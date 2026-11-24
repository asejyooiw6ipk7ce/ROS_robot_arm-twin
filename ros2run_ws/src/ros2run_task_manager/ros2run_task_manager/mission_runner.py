"""Pure-Python mission runner for PLACE_ONE and HOME execution."""

# [모듈 개요]
# rclpy 없이 동작하는 task_manager 미션 실행기(MissionRunner)와 결과 분류 순수 함수를 정의한다.
#
# [control·perception 덕 타이핑 계약]
# 별도의 Protocol/ABC 파일 없이 아래 4개 메서드 시그니처를 계약으로 사용한다.
# (테스트에서는 test/fakes.py, ROS 노드 브랜치에서는 service_clients.py가 구현한다.)
#   - control.move_to(pose: Pose, mode: MoveMode, speed: float, timeout_s: float) -> MoveResult
#   - control.gripper(cmd: GripperCmd) -> GripResult
#   - control.recover() -> MoveResult
#   - perception.detect(scene: Scene) -> DetectResult
#   호출 실패·타임아웃은 예외 대신 결과 객체(FAILED/TIMEOUT 또는 DetectResult(success=False))로
#   반환해야 하며, 포트가 예외를 던지면 잡지 않고 그대로 전파한다.
#
# [계약·가정]
#   - 노드는 Stop 시 stop Event만 set, ABORT 시 abort와 stop을 둘 다 set한다.
#   - stop 플래그는 작업 중단 지시일 뿐 하드웨어 안전 기능이 아니다.
#   - [가정] PALLET 검출에서 같은 marker_id가 여러 개 오면 첫 번째 마커를 사용한다.
#   - [가정] HOME 실행 시 직전 목표(last_target)가 있으면 travel_z로 먼저 MoveL 상승 후
#     홈으로 이동한다 (아키텍처 8.4 [미결] 보수적 가정).
#   - SAFE_FINISH·HOME 상승은 last_target.z < travel_z일 때만 수행한다(하강 MoveL 금지).
#   - MoveTo 응답이 OK이면 목표를, REJECTED이면 직전 값을 유지하고, STOPPED·TIMEOUT·FAILED는
#     min(목표.z, 직전.z)로 기록한다(직전 값 없으면 목표 그대로).
#   - 끝나지 않은 이동은 출발점과 목표 사이 어딘가에 있으므로 더 낮은 높이로 본다.
#     수평 이동은 안전 높이에서만 하고 오르내림은 수직이라는 이동 규칙을 전제로 한다.

from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
import threading
import time
from typing import Any, Optional

from ros2run_task_manager.pick_place_poses import grasp_poses, place_poses
from ros2run_task_manager.slot_ledger import SlotLedger
from ros2run_task_manager.task_config import TaskConfig
from ros2run_task_manager.task_constants import (
    Event,
    GripperCmd,
    GripState,
    INTERFERENCE_REASONS,
    MoveMode,
    REASON_ABORT_TIMEOUT,
    REASON_DETECT_FAILED,
    REASON_GRIP_EMPTY,
    REASON_GRIPPER_FAILED,
    REASON_MOVE_FAILED,
    REASON_MOVE_REJECTED,
    REASON_MOVE_TIMEOUT,
    REASON_NO_PALLET,
    REASON_NO_PICKABLE_BLOCK,
    REASON_RECOVER_FAILED,
    REASON_SAFE_FINISH_FAILED,
    REASON_SLOTS_FULL,
    REASON_UNKNOWN_COLOR,
    REASON_UNKNOWN_MARKER,
    ResultCode,
    Scene,
    Step,
)
from ros2run_task_manager.task_types import (
    Block,
    DetectResult,
    GripResult,
    Marker,
    MissionOutcome,
    MoveResult,
    Pose,
)


class CallStatus(IntEnum):
    """Normalized outcome category for a port call."""

    OK = 0
    STOPPED = 1
    INTERFERENCE = 2
    FAILED = 3


@dataclass(frozen=True)
class CallClassification:
    """Classified port call outcome with optional reason and detail."""

    status: CallStatus
    reason: str = ''
    detail: str = ''


class _MissionStopped(Exception):
    """Internal control-flow signal when mission is stopped by user or control."""

    def __init__(self, detail: str = '') -> None:
        """Initialize stopped signal with optional detail text."""
        super().__init__(detail)
        self.detail = detail


class _MissionInterference(Exception):
    """Internal control-flow signal when external control interference is reported."""

    def __init__(self, reason: str) -> None:
        """Initialize interference signal with standardized reason."""
        super().__init__(reason)
        self.reason = reason


class _MissionFailed(Exception):
    """Internal control-flow signal for non-interference mission failure."""

    def __init__(self, reason: str, detail: str = '') -> None:
        """Initialize failure signal with standardized reason and detail."""
        super().__init__(reason)
        self.reason = reason
        self.detail = detail


def classify_move_result(
    result: MoveResult,
    *,
    stop_requested: bool = False,
) -> CallClassification:
    """Classify a MoveTo service result and post-call stop state."""
    if result.code == ResultCode.STOPPED:
        return CallClassification(CallStatus.STOPPED, '', result.message)
    # ABORT 시 stop과 abort가 함께 set되므로 간섭(ESTOP 등)을 stop_requested보다 먼저 판정한다
    if result.code == ResultCode.FAILED and result.message in INTERFERENCE_REASONS:
        return CallClassification(
            CallStatus.INTERFERENCE, result.message, result.message
        )
    if result.code == ResultCode.OK:
        if stop_requested:
            return CallClassification(CallStatus.STOPPED, '', result.message)
        return CallClassification(CallStatus.OK)
    if result.code == ResultCode.REJECTED:
        return CallClassification(
            CallStatus.FAILED, REASON_MOVE_REJECTED, result.message
        )
    if result.code == ResultCode.TIMEOUT:
        return CallClassification(
            CallStatus.FAILED, REASON_MOVE_TIMEOUT, result.message
        )
    return CallClassification(
        CallStatus.FAILED, REASON_MOVE_FAILED, result.message
    )


def classify_gripper_result(
    cmd: GripperCmd,
    result: GripResult,
    *,
    stop_requested: bool = False,
) -> CallClassification:
    """Classify a Gripper service result and post-call stop state."""
    if result.code == ResultCode.STOPPED:
        return CallClassification(CallStatus.STOPPED, '', result.message)
    if result.code == ResultCode.FAILED and result.message in INTERFERENCE_REASONS:
        return CallClassification(
            CallStatus.INTERFERENCE, result.message, result.message
        )
    if result.code != ResultCode.OK:
        return CallClassification(
            CallStatus.FAILED, REASON_GRIPPER_FAILED, result.message
        )
    if cmd == GripperCmd.CLOSE and result.grip_state != GripState.HOLDING:
        return CallClassification(
            CallStatus.FAILED, REASON_GRIP_EMPTY, result.message
        )
    if stop_requested:
        return CallClassification(CallStatus.STOPPED, '', result.message)
    return CallClassification(CallStatus.OK)


def classify_recover_result(
    result: MoveResult,
    *,
    stop_requested: bool = False,
) -> CallClassification:
    """Classify a Recover service result and post-call stop state."""
    if result.code == ResultCode.STOPPED:
        return CallClassification(CallStatus.STOPPED, '', result.message)
    if result.code == ResultCode.FAILED and result.message in INTERFERENCE_REASONS:
        return CallClassification(
            CallStatus.INTERFERENCE, result.message, result.message
        )
    if result.code == ResultCode.OK:
        if stop_requested:
            return CallClassification(CallStatus.STOPPED, '', result.message)
        return CallClassification(CallStatus.OK)
    return CallClassification(
        CallStatus.FAILED, REASON_RECOVER_FAILED, result.message
    )


def classify_detect_result(
    result: DetectResult,
    *,
    stop_requested: bool = False,
) -> CallClassification:
    """Classify a Detect service result and post-call stop state."""
    if not result.success:
        return CallClassification(
            CallStatus.FAILED, REASON_DETECT_FAILED, result.message
        )
    if stop_requested:
        return CallClassification(CallStatus.STOPPED, '', result.message)
    return CallClassification(CallStatus.OK)


def _noop_step(_step: Step) -> None:
    """Ignore step updates when no callback is provided."""


def _noop_placed(_color: str, _marker_id: int) -> None:
    """Ignore placement notifications when no callback is provided."""


def _noop_total(_total: int) -> None:
    """총 작업 수 콜백이 없을 때 전달값을 무시한다."""


def _noop_target(_pose: Pose, _mode: MoveMode, _active: bool) -> None:
    """이동 목표 콜백이 없을 때 전달값을 무시한다."""


def _group_markers_by_color(
    pallets: tuple[Marker, ...],
) -> dict[str, list[Marker]]:
    """
    인식된 마커를 색상별로 묶고 같은 색상은 marker_id 오름차순으로 정렬한다.

    무엇을/왜: PALLETIZING에서 색에 맞는 마커를 id 순서대로 앞에서부터 채우기 위함이다.
    인자:
        pallets: PALLET 인식 결과 마커 튜플.
    반환:
        색상 문자열을 키로 하고 marker_id 오름차순 마커 목록을 값으로 갖는 딕셔너리.
    주의:
        같은 marker_id가 중복으로 들어오면 첫 번째 항목만 사용한다.
    """
    seen_ids: set[int] = set()
    by_color: dict[str, list[Marker]] = {}
    for marker in pallets:
        if marker.marker_id in seen_ids:
            continue
        seen_ids.add(marker.marker_id)
        by_color.setdefault(marker.color, []).append(marker)
    for markers in by_color.values():
        markers.sort(key=lambda marker: marker.marker_id)
    return by_color


def _first_free_marker_slot(
    markers: list[Marker],
    ledger: SlotLedger,
) -> Optional[tuple[Marker, int]]:
    """마커 목록에서 빈 슬롯이 있는 첫 마커와 가장 낮은 빈 슬롯 번호를 반환한다."""
    for marker in markers:
        slot = ledger.next_free(marker.marker_id)
        if slot is not None:
            return (marker, slot)
    return None


def _plan_palletizing_counts(
    candidates: list[Block],
    markers_by_color: dict[str, list[Marker]],
    ledger: SlotLedger,
) -> tuple[int, dict[str, int]]:
    """
    첫 PICK 인식 결과를 바탕으로 색별 옮길 블록 수와 전체 total을 계산한다.

    무엇을/왜: 각 색에 대해 후보 블록 수와 해당 색 마커들의 빈 슬롯 합 중 작은 값을
    택해 합산한다.
    인자:
        candidates: 신뢰도·대상 마커 빈 슬롯 조건을 만족하는 후보 블록 목록.
        markers_by_color: 색상별 마커 목록.
        ledger: 마커별 빈 슬롯 조회용 장부.
    반환:
        (전체 total, 색별 남은 목표 개수 딕셔너리) 튜플.
    """
    block_counts: dict[str, int] = {}
    for block in candidates:
        block_counts[block.color] = block_counts.get(block.color, 0) + 1

    remaining_by_color: dict[str, int] = {}
    for color, count in block_counts.items():
        free_slots = sum(
            ledger.free_count(marker.marker_id)
            for marker in markers_by_color[color]
        )
        remaining_by_color[color] = min(count, free_slots)

    return (sum(remaining_by_color.values()), remaining_by_color)


def _raise_if_not_ok(classification: CallClassification) -> None:
    """Translate non-OK call classification into internal control-flow exception."""
    if classification.status == CallStatus.OK:
        return
    if classification.status == CallStatus.STOPPED:
        raise _MissionStopped(classification.detail)
    if classification.status == CallStatus.INTERFERENCE:
        raise _MissionInterference(classification.reason)
    raise _MissionFailed(classification.reason, classification.detail)


def _find_marker(pallets: tuple[Marker, ...], marker_id: int) -> Marker:
    """Select the first detected marker matching marker_id or raise _MissionFailed."""
    # [가정] 같은 marker_id가 여러 개 들어오면 첫 번째 항목을 사용한다
    for marker in pallets:
        if marker.marker_id == marker_id:
            return marker
    raise _MissionFailed(REASON_UNKNOWN_MARKER, f'marker_id={marker_id}')


def _find_best_block(
    blocks: tuple[Block, ...],
    color: str,
    min_confidence: float,
) -> Block:
    """Select the highest-confidence block matching color and threshold."""
    candidates = [
        block for block in blocks
        if block.color == color and block.confidence >= min_confidence
    ]
    if not candidates:
        raise _MissionFailed(REASON_UNKNOWN_COLOR, f'color={color}')
    return max(candidates, key=lambda block: block.confidence)


class MissionRunner:
    """주입된 control·perception 포트로 PALLETIZING·PLACE_ONE·HOME 미션을 실행한다."""

    def __init__(
        self,
        control: Any,
        perception: Any,
        cfg: TaskConfig,
        *,
        on_step: Callable[[Step], None] = _noop_step,
        on_placed: Callable[[str, int], None] = _noop_placed,
        on_total: Callable[[int], None] = _noop_total,
        on_target: Callable[[Pose, MoveMode, bool], None] = _noop_target,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        """포트·설정·콜백·실행 상태를 초기화한다."""
        self._control = control
        self._perception = perception
        self._cfg = cfg
        self._on_step = on_step
        self._on_placed = on_placed
        self._on_total = on_total
        self._on_target = on_target
        self._sleep = sleep
        self.grip_state: GripState = GripState.UNKNOWN
        self.last_target: Optional[Pose] = None
        # 마커별 점유 슬롯 기록 (grip_state·last_target처럼 미션 사이에 유지한다)
        self.slot_ledger: SlotLedger = SlotLedger(4 * cfg.layers)
        # 예외 발생 시 실패 단계 보고를 위해 현재 진행 단계를 보관한다
        self._current_step: Step = Step.NONE

    def _set_step(self, step: Step) -> None:
        """현재 실행 단계를 기록하고 단계 변경 콜백을 호출한다."""
        self._current_step = step
        self._on_step(step)

    def _call_move(
        self,
        pose: Pose,
        mode: MoveMode,
        speed: float,
        timeout_s: float,
        stop: threading.Event,
    ) -> None:
        """이동 목표를 알린 뒤 MoveTo를 호출하고 결과에 따라 last_target을 갱신한다."""
        if stop.is_set():
            raise _MissionStopped('')
        self._on_target(pose, mode, True)
        try:
            result = self._control.move_to(pose, mode, speed, timeout_s)
        finally:
            # move_to 중 예외가 나도 latched active=true가 남지 않도록 종료를 알린다.
            self._on_target(pose, mode, False)
        if result.code == ResultCode.OK:
            self.last_target = pose
        elif result.code != ResultCode.REJECTED:
            if self.last_target is None:
                self.last_target = pose
            else:
                self.last_target = Pose(
                    x=pose.x,
                    y=pose.y,
                    z=min(pose.z, self.last_target.z),
                    rz=pose.rz,
                )
        _raise_if_not_ok(
            classify_move_result(result, stop_requested=stop.is_set())
        )

    def _call_gripper(
        self,
        cmd: GripperCmd,
        stop: threading.Event,
    ) -> GripResult:
        """Send a Gripper request, update grip_state, and classify outcome."""
        if stop.is_set():
            raise _MissionStopped('')
        result = self._control.gripper(cmd)
        self.grip_state = result.grip_state
        _raise_if_not_ok(
            classify_gripper_result(cmd, result, stop_requested=stop.is_set())
        )
        return result

    def _call_detect(
        self,
        scene: Scene,
        stop: threading.Event,
    ) -> DetectResult:
        """Send a Detect request and classify outcome."""
        if stop.is_set():
            raise _MissionStopped('')
        result = self._perception.detect(scene)
        _raise_if_not_ok(
            classify_detect_result(result, stop_requested=stop.is_set())
        )
        return result

    def _call_recover(self, stop: threading.Event) -> None:
        """Send a Recover request and classify outcome."""
        if stop.is_set():
            raise _MissionStopped('')
        result = self._control.recover()
        _raise_if_not_ok(
            classify_recover_result(result, stop_requested=stop.is_set())
        )

    def _move_above_last_target(self, stop: threading.Event) -> None:
        """Move linearly to travel_z above last_target only when below travel_z."""
        if self.last_target is None or self.last_target.z >= self._cfg.travel_z:
            return
        rise = Pose(
            x=self.last_target.x,
            y=self.last_target.y,
            z=self._cfg.travel_z,
            rz=self.last_target.rz,
        )
        self._call_move(
            rise,
            MoveMode.L,
            self._cfg.speed_l,
            self._cfg.timeout_l_s,
            stop,
        )

    def _handle_interference(
        self,
        step: Step,
        reason: str,
        abort: threading.Event,
    ) -> MissionOutcome:
        """Wait up to abort_wait_s for ABORT confirmation after interference failure."""
        if abort.wait(self._cfg.abort_wait_s):
            return MissionOutcome(Event.STOPPED, step, reason, reason)
        return MissionOutcome(Event.ERROR, step, REASON_ABORT_TIMEOUT, reason)

    def _run_safe_finish(
        self,
        failed_step: Step,
        failed_reason: str,
        failed_detail: str,
        stop: threading.Event,
        abort: threading.Event,
    ) -> MissionOutcome:
        """Raise to travel_z if last_target exists and move to home without touching gripper."""
        self._on_step(Step.SAFE_FINISH)
        try:
            self._move_above_last_target(stop)
            self._call_move(
                self._cfg.home,
                MoveMode.J,
                self._cfg.speed_home,
                self._cfg.timeout_home_s,
                stop,
            )
        except _MissionStopped as exc:
            return MissionOutcome(
                Event.STOPPED, Step.SAFE_FINISH, '', exc.detail
            )
        except _MissionInterference as exc:
            return self._handle_interference(
                Step.SAFE_FINISH, exc.reason, abort
            )
        except _MissionFailed as exc:
            return MissionOutcome(
                Event.ERROR,
                Step.SAFE_FINISH,
                REASON_SAFE_FINISH_FAILED,
                exc.detail or exc.reason,
            )
        return MissionOutcome(
            Event.FAILED, failed_step, failed_reason, failed_detail
        )

    def _pick_and_place(
        self,
        block: Block,
        marker: Marker,
        slot: int,
        stop: threading.Event,
    ) -> None:
        """
        블록 하나를 집어 지정된 마커의 슬롯에 놓는 공통 동작(APPROACH~VERIFY)을 수행한다.

        무엇을/왜: PLACE_ONE과 PALLETIZING이 동일한 파지·적재·열림 확인 절차를 공유한다.
        인자:
            block: 집을 대상 블록.
            marker: 놓을 대상 팔레트 마커.
            slot: 마커 내부 슬롯 번호 (0 ~ 4 * layers - 1).
            stop: 중단 요청 이벤트.
        주의:
            놓기 OPEN이 OK를 반환한 직후 슬롯 기록을 채운다. 이후 상승이나 RETURN_HOME이
            실패해도 블록은 이미 해당 칸 위에 놓여 있기 때문이다.
        """
        cfg = self._cfg
        pick_above, grasp = grasp_poses(block, cfg)
        place_above, release = place_poses(marker, slot, cfg)

        self._set_step(Step.APPROACH)
        self._call_move(
            pick_above,
            MoveMode.J,
            cfg.speed_j,
            cfg.timeout_j_s,
            stop,
        )

        self._set_step(Step.GRASP)
        self._call_gripper(GripperCmd.OPEN, stop)
        self._sleep(cfg.open_settle_s)
        self._call_move(
            grasp,
            MoveMode.L,
            cfg.speed_l,
            cfg.timeout_l_s,
            stop,
        )
        self._call_gripper(GripperCmd.CLOSE, stop)

        self._set_step(Step.RETREAT)
        self._call_move(
            pick_above,
            MoveMode.L,
            cfg.speed_l,
            cfg.timeout_l_s,
            stop,
        )

        self._set_step(Step.PLACE)
        self._call_move(
            place_above,
            MoveMode.J,
            cfg.speed_j,
            cfg.timeout_j_s,
            stop,
        )
        self._call_move(
            release,
            MoveMode.L,
            cfg.speed_l,
            cfg.timeout_l_s,
            stop,
        )
        self._call_gripper(GripperCmd.OPEN, stop)
        # 이후 상승이나 RETURN_HOME이 실패해도 블록은 이미 이 칸에 있으므로 즉시 점유 기록한다
        self.slot_ledger.mark_filled(marker.marker_id, slot)
        self._sleep(cfg.open_settle_s)
        self._call_move(
            place_above,
            MoveMode.L,
            cfg.speed_l,
            cfg.timeout_l_s,
            stop,
        )

        self._set_step(Step.VERIFY)
        if self.grip_state != GripState.OPEN:
            raise _MissionFailed(
                REASON_GRIPPER_FAILED,
                f'grip_state={self.grip_state.name}',
            )

    def run_place_one(
        self,
        color: str,
        marker_id: int,
        stop: threading.Event,
        abort: threading.Event,
    ) -> MissionOutcome:
        """
        지정 색상의 블록 하나를 지정 마커의 다음 빈 슬롯에 옮기는 PLACE_ONE 미션을 실행한다.

        무엇을/왜: 놓기 책상 마커를 인식하고 슬롯 장부에서 빈 칸을 찾은 뒤 집기·놓기 후 복귀한다.
        인자:
            color: 집을 블록 색상.
            marker_id: 놓을 대상 마커 ID.
            stop: 중단 요청 이벤트.
            abort: 외부 간섭 시 즉시 종료 확인용 이벤트.
        반환:
            미션 최종 종료 결과(MissionOutcome).
        주의:
            PLACE_ONE은 기존 슬롯 기록을 초기화하지 않는다.
        """
        cfg = self._cfg
        self._current_step = Step.NONE

        try:
            self._set_step(Step.OBSERVE)
            self._call_move(
                cfg.observe_place,
                MoveMode.J,
                cfg.speed_j,
                cfg.timeout_j_s,
                stop,
            )

            self._set_step(Step.DETECT)
            pallet_res = self._call_detect(Scene.PALLET, stop)
            marker = _find_marker(pallet_res.pallets, marker_id)
            slot = self.slot_ledger.next_free(marker.marker_id)
            if slot is None:
                raise _MissionFailed(
                    REASON_SLOTS_FULL, f'marker_id={marker_id}'
                )

            self._set_step(Step.OBSERVE)
            self._call_move(
                cfg.observe_pick,
                MoveMode.J,
                cfg.speed_j,
                cfg.timeout_j_s,
                stop,
            )

            self._set_step(Step.DETECT)
            pick_res = self._call_detect(Scene.PICK, stop)
            block = _find_best_block(
                pick_res.blocks, color, cfg.min_confidence
            )
            # 검출 결과를 여기서 래칭해 이후 단계에서는 재검출 없이 동일 목표를 사용한다
            self._pick_and_place(block, marker, slot, stop)

            self._on_placed(color, marker_id)

            self._set_step(Step.RETURN_HOME)
            self._call_move(
                cfg.home,
                MoveMode.J,
                cfg.speed_home,
                cfg.timeout_home_s,
                stop,
            )
        except _MissionStopped as exc:
            return MissionOutcome(
                Event.STOPPED, self._current_step, '', exc.detail
            )
        except _MissionInterference as exc:
            return self._handle_interference(
                self._current_step, exc.reason, abort
            )
        except _MissionFailed as exc:
            return self._run_safe_finish(
                self._current_step, exc.reason, exc.detail, stop, abort
            )

        return MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')

    def run_palletizing(
        self,
        stop: threading.Event,
        abort: threading.Event,
    ) -> MissionOutcome:
        """
        집기 책상의 블록을 색에 맞는 놓기 마커 슬롯으로 전부 옮기는 PALLETIZING 미션을 실행한다.

        무엇을/왜: 놓기 책상 마커를 인식하고 슬롯 장부를 비운 뒤, 첫 PICK 인식에서 계획한
        total 개수만큼 신뢰도가 높은 블록부터 순서대로 옮긴 후 홈으로 복귀한다.
        인자:
            stop: 중단 요청 이벤트.
            abort: 외부 간섭 시 즉시 종료 확인용 이벤트.
        반환:
            미션 최종 종료 결과(MissionOutcome).
        주의:
            GRASP 단계의 GRIP_EMPTY 실패만 max_retries까지 상승 후 재시도하며,
            그 외 실패·STOPPED·외부 간섭은 즉시 SAFE_FINISH 또는 중단 흐름으로 넘어간다.
        """
        cfg = self._cfg
        self._current_step = Step.NONE

        try:
            self._set_step(Step.OBSERVE)
            self._call_move(
                cfg.observe_place,
                MoveMode.J,
                cfg.speed_j,
                cfg.timeout_j_s,
                stop,
            )

            self._set_step(Step.DETECT)
            pallet_res = self._call_detect(Scene.PALLET, stop)
            if not pallet_res.pallets:
                raise _MissionFailed(REASON_NO_PALLET, 'no pallet markers')

            self.slot_ledger.reset()
            markers_by_color = _group_markers_by_color(pallet_res.pallets)

            total: Optional[int] = None
            remaining_by_color: dict[str, int] = {}
            placed = 0
            retries = 0

            # 비전이 매번 새로 인식하지만, 미션 중 블록이 추가되거나 고정 장면 Mock에서
            # 같은 블록이 다시 잡혀도 처음 계획한 개수만큼만 옮기고 끝나도록 placed < total로 제한한다
            while total is None or placed < total:
                self._set_step(Step.OBSERVE)
                self._call_move(
                    cfg.observe_pick,
                    MoveMode.J,
                    cfg.speed_j,
                    cfg.timeout_j_s,
                    stop,
                )

                self._set_step(Step.DETECT)
                pick_res = self._call_detect(Scene.PICK, stop)

                candidates = [
                    block for block in pick_res.blocks
                    if block.confidence >= cfg.min_confidence
                    and block.color in markers_by_color
                    and _first_free_marker_slot(
                        markers_by_color[block.color], self.slot_ledger
                    ) is not None
                    # 고정 장면 Mock에서도 색별 계획 수량만 옮기도록 남은 색 수량이 있는 블록만 고른다
                    and (
                        total is None
                        or remaining_by_color.get(block.color, 0) > 0
                    )
                ]

                if total is None:
                    total, remaining_by_color = _plan_palletizing_counts(
                        candidates, markers_by_color, self.slot_ledger
                    )
                    self._on_total(total)
                    if total == 0:
                        raise _MissionFailed(
                            REASON_NO_PICKABLE_BLOCK, 'no pickable blocks'
                        )

                if not candidates:
                    break

                block = max(candidates, key=lambda item: item.confidence)
                target = _first_free_marker_slot(
                    markers_by_color[block.color], self.slot_ledger
                )
                assert target is not None
                marker, slot = target

                try:
                    self._pick_and_place(block, marker, slot, stop)
                except _MissionFailed as exc:
                    if (
                        self._current_step != Step.GRASP
                        or exc.reason != REASON_GRIP_EMPTY
                    ):
                        raise
                    retries += 1
                    if retries > cfg.max_retries:
                        raise
                    # 관측 자세로 가는 MoveJ를 낮은 위치에서 시작하지 않도록 먼저 안전 높이로 상승한다
                    self._move_above_last_target(stop)
                    continue

                self._on_placed(block.color, marker.marker_id)
                placed += 1
                remaining_by_color[block.color] -= 1

            self._set_step(Step.RETURN_HOME)
            self._call_move(
                cfg.home,
                MoveMode.J,
                cfg.speed_home,
                cfg.timeout_home_s,
                stop,
            )
        except _MissionStopped as exc:
            return MissionOutcome(
                Event.STOPPED, self._current_step, '', exc.detail
            )
        except _MissionInterference as exc:
            return self._handle_interference(
                self._current_step, exc.reason, abort
            )
        except _MissionFailed as exc:
            return self._run_safe_finish(
                self._current_step, exc.reason, exc.detail, stop, abort
            )

        return MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')

    def run_home(
        self,
        stop: threading.Event,
        abort: threading.Event,
    ) -> MissionOutcome:
        """Execute a HOME recovery and return-to-home mission."""
        cfg = self._cfg
        self._on_step(Step.RETURN_HOME)
        try:
            self._call_recover(stop)
            # [가정] 직전 목표가 있으면 travel_z로 먼저 상승한 뒤 홈으로 이동한다 (아키텍처 8.4 [미결])
            self._move_above_last_target(stop)
            self._call_move(
                cfg.home,
                MoveMode.J,
                cfg.speed_home,
                cfg.timeout_home_s,
                stop,
            )
            self._call_gripper(GripperCmd.OPEN, stop)
        except _MissionStopped as exc:
            return MissionOutcome(
                Event.STOPPED, Step.RETURN_HOME, '', exc.detail
            )
        except _MissionInterference as exc:
            return self._handle_interference(
                Step.RETURN_HOME, exc.reason, abort
            )
        except _MissionFailed as exc:
            return MissionOutcome(
                Event.ERROR, Step.RETURN_HOME, exc.reason, exc.detail
            )

        return MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
