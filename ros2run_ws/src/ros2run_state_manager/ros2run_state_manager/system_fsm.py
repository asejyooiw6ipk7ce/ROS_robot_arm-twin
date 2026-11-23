"""시스템 상태 전이표, 명령 가드, 작업 응답 및 외부 간섭 처리를 담당하는 FSM."""

# [모듈 개요]
# state_manager의 핵심 상태 전이 로직을 순수 파이썬으로 구현한 모듈이다.
#   - ROS 서비스·토픽 객체를 직접 알지 않고, 외부로 보낼 요청 정보만 반환한다.
#   - StartTask 대기 요청은 한 번에 하나만 허용하며 request_id로 늦은 응답을 식별한다.
#   - TaskStatus 종료 이벤트는 mission_id당 한 번만 반영한다.

from dataclasses import dataclass
import json
import logging
from typing import Optional

from ros2run_state_manager.state_constants import (
    ERR_LINK_LOST,
    ERR_NONE,
    ERR_ROBOT_MANUAL_MODE,
    ERR_TASK_ERROR,
    EVT_COMMAND_REJECTED,
    EVT_ESTOP_DETECTED,
    EVT_LINK_LOST_DETECTED,
    EVT_MANUAL_MODE_DETECTED,
    EVT_MISSION_DONE,
    EVT_MISSION_FAILED,
    EVT_MISSION_STARTED,
    EVT_MISSION_STOPPED,
    EVT_STOP_REQUESTED,
    EVT_TASK_ERROR,
    MissionType,
    REASON_BUSY,
    REASON_NOT_ALLOWED,
    REASON_NOT_IMPLEMENTED,
    REASON_PENDING,
    REASON_ROBOT_NOT_READY,
    REASON_TASK_TIMEOUT,
    REASON_TASK_UNAVAILABLE,
    REASON_UNKNOWN_COMMAND,
    RobotCondition,
    SystemCmd,
    SystemState,
    TaskControlCmd,
    TaskEvent,
)

_LOGGER = logging.getLogger(__name__)

# TaskStatus 종료 이벤트별 (last_event, message 적용 방식) 매핑
_TERMINAL_EVENT_UPDATES = {
    TaskEvent.DONE: (EVT_MISSION_DONE, False),
    TaskEvent.FAILED: (EVT_MISSION_FAILED, True),
    TaskEvent.STOPPED: (EVT_MISSION_STOPPED, False),
    TaskEvent.ERROR: (EVT_TASK_ERROR, True),
}

# 외부 간섭(ERROR 전이 대상)별 (error_code, last_event) 매핑
_INTERFERENCE_ERROR_MAP = {
    RobotCondition.LINK_LOST: (ERR_LINK_LOST, EVT_LINK_LOST_DETECTED),
    RobotCondition.MANUAL_MODE: (ERR_ROBOT_MANUAL_MODE, EVT_MANUAL_MODE_DETECTED),
}


@dataclass
class StartRequest:
    """노드가 task/start 서비스로 비동기 전송할 StartTask 요청 정보."""

    request_id: int  # 늦은 응답을 구분하기 위한 단조 증가 요청 식별자
    mission_type: int  # StartTask.Request 미션 유형 상수
    param: str  # 미션 파라미터 JSON 문자열


@dataclass
class CommandResult:
    """명령(SystemCommand) 또는 배치 요청(PlaceRequest)의 즉시 처리 결과."""

    accepted: bool  # 가드 및 전이표 통과 여부
    message: str  # 거부 사유(수락 시 빈 문자열)
    start: Optional[StartRequest] = None  # task/start로 보낼 요청 정보
    control: Optional[int] = None  # task/control로 보낼 제어 명령(STOP/ABORT)


class SystemFsm:
    """시스템 전역 상태(IDLE/RUNNING/HOMING/E_STOP/ERROR)와 전이 규칙을 관리한다."""

    def __init__(self) -> None:
        """초기 상태(IDLE)와 기동 자동 HOME 무장 상태로 FSM을 초기화한다."""
        self._state: SystemState = SystemState.IDLE  # 현재 시스템 상태
        self._error_code: str = ERR_NONE  # 현재 오류 코드
        self._last_event: str = ''  # 마지막 상태 전이/거부 이벤트
        self._message: str = ''  # 사람이 읽을 수 있는 상태 설명 또는 거부 사유
        self._mission_id: int = 0  # 현재 또는 마지막으로 수락된 미션 식별자
        self._next_request_id: int = 1  # StartTask 요청마다 증가하는 내부 번호
        self._pending_request_id: Optional[int] = None  # 응답 대기 중인 요청 식별자
        self._pending_target_state: Optional[SystemState] = None  # 수락 시 전이할 목표 상태
        self._handled_mission_id: Optional[int] = None  # 종료 이벤트를 이미 처리한 미션 번호
        self._auto_home_armed: bool = True  # 기동 직후 1회 자동 HOME 실행 가능 여부

    @property
    def state(self) -> SystemState:
        """현재 시스템 상태를 반환한다."""
        return self._state

    @property
    def error_code(self) -> str:
        """현재 시스템 오류 코드를 반환한다."""
        return self._error_code

    @property
    def last_event(self) -> str:
        """마지막으로 기록된 이벤트 문자열을 반환한다."""
        return self._last_event

    @property
    def message(self) -> str:
        """현재 상태 설명 또는 거부 사유 문자열을 반환한다."""
        return self._message

    @property
    def mission_id(self) -> int:
        """현재 또는 마지막으로 수락된 미션 번호를 반환한다."""
        return self._mission_id

    @property
    def pending_request_id(self) -> Optional[int]:
        """현재 응답 대기 중인 StartTask 요청 식별자를 반환한다."""
        return self._pending_request_id

    def _clear_pending(self) -> None:
        """대기 중인 StartTask 요청 정보를 초기화한다."""
        self._pending_request_id = None
        self._pending_target_state = None

    @staticmethod
    def _robot_guard_reason(robot_cond: RobotCondition) -> Optional[str]:
        """로봇 조건이 정상이 아니면 가드 거부 사유 문자열을 반환한다."""
        if robot_cond == RobotCondition.OK:
            return None
        if robot_cond == RobotCondition.WAITING:
            return REASON_ROBOT_NOT_READY
        return robot_cond.value

    def _check_start_guards(
        self,
        allowed_states: tuple[SystemState, ...],
        wrong_state_reason: str,
        robot_cond: RobotCondition,
        task_ready: bool,
    ) -> Optional[str]:
        """시작 계열 명령의 가드 조건을 우선순위에 따라 검사해 거부 사유를 반환한다."""
        if self._pending_request_id is not None:
            return REASON_PENDING
        if self._state not in allowed_states:
            return wrong_state_reason
        robot_reason = self._robot_guard_reason(robot_cond)
        if robot_reason is not None:
            return robot_reason
        if not task_ready:
            return REASON_TASK_UNAVAILABLE
        return None

    def _create_start_request(
        self,
        mission_type: MissionType,
        param: str,
        target_state: SystemState,
    ) -> StartRequest:
        """새 StartTask 요청을 생성해 대기 상태로 등록하고 자동 HOME을 해제한다."""
        request_id = self._next_request_id
        self._next_request_id += 1
        self._pending_request_id = request_id
        self._pending_target_state = target_state
        self._auto_home_armed = False
        return StartRequest(
            request_id=request_id,
            mission_type=int(mission_type),
            param=param,
        )

    def _start_if_allowed(
        self,
        allowed_states: tuple[SystemState, ...],
        wrong_state_reason: str,
        mission_type: MissionType,
        param: str,
        target_state: SystemState,
        robot_cond: RobotCondition,
        task_ready: bool,
    ) -> CommandResult:
        """가드를 검사해 통과하면 StartRequest를 포함한 수락 결과를 반환한다."""
        reason = self._check_start_guards(
            allowed_states=allowed_states,
            wrong_state_reason=wrong_state_reason,
            robot_cond=robot_cond,
            task_ready=task_ready,
        )
        if reason is not None:
            return CommandResult(accepted=False, message=reason)

        req = self._create_start_request(mission_type, param, target_state)
        return CommandResult(accepted=True, message='', start=req)

    def handle_command(
        self,
        cmd: int,
        robot_cond: RobotCondition,
        task_ready: bool,
    ) -> CommandResult:
        """
        시스템 명령(START/HOME/RESET/STOP/MANUAL)을 전이표와 가드로 처리한다.

        인자:
            cmd: SystemCommand 요청의 cmd 정수 값.
            robot_cond: 현재 로봇 감시 판정 결과.
            task_ready: task/start 서비스 준비 여부.

        반환:
            즉시 응답 여부와 전송할 StartRequest 또는 TaskControl 명령을 담은 CommandResult.

        부작용:
            수락 시 대기 요청·자동 HOME 무장을 갱신하거나 STOP 시 즉시 IDLE로 전이한다.
        """
        if cmd == SystemCmd.MANUAL:
            return CommandResult(accepted=False, message=REASON_NOT_IMPLEMENTED)

        if cmd == SystemCmd.STOP:
            if self._state in (SystemState.RUNNING, SystemState.HOMING):
                # STOP은 task 응답을 기다리지 않고 즉시 IDLE로 전이한다.
                self._clear_pending()
                self._state = SystemState.IDLE
                self._error_code = ERR_NONE
                self._last_event = EVT_STOP_REQUESTED
                self._message = ''
                return CommandResult(
                    accepted=True,
                    message='',
                    control=int(TaskControlCmd.STOP),
                )
            if self._state == SystemState.IDLE and self._pending_request_id is not None:
                # 대기 중인 요청만 취소하고, 나중에 수락 응답이 오면 늦은 수락 규칙으로 ABORT한다.
                self._clear_pending()
                self._last_event = EVT_STOP_REQUESTED
                self._message = ''
                return CommandResult(accepted=True, message='')
            return CommandResult(accepted=False, message=REASON_NOT_ALLOWED)

        if cmd == SystemCmd.START:
            return self._start_if_allowed(
                allowed_states=(SystemState.IDLE,),
                wrong_state_reason=REASON_BUSY,
                mission_type=MissionType.PALLETIZING,
                param='',
                target_state=SystemState.RUNNING,
                robot_cond=robot_cond,
                task_ready=task_ready,
            )

        if cmd == SystemCmd.HOME:
            return self._start_if_allowed(
                allowed_states=(SystemState.IDLE,),
                wrong_state_reason=REASON_BUSY,
                mission_type=MissionType.HOME,
                param='',
                target_state=SystemState.HOMING,
                robot_cond=robot_cond,
                task_ready=task_ready,
            )

        if cmd == SystemCmd.RESET:
            return self._start_if_allowed(
                allowed_states=(SystemState.E_STOP, SystemState.ERROR),
                wrong_state_reason=REASON_NOT_ALLOWED,
                mission_type=MissionType.HOME,
                param='',
                target_state=SystemState.HOMING,
                robot_cond=robot_cond,
                task_ready=task_ready,
            )

        return CommandResult(accepted=False, message=REASON_UNKNOWN_COMMAND)

    def handle_place(
        self,
        color: str,
        marker_id: int,
        robot_cond: RobotCondition,
        task_ready: bool,
    ) -> CommandResult:
        """
        단일 블록 배치 요청(PlaceRequest)을 가드 검사 후 PLACE_ONE 미션으로 변환한다.

        인자:
            color: 배치할 블록 색상 문자열.
            marker_id: 목표 팔레트 마커 식별자.
            robot_cond: 현재 로봇 감시 판정 결과.
            task_ready: task/start 서비스 준비 여부.

        반환:
            즉시 응답 여부와 PLACE_ONE StartRequest를 담은 CommandResult.

        부작용:
            가드 통과 시 대기 요청을 등록하고 자동 HOME 무장을 해제한다.
        """
        # 색·마커 유효성 검증은 task_manager의 DETECT 단계가 담당하므로 여기서는 직렬화만 수행한다.
        param = json.dumps({'color': color, 'marker_id': marker_id})
        return self._start_if_allowed(
            allowed_states=(SystemState.IDLE,),
            wrong_state_reason=REASON_BUSY,
            mission_type=MissionType.PLACE_ONE,
            param=param,
            target_state=SystemState.RUNNING,
            robot_cond=robot_cond,
            task_ready=task_ready,
        )

    def on_start_response(
        self,
        request_id: int,
        accepted: bool,
        message: str,
        mission_id: int,
    ) -> Optional[int]:
        """
        비동기 StartTask 응답을 처리해 상태를 전이하거나 늦은 수락 시 ABORT를 반환한다.

        인자:
            request_id: StartTask 호출 시 발급한 내부 요청 식별자.
            accepted: task_manager의 요청 수락 여부.
            message: task_manager가 반환한 거부 사유.
            mission_id: 수락 시 task_manager가 발급한 미션 번호.

        반환:
            취소된 요청에 대한 늦은 수락이면 TaskControlCmd.ABORT, 그 외에는 None.

        부작용:
            대기 요청이 수락되면 목표 상태로 전이하고 mission_id·MISSION_STARTED를 기록한다.
            거부되면 상태는 유지하고 COMMAND_REJECTED와 거부 사유를 기록한다.
        """
        if self._pending_request_id is None or request_id != self._pending_request_id:
            if accepted:
                _LOGGER.warning(
                    '취소된 StartTask에 늦은 수락 응답 도착(request_id=%s, mission_id=%s): ABORT 전송',
                    request_id,
                    mission_id,
                )
                return int(TaskControlCmd.ABORT)
            _LOGGER.info(
                '취소된 StartTask 거부 응답 무시(request_id=%s, message=%s)',
                request_id,
                message,
            )
            return None

        target_state = self._pending_target_state
        self._clear_pending()

        if accepted:
            assert target_state is not None
            self._state = target_state
            self._error_code = ERR_NONE
            self._mission_id = int(mission_id)
            # task_manager 재기동 등으로 같은 mission_id가 다시 발급돼도 종료를 처리하도록 초기화한다.
            self._handled_mission_id = None
            self._last_event = EVT_MISSION_STARTED
            self._message = ''
            return None

        self._last_event = EVT_COMMAND_REJECTED
        self._message = str(message)
        return None

    def on_start_timeout(self, request_id: int) -> None:
        """
        마감 초과된 StartTask 대기 요청을 취소하고 타임아웃 거부 이벤트를 기록한다.

        인자:
            request_id: 마감 시간을 초과한 내부 요청 식별자.

        부작용:
            일치하는 대기 요청이 있으면 대기를 해제하고 COMMAND_REJECTED(TASK_TIMEOUT)를 기록한다.
        """
        if self._pending_request_id != request_id:
            return
        self._clear_pending()
        self._last_event = EVT_COMMAND_REJECTED
        self._message = REASON_TASK_TIMEOUT

    def on_task_status(self, mission_id: int, event: int, reason: str) -> None:
        """
        수신한 TaskStatus 종료 이벤트를 현재 미션과 대조해 중복 없이 상태를 전이한다.

        인자:
            mission_id: 수신한 TaskStatus 메시지의 미션 번호.
            event: TaskStatus 이벤트 코드(DONE/FAILED/STOPPED/ERROR 등).
            reason: 실패 또는 오류 사유 문자열.

        부작용:
            E_STOP·ERROR 상태에서는 기존 상태와 원인 이벤트(last_event·message)를 유지하고
            종료 이벤트를 무시한다. 그 외 상태에서는 미션당 한 번만 last_event·message를
            갱신하고 RUNNING/HOMING이면 IDLE 또는 ERROR로 전이한다.
        """
        if event not in _TERMINAL_EVENT_UPDATES:
            return

        # StartTask 응답보다 TaskStatus가 먼저 오면 mission_id가 아직 반영되지 않아 무시된다.
        # task_manager가 종료 상태를 1 Hz로 재발행하므로 응답 처리 후 다음 발행분에서 정상 반영된다.
        if self._mission_id == 0 or int(mission_id) != self._mission_id:
            return

        # 1 Hz 재발행으로 같은 종료 이벤트가 반복 수신되므로 미션당 한 번만 처리한다.
        if self._handled_mission_id == int(mission_id):
            return
        self._handled_mission_id = int(mission_id)

        if self._state in (SystemState.E_STOP, SystemState.ERROR):
            # 간섭·오류로 이미 전이한 상태의 원인 이벤트(*_DETECTED, TASK_ERROR)를
            # Unity가 계속 볼 수 있도록 last_event·message·상태를 유지한다.
            _LOGGER.info(
                '종료 이벤트 무시(mission_id=%s, event=%s, reason=%s, state=%s): '
                '기존 상태·원인 이벤트 유지',
                mission_id,
                TaskEvent(event).name,
                reason,
                self._state.name,
            )
            return

        if self._state == SystemState.HOMING and event == TaskEvent.FAILED:
            _LOGGER.warning(
                'HOMING 중 작업 FAILED 수신(계약 위반, mission_id=%s, reason=%s): 상태 유지',
                mission_id,
                reason,
            )
            return

        last_event, keep_reason = _TERMINAL_EVENT_UPDATES[TaskEvent(event)]
        self._last_event = last_event
        self._message = str(reason) if keep_reason else ''

        if self._state in (SystemState.RUNNING, SystemState.HOMING):
            if event == TaskEvent.ERROR:
                self._state = SystemState.ERROR
                self._error_code = ERR_TASK_ERROR
            else:
                self._state = SystemState.IDLE
                self._error_code = ERR_NONE

    def on_robot_condition(self, robot_cond: RobotCondition) -> Optional[int]:
        """
        로봇 감시 결과를 반영해 비상정지·연결 끊김·수동 모드 전이와 ABORT 여부를 결정한다.

        인자:
            robot_cond: robot_condition 함수가 판정한 현재 로봇 조건.

        반환:
            간섭으로 전이가 발생하면 TaskControlCmd.ABORT, 변화가 없으면 None.

        부작용:
            전이가 발생하면 대기 요청 취소·자동 HOME 해제를 수행하고 E_STOP 또는 ERROR로 전이한다.
        """
        if robot_cond == RobotCondition.ESTOP:
            if self._state == SystemState.E_STOP:
                return None
            self._state = SystemState.E_STOP
            self._error_code = ERR_NONE
            self._last_event = EVT_ESTOP_DETECTED
            self._message = ''
            self._clear_pending()
            self._auto_home_armed = False
            return int(TaskControlCmd.ABORT)

        error_spec = _INTERFERENCE_ERROR_MAP.get(robot_cond)
        if error_spec is not None:
            if self._state in (SystemState.E_STOP, SystemState.ERROR):
                return None
            error_code, last_event = error_spec
            self._state = SystemState.ERROR
            self._error_code = error_code
            self._last_event = last_event
            self._message = ''
            self._clear_pending()
            self._auto_home_armed = False
            return int(TaskControlCmd.ABORT)

        return None

    def poll_auto_home(
        self,
        robot_cond: RobotCondition,
        task_ready: bool,
    ) -> Optional[StartRequest]:
        """
        기동 직후 1회 자동 HOME 조건이 모두 충족되면 HOME 시작 요청을 반환한다.

        인자:
            robot_cond: 현재 로봇 감시 판정 결과.
            task_ready: task/start 서비스 준비 여부.

        반환:
            조건 충족 시 HOME StartRequest, 미충족 또는 이미 실행된 경우 None.

        부작용:
            요청을 반환하면 자동 HOME 무장을 해제하고 대기 요청으로 등록한다.
        """
        if (
            self._auto_home_armed
            and self._state == SystemState.IDLE
            and self._pending_request_id is None
            and robot_cond == RobotCondition.OK
            and task_ready
        ):
            return self._create_start_request(MissionType.HOME, '', SystemState.HOMING)
        return None

    def note_control_problem(self, reason: str) -> None:
        """
        제어 서비스(TaskControl) 전송 실패 또는 타임아웃 사유를 상태 메시지에 기록한다.

        인자:
            reason: 기록할 제어 오류 사유 문자열.

        부작용:
            현재 message 속성을 reason으로 갱신한다.
        """
        self._message = str(reason)
