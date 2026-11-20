"""FR5 RemoteCmdInterface command builder, response parser, and async client."""

# [모듈 개요]
# Fairino command_server의 RemoteCmdInterface 서비스(cmd_str -> cmd_res 문자열)를
# 파이썬 메서드로 감싼 래퍼. ROS 노드 자체가 아니라 "노드가 가진 서비스 클라이언트"를
# 주입받아 쓰는 구조라서, rclpy 없이도 FakeClient로 단위 테스트가 가능하다.
#   - build_command  : 'MoveJ(JNT1,10,0,0)' 같은 명령 문자열 생성
#   - parse_response : '0,a,b' 응답에서 결과코드 검사 후 데이터 토큰만 반환
#   - FairinoCommander: 서비스 호출 + 타임아웃 + 포인트 슬롯 관리

from collections.abc import Callable, Sequence
import math
import threading
from typing import Any, Optional

STOP_CMD = 'StopMotion()'  # TODO(실기 확인 R2): 정지 명령명 및 실기 정지 동작 확인 필요


# 예외 계층: FR5TimeoutError는 FR5Error의 하위 클래스이므로
# 호출 측에서 `except FR5Error`로 실패·타임아웃을 한 번에 잡을 수 있고,
# 타임아웃만 따로 처리하고 싶으면 FR5TimeoutError를 먼저 잡으면 된다.
class FR5Error(RuntimeError):
    """Error raised when an FR5 command fails or returns an invalid response."""


class FR5TimeoutError(FR5Error):
    """Error raised when a RemoteCmdInterface service call times out."""


def build_command(name: str, *args: Any) -> str:
    """Build an FR5 remote command string."""
    return name + '(' + ','.join(str(arg) for arg in args) + ')'


def parse_response(instruction: str, cmd_res: Optional[str]) -> list[str]:
    """Parse a RemoteCmdInterface response string and return data tokens."""
    # 응답 형식: '<결과코드>[,데이터1,데이터2,...]'  (결과코드 0 = 성공)
    # 예) '0' -> [],  '0,0,2' -> ['0', '2'],  '-1' / '14' -> FR5Error
    if cmd_res is None or not cmd_res.strip():
        raise FR5Error(f'Empty response: {instruction}')

    # 앞뒤 공백·개행(\r\n 포함)을 제거한 뒤 토큰마다 다시 strip
    parts = [part.strip() for part in cmd_res.strip().split(',')]
    try:
        # int()는 '0.5', 'abc', '' 같은 값을 거부하므로 형식 오류도 여기서 걸러진다
        result_code = int(parts[0])
    except ValueError as exc:
        raise FR5Error(f'Unexpected response: {cmd_res!r}') from exc

    if result_code != 0:
        raise FR5Error(f'{instruction} failed: {cmd_res}')

    # 결과코드를 뺀 나머지(문자열)만 반환 — 숫자 변환은 각 명령 메서드가 담당
    return parts[1:]


def parse_gripper_activate_status(
    tokens: Sequence[str],
    gripper_index: int = 1,
) -> bool:
    """Parse GetGripperActivateStatus tokens and return True if active."""
    # TODO(실기 확인): command_server.cpp는 '0,<fault>,<status>'를 반환한다.
    # robot.h 문서상 status는 bit0~bit15가 그리퍼 0~15에 대응(1번=bit1=2)하나,
    # DH PGEA-100-40 실기에서 1 또는 2 어느 쪽이 오는지 확인 전까지 둘 다 허용한다.
    if len(tokens) != 2:
        raise FR5Error(f'Unexpected gripper activate payload: {tokens!r}')
    try:
        fault = int(tokens[0])
        status = int(tokens[1])
    except ValueError as exc:
        raise FR5Error(f'Invalid gripper activate payload: {tokens!r}') from exc

    if fault != 0 or status < 0:
        raise FR5Error(
            f'Gripper activate status fault: fault={fault}, status={status}'
        )
    idx = int(gripper_index)
    if idx < 1:
        raise ValueError(f'gripper_index must be >= 1, got {gripper_index!r}')
    bit_mask = 1 << idx
    return bool(status & bit_mask) or (idx == 1 and status == 1)


def _format_number(value: float) -> str:
    """Format a finite number without scientific notation for command_server regex."""
    # str(1e-05)는 '1e-05'처럼 지수 표기가 되어 command_server 정규식이 거부할 수 있으므로
    # 소수점 고정 6자리로 만든 뒤 불필요한 0과 '.'을 잘라낸다.
    #   250.500000 -> '250.5',  180.000000 -> '180',  0.000010 -> '0.00001'
    val = float(value)
    # NaN/inf는 로봇 좌표로 보내면 안 되므로 서비스 호출 전에 차단
    if not math.isfinite(val):
        raise ValueError(f'Non-finite numeric value: {value!r}')
    # -0.0이나 -1e-8처럼 6자리 반올림 시 0이 되는 값이 '-0'으로 나가지 않도록 정규화
    if abs(val) < 1e-12:
        val = 0.0
    text = f'{val:.6f}'.rstrip('0').rstrip('.')
    return '0' if text in ('', '-0') else text


def _default_request_factory() -> Any:
    """Create a RemoteCmdInterface.Request instance lazily."""
    # fairino_msgs를 함수 안에서 import하는 이유: 모듈 import 시점에 의존하지 않게 해서
    # fairino_msgs가 없는 환경(단위 테스트)에서도 이 모듈을 불러올 수 있게 하기 위함
    from fairino_msgs.srv import RemoteCmdInterface
    return RemoteCmdInterface.Request()


class FairinoCommander:
    """Non-spinning async wrapper around FR5 RemoteCmdInterface service."""

    # [사용 전제 — 중요]
    # send()는 스스로 spin하지 않고 응답이 올 때까지 현재 스레드를 막고 기다린다.
    # 따라서 응답을 처리할 executor 스레드가 "따로" 돌고 있어야 한다.
    #   - 노드는 MultiThreadedExecutor(또는 별도 스레드의 executor)로 spin
    #   - 서비스/액션 콜백 안에서 send()를 부르면 client를 ReentrantCallbackGroup
    #     (또는 호출 콜백과 다른 callback group)에 넣어야 함
    # 이 조건이 안 맞으면 데드락이 아니라 "매번 타임아웃"으로 나타난다.
    #
    # [스레드 안전성] 내부에 lock이 없다. 슬롯 등록(register_*)은 한 스레드
    # (task_manager의 순차 실행 흐름)에서만 호출한다고 가정한다.

    def __init__(
        self,
        client: Any,
        logger: Any = None,
        tool_id: int = 0,
        user_id: int = 0,
        gripper_index: int = 1,
        default_timeout: float = 90.0,
        request_factory: Optional[Callable[[], Any]] = None,
    ) -> None:
        """Initialize FairinoCommander."""
        self._client = client
        self._logger = logger
        self.tool_id = int(tool_id)
        self.user_id = int(user_id)
        self.gripper_index = int(gripper_index)
        self.default_timeout = float(default_timeout)
        # 테스트에서는 SimpleNamespace 등 가짜 Request를 주입, 실제 실행에서는 None
        self._request_factory = request_factory
        # 슬롯 이름 -> 컨트롤러 포인트 번호(1부터). 예: {'target': 1, 'approach': 2}
        # CART와 JNT는 번호 공간이 따로라서 dict도 따로 둔다.
        self._point_slots: dict[str, int] = {}
        self._jnt_slots: dict[str, int] = {}

    def send(self, instruction: str, timeout: Optional[float] = None) -> list[str]:
        """Send an instruction via call_async and wait on an Event without spinning."""
        effective_timeout = (
            self.default_timeout if timeout is None else float(timeout)
        )
        if self._logger is not None:
            self._logger.info(f'SERVICE: {instruction}')

        req = (
            self._request_factory()
            if self._request_factory is not None
            else _default_request_factory()
        )
        req.cmd_str = instruction
        future = self._client.call_async(req)

        # [대기 방식] rclpy.spin_until_future_complete()를 쓰면 이미 spin 중인 노드와
        # executor가 충돌하므로, 응답 완료 콜백에서 Event를 set하고 여기서는 wait만 한다.
        done_event = threading.Event()
        future.add_done_callback(lambda _fut: done_event.set())
        # 콜백 등록 전에 이미 완료된 경우 대비. rclpy Future는 완료된 상태에서
        # add_done_callback을 하면 콜백을 executor 작업으로 미루므로 바로 set해 둔다.
        if future.done():
            done_event.set()

        # wait()가 False면 시간 초과. future.done()을 한 번 더 보는 것은 방어적 이중 확인.
        if not done_event.wait(timeout=effective_timeout) or not future.done():
            # 타임아웃된 요청을 클라이언트 대기 목록에서 제거해 메모리·늦은 응답 처리 누수를 막음
            # (rclpy Client에는 있고, 테스트용 가짜 클라이언트에는 없을 수 있어 hasattr로 확인)
            if hasattr(self._client, 'remove_pending_request'):
                self._client.remove_pending_request(future)
            raise FR5TimeoutError(
                f'Service timeout ({effective_timeout}s): {instruction}'
            )

        # 전송 계층 예외(서비스 서버 종료 등)를 FR5Error로 감싸 호출 측 예외 처리를 단일화
        exc = future.exception()
        if exc is not None:
            raise FR5Error(f'{instruction} exception: {exc}') from exc

        res = future.result()
        cmd_res = getattr(res, 'cmd_res', None) if res is not None else None
        return parse_response(instruction, cmd_res)

    def _register_point(
        self,
        cmd_name: str,
        prefix: str,
        slots: dict[str, int],
        slot_name: str,
        values: Sequence[float],
        expected_desc: str,
        timeout: float,
    ) -> str:
        # CARTPoint/JNTPoint 공통 처리: 컨트롤러의 포인트 슬롯에 값을 저장하고
        # MoveJ/MoveL에 넘길 참조 이름('CART1', 'JNT2' ...)을 반환한다.

        # 길이·유한값 검증을 먼저 끝내서, 잘못된 값이면 서비스 호출 자체를 하지 않음
        if len(values) != 6:
            raise ValueError(expected_desc)
        formatted = [_format_number(val) for val in values]

        # 이미 쓰던 이름이면 같은 번호를 재사용(덮어쓰기), 새 이름이면 다음 번호 할당.
        # 주의: 이름마다 번호가 하나씩 늘어나므로 블록마다 새 이름을 만들면 슬롯이 계속
        # 증가한다. 'target', 'approach'처럼 고정된 이름을 재사용하는 것이 전제.
        # (컨트롤러 슬롯 개수 상한은 실기·문서 확인 필요)
        idx = slots.get(slot_name, len(slots) + 1)
        self.send(build_command(cmd_name, idx, *formatted), timeout=timeout)
        # send가 예외 없이 끝난 경우에만 기록 → 실패한 등록이 번호를 차지하지 않음
        slots[slot_name] = idx
        return f'{prefix}{idx}'

    def register_cart(
        self,
        slot: str,
        pose: Sequence[float],
        timeout: float = 10.0,
    ) -> str:
        """Register a 6-DOF Cartesian pose (mm, deg) in a sequential 1-based slot."""
        return self._register_point(
            cmd_name='CARTPoint',
            prefix='CART',
            slots=self._point_slots,
            slot_name=slot,
            values=pose,
            expected_desc='pose must have 6 values: (x, y, z, rx, ry, rz)',
            timeout=timeout,
        )

    def register_joint(
        self,
        slot: str,
        joints: Sequence[float],
        timeout: float = 10.0,
    ) -> str:
        """Register a 6-axis joint target (deg) in a sequential 1-based slot."""
        return self._register_point(
            cmd_name='JNTPoint',
            prefix='JNT',
            slots=self._jnt_slots,
            slot_name=slot,
            values=joints,
            expected_desc='joints must have 6 values: (j1..j6)',
            timeout=timeout,
        )

    def move_j(
        self,
        name: str,
        speed: int,
        timeout: Optional[float] = None,
    ) -> list[str]:
        """Send MoveJ for a point reference such as CART1 or JNT1."""
        # MoveJ(포인트, 속도%, 툴 좌표계, 유저 좌표계) — 관절 보간 이동
        # timeout=None이면 default_timeout(90s): 이동 완료까지 응답이 늦을 수 있어 길게 잡음
        return self.send(
            build_command('MoveJ', name, int(speed), self.tool_id, self.user_id),
            timeout=timeout,
        )

    def move_l(
        self,
        name: str,
        speed: int,
        timeout: Optional[float] = None,
    ) -> list[str]:
        """Send MoveL for a point reference such as CART1 or JNT1."""
        # MoveL: 직선 보간 이동. 파지 직전 하강/상승처럼 경로가 직선이어야 할 때 사용
        return self.send(
            build_command('MoveL', name, int(speed), self.tool_id, self.user_id),
            timeout=timeout,
        )

    def act_gripper(self, act: int = 1, timeout: float = 15.0) -> list[str]:
        """Reset (act=0) or activate (act=1) the configured gripper."""
        act_val = int(act)
        if act_val not in (0, 1):
            raise ValueError(f'act must be 0 or 1, got {act!r}')
        return self.send(
            build_command('ActGripper', self.gripper_index, act_val),
            timeout=timeout,
        )

    def move_gripper(self, pos: int, timeout: float = 35.0) -> list[str]:
        """Move the configured gripper to position 0..100."""
        # 그리퍼 사용 전 act_gripper()로 활성화가 먼저 되어 있어야 함.
        # pos 범위(0..100)는 여기서 검사하지 않고 컨트롤러 응답에 맡긴다.
        return self.send(
            build_command('MoveGripper', self.gripper_index, int(pos)),
            timeout=timeout,
        )

    def get_gripper_motion_done(self, timeout: float = 5.0) -> tuple[int, int]:
        """Query gripper fault and motion status via GetGripperMotionDone()."""
        # 응답 '0,<fault>,<status>' → parse 후 ['fault', 'status'] 두 개여야 정상
        # 반환: (fault, status) — 각 값의 의미(코드표)는 실기·SDK 문서로 확인 필요
        parts = self.send('GetGripperMotionDone()', timeout=timeout)
        if len(parts) != 2:
            raise FR5Error(f'Unexpected gripper feedback: {parts!r}')
        try:
            return int(parts[0]), int(parts[1])
        except ValueError as exc:
            raise FR5Error(f'Invalid gripper feedback: {parts!r}') from exc

    def is_gripper_activated(self, timeout: float = 5.0) -> bool:
        """Query whether the configured gripper is already activated."""
        tokens = self.send('GetGripperActivateStatus()', timeout=timeout)
        return parse_gripper_activate_status(tokens, self.gripper_index)

    def stop(self, timeout: float = 3.0) -> list[str]:
        """Send robot motion stop command."""
        # 정지는 빨리 결과를 알아야 하므로 타임아웃을 짧게(3s) 둔다.
        # 주의: 다른 스레드에서 MoveJ/MoveL이 응답 대기 중일 때 호출될 수 있다.
        # command_server가 요청을 순차 처리한다면 이동 명령 뒤에 줄을 서게 되어
        # 즉시 정지가 안 될 수 있음 → 실기 확인 항목(R2)
        return self.send(STOP_CMD, timeout=timeout)

    def enable(self, global_speed: int = 10, timeout: float = 15.0) -> None:
        """Switch controller to auto mode, enable robot, and set global speed."""
        # 순서: 자동 모드(Mode 0) → 로봇 활성화 → 전역 속도(%) 설정
        # 중간 단계가 실패하면 예외가 나서 이후 단계는 실행되지 않는다.
        self.send('Mode(0)', timeout=timeout)
        self.send('RobotEnable(1)', timeout=timeout)
        self.send(
            build_command('SetSpeed', int(global_speed)),
            timeout=min(timeout, 10.0),
        )

    def reset_errors(self, timeout: float = 10.0) -> list[str]:
        """Clear controller alarms via ResetAllError()."""
        return self.send('ResetAllError()', timeout=timeout)
