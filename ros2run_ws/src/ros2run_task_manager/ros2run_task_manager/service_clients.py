"""ROS 2 service clients and message conversions for task_manager."""

# [모듈 개요]
# task_manager의 MissionRunner가 사용하는 control·perception ROS 2 서비스 클라이언트와
# ROS 메시지 ↔ 순수 파이썬 dataclass(task_types) 변환 함수를 제공한다.
#   - ControlClient: control/move_to, control/gripper, control/recover, control/stop
#   - PerceptionClient: perception/detect
#   - hmi_bridge_node._call_service와 동일한 Event.wait + request_shutdown 패턴을 따르며,
#     호출 실패·타임아웃 시 예외를 던지지 않고 실패 결과 객체로 반환한다.

import contextlib
import threading
from typing import Any, Callable, Optional

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from ros2run_interfaces.srv import Detect, Gripper, MoveTo, Recover, Stop

from ros2run_task_manager.task_config import ClientTimeouts
from ros2run_task_manager.task_constants import (
    GripperCmd,
    GripState,
    MoveMode,
    ResultCode,
    Scene,
)
from ros2run_task_manager.task_types import (
    Block,
    DetectResult,
    GripResult,
    Marker,
    MoveResult,
    Pose,
)

# 내부 서비스 상대 경로 (기본 namespace '/fr5' 아래 /fr5/control/*, /fr5/perception/*로 해석)
MOVE_TO_SERVICE = 'control/move_to'
GRIPPER_SERVICE = 'control/gripper'
RECOVER_SERVICE = 'control/recover'
STOP_SERVICE = 'control/stop'
DETECT_SERVICE = 'perception/detect'

# 클라이언트 계층 표준 오류/중단 사유 문자열 (INTERFERENCE_REASONS와 겹치지 않음)
ERR_SERVICE_UNAVAILABLE = 'SERVICE_UNAVAILABLE'
ERR_CLIENT_TIMEOUT = 'CLIENT_TIMEOUT'
ERR_SERVICE_CALL_FAILED = 'SERVICE_CALL_FAILED'
MSG_STOP_REQUESTED = 'STOP_REQUESTED'

_MOVE_RESULT_CODES = frozenset(ResultCode)
_GRIPPER_RESULT_CODES = frozenset({
    ResultCode.OK,
    ResultCode.STOPPED,
    ResultCode.TIMEOUT,
    ResultCode.FAILED,
})
_RECOVER_RESULT_CODES = frozenset({
    ResultCode.OK,
    ResultCode.FAILED,
})


def build_move_to_request(
    pose: Pose,
    mode: MoveMode,
    speed: float,
    timeout_s: float,
) -> MoveTo.Request:
    """Build a MoveTo.Request message from core motion arguments."""
    return MoveTo.Request(
        x=float(pose.x),
        y=float(pose.y),
        z=float(pose.z),
        rz=float(pose.rz),
        mode=int(mode),
        speed=float(speed),
        timeout_s=float(timeout_s),
    )


def build_gripper_request(
    cmd: GripperCmd,
    pos: float = 0.0,
) -> Gripper.Request:
    """Build a Gripper.Request message from a GripperCmd."""
    return Gripper.Request(
        cmd=int(cmd),
        pos=float(pos),
    )


def build_detect_request(scene: Scene) -> Detect.Request:
    """Build a Detect.Request message from a Scene enum."""
    return Detect.Request(scene=int(scene))


def _append_detail(message: str, detail: str) -> str:
    """Append diagnostic detail to a response message without losing existing text."""
    return f'{message} ({detail})' if message else detail


def _parse_result_code(
    raw_code: Any,
    message: str,
    valid_codes: frozenset[ResultCode],
) -> tuple[ResultCode, str]:
    """Normalize raw service result_code into a valid ResultCode or FAILED."""
    try:
        code_int = int(raw_code)
        code = ResultCode(code_int)
    except (TypeError, ValueError):
        return (
            ResultCode.FAILED,
            _append_detail(message, f'unknown result_code={raw_code!r}'),
        )
    if code not in valid_codes:
        return (
            ResultCode.FAILED,
            _append_detail(message, f'unknown result_code={raw_code!r}'),
        )
    return (code, message)


def _parse_grip_state(
    raw_state: Any,
    message: str,
) -> tuple[GripState, str]:
    """Normalize raw grip_state into a valid GripState or UNKNOWN."""
    try:
        state_int = int(raw_state)
        state = GripState(state_int)
    except (TypeError, ValueError):
        return (
            GripState.UNKNOWN,
            _append_detail(message, f'unknown grip_state={raw_state!r}'),
        )
    return (state, message)


def move_result_from_response(resp: Any) -> MoveResult:
    """Convert a MoveTo response object into a MoveResult dataclass."""
    code, message = _parse_result_code(
        resp.result_code, str(resp.message), _MOVE_RESULT_CODES
    )
    return MoveResult(code=code, message=message)


def recover_result_from_response(resp: Any) -> MoveResult:
    """Convert a Recover response object into a MoveResult dataclass."""
    code, message = _parse_result_code(
        resp.result_code, str(resp.message), _RECOVER_RESULT_CODES
    )
    return MoveResult(code=code, message=message)


def grip_result_from_response(resp: Any) -> GripResult:
    """Convert a Gripper response object into a GripResult dataclass."""
    code, message = _parse_result_code(
        resp.result_code, str(resp.message), _GRIPPER_RESULT_CODES
    )
    grip_state, message = _parse_grip_state(resp.grip_state, message)
    return GripResult(code=code, grip_state=grip_state, message=message)


def block_from_msg(msg: Any) -> Block:
    """Convert a DetectedObject3D message into a Block dataclass."""
    return Block(
        color=str(msg.color),
        x=float(msg.x),
        y=float(msg.y),
        z=float(msg.z),
        theta=float(msg.theta),
        confidence=float(msg.confidence),
    )


def marker_from_msg(msg: Any) -> Marker:
    """Convert a DetectedPallet message into a Marker dataclass."""
    return Marker(
        color=str(msg.color),
        marker_id=int(msg.marker_id),
        x=float(msg.x),
        y=float(msg.y),
        z=float(msg.z),
        theta=float(msg.theta),
    )


def detect_result_from_response(resp: Any) -> DetectResult:
    """Convert a Detect response object into a DetectResult dataclass."""
    return DetectResult(
        success=bool(resp.success),
        message=str(resp.message),
        blocks=tuple(block_from_msg(block) for block in resp.blocks),
        pallets=tuple(marker_from_msg(pallet) for pallet in resp.pallets),
    )


def _resolve_service_name(node: Node, name: str) -> str:
    """Return the fully qualified ROS service name for logging."""
    if name.startswith('/'):
        return name
    ns = node.get_namespace().rstrip('/')
    return f'{ns}/{name}' if ns else f'/{name}'


class _PendingWaitTracker:
    """Thread-safe tracker that wakes blocked service waits on node shutdown."""

    def __init__(self) -> None:
        """Initialize shutdown flag and pending event set."""
        self._lock = threading.Lock()
        self._shutting_down = False
        self._pending_events: set[threading.Event] = set()

    def is_shutting_down(self) -> bool:
        """Return True once request_shutdown() has been triggered."""
        with self._lock:
            return self._shutting_down

    def register(self, event: threading.Event) -> None:
        """Track an active wait event, or wake it immediately if shutting down."""
        with self._lock:
            if self._shutting_down:
                event.set()
            else:
                self._pending_events.add(event)

    def discard(self, event: threading.Event) -> None:
        """Remove a completed or timed-out wait event."""
        with self._lock:
            self._pending_events.discard(event)

    def request_shutdown(self) -> None:
        """Mark shutting down and wake every waiting call immediately."""
        with self._lock:
            self._shutting_down = True
            events = list(self._pending_events)
        for ev in events:
            ev.set()


def _call_service(
    client: Any,
    request: Any,
    *,
    timeout_s: float,
    service_name: str,
    logger: Any,
    tracker: _PendingWaitTracker,
    send_lock: Optional[threading.Lock] = None,
    is_stop_requested: Optional[Callable[[], bool]] = None,
) -> tuple[Optional[Any], Optional[str], bool]:
    """Call a ROS 2 service using Event.wait and return (response, err, stopped)."""
    lock_ctx: Any = send_lock if send_lock is not None else contextlib.nullcontext()
    with lock_ctx:
        # Stop 확인과 call_async를 같은 락에서 수행해 역전 window를 줄인다.
        # 완전히 없애지는 못하며 소프트 STOP은 안전 기능이 아니다.
        if is_stop_requested is not None and is_stop_requested():
            return (None, MSG_STOP_REQUESTED, True)
        if not client.service_is_ready():
            logger.warning(f'Service {service_name} is unavailable')
            return (None, ERR_SERVICE_UNAVAILABLE, False)
        try:
            future = client.call_async(request)
        except Exception as exc:
            logger.warning(f'Failed to invoke service {service_name}: {exc}')
            return (None, ERR_SERVICE_CALL_FAILED, False)

    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    if future.done():
        done.set()
    tracker.register(done)
    try:
        done.wait(timeout=timeout_s)
    finally:
        tracker.discard(done)

    if not future.done():
        # 타임아웃 또는 종료 요청: 대기 중인 시퀀스 번호가 누수되지 않게 제거한다.
        try:
            client.remove_pending_request(future)
        except Exception:
            pass
        if tracker.is_shutting_down():
            return (None, ERR_SERVICE_CALL_FAILED, False)
        logger.warning(
            f'Service {service_name} timed out after {timeout_s:.2f}s'
        )
        return (None, ERR_CLIENT_TIMEOUT, False)

    try:
        result = future.result()
    except Exception as exc:
        logger.warning(f'Service {service_name} raised error: {exc}')
        return (None, ERR_SERVICE_CALL_FAILED, False)
    if result is None:
        logger.warning(f'Service {service_name} returned empty response')
        return (None, ERR_SERVICE_CALL_FAILED, False)
    return (result, None, False)


def _error_to_move_result(err: Optional[str], stopped: bool) -> MoveResult:
    """Translate a _call_service error/stop signal into MoveResult."""
    if stopped:
        return MoveResult(ResultCode.STOPPED, MSG_STOP_REQUESTED)
    if err == ERR_CLIENT_TIMEOUT:
        return MoveResult(ResultCode.TIMEOUT, ERR_CLIENT_TIMEOUT)
    return MoveResult(ResultCode.FAILED, err or ERR_SERVICE_CALL_FAILED)


def _error_to_grip_result(err: Optional[str], stopped: bool) -> GripResult:
    """Translate a _call_service error/stop signal into GripResult."""
    if stopped:
        return GripResult(ResultCode.STOPPED, GripState.UNKNOWN, MSG_STOP_REQUESTED)
    if err == ERR_CLIENT_TIMEOUT:
        return GripResult(ResultCode.TIMEOUT, GripState.UNKNOWN, ERR_CLIENT_TIMEOUT)
    return GripResult(
        ResultCode.FAILED, GripState.UNKNOWN, err or ERR_SERVICE_CALL_FAILED
    )


class ControlClient:
    """Synchronous ROS 2 service wrapper for FR5 control services."""

    def __init__(
        self,
        node: Node,
        callback_group: CallbackGroup,
        timeouts: ClientTimeouts,
        send_lock: threading.Lock,
        is_stop_requested: Callable[[], bool],
    ) -> None:
        """Initialize control service clients on node under callback_group."""
        self._node = node
        self._logger = node.get_logger()
        self._timeouts = timeouts
        self._send_lock = send_lock
        self._is_stop_requested = is_stop_requested
        self._tracker = _PendingWaitTracker()

        self._move_client = node.create_client(
            MoveTo, MOVE_TO_SERVICE, callback_group=callback_group
        )
        self._gripper_client = node.create_client(
            Gripper, GRIPPER_SERVICE, callback_group=callback_group
        )
        self._recover_client = node.create_client(
            Recover, RECOVER_SERVICE, callback_group=callback_group
        )
        self._stop_client = node.create_client(
            Stop, STOP_SERVICE, callback_group=callback_group
        )

    def move_to(
        self,
        pose: Pose,
        mode: MoveMode,
        speed: float,
        timeout_s: float,
    ) -> MoveResult:
        """Call control/move_to synchronously and return a MoveResult."""
        req = build_move_to_request(pose, mode, speed, timeout_s)
        wait_timeout = float(timeout_s) + self._timeouts.move_timeout_margin_s
        resp, err, stopped = _call_service(
            self._move_client,
            req,
            timeout_s=wait_timeout,
            service_name=_resolve_service_name(self._node, MOVE_TO_SERVICE),
            logger=self._logger,
            tracker=self._tracker,
            send_lock=self._send_lock,
            is_stop_requested=self._is_stop_requested,
        )
        if err is not None or stopped or resp is None:
            return _error_to_move_result(err, stopped)
        try:
            return move_result_from_response(resp)
        except Exception as exc:
            self._logger.warning(f'Invalid MoveTo response: {exc}')
            return MoveResult(ResultCode.FAILED, ERR_SERVICE_CALL_FAILED)

    def gripper(self, cmd: GripperCmd) -> GripResult:
        """Call control/gripper synchronously and return a GripResult."""
        req = build_gripper_request(cmd)
        resp, err, stopped = _call_service(
            self._gripper_client,
            req,
            timeout_s=self._timeouts.gripper_timeout_s,
            service_name=_resolve_service_name(self._node, GRIPPER_SERVICE),
            logger=self._logger,
            tracker=self._tracker,
            send_lock=self._send_lock,
            is_stop_requested=self._is_stop_requested,
        )
        if err is not None or stopped or resp is None:
            return _error_to_grip_result(err, stopped)
        try:
            return grip_result_from_response(resp)
        except Exception as exc:
            self._logger.warning(f'Invalid Gripper response: {exc}')
            return GripResult(
                ResultCode.FAILED, GripState.UNKNOWN, ERR_SERVICE_CALL_FAILED
            )

    def recover(self) -> MoveResult:
        """Call control/recover synchronously without holding send_lock."""
        resp, err, stopped = _call_service(
            self._recover_client,
            Recover.Request(),
            timeout_s=self._timeouts.recover_timeout_s,
            service_name=_resolve_service_name(self._node, RECOVER_SERVICE),
            logger=self._logger,
            tracker=self._tracker,
        )
        if err is not None or stopped or resp is None:
            return _error_to_move_result(err, stopped)
        try:
            return recover_result_from_response(resp)
        except Exception as exc:
            self._logger.warning(f'Invalid Recover response: {exc}')
            return MoveResult(ResultCode.FAILED, ERR_SERVICE_CALL_FAILED)

    def send_stop(self) -> bool:
        """Send control/stop asynchronously without blocking; return whether sent."""
        service_name = _resolve_service_name(self._node, STOP_SERVICE)
        if not self._stop_client.service_is_ready():
            self._logger.warning(f'Service {service_name} is unavailable')
            return False
        try:
            future = self._stop_client.call_async(Stop.Request())
        except Exception as exc:
            self._logger.warning(f'Failed to invoke {service_name}: {exc}')
            return False
        future.add_done_callback(self._on_stop_done)
        return True

    def _on_stop_done(self, future: Any) -> None:
        """Log asynchronous control/stop response when it arrives."""
        service_name = _resolve_service_name(self._node, STOP_SERVICE)
        try:
            resp = future.result()
        except Exception as exc:
            self._logger.warning(f'{service_name} failed: {exc}')
            return
        if resp is None:
            self._logger.warning(f'{service_name} returned empty response')
            return
        if int(resp.result_code) == Stop.Response.OK:
            self._logger.info(f'{service_name} acknowledged: {resp.message}')
        else:
            self._logger.warning(
                f'{service_name} failed (code={resp.result_code}): {resp.message}'
            )

    def request_shutdown(self) -> None:
        """Wake any waiting control service calls prior to executor shutdown."""
        self._tracker.request_shutdown()


class PerceptionClient:
    """Synchronous ROS 2 service wrapper for perception/detect."""

    def __init__(
        self,
        node: Node,
        callback_group: CallbackGroup,
        timeouts: ClientTimeouts,
    ) -> None:
        """Initialize perception/detect client on node under callback_group."""
        self._node = node
        self._logger = node.get_logger()
        self._timeouts = timeouts
        self._tracker = _PendingWaitTracker()
        self._detect_client = node.create_client(
            Detect, DETECT_SERVICE, callback_group=callback_group
        )

    def detect(self, scene: Scene) -> DetectResult:
        """Call perception/detect synchronously and return a DetectResult."""
        req = build_detect_request(scene)
        resp, err, _stopped = _call_service(
            self._detect_client,
            req,
            timeout_s=self._timeouts.detect_timeout_s,
            service_name=_resolve_service_name(self._node, DETECT_SERVICE),
            logger=self._logger,
            tracker=self._tracker,
        )
        if err is not None or resp is None:
            return DetectResult(
                success=False, message=err or ERR_SERVICE_CALL_FAILED
            )
        try:
            return detect_result_from_response(resp)
        except Exception as exc:
            self._logger.warning(f'Invalid Detect response: {exc}')
            return DetectResult(success=False, message=ERR_SERVICE_CALL_FAILED)

    def request_shutdown(self) -> None:
        """Wake any waiting perception service calls prior to executor shutdown."""
        self._tracker.request_shutdown()
