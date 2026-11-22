"""시스템 전역 상태와 명령 가드를 관리하는 ROS 2 StateManagerNode."""

# [모듈 개요]
# SystemFsm과 robot_condition을 ROS 2 토픽·서비스에 연결하는 얇은 노드이다.
# 기본 namespace('/fr5') 아래 상대 경로 인터페이스를 제공한다:
#   - 서버: system/command (SystemCommand), system/place (PlaceRequest)
#   - 발행: system/status (SystemStatus, TRANSIENT_LOCAL + 1 Hz 재발행)
#   - 클라이언트: task/start (StartTask), task/control (TaskControl)
#   - 구독: task/status (TaskStatus, TRANSIENT_LOCAL), /nonrt_state_data (RobotNonrtState)
# 실행 모델: SingleThreadedExecutor + 기본 콜백 그룹 하나만 사용하며,
# 비동기 서비스 호출은 call_async + future.add_done_callback + 10 Hz 틱 타임아웃으로 처리한다.

from dataclasses import dataclass
import math
import time
from typing import Any, Optional

from fairino_msgs.msg import RobotNonrtState
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros2run_interfaces.msg import SystemStatus, TaskStatus
from ros2run_interfaces.srv import PlaceRequest, StartTask, SystemCommand, TaskControl

from ros2run_state_manager.robot_condition import robot_condition
from ros2run_state_manager.state_constants import (
    REASON_TASK_CONTROL_REJECTED,
    REASON_TASK_CONTROL_TIMEOUT,
    REASON_TASK_CONTROL_UNAVAILABLE,
    REASON_TASK_UNAVAILABLE,
    RobotCondition,
)
from ros2run_state_manager.system_fsm import StartRequest, SystemFsm

DEFAULT_NAMESPACE = '/fr5'
NODE_NAME = 'state_manager_node'

SYSTEM_COMMAND_SERVICE = 'system/command'
SYSTEM_PLACE_SERVICE = 'system/place'
SYSTEM_STATUS_TOPIC = 'system/status'
TASK_START_SERVICE = 'task/start'
TASK_CONTROL_SERVICE = 'task/control'
TASK_STATUS_TOPIC = 'task/status'
ROBOT_STATE_TOPIC = '/nonrt_state_data'  # 드라이버 전역 토픽

CALL_KIND_START = 'start'
CALL_KIND_CONTROL = 'control'

LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


@dataclass
class PendingCall:
    """비동기 서비스 호출의 마감 시각과 식별 정보를 보관하는 구조체."""

    future: Any  # rclpy Future 객체
    deadline: float  # time.monotonic() 기준 만료 시각(초)
    kind: str  # CALL_KIND_START 또는 CALL_KIND_CONTROL
    request_id: int  # StartTask 내부 request_id 또는 TaskControl cmd


class StateManagerNode(Node):
    """명령 가드, 비동기 작업 호출, 로봇 감시, 시스템 상태 발행을 수행하는 노드."""

    def __init__(self, **kwargs: Any) -> None:
        """
        노드 파라미터와 SystemFsm을 초기화하고 ROS 2 통신 인터페이스를 생성한다.

        인자:
            **kwargs: Node 생성자에 전달할 선택 키워드 인자(namespace 등).

        부작용:
            토픽·서비스·타이머를 등록하고 초기 IDLE 상태를 latched로 발행한다.
        """
        kwargs.setdefault('namespace', DEFAULT_NAMESPACE)
        super().__init__(NODE_NAME, **kwargs)

        self._enable_robot_monitor = bool(
            self.declare_parameter('enable_robot_monitor', True).value
        )
        self._link_timeout_s = self._declare_duration('link_timeout_s', 2.0, allow_zero=False)
        self._startup_grace_s = self._declare_duration('startup_grace_s', 5.0, allow_zero=True)
        self._start_task_timeout_s = self._declare_duration(
            'start_task_timeout_s', 2.0, allow_zero=False
        )
        self._task_control_timeout_s = self._declare_duration(
            'task_control_timeout_s', 1.0, allow_zero=False
        )
        tick_period_s = self._declare_duration('tick_period_s', 0.1, allow_zero=False)
        status_period_s = self._declare_duration('status_period_s', 1.0, allow_zero=False)

        self._fsm = SystemFsm()  # 상태 전이와 가드 판정 FSM
        self._started_at = time.monotonic()  # 기동 유예 계산 기준 시각
        self._last_robot_msg: Optional[RobotNonrtState] = None  # 마지막 수신 로봇 상태
        self._last_robot_rx: Optional[float] = None  # 마지막 로봇 상태 수신 시각
        self._pending_calls: list[PendingCall] = []  # 응답 대기 중인 서비스 호출 목록
        self._last_status_snapshot: Optional[tuple[Any, ...]] = None  # 직전 발행 스냅샷

        self._status_pub = self.create_publisher(
            SystemStatus,
            SYSTEM_STATUS_TOPIC,
            LATCHED_QOS,
        )
        self._task_start_client = self.create_client(StartTask, TASK_START_SERVICE)
        self._task_control_client = self.create_client(TaskControl, TASK_CONTROL_SERVICE)

        self.create_subscription(
            TaskStatus,
            TASK_STATUS_TOPIC,
            self.on_task_status,
            LATCHED_QOS,
        )
        self.create_subscription(
            RobotNonrtState,
            ROBOT_STATE_TOPIC,
            self.on_robot_state,
            10,
        )

        self.create_service(
            SystemCommand,
            SYSTEM_COMMAND_SERVICE,
            self.on_system_command,
        )
        self.create_service(
            PlaceRequest,
            SYSTEM_PLACE_SERVICE,
            self.on_system_place,
        )

        self._tick_timer = self.create_timer(tick_period_s, self._on_tick)
        self._status_timer = self.create_timer(status_period_s, self._on_status_timer)

        # 기동 직후 늦게 붙는 구독자도 초기 IDLE 상태를 즉시 받을 수 있게 1회 발행한다.
        self._publish_status(force=True)

    def _declare_duration(self, name: str, default: float, *, allow_zero: bool) -> float:
        """시간 관련 ROS 파라미터를 선언하고 유한·범위 유효성을 검사한다."""
        value = float(self.declare_parameter(name, default).value)
        invalid = not math.isfinite(value) or (value < 0.0 if allow_zero else value <= 0.0)
        if invalid:
            raise ValueError(f'{name} must be finite and valid, got {value!r}')
        return value

    def _current_robot_condition(self, now: Optional[float] = None) -> RobotCondition:
        """감시 활성화 설정을 반영해 현재 로봇 조건을 계산한다."""
        if not self._enable_robot_monitor:
            return RobotCondition.OK
        current = time.monotonic() if now is None else now
        return robot_condition(
            self._last_robot_msg,
            self._last_robot_rx,
            current,
            self._started_at,
            self._link_timeout_s,
            self._startup_grace_s,
        )

    def on_system_command(
        self,
        request: SystemCommand.Request,
        response: SystemCommand.Response,
    ) -> SystemCommand.Response:
        """
        시스템 명령(START/STOP/HOME/RESET/MANUAL)을 가드 검사 후 즉시 응답한다.

        인자:
            request: SystemCommand 요청(cmd, param).
            response: SystemCommand 응답 객체.

        반환:
            accepted와 message가 채워진 SystemCommand 응답.

        부작용:
            필요 시 task/start 또는 task/control을 비동기 호출하고 상태를 발행한다.
        """
        result = self._fsm.handle_command(
            int(request.cmd),
            self._current_robot_condition(),
            self._task_start_client.service_is_ready(),
        )
        if result.control is not None:
            self._send_control(result.control)
        if result.start is not None:
            self._send_start(result.start)
        self._publish_status()

        response.accepted = result.accepted
        response.message = result.message
        return response

    def on_system_place(
        self,
        request: PlaceRequest.Request,
        response: PlaceRequest.Response,
    ) -> PlaceRequest.Response:
        """
        단일 블록 배치 요청(PlaceRequest)을 가드 검사 후 즉시 응답한다.

        인자:
            request: PlaceRequest 요청(color, marker_id).
            response: PlaceRequest 응답 객체.

        반환:
            accepted와 message가 채워진 PlaceRequest 응답.

        부작용:
            통과 시 PLACE_ONE 미션의 StartTask를 비동기 호출한다.
        """
        result = self._fsm.handle_place(
            str(request.color),
            int(request.marker_id),
            self._current_robot_condition(),
            self._task_start_client.service_is_ready(),
        )
        if result.control is not None:
            self._send_control(result.control)
        if result.start is not None:
            self._send_start(result.start)
        self._publish_status()

        response.accepted = result.accepted
        response.message = result.message
        return response

    def _send_start(self, req: StartRequest) -> None:
        """비동기 StartTask 호출을 전송하고 응답·타임아웃 추적 목록에 등록한다."""
        ros_req = StartTask.Request(
            mission_type=int(req.mission_type),
            param=str(req.param),
        )
        future = self._task_start_client.call_async(ros_req)
        self._pending_calls.append(
            PendingCall(
                future=future,
                deadline=time.monotonic() + self._start_task_timeout_s,
                kind=CALL_KIND_START,
                request_id=req.request_id,
            )
        )
        future.add_done_callback(
            lambda done_future, rid=req.request_id: self._on_start_done(rid, done_future)
        )

    def _send_control(self, cmd: int) -> None:
        """비동기 TaskControl(STOP/ABORT) 호출을 전송하고 미준비 시 사유를 기록한다."""
        if not self._task_control_client.service_is_ready():
            self.get_logger().warning(
                f'task/control 서비스 미준비로 명령 전송 생략(cmd={cmd})'
            )
            self._fsm.note_control_problem(REASON_TASK_CONTROL_UNAVAILABLE)
            self._publish_status()
            return

        ros_req = TaskControl.Request(cmd=int(cmd))
        future = self._task_control_client.call_async(ros_req)
        self._pending_calls.append(
            PendingCall(
                future=future,
                deadline=time.monotonic() + self._task_control_timeout_s,
                kind=CALL_KIND_CONTROL,
                request_id=int(cmd),
            )
        )
        future.add_done_callback(
            lambda done_future, c=int(cmd): self._on_control_done(c, done_future)
        )

    def _remove_pending(self, future: Any) -> bool:
        """대기 목록에서 지정한 future를 제거하고 존재 여부를 반환한다."""
        for idx, call in enumerate(self._pending_calls):
            if call.future is future:
                self._pending_calls.pop(idx)
                return True
        return False

    def _on_start_done(self, request_id: int, future: Any) -> None:
        """비동기 StartTask 응답을 받아 FSM에 전달하고 늦은 수락이면 ABORT를 보낸다."""
        self._remove_pending(future)
        if future.cancelled():
            return

        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().warning(f'task/start 호출 예외(request_id={request_id}): {exc}')
            res = None

        if res is None:
            ctrl = self._fsm.on_start_response(
                request_id, accepted=False, message=REASON_TASK_UNAVAILABLE, mission_id=0
            )
        else:
            ctrl = self._fsm.on_start_response(
                request_id,
                accepted=bool(res.accepted),
                message=str(res.message),
                mission_id=int(res.mission_id),
            )

        if ctrl is not None:
            self._send_control(ctrl)
        self._publish_status()

    def _on_control_done(self, cmd: int, future: Any) -> None:
        """비동기 TaskControl 응답을 확인하고 거부·실패 시 경고 로그와 메시지를 남긴다."""
        if not self._remove_pending(future) or future.cancelled():
            return

        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().warning(f'task/control 호출 예외(cmd={cmd}): {exc}')
            res = None

        if res is None or not bool(res.accepted):
            detail = '' if res is None else str(res.message)
            self.get_logger().warning(
                f'task/control 거부 또는 실패(cmd={cmd}, detail={detail!r})'
            )
            self._fsm.note_control_problem(REASON_TASK_CONTROL_REJECTED)
            self._publish_status()

    def on_task_status(self, msg: TaskStatus) -> None:
        """
        수신한 TaskStatus 이벤트를 FSM에 반영하고 변경 시 시스템 상태를 발행한다.

        인자:
            msg: task/status 토픽에서 수신한 TaskStatus 메시지.

        부작용:
            종료 이벤트면 FSM 상태를 전이하고 SystemStatus를 발행한다.
        """
        self._fsm.on_task_status(
            int(msg.mission_id),
            int(msg.event),
            str(msg.reason),
        )
        self._publish_status()

    def on_robot_state(self, msg: RobotNonrtState) -> None:
        """마지막 로봇 상태 메시지와 수신 시각만 저장하고 실제 판정은 틱에 위임한다."""
        self._last_robot_msg = msg
        self._last_robot_rx = time.monotonic()

    def _check_pending_timeouts(self, now: float) -> None:
        """마감 시각을 넘긴 비동기 서비스 호출을 정리하고 타임아웃을 FSM에 통지한다."""
        expired: list[PendingCall] = []
        remaining: list[PendingCall] = []
        for call in self._pending_calls:
            if now >= call.deadline:
                expired.append(call)
            else:
                remaining.append(call)
        self._pending_calls = remaining

        for call in expired:
            if call.kind == CALL_KIND_START:
                # START 타임아웃 시 remove_pending_request를 부르면 rclpy가 뒤늦게 도착한 응답을
                # 버려 _on_start_done이 실행되지 않으므로, done 콜백을 살려 늦은 수락 → ABORT 경로를 보장한다.
                # 응답이 끝내 오지 않는 future가 남을 수 있으나 StartTask는 task가 즉시 응답하므로 무시해도 되는 수준이다.
                self.get_logger().warning(
                    f'task/start 응답 시간 초과(request_id={call.request_id})'
                )
                self._fsm.on_start_timeout(call.request_id)
            else:
                # CONTROL 늦은 응답은 쓸 곳이 없으므로 타임아웃 시 pending request를 정리한다.
                try:
                    self._task_control_client.remove_pending_request(call.future)
                except Exception:
                    pass
                self.get_logger().warning(
                    f'task/control 응답 시간 초과(cmd={call.request_id})'
                )
                self._fsm.note_control_problem(REASON_TASK_CONTROL_TIMEOUT)

    def _on_tick(self) -> None:
        """로봇 감시, 비동기 호출 타임아웃, 기동 자동 HOME을 주기적으로 처리한다."""
        now = time.monotonic()
        cond = self._current_robot_condition(now)

        abort_cmd = self._fsm.on_robot_condition(cond)
        if abort_cmd is not None:
            self._send_control(abort_cmd)

        self._check_pending_timeouts(now)

        auto_home_req = self._fsm.poll_auto_home(
            cond,
            self._task_start_client.service_is_ready(),
        )
        if auto_home_req is not None:
            self._send_start(auto_home_req)

        self._publish_status()

    def _on_status_timer(self) -> None:
        """1 Hz 주기 타이머 콜백으로 현재 SystemStatus를 재발행한다."""
        self._publish_status(force=True)

    def _publish_status(self, force: bool = False) -> None:
        """상태 스냅샷이 바뀌었거나 강제 발행 요청이면 SystemStatus를 발행한다."""
        snapshot = (
            int(self._fsm.state),
            self._fsm.error_code,
            self._fsm.last_event,
            self._fsm.message,
            int(self._fsm.mission_id),
        )
        if not force and snapshot == self._last_status_snapshot:
            return
        self._last_status_snapshot = snapshot

        msg = SystemStatus(
            state=snapshot[0],
            error_code=snapshot[1],
            last_event=snapshot[2],
            message=snapshot[3],
            mission_id=snapshot[4],
            stamp=self.get_clock().now().to_msg(),
        )
        self._status_pub.publish(msg)


def main(args: Optional[list[str]] = None) -> None:
    """단일 스레드 실행기(SingleThreadedExecutor)로 StateManagerNode를 실행한다."""
    rclpy.init(args=args)
    node: Optional[StateManagerNode] = None
    executor: Optional[SingleThreadedExecutor] = None
    try:
        node = StateManagerNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=1.0)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
