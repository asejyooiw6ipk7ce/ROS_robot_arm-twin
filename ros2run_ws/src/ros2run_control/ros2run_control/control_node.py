"""ROS 2 ControlNode integrating MotionGuard, FairinoCommander, and ArrivalWaiter."""

# [모듈 개요]
# 클래스 다이어그램의 ControlNode 구현체.
# 기본 namespace('/fr5') 아래 상대 경로 4개 서비스(control/move_to, control/gripper,
# control/stop, control/recover -> /fr5/control/*)를 제공하고,
# control/gripper_state(/fr5/control/gripper_state, latched) 토픽으로 그리퍼 상태를 발행하며,
# 내부 부품인 MotionGuard·FairinoCommander·ArrivalWaiter를 조합해 FR5 로봇 이동 및
# 그리퍼 동작을 수행한다.
# 외부 Fairino 드라이버 인터페이스(/fairino_remote_command_service, /nonrt_state_data)는
# 전역 절대 경로를 유지한다.
#   - 실행 모델: MoveTo/Gripper가 도착 대기(ArrivalWaiter.wait)로 블로킹되는 동안에도
#     /nonrt_state_data 구독 콜백, Stop 서비스, RemoteCmdInterface 클라이언트 응답이
#     막히지 않도록 MultiThreadedExecutor와 4개의 CallbackGroup으로 분리한다.
#
# [변경 2026-11-21] 전역 기본 네임스페이스(/fr5) 지정 및 내부 상대 경로 통일 (스펙 §1, §2)
#   - DEFAULT_NAMESPACE = '/fr5' 기본 적용 + MOVE_TO_SRV/GRIPPER_SRV/STOP_SRV/RECOVER_SRV를
#     상대 경로('control/*')로 선언해 /fr5/control/* 4개 서비스가 자동 노출되도록 변경.

import math
import time
from typing import Any, Optional

from fairino_msgs.msg import RobotNonrtState
from fairino_msgs.srv import RemoteCmdInterface
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros2run_interfaces.msg import GripperState
from ros2run_interfaces.srv import Gripper, MoveTo, Recover, Stop

from ros2run_control.arrival_waiter import (
    ArrivalWaiter,
    WAIT_FAILED,
    WAIT_OK,
    WAIT_STOPPED,
)
from ros2run_control.commander import (
    FairinoCommander,
    FR5Error,
    FR5TimeoutError,
)
from ros2run_control.interference import (
    interference_reason,
    REASON_ESTOP,
    REASON_MANUAL_MODE,
)
from ros2run_control.motion_guard import MotionGuard

# 기본 네임스페이스: 내부 제어 서비스에만 적용되며 외부 드라이버 통신에는 붙지 않는다.
DEFAULT_NAMESPACE = '/fr5'
# 외부 Fairino 드라이버 토픽·서비스는 전역 루트에 고정되므로 절대 경로를 유지한다.
CMD_SERVICE = '/fairino_remote_command_service'
STATE_TOPIC = '/nonrt_state_data'

# TaskManager가 호출하는 내부 제어 서비스(상대 경로 -> /fr5/control/*).
MOVE_TO_SRV = 'control/move_to'
GRIPPER_SRV = 'control/gripper'
STOP_SRV = 'control/stop'
RECOVER_SRV = 'control/recover'

# 그리퍼 상태 원본 토픽(상대 경로 -> /fr5/control/gripper_state).
GRIPPER_STATE_TOPIC = 'control/gripper_state'
# 늦게 붙는 구독자(hmi_bridge·테스트)도 마지막 그리퍼 상태를 바로 받도록 latched QoS 사용.
LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

GRIPPER_ACT_WAIT_S = 1.0
GRIPPER_DONE_TIMEOUT_S = 5.0
GRIPPER_POLL_INTERVAL_S = 0.1
INTERFERENCE_STOP_TIMEOUT_S = 0.5


class ControlNode(Node):
    """ROS 2 control node for FR5 robot arm and gripper services."""

    # [콜백 그룹 분리 구조]
    # 1. _motion_group (MutuallyExclusive): on_move_to, on_gripper
    #    - 팔 이동과 그리퍼 동작이 동시에 실행되지 않도록 직렬화한다.
    # 2. _control_group (MutuallyExclusive): on_stop, on_recover
    #    - 이동 대기 중에도 즉시 실행되면서, Stop과 Recover끼리는 서로 겹치지 않게 직렬화한다.
    # 3. _state_group (MutuallyExclusive): /nonrt_state_data 구독
    #    - 어떤 서비스가 실행 중이든 최신 로봇 상태 수신이 블로킹되지 않도록 독립시킨다.
    # 4. _client_group (MutuallyExclusive): RemoteCmdInterface 서비스 클라이언트
    #    - 서비스 콜백 안에서 FairinoCommander.send()가 Event.wait()로 대기할 때
    #      응답 콜백이 별도 스레드에서 처리되도록 보장한다.

    def __init__(self, *, auto_init: bool = True, **kwargs: Any) -> None:
        """Initialize ControlNode, parameters, components, and ROS interfaces."""
        # 단독 실행(ros2 run) 시에도 /fr5/control/* 규격을 따르도록 기본 네임스페이스를 지정한다.
        kwargs.setdefault('namespace', DEFAULT_NAMESPACE)
        super().__init__('control_node', **kwargs)

        # 안전 가드(z_min, xy_bounds)는 외부(safety.yaml)에서 반드시 주입되어야 한다
        z_min_param = self.declare_parameter('z_min', Parameter.Type.DOUBLE)
        xy_bounds_param = self.declare_parameter(
            'xy_bounds', Parameter.Type.DOUBLE_ARRAY
        )
        if (
            z_min_param.type_ == Parameter.Type.NOT_SET
            or xy_bounds_param.type_ == Parameter.Type.NOT_SET
        ):
            msg = (
                'Required safety parameters z_min and xy_bounds must be '
                'provided (e.g. via ros2run_bringup/config/safety.yaml)'
            )
            self.get_logger().error(msg)
            raise ValueError(msg)
        z_min = float(z_min_param.value)
        xy_bounds = list(xy_bounds_param.value)
        self._fixed_rx = float(self.declare_parameter('fixed_rx', 180.0).value)
        self._fixed_ry = float(self.declare_parameter('fixed_ry', 0.0).value)
        self._default_speed = float(
            self.declare_parameter('default_speed', 10.0).value
        )
        self._default_timeout_s = float(
            self.declare_parameter('default_timeout_s', 65.0).value
        )

        tool_id = int(self.declare_parameter('tool_id', 1).value)
        user_id = int(self.declare_parameter('user_id', 0).value)
        self._global_speed = int(
            self.declare_parameter('global_speed', 10).value
        )

        gripper_index = int(self.declare_parameter('gripper_index', 1).value)
        self._gripper_open_pos = int(
            self.declare_parameter('gripper_open_pos', 100).value
        )
        self._gripper_close_pos = int(
            self.declare_parameter('gripper_close_pos', 0).value
        )

        arrival_tol = float(self.declare_parameter('arrival_tol', 2.0).value)
        arrival_n_stable = int(
            self.declare_parameter('arrival_n_stable', 3).value
        )
        self._feedback_max_age_s = float(
            self.declare_parameter('feedback_max_age_s', 2.0).value
        )

        self._validate_params(tool_id, user_id, gripper_index)

        self._state_sample: tuple[
            Optional[RobotNonrtState], Optional[float]
        ] = (None, None)
        self._stop_seq = 0
        self._move_stop_seq = 0
        self._shutting_down = False
        self._last_init_error = ''
        self._services_registered = False
        self._init_timer = None
        self._monotonic_clock = time.monotonic
        self._sleep = time.sleep

        # 파라미터 검증(MotionGuard, ArrivalWaiter 포함)을 마친 뒤 ROS 인터페이스를 생성한다
        self._guard = MotionGuard(z_min=z_min, xy_bounds=xy_bounds)
        self._waiter = ArrivalWaiter(
            tol=arrival_tol,
            n_stable=arrival_n_stable,
            state_getter=lambda: self._state_sample[0],
            stop_checker=self._is_move_stopped,
            interference_checker=self._check_interference,
        )

        self._motion_group = MutuallyExclusiveCallbackGroup()
        self._control_group = MutuallyExclusiveCallbackGroup()
        self._state_group = MutuallyExclusiveCallbackGroup()
        self._client_group = MutuallyExclusiveCallbackGroup()

        self._client = self.create_client(
            RemoteCmdInterface,
            CMD_SERVICE,
            callback_group=self._client_group,
        )
        self._cmd = FairinoCommander(
            self._client,
            logger=self.get_logger(),
            tool_id=tool_id,
            user_id=user_id,
            gripper_index=gripper_index,
        )

        self.create_subscription(
            RobotNonrtState,
            STATE_TOPIC,
            self._on_state,
            10,
            callback_group=self._state_group,
        )
        # 그리퍼 상태 토픽을 먼저 생성해 기동 직후 미확정(UNKNOWN) 상태를 1회 래치한다.
        self._gripper_state_pub = self.create_publisher(
            GripperState,
            GRIPPER_STATE_TOPIC,
            LATCHED_QOS,
        )
        self._publish_gripper_state(
            grip_state=GripperState.GRIP_UNKNOWN,
            last_cmd=GripperState.CMD_NONE,
            pos=0.0,
            result_code=0,
        )

        if auto_init:
            # executor.spin() 시작 후 _client_group 응답이 처리되는 상태에서 초기화한 뒤
            # 서비스를 공개해 TaskManager가 초기화 전 MoveTo를 호출하는 경합을 막는다.
            self._init_timer = self.create_timer(
                0.01,
                self._on_startup_init,
                callback_group=self._control_group,
            )
        else:
            self._register_services()

    def _validate_params(
        self, tool_id: int, user_id: int, gripper_index: int
    ) -> None:
        """Validate scalar configuration parameters declared on startup."""
        if not (
            math.isfinite(self._fixed_rx) and math.isfinite(self._fixed_ry)
        ):
            raise ValueError(
                f'fixed_rx and fixed_ry must be finite, '
                f'got ({self._fixed_rx}, {self._fixed_ry})'
            )
        if (
            not math.isfinite(self._default_speed)
            or not (1.0 <= self._default_speed <= 100.0)
        ):
            raise ValueError(
                f'default_speed must be in [1, 100], got {self._default_speed}'
            )
        if (
            not math.isfinite(self._default_timeout_s)
            or self._default_timeout_s <= 0.0
        ):
            raise ValueError(
                f'default_timeout_s must be > 0, got {self._default_timeout_s}'
            )
        if tool_id < 0 or user_id < 0:
            raise ValueError(
                f'tool_id and user_id must be >= 0, got ({tool_id}, {user_id})'
            )
        if not (1 <= self._global_speed <= 100):
            raise ValueError(
                f'global_speed must be in [1, 100], got {self._global_speed}'
            )
        if gripper_index < 1:
            raise ValueError(
                f'gripper_index must be >= 1, got {gripper_index}'
            )
        if not (
            0 <= self._gripper_open_pos <= 100
            and 0 <= self._gripper_close_pos <= 100
        ):
            raise ValueError(
                'gripper_open_pos and gripper_close_pos must be in [0, 100]'
            )
        if (
            not math.isfinite(self._feedback_max_age_s)
            or self._feedback_max_age_s <= 0.0
        ):
            raise ValueError(
                f'feedback_max_age_s must be > 0, '
                f'got {self._feedback_max_age_s}'
            )

    def _register_services(self) -> None:
        """Advertise ROS control services once."""
        if self._services_registered:
            return
        self.create_service(
            MoveTo,
            MOVE_TO_SRV,
            self.on_move_to,
            callback_group=self._motion_group,
        )
        self.create_service(
            Gripper,
            GRIPPER_SRV,
            self.on_gripper,
            callback_group=self._motion_group,
        )
        self.create_service(
            Stop,
            STOP_SRV,
            self.on_stop,
            callback_group=self._control_group,
        )
        self.create_service(
            Recover,
            RECOVER_SRV,
            self.on_recover,
            callback_group=self._control_group,
        )
        self._services_registered = True

    def _on_startup_init(self) -> None:
        """Run startup init once on spin start, then expose control services."""
        if self._init_timer is not None:
            self._init_timer.cancel()
            self._init_timer = None
        if self._services_registered:
            return
        try:
            self._init_robot()
        finally:
            if rclpy.ok() and not self._shutting_down:
                self._register_services()

    def request_shutdown(self) -> None:
        """Signal any waiting arrival loop to abort cleanly before executor shutdown."""
        self._shutting_down = True

    def _is_move_stopped(self) -> bool:
        """Return True if a stop or node shutdown interrupted the active move."""
        return (
            self._stop_seq != self._move_stop_seq
            or self._shutting_down
            or not rclpy.ok()
        )

    def _try_stop(self, *, timeout: Optional[float] = None) -> None:
        """Send best-effort StopMotion and log any failure without raising."""
        try:
            if timeout is None:
                self._cmd.stop()
            else:
                self._cmd.stop(timeout=timeout)
        except FR5Error as exc:
            self.get_logger().warning(
                f'Best-effort StopMotion failed: {exc}'
            )

    def _on_state(self, msg: RobotNonrtState) -> None:
        """Update cached RobotNonrtState message and receive timestamp."""
        self._state_sample = (msg, float(self._monotonic_clock()))

    def _check_interference(self) -> Optional[str]:
        """Return active external interference reason or None."""
        state, last_rx = self._state_sample
        return interference_reason(
            state,
            last_rx,
            float(self._monotonic_clock()),
            self._feedback_max_age_s,
        )

    def _check_gripper_activated(self) -> bool:
        """Query gripper activation status; return False on error with a warning."""
        try:
            return self._cmd.is_gripper_activated()
        except FR5Error as exc:
            self.get_logger().warning(
                f'GetGripperActivateStatus failed ({exc}); '
                'falling back to ActGripper'
            )
            return False

    def _init_robot(self, *, reset_gripper: bool = False) -> bool:
        """Enable robot in auto mode, set global speed, and activate gripper."""
        # command_server가 아직 안 떠 있을 수 있으므로 짧게 대기 후 없으면 경고만 남김
        # (이후 command_server 기동 뒤 Recover 서비스로 재초기화 가능)
        self._last_init_error = ''
        if not self._client.wait_for_service(timeout_sec=2.0):
            self._last_init_error = f'Service {CMD_SERVICE} unavailable'
            self.get_logger().warning(
                f'Service {CMD_SERVICE} unavailable at init; '
                f'call {RECOVER_SRV} when ready'
            )
            return False

        try:
            self._cmd.enable(global_speed=self._global_speed)
            # 이미 활성화된 그리퍼를 다시 ActGripper 하면 쥐고 있던 물체가 떨어지므로 생략
            if self._check_gripper_activated():
                self.get_logger().info(
                    'Gripper already activated; skipping ActGripper'
                )
            else:
                if reset_gripper:
                    self._cmd.act_gripper(0)
                    self._sleep(GRIPPER_ACT_WAIT_S)
                self._cmd.act_gripper(1)
                self._sleep(GRIPPER_ACT_WAIT_S)
        except FR5Error as exc:
            self._last_init_error = str(exc)
            self.get_logger().error(f'Robot init failed: {exc}')
            return False

        self.get_logger().info('Robot initialized (auto mode, enabled, gripper active)')
        return True

    def on_move_to(
        self,
        req: MoveTo.Request,
        res: Optional[MoveTo.Response] = None,
    ) -> MoveTo.Response:
        """Handle MoveTo service request: guard -> CARTPoint -> MoveJ/L -> wait."""
        if res is None:
            res = MoveTo.Response()

        target = (float(req.x), float(req.y), float(req.z), float(req.rz))
        if not self._guard.validate(target):
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Target out of bounds: {target}'
            self.get_logger().warning(res.message)
            return res

        mode = int(req.mode)
        if mode not in (MoveTo.Request.MODE_J, MoveTo.Request.MODE_L):
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid motion mode: {mode}'
            return res

        raw_speed = float(req.speed)
        if not math.isfinite(raw_speed) or raw_speed < 0.0:
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid speed (%): {req.speed}'
            return res
        speed_val = self._default_speed if raw_speed == 0.0 else raw_speed
        if not (1.0 <= speed_val <= 100.0):
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid speed (%): {req.speed}'
            return res
        speed = int(round(speed_val))

        raw_timeout = float(req.timeout_s)
        if not math.isfinite(raw_timeout) or raw_timeout < 0.0:
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid timeout_s: {req.timeout_s}'
            return res
        timeout = (
            self._default_timeout_s if raw_timeout == 0.0 else raw_timeout
        )

        reason = self._check_interference()
        if reason is not None:
            res.result_code = MoveTo.Response.FAILED
            res.message = reason
            self.get_logger().warning(
                f'MoveTo blocked by interference: {reason}'
            )
            return res

        # 이번 이동 시작 시점의 stop 시퀀스를 스냅샷(on_recover와 독립 유지)
        start_stop_seq = self._stop_seq
        self._move_stop_seq = start_stop_seq
        deadline = float(self._monotonic_clock()) + timeout
        move_dispatched = False
        pose_6d = (
            target[0],
            target[1],
            target[2],
            self._fixed_rx,
            self._fixed_ry,
            target[3],
        )

        try:
            cart_ref = self._cmd.register_cart(
                'target', pose_6d, timeout=min(10.0, timeout)
            )
            # register_cart() 대기 도중 stop 또는 종료가 들어왔으면 이동 명령 없이 중단
            if self._stop_seq != start_stop_seq or self._shutting_down:
                res.result_code = MoveTo.Response.STOPPED
                res.message = 'Stopped'
                return res
            reason = self._check_interference()
            if reason is not None:
                res.result_code = MoveTo.Response.FAILED
                res.message = reason
                self.get_logger().warning(
                    f'MoveTo blocked by interference: {reason}'
                )
                return res
            remaining = deadline - float(self._monotonic_clock())
            if remaining <= 0.0:
                res.result_code = MoveTo.Response.TIMEOUT
                res.message = f'MoveTo timeout ({timeout}s)'
                return res
            move_dispatched = True
            if mode == MoveTo.Request.MODE_L:
                self._cmd.move_l(cart_ref, speed, timeout=remaining)
            else:
                self._cmd.move_j(cart_ref, speed, timeout=remaining)
        except FR5TimeoutError as exc:
            if move_dispatched:
                self._try_stop()
            res.result_code = MoveTo.Response.TIMEOUT
            res.message = str(exc)
            return res
        except (FR5Error, ValueError) as exc:
            res.result_code = MoveTo.Response.FAILED
            res.message = str(exc)
            return res

        # MoveJ/L 송신 직전·직후 창에 on_stop이 끼어들었으면 후속 정지를 전송하고 STOPPED 반환
        if self._stop_seq != start_stop_seq or self._shutting_down:
            self._try_stop()
            res.result_code = MoveTo.Response.STOPPED
            res.message = 'Stopped'
            return res

        remaining = max(0.0, deadline - float(self._monotonic_clock()))
        wait_code = self._waiter.wait(target, remaining)
        if wait_code == WAIT_OK:
            res.result_code = MoveTo.Response.OK
            res.message = 'Arrived'
        elif wait_code == WAIT_STOPPED:
            res.result_code = MoveTo.Response.STOPPED
            res.message = 'Stopped'
        elif wait_code == WAIT_FAILED:
            reason = self._waiter.last_failure_reason or 'INTERFERENCE'
            self._try_stop(timeout=INTERFERENCE_STOP_TIMEOUT_S)
            if self._is_move_stopped():
                res.result_code = MoveTo.Response.STOPPED
                res.message = 'Stopped'
                return res
            self.get_logger().warning(
                f'MoveTo aborted by interference: {reason}'
            )
            res.result_code = MoveTo.Response.FAILED
            res.message = reason
        else:
            # 도착 대기 타임아웃 시 로봇이 계속 움직이지 않도록 정지 명령을 시도(실패 무시)
            self._try_stop()
            res.result_code = MoveTo.Response.TIMEOUT
            res.message = f'Arrival timeout ({timeout}s)'
        return res

    def _publish_gripper_state(
        self,
        *,
        grip_state: int,
        last_cmd: int,
        pos: float,
        result_code: int,
    ) -> None:
        """그리퍼 상태 메시지를 구성해 latched 토픽으로 1회 발행한다."""
        msg = GripperState()
        msg.grip_state = int(grip_state)
        msg.last_cmd = int(last_cmd)
        msg.pos = float(pos)
        msg.result_code = int(result_code)
        msg.stamp = self.get_clock().now().to_msg()
        self._gripper_state_pub.publish(msg)

    def on_gripper(
        self,
        req: Gripper.Request,
        res: Optional[Gripper.Response] = None,
    ) -> Gripper.Response:
        """Gripper 서비스 요청을 실행하고 결과를 control/gripper_state로 발행한다."""
        if res is None:
            res = Gripper.Response()

        res, pos = self._execute_gripper(req, res)
        cmd = int(req.cmd)
        last_cmd = (
            cmd
            if cmd in (Gripper.Request.OPEN, Gripper.Request.CLOSE)
            else GripperState.CMD_NONE
        )
        self._publish_gripper_state(
            grip_state=res.grip_state,
            last_cmd=last_cmd,
            pos=pos,
            result_code=res.result_code,
        )
        return res

    def _execute_gripper(
        self,
        req: Gripper.Request,
        res: Gripper.Response,
    ) -> tuple[Gripper.Response, float]:
        """Gripper 동작을 수행하고 (응답 객체, 실제 적용 목표 위치 %)를 반환한다."""
        cmd = int(req.cmd)
        if cmd not in (Gripper.Request.OPEN, Gripper.Request.CLOSE):
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = f'Invalid gripper cmd: {cmd}'
            return res, 0.0

        raw_pos = float(req.pos)
        if not math.isfinite(raw_pos) or raw_pos < 0.0 or raw_pos > 100.0:
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = f'Invalid gripper pos: {req.pos}'
            return res, 0.0
        if raw_pos == 0.0:
            pos = (
                self._gripper_open_pos
                if cmd == Gripper.Request.OPEN
                else self._gripper_close_pos
            )
        else:
            pos = int(round(raw_pos))

        reason = self._check_interference()
        if reason is not None:
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = reason
            self.get_logger().warning(
                f'Gripper blocked by interference: {reason}'
            )
            return res, float(pos)

        start_stop_seq = self._stop_seq
        try:
            self._cmd.move_gripper(pos)
            if self._stop_seq != start_stop_seq or self._shutting_down:
                res.result_code = Gripper.Response.STOPPED
                res.grip_state = Gripper.Response.GRIP_UNKNOWN
                res.message = 'Stopped'
                return res, float(pos)
            if cmd == Gripper.Request.OPEN:
                res.result_code = Gripper.Response.OK
                res.grip_state = Gripper.Response.GRIP_OPEN
                res.message = 'Gripper opened'
                return res, float(pos)

            # 닫기(CLOSE) 후 파지 상태가 확정될 때까지 폴링
            res.result_code, res.grip_state, res.message = (
                self._wait_gripper_done(start_stop_seq)
            )
        except FR5TimeoutError as exc:
            res.result_code = Gripper.Response.TIMEOUT
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = str(exc)
        except FR5Error as exc:
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = str(exc)

        return res, float(pos)

    def _wait_gripper_done(
        self, start_stop_seq: int
    ) -> tuple[int, int, str]:
        """Poll GetGripperMotionDone until closed state settles, stopped, or timeout."""
        # TODO(실기 확인 R5): PGEA-100-40 GetGripperMotionDone() status 코드 실기 검증
        deadline = float(self._monotonic_clock()) + GRIPPER_DONE_TIMEOUT_S
        while True:
            if (
                self._stop_seq != start_stop_seq
                or self._shutting_down
                or not rclpy.ok()
            ):
                return (
                    Gripper.Response.STOPPED,
                    Gripper.Response.GRIP_UNKNOWN,
                    'Stopped',
                )
            reason = self._check_interference()
            if reason is not None:
                self._try_stop(timeout=INTERFERENCE_STOP_TIMEOUT_S)
                if (
                    self._stop_seq != start_stop_seq
                    or self._shutting_down
                    or not rclpy.ok()
                ):
                    return (
                        Gripper.Response.STOPPED,
                        Gripper.Response.GRIP_UNKNOWN,
                        'Stopped',
                    )
                self.get_logger().warning(
                    f'Gripper wait aborted by interference: {reason}'
                )
                return (
                    Gripper.Response.FAILED,
                    Gripper.Response.GRIP_UNKNOWN,
                    reason,
                )
            fault, status = self._cmd.get_gripper_motion_done()
            if fault != 0 or status == 3:
                return (
                    Gripper.Response.FAILED,
                    Gripper.Response.GRIP_UNKNOWN,
                    f'Gripper fault/drop: fault={fault}, status={status}',
                )
            if status == 2:
                return (
                    Gripper.Response.OK,
                    Gripper.Response.GRIP_HOLDING,
                    'Gripper holding object',
                )
            if status == 1:
                return (
                    Gripper.Response.OK,
                    Gripper.Response.GRIP_EMPTY,
                    'Gripper closed without object',
                )
            if status != 0:
                return (
                    Gripper.Response.OK,
                    Gripper.Response.GRIP_UNKNOWN,
                    f'Gripper closed (status={status})',
                )
            if float(self._monotonic_clock()) >= deadline:
                return (
                    Gripper.Response.TIMEOUT,
                    Gripper.Response.GRIP_UNKNOWN,
                    f'Gripper motion timeout ({GRIPPER_DONE_TIMEOUT_S}s)',
                )
            self._sleep(GRIPPER_POLL_INTERVAL_S)

    def on_stop(
        self,
        req: Stop.Request,
        res: Optional[Stop.Response] = None,
    ) -> Stop.Response:
        """Handle Stop service request: interrupt ArrivalWaiter and send StopMotion."""
        del req
        if res is None:
            res = Stop.Response()

        # 진행 중인 ArrivalWaiter.wait() 루프 및 송신 경계 체크가 즉시 중단되도록 시퀀스 증가
        self._stop_seq += 1
        try:
            self._cmd.stop()
            res.result_code = Stop.Response.OK
            res.message = 'Stopped'
        except FR5Error as exc:
            res.result_code = Stop.Response.FAILED
            res.message = str(exc)
        return res

    def on_recover(
        self,
        req: Recover.Request,
        res: Optional[Recover.Response] = None,
    ) -> Recover.Response:
        """Handle Recover service request: clear errors and re-initialize robot."""
        del req
        if res is None:
            res = Recover.Response()

        reason = self._check_interference()
        if reason in (REASON_ESTOP, REASON_MANUAL_MODE):
            res.result_code = Recover.Response.FAILED
            res.message = reason
            self.get_logger().warning(
                f'Recover blocked by interference: {reason}'
            )
            return res

        if not self._client.wait_for_service(timeout_sec=2.0):
            res.result_code = Recover.Response.FAILED
            res.message = f'Service {CMD_SERVICE} unavailable'
            return res

        try:
            self._cmd.reset_errors()
        except FR5Error as exc:
            res.result_code = Recover.Response.FAILED
            res.message = str(exc)
            return res

        if not self._init_robot(reset_gripper=True):
            res.result_code = Recover.Response.FAILED
            res.message = (
                self._last_init_error or 'Robot re-initialization failed'
            )
            return res

        res.result_code = Recover.Response.OK
        res.message = 'Recovered'
        return res


def main(args: Optional[list[str]] = None) -> None:
    """Run ControlNode with MultiThreadedExecutor."""
    rclpy.init(args=args)
    node: Optional[ControlNode] = None
    executor: Optional[MultiThreadedExecutor] = None
    try:
        node = ControlNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.request_shutdown()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
