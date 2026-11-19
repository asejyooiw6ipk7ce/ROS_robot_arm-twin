"""ROS 2 ControlNode integrating MotionGuard, FairinoCommander, and ArrivalWaiter."""

# [모듈 개요]
# 클래스 다이어그램의 ControlNode 구현체.
# TaskManager가 호출하는 4개 서비스(/control/move_to, /control/gripper, /control/stop,
# /control/recover)를 제공하고, 내부 부품인 MotionGuard·FairinoCommander·ArrivalWaiter를
# 조합해 FR5 로봇 이동 및 그리퍼 동작을 수행한다.
#   - 실행 모델: MoveTo/Gripper가 도착 대기(ArrivalWaiter.wait)로 블로킹되는 동안에도
#     /nonrt_state_data 구독 콜백, Stop 서비스, RemoteCmdInterface 클라이언트 응답이
#     막히지 않도록 MultiThreadedExecutor와 3개의 CallbackGroup으로 분리한다.

import math
from typing import Optional

from fairino_msgs.msg import RobotNonrtState
from fairino_msgs.srv import RemoteCmdInterface
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros2run_interfaces.srv import Gripper, MoveTo, Recover, Stop

from ros2run_control.arrival_waiter import (
    ArrivalWaiter,
    WAIT_OK,
    WAIT_STOPPED,
)
from ros2run_control.commander import (
    FairinoCommander,
    FR5Error,
    FR5TimeoutError,
)
from ros2run_control.motion_guard import MotionGuard

CMD_SERVICE = '/fairino_remote_command_service'
STATE_TOPIC = '/nonrt_state_data'

MOVE_TO_SRV = '/control/move_to'
GRIPPER_SRV = '/control/gripper'
STOP_SRV = '/control/stop'
RECOVER_SRV = '/control/recover'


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

    def __init__(self, *, auto_init: bool = True) -> None:
        """Initialize ControlNode, parameters, components, and ROS interfaces."""
        super().__init__('control_node')

        # config/control.yaml과 1:1 대응하는 파라미터 선언
        z_min = float(self.declare_parameter('z_min', 50.0).value)
        xy_bounds = list(
            self.declare_parameter(
                'xy_bounds', [-700.0, 700.0, -700.0, 700.0]
            ).value
        )
        self._fixed_rx = float(self.declare_parameter('fixed_rx', 180.0).value)
        self._fixed_ry = float(self.declare_parameter('fixed_ry', 0.0).value)
        self._default_speed = float(
            self.declare_parameter('default_speed', 10.0).value
        )
        self._default_timeout_s = float(
            self.declare_parameter('default_timeout_s', 65.0).value
        )

        tool_id = int(self.declare_parameter('tool_id', 0).value)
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

        self._latest_state: Optional[RobotNonrtState] = None
        self._stop_requested = False

        self._motion_group = MutuallyExclusiveCallbackGroup()
        self._control_group = MutuallyExclusiveCallbackGroup()
        self._state_group = MutuallyExclusiveCallbackGroup()
        self._client_group = MutuallyExclusiveCallbackGroup()

        self._client = self.create_client(
            RemoteCmdInterface,
            CMD_SERVICE,
            callback_group=self._client_group,
        )

        # 다이어그램의 3개 합성 부품(MotionGuard, FairinoCommander, ArrivalWaiter) 생성
        self._guard = MotionGuard(z_min=z_min, xy_bounds=xy_bounds)
        self._cmd = FairinoCommander(
            self._client,
            logger=self.get_logger(),
            tool_id=tool_id,
            user_id=user_id,
            gripper_index=gripper_index,
        )
        self._waiter = ArrivalWaiter(
            tol=arrival_tol,
            n_stable=arrival_n_stable,
            state_getter=lambda: self._latest_state,
            stop_checker=lambda: self._stop_requested,
        )

        self.create_subscription(
            RobotNonrtState,
            STATE_TOPIC,
            self._on_state,
            10,
            callback_group=self._state_group,
        )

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

        if auto_init:
            self._init_robot()

    def _on_state(self, msg: RobotNonrtState) -> None:
        """Update cached RobotNonrtState message from subscription."""
        self._latest_state = msg

    def _init_robot(self) -> bool:
        """Enable robot in auto mode, set global speed, and activate gripper."""
        # command_server가 아직 안 떠 있을 수 있으므로 짧게 대기 후 없으면 경고만 남김
        # (이후 command_server 기동 뒤 Recover 서비스로 재초기화 가능)
        if not self._client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning(
                f'Service {CMD_SERVICE} unavailable at init; '
                f'call {RECOVER_SRV} when ready'
            )
            return False

        try:
            self._cmd.enable(global_speed=self._global_speed)
            self._cmd.act_gripper()
        except FR5Error as exc:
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
        speed_val = self._default_speed if raw_speed <= 0.0 else raw_speed
        if not math.isfinite(speed_val) or not (1.0 <= speed_val <= 100.0):
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid speed (%): {req.speed}'
            return res
        speed = int(round(speed_val))

        raw_timeout = float(req.timeout_s)
        timeout = (
            self._default_timeout_s if raw_timeout <= 0.0 else raw_timeout
        )

        # 새 이동 시작 전 이전 stop 플래그 해제
        self._stop_requested = False
        pose_6d = (
            target[0],
            target[1],
            target[2],
            self._fixed_rx,
            self._fixed_ry,
            target[3],
        )

        try:
            cart_ref = self._cmd.register_cart('target', pose_6d)
            # register_cart() 대기 도중 on_stop이 호출되었으면 이동 명령을 보내지 않고 중단
            if self._stop_requested:
                res.result_code = MoveTo.Response.STOPPED
                res.message = 'Stopped'
                return res
            if mode == MoveTo.Request.MODE_L:
                self._cmd.move_l(cart_ref, speed)
            else:
                self._cmd.move_j(cart_ref, speed)
        except FR5TimeoutError as exc:
            res.result_code = MoveTo.Response.TIMEOUT
            res.message = str(exc)
            return res
        except (FR5Error, ValueError) as exc:
            res.result_code = MoveTo.Response.FAILED
            res.message = str(exc)
            return res

        wait_code = self._waiter.wait(target, timeout)
        res.result_code = wait_code
        if wait_code == WAIT_OK:
            res.message = 'Arrived'
        elif wait_code == WAIT_STOPPED:
            res.message = 'Stopped'
        else:
            # 도착 대기 타임아웃 시 로봇이 계속 움직이지 않도록 정지 명령을 시도(실패 무시)
            try:
                self._cmd.stop()
            except FR5Error:
                pass
            res.message = f'Arrival timeout ({timeout}s)'
        return res

    def on_gripper(
        self,
        req: Gripper.Request,
        res: Optional[Gripper.Response] = None,
    ) -> Gripper.Response:
        """Handle Gripper service request (OPEN/CLOSE) and report grip_state."""
        if res is None:
            res = Gripper.Response()

        cmd = int(req.cmd)
        if cmd not in (Gripper.Request.OPEN, Gripper.Request.CLOSE):
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = f'Invalid gripper cmd: {cmd}'
            return res

        raw_pos = float(req.pos)
        if raw_pos <= 0.0:
            pos = (
                self._gripper_open_pos
                if cmd == Gripper.Request.OPEN
                else self._gripper_close_pos
            )
        elif not math.isfinite(raw_pos) or raw_pos > 100.0:
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = f'Invalid gripper pos: {req.pos}'
            return res
        else:
            pos = int(round(raw_pos))

        try:
            self._cmd.move_gripper(pos)
            if cmd == Gripper.Request.OPEN:
                res.result_code = Gripper.Response.OK
                res.grip_state = Gripper.Response.GRIP_OPEN
                res.message = 'Gripper opened'
                return res

            # 닫기(CLOSE) 후 파지 상태 조회:
            # TODO(실기 확인 R5): PGEA-100-40 GetGripperMotionDone() status 코드 실기 검증
            fault, status = self._cmd.get_gripper_motion_done()
            if fault != 0 or status == 3:
                res.result_code = Gripper.Response.FAILED
                res.grip_state = Gripper.Response.GRIP_UNKNOWN
                res.message = f'Gripper fault/drop: fault={fault}, status={status}'
            elif status == 2:
                res.result_code = Gripper.Response.OK
                res.grip_state = Gripper.Response.GRIP_HOLDING
                res.message = 'Gripper holding object'
            elif status == 1:
                res.result_code = Gripper.Response.OK
                res.grip_state = Gripper.Response.GRIP_EMPTY
                res.message = 'Gripper closed without object'
            else:
                res.result_code = Gripper.Response.OK
                res.grip_state = Gripper.Response.GRIP_UNKNOWN
                res.message = f'Gripper closed (status={status})'
        except FR5TimeoutError as exc:
            res.result_code = Gripper.Response.TIMEOUT
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = str(exc)
        except FR5Error as exc:
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = str(exc)

        return res

    def on_stop(
        self,
        req: Stop.Request,
        res: Optional[Stop.Response] = None,
    ) -> Stop.Response:
        """Handle Stop service request: interrupt ArrivalWaiter and send StopMotion."""
        del req
        if res is None:
            res = Stop.Response()

        # 진행 중인 ArrivalWaiter.wait() 루프가 즉시 WAIT_STOPPED로 빠져나오도록 플래그부터 설정
        self._stop_requested = True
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

        self._stop_requested = False
        try:
            self._cmd.reset_errors()
        except FR5Error as exc:
            res.result_code = Recover.Response.FAILED
            res.message = str(exc)
            return res

        if not self._init_robot():
            res.result_code = Recover.Response.FAILED
            res.message = 'Robot re-initialization failed'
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
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
