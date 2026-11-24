"""로봇 하드웨어 없이 control 서비스를 모사하는 MockControlNode 모듈."""

# [모듈 개요]
# 실제 FR5 드라이버(fairino_msgs)에 의존하지 않고 task_manager의 제어 클라이언트가
# 기대하는 4개 서비스(/fr5/control/move_to, gripper, stop, recover)를 모사하며,
# control_node와 동일하게 /fr5/control/gripper_state(latched) 토픽을 발행한다.
# 실행 모델: MultiThreadedExecutor(EXECUTOR_NUM_THREADS=2) +
#   MutuallyExclusiveCallbackGroup 2개(_motion_group, _control_group)로
#   이동/그리퍼 대기 중에도 Stop·Recover 콜백이 즉시 처리되도록 분리한다.

import math
import threading
from typing import Any, Optional

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros2run_interfaces.msg import GripperState
from ros2run_interfaces.srv import Gripper, MoveTo, Recover, Stop

DEFAULT_NAMESPACE = '/fr5'  # task_manager·control과 맞추는 기본 네임스페이스
NODE_NAME = 'mock_control_node'  # ROS 2 그래프에 등록되는 노드 이름
EXECUTOR_NUM_THREADS = 2  # 콜백 그룹 2개와 맞춤

# control_node.py와 동일한 상대 경로 서비스 이름 (/fr5/control/* 로 해석)
MOVE_TO_SRV = 'control/move_to'
GRIPPER_SRV = 'control/gripper'
STOP_SRV = 'control/stop'
RECOVER_SRV = 'control/recover'

# control_node.py와 동일한 그리퍼 상태 토픽 및 latched QoS
GRIPPER_STATE_TOPIC = 'control/gripper_state'
LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# close_grip_state 파라미터 문자열과 Gripper 응답 상수의 매핑 테이블
_CLOSE_GRIP_STATE_MAP: dict[str, int] = {
    'HOLDING': Gripper.Response.GRIP_HOLDING,
    'EMPTY': Gripper.Response.GRIP_EMPTY,
}


class MockControlNode(Node):
    """FR5 로봇 이동·그리퍼·정지·복구 서비스를 모사하는 ROS 2 노드."""

    def __init__(self, **kwargs: Any) -> None:
        """
        파라미터를 검증하고 Mock 제어 서비스와 콜백 그룹을 초기화한다.

        무엇을/왜: safety.yaml의 z_min·xy_bounds와 mock_control.yaml 파라미터를
        선언·검증한 뒤 _motion_group(move_to, gripper)과 _control_group(stop, recover)에
        서비스를 등록해 이동 대기 중에도 Stop을 받을 수 있게 한다.
        인자:
            **kwargs: rclpy.node.Node 생성자에 전달할 키워드 인자(namespace 등).
        예외:
            ValueError: 필수 안전 파라미터가 누락되었거나 설정값이 범위를 벗어난 경우.
        """
        kwargs.setdefault('namespace', DEFAULT_NAMESPACE)
        super().__init__(NODE_NAME, **kwargs)

        # 안전 가드 파라미터는 control_node와 동일하게 외부 주입을 필수로 요구한다.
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

        self._z_min = float(z_min_param.value)  # TCP 목표 높이 하한(mm)
        xy_raw = [float(val) for val in xy_bounds_param.value]
        if len(xy_raw) != 4 or not all(
            math.isfinite(val) for val in (self._z_min, *xy_raw)
        ):
            raise ValueError(
                'z_min must be finite and xy_bounds must have 4 finite values'
            )
        if xy_raw[0] >= xy_raw[1] or xy_raw[2] >= xy_raw[3]:
            raise ValueError(
                f'Invalid xy_bounds [x_min, x_max, y_min, y_max]: {xy_raw}'
            )
        # (x_min, x_max, y_min, y_max) 수평 작업영역 경계(mm)
        self._xy_bounds = (xy_raw[0], xy_raw[1], xy_raw[2], xy_raw[3])

        self._move_delay_s = float(
            self.declare_parameter('move_delay_s', 1.0).value
        )  # 이동 1회 모사 대기 시간(s)
        self._gripper_delay_s = float(
            self.declare_parameter('gripper_delay_s', 0.3).value
        )  # 그리퍼 동작 1회 모사 대기 시간(s)
        self._default_timeout_s = float(
            self.declare_parameter('default_timeout_s', 65.0).value
        )  # MoveTo.timeout_s=0일 때 적용하는 기본 제한 시간(s)
        close_state_name = str(
            self.declare_parameter('close_grip_state', 'HOLDING').value
        )
        self._validate_timing_and_grip_params(close_state_name)
        # 기동 시 검증된 CLOSE 파지 상태 기본값 (잘못된 런타임 파라미터 변경 시 폴백용)
        self._default_close_grip_state = _CLOSE_GRIP_STATE_MAP[close_state_name]

        # Stop 콜백이 대기 중인 MoveTo/Gripper 스레드를 즉시 깨우기 위한 이벤트와 종료 플래그
        self._stop_event = threading.Event()
        self._shutting_down = False

        # 이동/그리퍼는 직렬 실행하고 Stop/Recover는 별도 스레드에서 즉시 받도록 그룹을 분리한다.
        self._motion_group = MutuallyExclusiveCallbackGroup()
        self._control_group = MutuallyExclusiveCallbackGroup()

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
        # 실제 control_node와 동일하게 기동 직후 UNKNOWN 상태를 1회 래치한다.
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

    def _validate_timing_and_grip_params(self, close_state_name: str) -> None:
        """지연 시간·타임아웃·파지 상태 파라미터의 유효성을 검사한다."""
        if not math.isfinite(self._move_delay_s) or self._move_delay_s < 0.0:
            raise ValueError(
                f'move_delay_s must be finite and >= 0, got {self._move_delay_s}'
            )
        if not math.isfinite(self._gripper_delay_s) or self._gripper_delay_s < 0.0:
            raise ValueError(
                f'gripper_delay_s must be finite and >= 0, got {self._gripper_delay_s}'
            )
        if not math.isfinite(self._default_timeout_s) or self._default_timeout_s <= 0.0:
            raise ValueError(
                f'default_timeout_s must be finite and > 0, got {self._default_timeout_s}'
            )
        if close_state_name not in _CLOSE_GRIP_STATE_MAP:
            raise ValueError(
                'close_grip_state must be HOLDING or EMPTY, '
                f'got {close_state_name!r}'
            )

    def _validate_target(self, x: float, y: float, z: float, rz: float) -> bool:
        """목표 TCP 좌표가 유한값이고 z_min·xy_bounds 작업영역 안에 있는지 검사한다."""
        if not all(math.isfinite(val) for val in (x, y, z, rz)):
            return False
        x_min, x_max, y_min, y_max = self._xy_bounds
        return z >= self._z_min and x_min <= x <= x_max and y_min <= y <= y_max

    def _resolve_close_grip_state(self) -> int:
        """현재 close_grip_state 파라미터를 읽어 Gripper 응답 상수로 변환한다."""
        raw = str(self.get_parameter('close_grip_state').value)
        state = _CLOSE_GRIP_STATE_MAP.get(raw)
        if state is None:
            self.get_logger().warning(
                f'Invalid close_grip_state {raw!r}; using default'
            )
            return self._default_close_grip_state
        return state

    def on_move_to(
        self,
        req: MoveTo.Request,
        res: Optional[MoveTo.Response] = None,
    ) -> MoveTo.Response:
        """
        가드 검사 후 MoveTo 요청을 모사 실행하고 결과를 반환한다.

        무엇을/왜: 가드(z_min, xy_bounds, mode, speed, timeout_s)를 먼저 검사해
        위반 시 대기 없이 REJECTED를 돌려주고, 유효하면 move_delay_s 동안
        _stop_event.wait()로 이동을 흉내 내어 Stop·타임아웃 경합을 재현한다.
        인자:
            req: MoveTo 서비스 요청(x, y, z, rz, mode, speed, timeout_s).
            res: 채워서 반환할 응답 객체(직접 호출 테스트 시 생략 가능).
        반환:
            결과 코드(OK/STOPPED/REJECTED/TIMEOUT)와 메시지가 채워진 MoveTo.Response.
        주의:
            Stop 이후 새로 들어온 이동이 정상 실행되도록 대기 직전 _stop_event를 clear한다.
        """
        if res is None:
            res = MoveTo.Response()

        x = float(req.x)
        y = float(req.y)
        z = float(req.z)
        rz = float(req.rz)
        mode = int(req.mode)
        speed = float(req.speed)
        raw_timeout = float(req.timeout_s)

        if not self._validate_target(x, y, z, rz):
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Target out of bounds: ({x}, {y}, {z}, {rz})'
        elif mode not in (MoveTo.Request.MODE_J, MoveTo.Request.MODE_L):
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid motion mode: {mode}'
        elif not math.isfinite(speed) or speed < 0.0 or speed > 100.0:
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid speed (%): {req.speed}'
        elif not math.isfinite(raw_timeout) or raw_timeout < 0.0:
            res.result_code = MoveTo.Response.REJECTED
            res.message = f'Invalid timeout_s: {req.timeout_s}'
        else:
            timeout_s = self._default_timeout_s if raw_timeout == 0.0 else raw_timeout
            # Stop 이후 새로 들어온 이동은 정상 실행된다(control과 같음).
            # 단, 노드 종료 중에는 대기하지 않고 즉시 깨어나도록 clear를 건너뛴다.
            if not self._shutting_down:
                self._stop_event.clear()

            if timeout_s < self._move_delay_s:
                stopped = self._stop_event.wait(timeout=timeout_s)
                if stopped:
                    res.result_code = MoveTo.Response.STOPPED
                    res.message = 'Stopped (mock)'
                else:
                    res.result_code = MoveTo.Response.TIMEOUT
                    res.message = f'MoveTo timeout ({timeout_s}s)'
            else:
                stopped = self._stop_event.wait(timeout=self._move_delay_s)
                if stopped:
                    res.result_code = MoveTo.Response.STOPPED
                    res.message = 'Stopped (mock)'
                else:
                    res.result_code = MoveTo.Response.OK
                    res.message = 'Arrived (mock)'

        self.get_logger().info(
            f'MoveTo(x={x:.1f}, y={y:.1f}, z={z:.1f}, rz={rz:.1f}, mode={mode}) '
            f'-> code={res.result_code} ({res.message})'
        )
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
        """그리퍼 요청을 모사 실행하고 결과를 control/gripper_state로 발행한다."""
        if res is None:
            res = Gripper.Response()

        res, pos = self._execute_gripper(req, res)
        cmd = int(req.cmd)
        self.get_logger().info(
            f'Gripper(cmd={cmd}) -> code={res.result_code}, '
            f'grip_state={res.grip_state} ({res.message})'
        )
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
        """
        그리퍼(OPEN/CLOSE) 모사 동작을 수행하고 (응답, 위치 %)를 반환한다.

        무엇을/왜: OPEN/CLOSE 명령을 gripper_delay_s 동안 _stop_event.wait()로 모사하고,
        CLOSE 시 close_grip_state 파라미터에 따라 HOLDING 또는 EMPTY 경로를 시험할 수 있게 한다.
        인자:
            req: Gripper 서비스 요청(cmd, pos).
            res: 채워서 반환할 응답 객체.
        반환:
            (result_code·grip_state가 설정된 Gripper.Response, 위치 %).
        주의:
            MoveTo와 동일하게 시작 시 _stop_event를 clear해 이전 Stop의 영향을 끊는다.
        """
        cmd = int(req.cmd)
        if cmd not in (Gripper.Request.OPEN, Gripper.Request.CLOSE):
            res.result_code = Gripper.Response.FAILED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = f'Invalid gripper cmd: {cmd}'
            return res, 0.0

        # Stop 이후 새로 들어온 그리퍼 동작은 정상 실행된다(control과 같음).
        if not self._shutting_down:
            self._stop_event.clear()

        if self._stop_event.wait(timeout=self._gripper_delay_s):
            res.result_code = Gripper.Response.STOPPED
            res.grip_state = Gripper.Response.GRIP_UNKNOWN
            res.message = 'Stopped (mock)'
        elif cmd == Gripper.Request.OPEN:
            res.result_code = Gripper.Response.OK
            res.grip_state = Gripper.Response.GRIP_OPEN
            res.message = 'Gripper opened (mock)'
        else:
            res.result_code = Gripper.Response.OK
            res.grip_state = self._resolve_close_grip_state()
            res.message = 'Gripper closed (mock)'

        raw_pos = float(req.pos)
        pos = raw_pos if math.isfinite(raw_pos) else 0.0
        return res, pos

    def on_stop(
        self,
        req: Stop.Request,
        res: Optional[Stop.Response] = None,
    ) -> Stop.Response:
        """Stop 요청 시 대기 중인 이동·그리퍼 이벤트를 깨우고 OK를 반환한다."""
        del req
        if res is None:
            res = Stop.Response()

        # 대기 중인 _motion_group 스레드가 즉시 STOPPED로 빠져나오도록 이벤트를 set한다.
        self._stop_event.set()
        res.result_code = Stop.Response.OK
        res.message = 'Stopped (mock)'
        self.get_logger().info('Stop -> OK (mock)')
        return res

    def on_recover(
        self,
        req: Recover.Request,
        res: Optional[Recover.Response] = None,
    ) -> Recover.Response:
        """Recover 요청 시 별도 하드웨어 초기화 없이 OK를 반환한다."""
        del req
        if res is None:
            res = Recover.Response()

        res.result_code = Recover.Response.OK
        res.message = 'Recovered (mock)'
        self.get_logger().info('Recover -> OK (mock)')
        return res

    def request_shutdown(self) -> None:
        """노드 종료 전 대기 중인 이동·그리퍼 스레드를 즉시 깨운다."""
        self._shutting_down = True
        self._stop_event.set()


def main(args: Optional[list[str]] = None) -> None:
    """MultiThreadedExecutor로 MockControlNode를 실행하고 종료 시 정리한다."""
    rclpy.init(args=args)
    node: Optional[MockControlNode] = None
    executor: Optional[MultiThreadedExecutor] = None
    try:
        node = MockControlNode()
        executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 종료 시 Event.wait 대기 중인 서비스 콜백을 먼저 깨워 shutdown 지연을 막는다.
        if node is not None:
            node.request_shutdown()
        if executor is not None:
            executor.shutdown(timeout_sec=1.0)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
