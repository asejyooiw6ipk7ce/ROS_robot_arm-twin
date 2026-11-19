"""Unit and integration tests for ControlNode service handlers."""

from concurrent.futures import Future
from types import SimpleNamespace

from fairino_msgs.msg import RobotNonrtState
import pytest
import rclpy
from ros2run_interfaces.srv import Gripper, MoveTo, Recover, Stop

from ros2run_control.control_node import ControlNode


class FakeCmdClient:
    """In-memory RemoteCmdInterface client test double."""

    def __init__(self, handler=None, service_ready: bool = True) -> None:
        """Initialize FakeCmdClient."""
        self.commands: list[str] = []
        self.service_ready = service_ready
        self._handler = handler or (lambda _cmd: SimpleNamespace(cmd_res='0'))

    def wait_for_service(self, timeout_sec: float = 0.0) -> bool:
        """Return configured service availability."""
        del timeout_sec
        return self.service_ready

    def call_async(self, req):
        """Record cmd_str and return a completed Future."""
        self.commands.append(req.cmd_str)
        fut: Future = Future()
        outcome = self._handler(req.cmd_str)
        if outcome is not None:
            fut.set_result(outcome)
        return fut

    def remove_pending_request(self, future: Future) -> None:
        """No-op pending request cleanup."""
        del future


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """Initialize rclpy once for ControlNode tests."""
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _make_node(handler=None, service_ready: bool = True):
    node = ControlNode(auto_init=False)
    fake_client = FakeCmdClient(handler=handler, service_ready=service_ready)
    node._client = fake_client
    node._cmd._client = fake_client
    return node, fake_client


def _feed_pose(
    node: ControlNode,
    x: float = 100.0,
    y: float = 200.0,
    z: float = 300.0,
    rz: float = 45.0,
    done: int = 1,
) -> None:
    msg = RobotNonrtState()
    msg.cart_x_cur_pos = float(x)
    msg.cart_y_cur_pos = float(y)
    msg.cart_z_cur_pos = float(z)
    msg.cart_c_cur_pos = float(rz)
    msg.robot_motion_done = int(done)
    node._on_state(msg)


def test_init_robot_sends_enable_sequence_and_activates_gripper():
    """Verify _init_robot sends Mode, RobotEnable, SetSpeed, and ActGripper."""
    node, client = _make_node()
    try:
        assert node._init_robot() is True
        assert client.commands == [
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'ActGripper(1,1)',
        ]
    finally:
        node.destroy_node()


def test_init_robot_returns_false_when_service_unavailable():
    """Verify _init_robot returns False without raising if command_server is down."""
    node, client = _make_node(service_ready=False)
    try:
        assert node._init_robot() is False
        assert client.commands == []
    finally:
        node.destroy_node()


def test_move_to_rejects_out_of_bounds_without_sending_command():
    """Verify MoveTo returns REJECTED when target violates MotionGuard."""
    node, client = _make_node()
    try:
        req = MoveTo.Request(
            x=100.0,
            y=200.0,
            z=10.0,  # z_min(50.0) 미만
            rz=0.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=1.0,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.REJECTED
        assert client.commands == []
    finally:
        node.destroy_node()


def test_move_to_mode_l_registers_cart_moves_and_waits_for_arrival():
    """Verify MoveTo registers CART1, sends MoveL, and returns OK on arrival."""
    node, client = _make_node()
    try:
        # sleep_fn이 호출될 때마다 새 도착 상태 메시지를 공급
        node._waiter._sleep = lambda _dt: _feed_pose(
            node, x=150.0, y=-100.0, z=200.0, rz=30.0, done=1
        )
        _feed_pose(node, x=150.0, y=-100.0, z=200.0, rz=30.0, done=1)

        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=0.0,      # 0이면 default_speed(10) 사용
            timeout_s=0.0,  # 0이면 default_timeout_s 사용
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.OK
        assert client.commands == [
            'CARTPoint(1,150,-100,200,180,0,30)',
            'MoveL(CART1,10,0,0)',
        ]
    finally:
        node.destroy_node()


def test_move_to_arrival_timeout_sends_stop_and_returns_timeout():
    """Verify MoveTo sends StopMotion and returns TIMEOUT when arrival times out."""
    node, client = _make_node()
    try:
        clock = {'t': 0.0}
        node._waiter._clock = lambda: clock['t']

        def advance(dt):
            clock['t'] += dt

        node._waiter._sleep = advance

        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_J,
            speed=20.0,
            timeout_s=0.2,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.TIMEOUT
        assert client.commands == [
            'CARTPoint(1,150,-100,200,180,0,30)',
            'MoveJ(CART1,20,0,0)',
            'StopMotion()',
        ]
    finally:
        node.destroy_node()


def test_stop_interrupts_move_to_and_sends_stop_motion():
    """Verify on_stop interrupts ArrivalWaiter with STOPPED and sends StopMotion."""
    node, client = _make_node()
    try:
        # 첫 폴링 대기 시점에 on_stop 호출을 시뮬레이션
        def trigger_stop(_dt):
            stop_res = node.on_stop(Stop.Request())
            assert stop_res.result_code == Stop.Response.OK

        node._waiter._sleep = trigger_stop

        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_J,
            speed=15.0,
            timeout_s=5.0,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.STOPPED
        assert 'StopMotion()' in client.commands
    finally:
        node.destroy_node()


def test_stop_during_register_cart_skips_move_command():
    """Verify stop requested during CARTPoint registration prevents MoveJ/L send."""
    node, client = _make_node()
    try:
        def handler(cmd_str):
            if cmd_str.startswith('CARTPoint('):
                node._stop_requested = True
            return SimpleNamespace(cmd_res='0')

        client._handler = handler
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=5.0,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.STOPPED
        assert client.commands == ['CARTPoint(1,150,-100,200,180,0,30)']
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'cmd, pos, status_reply, expected_code, expected_grip',
    [
        (
            Gripper.Request.OPEN,
            0.0,
            '0,0,1',
            Gripper.Response.OK,
            Gripper.Response.GRIP_OPEN,
        ),
        (
            Gripper.Request.CLOSE,
            0.0,
            '0,0,2',
            Gripper.Response.OK,
            Gripper.Response.GRIP_HOLDING,
        ),
        (
            Gripper.Request.CLOSE,
            20.0,
            '0,0,1',
            Gripper.Response.OK,
            Gripper.Response.GRIP_EMPTY,
        ),
        (
            Gripper.Request.CLOSE,
            20.0,
            '0,1,3',
            Gripper.Response.FAILED,
            Gripper.Response.GRIP_UNKNOWN,
        ),
    ],
)
def test_gripper_open_and_close_states(
    cmd, pos, status_reply, expected_code, expected_grip
):
    """Verify Gripper service maps OPEN/CLOSE and GetGripperMotionDone status."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res=status_reply)
        return SimpleNamespace(cmd_res='0')

    node, _ = _make_node(handler=handler)
    try:
        res = node.on_gripper(Gripper.Request(cmd=cmd, pos=pos))
        assert res.result_code == expected_code
        assert res.grip_state == expected_grip
    finally:
        node.destroy_node()


def test_recover_resets_errors_and_reinitializes_robot():
    """Verify on_recover sends ResetAllError followed by enable and ActGripper."""
    node, client = _make_node()
    try:
        res = node.on_recover(Recover.Request())

        assert res.result_code == Recover.Response.OK
        assert client.commands == [
            'ResetAllError()',
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'ActGripper(1,1)',
        ]
    finally:
        node.destroy_node()
