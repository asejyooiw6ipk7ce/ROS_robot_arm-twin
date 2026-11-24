"""Unit and integration tests for ControlNode service handlers."""

from concurrent.futures import Future
import math
import os
import threading
import time
from types import SimpleNamespace

from fairino_msgs.msg import RobotNonrtState
from fairino_msgs.srv import RemoteCmdInterface
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros2run_interfaces.msg import GripperState
from ros2run_interfaces.srv import Gripper, MoveTo, Recover, Stop

from ros2run_control.control_node import (
    CMD_SERVICE,
    ControlNode,
    DEFAULT_NAMESPACE,
    GRIPPER_STATE_TOPIC,
    LATCHED_QOS,
    MOVE_TO_SRV,
    STATE_TOPIC,
    STOP_SRV,
)
from ros2run_control.interference import (
    REASON_ESTOP,
    REASON_LINK_LOST,
    REASON_MANUAL_MODE,
)


def _fr5_name(relative_name: str) -> str:
    """Resolve an internal relative service name under DEFAULT_NAMESPACE."""
    # 루트 네임스페이스의 테스트 호출 노드가 /fr5/control/* 전체 이름에 접근하도록 조합한다.
    return f'{DEFAULT_NAMESPACE}/{relative_name}'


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
    """Initialize rclpy on an isolated localhost domain away from live FR5."""
    live_domain = os.environ.get('ROS_DOMAIN_ID', '').strip()
    test_domain = 99 if live_domain != '99' else 98
    saved_env = {
        key: os.environ.get(key)
        for key in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'CYCLONEDDS_URI')
    }
    os.environ['ROS_DOMAIN_ID'] = str(test_domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('CYCLONEDDS_URI', None)
    try:
        if not rclpy.ok():
            rclpy.init(domain_id=test_domain)
        yield
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        for key, val in saved_env.items():
            if val is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = val


_TEST_GUARD_OVERRIDES = [
    Parameter('z_min', value=50.0),
    Parameter('xy_bounds', value=[-700.0, 700.0, -700.0, 700.0]),
]


def _make_node(
    handler=None,
    service_ready: bool = True,
    feed_state: bool = True,
):
    node = ControlNode(
        auto_init=False,
        parameter_overrides=list(_TEST_GUARD_OVERRIDES),
    )
    fake_client = FakeCmdClient(handler=handler, service_ready=service_ready)
    node._client = fake_client
    node._cmd._client = fake_client
    node._sleep = lambda _dt: None
    if feed_state:
        _feed_pose(node, x=0.0, y=0.0, z=0.0, rz=0.0, done=0)
    return node, fake_client


def _feed_pose(
    node: ControlNode,
    x: float = 100.0,
    y: float = 200.0,
    z: float = 300.0,
    rz: float = 45.0,
    done: int = 1,
    emg: int = 0,
    robot_mode: int = 0,
) -> None:
    msg = RobotNonrtState()
    msg.cart_x_cur_pos = float(x)
    msg.cart_y_cur_pos = float(y)
    msg.cart_z_cur_pos = float(z)
    msg.cart_c_cur_pos = float(rz)
    msg.robot_motion_done = int(done)
    msg.emg = int(emg)
    msg.robot_mode = int(robot_mode)
    node._on_state(msg)


def test_init_robot_sends_enable_sequence_and_activates_gripper():
    """Verify _init_robot activates gripper when GetGripperActivateStatus is inactive."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperActivateStatus()':
            return SimpleNamespace(cmd_res='0,0,0')
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    sleeps: list[float] = []
    node._sleep = sleeps.append
    try:
        assert node._init_robot() is True
        assert client.commands == [
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'GetGripperActivateStatus()',
            'ActGripper(1,1)',
        ]
        assert sleeps == [1.0]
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
            'MoveL(CART1,10,1,0)',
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
            'MoveJ(CART1,20,1,0)',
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
    """Verify stop called during CARTPoint registration skips MoveJ/L send."""
    node, client = _make_node()
    try:
        def handler(cmd_str):
            if cmd_str.startswith('CARTPoint('):
                stop_res = node.on_stop(Stop.Request())
                assert stop_res.result_code == Stop.Response.OK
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
        assert client.commands == [
            'CARTPoint(1,150,-100,200,180,0,30)',
            'StopMotion()',
        ]
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'speed, timeout_s',
    [
        (-1.0, 5.0),
        (math.nan, 5.0),
        (math.inf, 5.0),
        (101.0, 5.0),
        (0.5, 5.0),
        (10.0, -0.5),
        (10.0, math.nan),
        (10.0, math.inf),
    ],
)
def test_move_to_rejects_invalid_speed_and_timeout(speed, timeout_s):
    """Verify MoveTo rejects negative, non-finite, or out-of-range inputs."""
    node, client = _make_node()
    try:
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=speed,
            timeout_s=timeout_s,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.REJECTED
        assert client.commands == []
    finally:
        node.destroy_node()


def test_move_to_send_timeout_uses_remaining_budget_and_stops():
    """Verify MoveL timeout respects request timeout_s and sends StopMotion."""
    def handler(cmd_str):
        if cmd_str.startswith('MoveL('):
            return None
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    try:
        t0 = time.monotonic()
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=0.05,
        )
        res = node.on_move_to(req)
        elapsed = time.monotonic() - t0

        assert res.result_code == MoveTo.Response.TIMEOUT
        assert elapsed < 0.5
        assert client.commands == [
            'CARTPoint(1,150,-100,200,180,0,30)',
            'MoveL(CART1,10,1,0)',
            'StopMotion()',
        ]
    finally:
        node.destroy_node()


def test_move_to_register_cart_timeout_skips_stop_command():
    """Verify CARTPoint timeout returns TIMEOUT without sending StopMotion."""
    def handler(cmd_str):
        if cmd_str.startswith('CARTPoint('):
            return None
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    try:
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=0.05,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.TIMEOUT
        assert client.commands == ['CARTPoint(1,150,-100,200,180,0,30)']
    finally:
        node.destroy_node()


def test_stop_during_move_dispatch_sends_followup_stop_and_returns_stopped():
    """Verify stop racing with MoveL dispatch triggers follow-up StopMotion."""
    node, client = _make_node()
    try:
        def handler(cmd_str):
            if cmd_str.startswith('MoveL('):
                stop_res = node.on_stop(Stop.Request())
                assert stop_res.result_code == Stop.Response.OK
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
        assert client.commands == [
            'CARTPoint(1,150,-100,200,180,0,30)',
            'MoveL(CART1,10,1,0)',
            'StopMotion()',
            'StopMotion()',
        ]
    finally:
        node.destroy_node()


@pytest.mark.parametrize('bad_pos', [-1.0, 100.1, math.nan, math.inf])
def test_gripper_rejects_invalid_pos(bad_pos):
    """Verify Gripper rejects negative, non-finite, or >100 position values."""
    node, client = _make_node()
    try:
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.OPEN, pos=bad_pos)
        )

        assert res.result_code == Gripper.Response.FAILED
        assert res.grip_state == Gripper.Response.GRIP_UNKNOWN
        assert client.commands == []
    finally:
        node.destroy_node()


def test_gripper_interrupted_by_stop_returns_stopped():
    """Verify Gripper returns STOPPED if on_stop occurred during move_gripper."""
    node, client = _make_node()
    try:
        def handler(cmd_str):
            if cmd_str.startswith('MoveGripper('):
                node.on_stop(Stop.Request())
            return SimpleNamespace(cmd_res='0')

        client._handler = handler
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        )

        assert res.result_code == Gripper.Response.STOPPED
        assert res.grip_state == Gripper.Response.GRIP_UNKNOWN
        assert 'GetGripperMotionDone()' not in client.commands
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


def test_gripper_close_polls_until_holding():
    """Verify Gripper CLOSE polls status == 0 until GRIP_HOLDING arrives."""
    replies = iter(['0,0,0', '0,0,0', '0,0,2'])

    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res=next(replies))
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    try:
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        )

        assert res.result_code == Gripper.Response.OK
        assert res.grip_state == Gripper.Response.GRIP_HOLDING
        assert client.commands.count('GetGripperMotionDone()') == 3
    finally:
        node.destroy_node()


def test_gripper_close_poll_timeout_returns_timeout():
    """Verify Gripper CLOSE returns TIMEOUT if status stays 0 past deadline."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res='0,0,0')
        return SimpleNamespace(cmd_res='0')

    node, _ = _make_node(handler=handler, feed_state=False)
    clock = {'t': 0.0}
    node._monotonic_clock = lambda: clock['t']
    _feed_pose(node)

    def advance(dt):
        clock['t'] += dt
        _feed_pose(node)

    node._sleep = advance
    try:
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        )

        assert res.result_code == Gripper.Response.TIMEOUT
        assert res.grip_state == Gripper.Response.GRIP_UNKNOWN
    finally:
        node.destroy_node()


def test_gripper_close_poll_interrupted_by_stop_returns_stopped():
    """Verify Stop during GetGripperMotionDone polling returns STOPPED."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res='0,0,0')
        return SimpleNamespace(cmd_res='0')

    node, _ = _make_node(handler=handler)
    node._sleep = lambda _dt: node.on_stop(Stop.Request())
    try:
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        )

        assert res.result_code == Gripper.Response.STOPPED
        assert res.grip_state == Gripper.Response.GRIP_UNKNOWN
    finally:
        node.destroy_node()


def test_recover_resets_errors_and_reinitializes_robot():
    """Verify on_recover resets errors and activates gripper when inactive."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperActivateStatus()':
            return SimpleNamespace(cmd_res='0,0,0')
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    sleeps: list[float] = []
    node._sleep = sleeps.append
    try:
        res = node.on_recover(Recover.Request())

        assert res.result_code == Recover.Response.OK
        assert client.commands == [
            'ResetAllError()',
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'GetGripperActivateStatus()',
            'ActGripper(1,0)',
            'ActGripper(1,1)',
        ]
        assert sleeps == [1.0, 1.0]
    finally:
        node.destroy_node()


def test_recover_fails_fast_when_command_service_unavailable():
    """Verify on_recover returns FAILED immediately when command_server is down."""
    node, client = _make_node(service_ready=False)
    try:
        res = node.on_recover(Recover.Request())

        assert res.result_code == Recover.Response.FAILED
        assert 'unavailable' in res.message
        assert client.commands == []
    finally:
        node.destroy_node()


def test_recover_surfaces_init_failure_reason_and_preserves_stop_seq():
    """Verify on_recover returns exact init error and does not clear stop seq."""
    def handler(cmd_str):
        if cmd_str == 'ActGripper(1,1)':
            return SimpleNamespace(cmd_res='-1')
        return SimpleNamespace(cmd_res='0')

    node, _ = _make_node(handler=handler)
    try:
        node._move_stop_seq = node._stop_seq
        node.on_stop(Stop.Request())
        res = node.on_recover(Recover.Request())

        assert res.result_code == Recover.Response.FAILED
        assert 'ActGripper' in res.message
        assert node._is_move_stopped() is True
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'param_name, value',
    [
        ('default_speed', 0.0),
        ('default_speed', 101.0),
        ('default_timeout_s', 0.0),
        ('default_timeout_s', -1.0),
        ('global_speed', 0),
        ('gripper_index', 0),
        ('gripper_open_pos', 101),
        ('arrival_tol', 0.0),
        ('arrival_n_stable', 0),
        ('feedback_max_age_s', 0.0),
        ('feedback_max_age_s', -1.0),
        ('feedback_max_age_s', math.nan),
        ('z_min', math.nan),
    ],
)
def test_invalid_ros_parameter_overrides_raise_value_error(param_name, value):
    """Verify invalid startup ROS parameters fail fast with ValueError."""
    overrides = [
        p for p in _TEST_GUARD_OVERRIDES if p.name != param_name
    ] + [Parameter(param_name, value=value)]
    with pytest.raises(ValueError):
        ControlNode(
            auto_init=False,
            parameter_overrides=overrides,
        )


@pytest.mark.parametrize(
    'overrides',
    [
        [],
        [Parameter('z_min', value=50.0)],
        [Parameter('xy_bounds', value=[-700.0, 700.0, -700.0, 700.0])],
    ],
)
def test_missing_safety_parameters_reject_startup(overrides):
    """Verify ControlNode refuses startup when required safety params are omitted."""
    with pytest.raises(ValueError):
        ControlNode(
            auto_init=False,
            parameter_overrides=overrides,
        )


class _FakeFR5Node(Node):
    """In-process fake FR5 command_server and non-realtime state publisher."""

    def __init__(self, node_name: str) -> None:
        """Initialize service server and state publisher."""
        super().__init__(node_name)
        self.commands: list[str] = []
        self._lock = threading.Lock()
        self.create_service(
            RemoteCmdInterface,
            CMD_SERVICE,
            self._on_cmd,
        )
        self._state_pub = self.create_publisher(
            RobotNonrtState,
            STATE_TOPIC,
            10,
        )

    def _on_cmd(self, req, res):
        """Record received command and reply status/success."""
        with self._lock:
            self.commands.append(req.cmd_str)
        if req.cmd_str == 'GetGripperActivateStatus()':
            res.cmd_res = '0,0,0'
        else:
            res.cmd_res = '0'
        return res

    def recorded_commands(self) -> list[str]:
        """Return a thread-safe snapshot of received commands."""
        with self._lock:
            return list(self.commands)

    def publish_pose(
        self,
        x: float,
        y: float,
        z: float,
        rz: float,
        done: int = 1,
    ) -> None:
        """Publish one RobotNonrtState pose sample."""
        msg = RobotNonrtState()
        msg.cart_x_cur_pos = float(x)
        msg.cart_y_cur_pos = float(y)
        msg.cart_z_cur_pos = float(z)
        msg.cart_c_cur_pos = float(rz)
        msg.robot_motion_done = int(done)
        self._state_pub.publish(msg)


def _call_ros_service(client, req, timeout_sec: float = 5.0):
    """Call a ROS 2 service asynchronously and wait for its result."""
    assert client.wait_for_service(timeout_sec=timeout_sec)
    fut = client.call_async(req)
    done = threading.Event()
    fut.add_done_callback(lambda _fut: done.set())
    if fut.done():
        done.set()
    assert done.wait(timeout=timeout_sec)
    return fut.result()


def test_executor_auto_init_completes_before_services_ready():
    """Verify MultiThreadedExecutor runs auto_init before exposing services."""
    fake_fr5 = _FakeFR5Node('fake_fr5_init_test')
    caller_node = Node('test_caller_init')
    move_client = caller_node.create_client(MoveTo, _fr5_name(MOVE_TO_SRV))

    fr5_executor = MultiThreadedExecutor(num_threads=2)
    fr5_executor.add_node(fake_fr5)
    fr5_executor.add_node(caller_node)
    fr5_thread = threading.Thread(target=fr5_executor.spin, daemon=True)
    fr5_thread.start()

    control_node = ControlNode(
        auto_init=True,
        parameter_overrides=list(_TEST_GUARD_OVERRIDES),
    )
    ctrl_executor = MultiThreadedExecutor(num_threads=4)
    ctrl_executor.add_node(control_node)
    ctrl_thread = threading.Thread(target=ctrl_executor.spin, daemon=True)
    ctrl_thread.start()

    try:
        assert move_client.wait_for_service(timeout_sec=5.0)
        assert fake_fr5.recorded_commands() == [
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'GetGripperActivateStatus()',
            'ActGripper(1,1)',
        ]
    finally:
        control_node.request_shutdown()
        ctrl_executor.shutdown()
        fr5_executor.shutdown()
        ctrl_thread.join(timeout=2.0)
        fr5_thread.join(timeout=2.0)
        caller_node.destroy_node()
        control_node.destroy_node()
        fake_fr5.destroy_node()


def test_executor_move_to_arrival_and_concurrent_stop():
    """Verify real-executor MoveTo arrival and concurrent Stop interruption."""
    fake_fr5 = _FakeFR5Node('fake_fr5_motion_test')
    caller_node = Node('test_caller_motion')
    move_client = caller_node.create_client(MoveTo, _fr5_name(MOVE_TO_SRV))
    stop_client = caller_node.create_client(Stop, _fr5_name(STOP_SRV))

    fr5_executor = MultiThreadedExecutor(num_threads=2)
    fr5_executor.add_node(fake_fr5)
    fr5_executor.add_node(caller_node)
    fr5_thread = threading.Thread(target=fr5_executor.spin, daemon=True)
    fr5_thread.start()

    control_node = ControlNode(
        auto_init=True,
        parameter_overrides=list(_TEST_GUARD_OVERRIDES),
    )
    ctrl_executor = MultiThreadedExecutor(num_threads=4)
    ctrl_executor.add_node(control_node)
    ctrl_thread = threading.Thread(target=ctrl_executor.spin, daemon=True)
    ctrl_thread.start()

    try:
        assert move_client.wait_for_service(timeout_sec=5.0)
        assert stop_client.wait_for_service(timeout_sec=5.0)

        init_deadline = time.monotonic() + 2.0
        while (
            control_node._state_sample[0] is None
            and time.monotonic() < init_deadline
        ):
            fake_fr5.publish_pose(0.0, 0.0, 100.0, 0.0, done=1)
            time.sleep(0.02)
        assert control_node._state_sample[0] is not None

        # 1) 실제 토픽 피드백을 통한 MoveL 도착 완료 검증
        move_req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=15.0,
            timeout_s=5.0,
        )
        move_fut = move_client.call_async(move_req)
        deadline = time.monotonic() + 4.0
        while not move_fut.done() and time.monotonic() < deadline:
            if 'MoveL(CART1,15,1,0)' in fake_fr5.recorded_commands():
                fake_fr5.publish_pose(150.0, -100.0, 200.0, 30.0, done=1)
            time.sleep(0.03)
        assert move_fut.done()
        assert move_fut.result().result_code == MoveTo.Response.OK

        # 2) 도착 대기 중 별도 콜백 그룹의 Stop 서비스 동시 인터럽트 검증
        fake_fr5.publish_pose(0.0, 0.0, 100.0, 0.0, done=1)
        move_req2 = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=250.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_J,
            speed=20.0,
            timeout_s=5.0,
        )
        move_fut2 = move_client.call_async(move_req2)
        dispatch_deadline = time.monotonic() + 2.0
        while (
            'MoveJ(CART1,20,1,0)' not in fake_fr5.recorded_commands()
            and time.monotonic() < dispatch_deadline
        ):
            time.sleep(0.02)
        assert 'MoveJ(CART1,20,1,0)' in fake_fr5.recorded_commands()

        stop_res = _call_ros_service(stop_client, Stop.Request(), timeout_sec=2.0)
        assert stop_res.result_code == Stop.Response.OK

        stop_deadline = time.monotonic() + 2.0
        while not move_fut2.done() and time.monotonic() < stop_deadline:
            time.sleep(0.02)
        assert move_fut2.done()
        assert move_fut2.result().result_code == MoveTo.Response.STOPPED
        assert 'StopMotion()' in fake_fr5.recorded_commands()
    finally:
        control_node.request_shutdown()
        ctrl_executor.shutdown()
        fr5_executor.shutdown()
        ctrl_thread.join(timeout=2.0)
        fr5_thread.join(timeout=2.0)
        caller_node.destroy_node()
        control_node.destroy_node()
        fake_fr5.destroy_node()


def _make_interfered_node(scenario: str):
    if scenario == 'no_state':
        return _make_node(feed_state=False)
    if scenario == 'estop':
        node, client = _make_node()
        _feed_pose(node, emg=1, robot_mode=0)
        return node, client
    if scenario == 'manual_mode':
        node, client = _make_node()
        _feed_pose(node, emg=0, robot_mode=1)
        return node, client
    if scenario == 'stale':
        node, client = _make_node(feed_state=False)
        clock = {'t': 10.0}
        node._monotonic_clock = lambda: clock['t']
        _feed_pose(node, emg=0, robot_mode=0)
        clock['t'] = 12.1
        return node, client
    raise AssertionError(f'Unexpected scenario: {scenario}')


@pytest.mark.parametrize(
    'scenario, expected_reason',
    [
        ('estop', REASON_ESTOP),
        ('manual_mode', REASON_MANUAL_MODE),
        ('no_state', REASON_LINK_LOST),
        ('stale', REASON_LINK_LOST),
    ],
)
def test_move_to_blocks_on_interference_without_sending_command(
    scenario, expected_reason
):
    """Verify MoveTo returns FAILED with interference reason without commanding FR5."""
    node, client = _make_interfered_node(scenario)
    try:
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

        assert res.result_code == MoveTo.Response.FAILED
        assert expected_reason in res.message
        assert client.commands == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'scenario, expected_reason',
    [
        ('estop', REASON_ESTOP),
        ('manual_mode', REASON_MANUAL_MODE),
        ('no_state', REASON_LINK_LOST),
        ('stale', REASON_LINK_LOST),
    ],
)
def test_gripper_blocks_on_interference_without_sending_command(
    scenario, expected_reason
):
    """Verify Gripper returns FAILED with interference reason without commanding FR5."""
    node, client = _make_interfered_node(scenario)
    try:
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        )

        assert res.result_code == Gripper.Response.FAILED
        assert res.grip_state == Gripper.Response.GRIP_UNKNOWN
        assert expected_reason in res.message
        assert client.commands == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'scenario, expected_reason',
    [
        ('estop', REASON_ESTOP),
        ('manual_mode', REASON_MANUAL_MODE),
    ],
)
def test_recover_blocks_on_estop_and_manual_mode_without_sending_command(
    scenario, expected_reason
):
    """Verify Recover returns FAILED on ESTOP or MANUAL_MODE without calling FR5."""
    node, client = _make_interfered_node(scenario)
    try:
        res = node.on_recover(Recover.Request())

        assert res.result_code == Recover.Response.FAILED
        assert expected_reason in res.message
        assert client.commands == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize('scenario', ['no_state', 'stale'])
def test_recover_allows_link_lost_for_delayed_driver_recovery(scenario):
    """Verify Recover still runs re-init when robot state is missing or stale."""
    node, client = _make_interfered_node(scenario)
    try:
        res = node.on_recover(Recover.Request())

        assert res.result_code == Recover.Response.OK
        assert client.commands[0] == 'ResetAllError()'
    finally:
        node.destroy_node()


def test_interference_during_register_cart_skips_move_command():
    """Verify interference appearing during CARTPoint skips MoveJ/L send."""
    node, client = _make_node()
    try:
        def handler(cmd_str):
            if cmd_str.startswith('CARTPoint('):
                _feed_pose(node, done=0, emg=1)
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

        assert res.result_code == MoveTo.Response.FAILED
        assert res.message == REASON_ESTOP
        assert client.commands == ['CARTPoint(1,150,-100,200,180,0,30)']
    finally:
        node.destroy_node()


def test_move_to_aborts_immediately_on_estop_during_wait():
    """Verify MoveTo aborts immediately with FAILED on emg=1 without waiting timeout."""
    node, client = _make_node(feed_state=False)
    clock = {'t': 0.0}
    node._monotonic_clock = lambda: clock['t']
    node._waiter._clock = lambda: clock['t']
    _feed_pose(node, done=0)

    def step(dt):
        clock['t'] += dt
        if clock['t'] >= 0.1:
            _feed_pose(node, done=0, emg=1)

    node._waiter._sleep = step
    try:
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=30.0,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.FAILED
        assert res.message == REASON_ESTOP
        assert clock['t'] < 1.0
        assert client.commands.count('StopMotion()') == 1
    finally:
        node.destroy_node()


def test_move_to_aborts_and_sends_stop_on_manual_mode_during_wait():
    """Verify MoveTo sends StopMotion and returns FAILED when robot_mode becomes 1."""
    node, client = _make_node()
    node._waiter._sleep = lambda _dt: _feed_pose(node, done=0, robot_mode=1)
    try:
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_J,
            speed=10.0,
            timeout_s=30.0,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.FAILED
        assert res.message == REASON_MANUAL_MODE
        assert client.commands.count('StopMotion()') == 1
    finally:
        node.destroy_node()


def test_move_to_aborts_on_link_lost_during_wait():
    """Verify MoveTo sends StopMotion and returns FAILED when state stops arriving."""
    node, client = _make_node(feed_state=False)
    clock = {'t': 0.0}
    node._monotonic_clock = lambda: clock['t']
    node._waiter._clock = lambda: clock['t']
    _feed_pose(node, done=0)

    def advance_stale(_dt):
        clock['t'] += 0.5

    node._waiter._sleep = advance_stale
    try:
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=30.0,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.FAILED
        assert res.message == REASON_LINK_LOST
        assert clock['t'] < 5.0
        assert client.commands.count('StopMotion()') == 1
    finally:
        node.destroy_node()


@pytest.mark.parametrize('stop_outcome', ['error', 'hang'])
def test_move_to_interference_stop_failure_does_not_delay_return(stop_outcome):
    """Verify failed or hanging StopMotion on interference still returns promptly."""
    def handler(cmd_str):
        if cmd_str == 'StopMotion()':
            return None if stop_outcome == 'hang' else SimpleNamespace(cmd_res='14')
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    node._waiter._sleep = lambda _dt: _feed_pose(node, done=0, emg=1)
    try:
        t0 = time.monotonic()
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=10.0,
        )
        res = node.on_move_to(req)
        elapsed = time.monotonic() - t0

        assert res.result_code == MoveTo.Response.FAILED
        assert res.message == REASON_ESTOP
        assert 'StopMotion()' in client.commands
        assert elapsed < (0.2 if stop_outcome == 'error' else 1.0)
    finally:
        node.destroy_node()


@pytest.mark.parametrize('race_stage', ['in_wait', 'during_stop_send'])
def test_move_to_stop_takes_precedence_over_concurrent_interference(race_stage):
    """Verify STOPPED wins if /fr5/control/stop arrives alongside external interference."""
    node, _ = _make_node()
    raced = {'done': False}

    def handler(cmd_str):
        if (
            race_stage == 'during_stop_send'
            and cmd_str == 'StopMotion()'
            and not raced['done']
        ):
            raced['done'] = True
            node.on_stop(Stop.Request())
        return SimpleNamespace(cmd_res='0')

    node._cmd._client._handler = handler

    def inject(_dt):
        _feed_pose(node, done=0, emg=1)
        if race_stage == 'in_wait':
            node.on_stop(Stop.Request())

    node._waiter._sleep = inject
    try:
        req = MoveTo.Request(
            x=150.0,
            y=-100.0,
            z=200.0,
            rz=30.0,
            mode=MoveTo.Request.MODE_L,
            speed=10.0,
            timeout_s=10.0,
        )
        res = node.on_move_to(req)

        assert res.result_code == MoveTo.Response.STOPPED
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'scenario, expected_reason',
    [
        ('estop', REASON_ESTOP),
        ('manual_mode', REASON_MANUAL_MODE),
        ('link_lost', REASON_LINK_LOST),
    ],
)
def test_gripper_wait_aborts_on_interference(scenario, expected_reason):
    """Verify Gripper CLOSE wait aborts with StopMotion and FAILED on interference."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res='0,0,0')
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler, feed_state=False)
    clock = {'t': 0.0}
    node._monotonic_clock = lambda: clock['t']
    _feed_pose(node)

    def step(_dt):
        clock['t'] += 0.5
        if scenario == 'estop':
            _feed_pose(node, emg=1)
        elif scenario == 'manual_mode':
            _feed_pose(node, robot_mode=1)

    node._sleep = step
    try:
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        )

        assert res.result_code == Gripper.Response.FAILED
        assert res.grip_state == Gripper.Response.GRIP_UNKNOWN
        assert res.message == expected_reason
        assert clock['t'] < 3.0
        assert client.commands.count('StopMotion()') == 1
    finally:
        node.destroy_node()


def test_gripper_wait_stop_takes_precedence_over_interference():
    """Verify Gripper CLOSE returns STOPPED when Stop occurs with interference."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res='0,0,0')
        return SimpleNamespace(cmd_res='0')

    node, _ = _make_node(handler=handler)

    def inject(_dt):
        _feed_pose(node, emg=1)
        node.on_stop(Stop.Request())

    node._sleep = inject
    try:
        res = node.on_gripper(
            Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        )

        assert res.result_code == Gripper.Response.STOPPED
        assert res.grip_state == Gripper.Response.GRIP_UNKNOWN
    finally:
        node.destroy_node()


class _SpyLogger:
    """Minimal logger test double capturing info and warning messages."""

    def __init__(self) -> None:
        """Initialize log message buffers."""
        self.infos: list[str] = []
        self.warnings: list[str] = []

    def info(self, msg: str) -> None:
        """Record an info log message."""
        self.infos.append(msg)

    def warning(self, msg: str) -> None:
        """Record a warning log message."""
        self.warnings.append(msg)

    def error(self, msg: str) -> None:
        """Ignore error logs in activation-status spy."""
        del msg


@pytest.mark.parametrize('status_reply', ['0,0,1', '0,0,2'])
def test_init_robot_skips_act_gripper_when_already_activated(
    monkeypatch, status_reply
):
    """Verify _init_robot skips ActGripper and logs INFO when gripper is active."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperActivateStatus()':
            return SimpleNamespace(cmd_res=status_reply)
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    spy = _SpyLogger()
    monkeypatch.setattr(node, 'get_logger', lambda: spy)
    sleeps: list[float] = []
    node._sleep = sleeps.append
    try:
        assert node._init_robot() is True
        assert client.commands == [
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'GetGripperActivateStatus()',
        ]
        assert sleeps == []
        assert any('skipping ActGripper' in msg for msg in spy.infos)
        assert spy.warnings == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'bad_reply',
    [
        '-1',
        'Command error:invalid fucntion name',
        '0,0',
        '0,1,1',
        '0,a,b',
    ],
)
def test_init_robot_falls_back_to_act_gripper_with_warning_on_status_failure(
    monkeypatch, bad_reply
):
    """Verify status query failure falls back to ActGripper(1,1) with WARN log."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperActivateStatus()':
            return SimpleNamespace(cmd_res=bad_reply)
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    spy = _SpyLogger()
    monkeypatch.setattr(node, 'get_logger', lambda: spy)
    sleeps: list[float] = []
    node._sleep = sleeps.append
    try:
        assert node._init_robot() is True
        assert client.commands == [
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'GetGripperActivateStatus()',
            'ActGripper(1,1)',
        ]
        assert sleeps == [1.0]
        assert any('GetGripperActivateStatus failed' in msg for msg in spy.warnings)
    finally:
        node.destroy_node()


def test_recover_skips_gripper_reactivation_when_already_activated(monkeypatch):
    """Verify on_recover skips ActGripper reset/activation when already active."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperActivateStatus()':
            return SimpleNamespace(cmd_res='0,0,2')
        return SimpleNamespace(cmd_res='0')

    node, client = _make_node(handler=handler)
    spy = _SpyLogger()
    monkeypatch.setattr(node, 'get_logger', lambda: spy)
    sleeps: list[float] = []
    node._sleep = sleeps.append
    try:
        res = node.on_recover(Recover.Request())

        assert res.result_code == Recover.Response.OK
        assert client.commands == [
            'ResetAllError()',
            'Mode(0)',
            'RobotEnable(1)',
            'SetSpeed(10)',
            'GetGripperActivateStatus()',
        ]
        assert sleeps == []
        assert any('skipping ActGripper' in msg for msg in spy.infos)
    finally:
        node.destroy_node()


def _wait_node_services(
    node: Node,
    expected_names: set[str],
    timeout_s: float = 2.0,
) -> dict[str, list[str]]:
    """Poll ROS graph discovery until expected service names appear on node."""
    # 노드 생성 직후 DDS 그래프 캐시에 서비스가 반영될 때까지 짧게 폴링한다.
    deadline = time.monotonic() + timeout_s
    services: dict[str, list[str]] = {}
    while time.monotonic() < deadline:
        try:
            services = dict(
                node.get_service_names_and_types_by_node(
                    node.get_name(),
                    node.get_namespace(),
                )
            )
            if expected_names.issubset(services.keys()):
                return services
        except Exception:
            pass
        time.sleep(0.02)
    return dict(
        node.get_service_names_and_types_by_node(
            node.get_name(),
            node.get_namespace(),
        )
    )


def _wait_node_clients(
    node: Node,
    expected_names: set[str],
    timeout_s: float = 2.0,
) -> dict[str, list[str]]:
    """Poll ROS graph discovery until expected service client names appear on node."""
    # 외부 드라이버 클라이언트가 노드 네임스페이스와 무관하게 루트에 남는지 확인하기 위해 조회.
    deadline = time.monotonic() + timeout_s
    clients: dict[str, list[str]] = {}
    while time.monotonic() < deadline:
        try:
            clients = dict(
                node.get_client_names_and_types_by_node(
                    node.get_name(),
                    node.get_namespace(),
                )
            )
            if expected_names.issubset(clients.keys()):
                return clients
        except Exception:
            pass
        time.sleep(0.02)
    return dict(
        node.get_client_names_and_types_by_node(
            node.get_name(),
            node.get_namespace(),
        )
    )


def test_default_namespace_resolves_control_services_under_fr5():
    """Verify default namespace /fr5 exposes /fr5/control/* and keeps FR5 driver global."""
    # 목적: 기본 실행 시 4개 제어 서비스는 /fr5/control/* 로, 드라이버 통신은 루트로 유지 확인.
    node = ControlNode(
        auto_init=False,
        parameter_overrides=list(_TEST_GUARD_OVERRIDES),
    )
    try:
        assert node.get_namespace() == '/fr5'
        assert node.get_fully_qualified_name() == '/fr5/control_node'
        assert '/nonrt_state_data' in [sub.topic_name for sub in node.subscriptions]

        expected_services = {
            '/fr5/control/move_to',
            '/fr5/control/gripper',
            '/fr5/control/stop',
            '/fr5/control/recover',
        }
        services = _wait_node_services(node, expected_services)
        assert expected_services.issubset(services.keys())

        clients = _wait_node_clients(node, {'/fairino_remote_command_service'})
        assert '/fairino_remote_command_service' in clients
    finally:
        node.destroy_node()


def test_custom_namespace_override_and_ros_args_remap_preserve_external_driver_interfaces():
    """Verify namespace override and __ns remap move /control/* without driver names."""
    # 목적: 커스텀 네임스페이스(/fr5_alt) 및 __ns:=/fr5 리매핑 시에도
    # 내부 서비스만 네임스페이스를 따르고 외부 드라이버 토픽·서비스는 전역으로 유지됨을 검증.
    node_custom = ControlNode(
        auto_init=False,
        namespace='/fr5_alt',
        parameter_overrides=list(_TEST_GUARD_OVERRIDES),
    )
    node_remap = None
    try:
        assert node_custom.get_namespace() == '/fr5_alt'
        assert '/nonrt_state_data' in [
            sub.topic_name for sub in node_custom.subscriptions
        ]

        expected_custom = {
            '/fr5_alt/control/move_to',
            '/fr5_alt/control/gripper',
            '/fr5_alt/control/stop',
            '/fr5_alt/control/recover',
        }
        services = _wait_node_services(node_custom, expected_custom)
        assert expected_custom.issubset(services.keys())

        clients = _wait_node_clients(node_custom, {'/fairino_remote_command_service'})
        assert '/fairino_remote_command_service' in clients

        # launch/CLI에서 __ns:=/fr5가 중복 전달되어도 /fr5/fr5로 중첩되지 않는지 확인.
        node_remap = ControlNode(
            auto_init=False,
            cli_args=['--ros-args', '-r', '__ns:=/fr5'],
            parameter_overrides=list(_TEST_GUARD_OVERRIDES),
        )
        assert node_remap.get_namespace() == '/fr5'
        assert '/nonrt_state_data' in [
            sub.topic_name for sub in node_remap.subscriptions
        ]
        remap_services = _wait_node_services(node_remap, {'/fr5/control/move_to'})
        assert '/fr5/control/move_to' in remap_services
    finally:
        if node_remap is not None:
            node_remap.destroy_node()
        node_custom.destroy_node()


def _spin_until(nodes, predicate, timeout_s: float = 2.0) -> bool:
    """Spin given nodes until predicate returns True or timeout expires."""
    executor = SingleThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline:
            if predicate():
                return True
            executor.spin_once(timeout_sec=0.02)
        return bool(predicate())
    finally:
        executor.shutdown()


def test_gripper_state_publishes_initial_unknown_latched():
    """Verify ControlNode publishes latched GRIP_UNKNOWN/CMD_NONE on startup."""
    node, _ = _make_node()
    sub_node = Node('test_gripper_state_sub_init')
    received: list[GripperState] = []
    sub_node.create_subscription(
        GripperState,
        _fr5_name(GRIPPER_STATE_TOPIC),
        received.append,
        LATCHED_QOS,
    )
    try:
        assert _spin_until([node, sub_node], lambda: len(received) >= 1)
        msg = received[0]
        assert len(received) == 1
        assert msg.grip_state == GripperState.GRIP_UNKNOWN
        assert msg.last_cmd == GripperState.CMD_NONE
        assert msg.pos == 0.0
        assert msg.result_code == 0
    finally:
        sub_node.destroy_node()
        node.destroy_node()


def test_gripper_state_publishes_holding_with_default_close_pos():
    """Verify CLOSE finishing with HOLDING publishes GripperState with YAML pos."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res='0,0,2')
        return SimpleNamespace(cmd_res='0')

    node = ControlNode(
        auto_init=False,
        parameter_overrides=[
            *_TEST_GUARD_OVERRIDES,
            Parameter('gripper_close_pos', value=25),
        ],
    )
    fake_client = FakeCmdClient(handler=handler)
    node._client = fake_client
    node._cmd._client = fake_client
    node._sleep = lambda _dt: None
    _feed_pose(node, x=0.0, y=0.0, z=0.0, rz=0.0, done=0)

    sub_node = Node('test_gripper_state_sub_holding')
    received: list[GripperState] = []
    sub_node.create_subscription(
        GripperState,
        _fr5_name(GRIPPER_STATE_TOPIC),
        received.append,
        LATCHED_QOS,
    )
    try:
        assert _spin_until([node, sub_node], lambda: len(received) >= 1)
        res = node.on_gripper(Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0))
        assert res.result_code == Gripper.Response.OK
        assert res.grip_state == Gripper.Response.GRIP_HOLDING

        assert _spin_until([node, sub_node], lambda: len(received) >= 2)
        msg = received[-1]
        assert msg.grip_state == GripperState.GRIP_HOLDING
        assert msg.last_cmd == GripperState.CMD_CLOSE
        assert msg.pos == 25.0
        assert msg.result_code == Gripper.Response.OK
    finally:
        sub_node.destroy_node()
        node.destroy_node()


def test_gripper_state_publishes_once_on_interference_failure():
    """Verify interference rejection publishes GripperState once with FAILED."""
    node, _ = _make_node(feed_state=False)
    _feed_pose(node, emg=1)
    sub_node = Node('test_gripper_state_sub_interference')
    received: list[GripperState] = []
    sub_node.create_subscription(
        GripperState,
        _fr5_name(GRIPPER_STATE_TOPIC),
        received.append,
        LATCHED_QOS,
    )
    try:
        assert _spin_until([node, sub_node], lambda: len(received) >= 1)
        count_before = len(received)

        res = node.on_gripper(Gripper.Request(cmd=Gripper.Request.CLOSE, pos=10.0))
        assert res.result_code == Gripper.Response.FAILED
        assert _spin_until([node, sub_node], lambda: len(received) >= count_before + 1)
        assert len(received) == count_before + 1
        msg = received[-1]
        assert msg.grip_state == GripperState.GRIP_UNKNOWN
        assert msg.last_cmd == GripperState.CMD_CLOSE
        assert msg.pos == 10.0
        assert msg.result_code == Gripper.Response.FAILED
    finally:
        sub_node.destroy_node()
        node.destroy_node()
