"""Unit and integration tests for HmiBridgeNode joint mirroring."""

import math
import os
import threading
import time

from fairino_msgs.msg import RobotNonrtState
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ros2run_hmi_bridge.hmi_bridge_node import (
    HmiBridgeNode,
    JOINT_NAMES,
    JOINT_STATES_TOPIC,
    ROBOT_STATE_TOPIC,
)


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


def _make_nonrt_state(
    joints_deg=(0.0, -90.0, 90.0, -90.0, -90.0, 45.0),
    *,
    reconnect_flag: int = 0,
    emg: int = 0,
    robot_mode: int = 0,
    alarm: int = 0,
    main_error_code: int = 0,
) -> RobotNonrtState:
    """Create a RobotNonrtState test message with given joint degrees and flags."""
    msg = RobotNonrtState()
    msg.j1_cur_pos = float(joints_deg[0])
    msg.j2_cur_pos = float(joints_deg[1])
    msg.j3_cur_pos = float(joints_deg[2])
    msg.j4_cur_pos = float(joints_deg[3])
    msg.j5_cur_pos = float(joints_deg[4])
    msg.j6_cur_pos = float(joints_deg[5])
    msg.reconnect_flag = int(reconnect_flag)
    msg.emg = int(emg)
    msg.robot_mode = int(robot_mode)
    msg.alarm = int(alarm)
    msg.main_error_code = int(main_error_code)
    return msg


def test_to_joint_state_converts_degrees_to_radians_and_populates_fields():
    """Verify _to_joint_state converts deg to rad and fills standard JointState fields."""
    node = HmiBridgeNode()
    try:
        joints_deg = (15.0, -90.0, 90.0, -45.0, 180.0, -180.0)
        nrt = _make_nonrt_state(joints_deg)

        joint_state = node._to_joint_state(nrt)

        assert joint_state.header.stamp.sec > 0 or joint_state.header.stamp.nanosec > 0
        assert list(joint_state.name) == list(JOINT_NAMES)
        assert len(joint_state.name) == 6
        assert list(joint_state.position) == pytest.approx(
            [math.radians(val) for val in joints_deg]
        )
        assert list(joint_state.velocity) == []
        assert list(joint_state.effort) == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize('bad_value', [math.nan, math.inf, -math.inf])
def test_to_joint_state_rejects_non_finite_values(bad_value):
    """Verify _to_joint_state raises ValueError on NaN or infinite joint angles."""
    node = HmiBridgeNode()
    try:
        nrt = _make_nonrt_state((0.0, bad_value, 90.0, 0.0, 0.0, 0.0))
        with pytest.raises(ValueError):
            node._to_joint_state(nrt)
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'emg, robot_mode, alarm, main_error_code',
    [
        (1, 0, 0, 0),
        (0, 1, 0, 0),
        (0, 0, 1, 14),
    ],
)
def test_on_robot_state_publishes_during_estop_error_and_manual_mode(
    emg, robot_mode, alarm, main_error_code
):
    """Verify joint mirroring continues regardless of E_STOP, manual mode, or error."""
    node = HmiBridgeNode()
    published: list[JointState] = []
    node._joint_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        joints_deg = (10.0, -80.0, 75.0, -85.0, -90.0, 30.0)
        nrt = _make_nonrt_state(
            joints_deg,
            emg=emg,
            robot_mode=robot_mode,
            alarm=alarm,
            main_error_code=main_error_code,
        )

        node.on_robot_state(nrt)

        assert len(published) == 1
        assert list(published[0].name) == list(JOINT_NAMES)
        assert list(published[0].position) == pytest.approx(
            [math.radians(val) for val in joints_deg]
        )
    finally:
        node.destroy_node()


def test_on_robot_state_ignores_reconnect_flag_and_recovers():
    """Verify disconnect packets (reconnect_flag!=0) are dropped and recovery resumes."""
    node = HmiBridgeNode()
    published: list[JointState] = []
    node._joint_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        disconnect_nrt = _make_nonrt_state(
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            reconnect_flag=1,
        )
        node.on_robot_state(disconnect_nrt)
        assert published == []
        assert node._link_lost_logged is True

        valid_deg = (30.0, -60.0, 45.0, -30.0, -90.0, 0.0)
        node.on_robot_state(_make_nonrt_state(valid_deg, reconnect_flag=0))
        assert len(published) == 1
        assert node._link_lost_logged is False
        assert list(published[0].position) == pytest.approx(
            [math.radians(val) for val in valid_deg]
        )
    finally:
        node.destroy_node()


def test_on_robot_state_skips_non_finite_sample_without_raising():
    """Verify invalid non-finite samples do not publish or crash the callback."""
    node = HmiBridgeNode()
    published: list[JointState] = []
    node._joint_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        node.on_robot_state(_make_nonrt_state((math.nan, 0.0, 0.0, 0.0, 0.0, 0.0)))
        assert published == []
    finally:
        node.destroy_node()


def test_ros_pubsub_mirrors_nonrt_state_to_hmi_joint_states():
    """Verify end-to-end ROS 2 pub/sub mirroring and disconnect suppression."""
    hmi_node = HmiBridgeNode()
    peer_node = Node('test_hmi_bridge_peer')
    received: list[JointState] = []
    received_event = threading.Event()

    def _on_joint_state(msg: JointState) -> None:
        received.append(msg)
        received_event.set()

    state_pub = peer_node.create_publisher(RobotNonrtState, ROBOT_STATE_TOPIC, 10)
    peer_node.create_subscription(
        JointState,
        JOINT_STATES_TOPIC,
        _on_joint_state,
        10,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(hmi_node)
    executor.add_node(peer_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if (
                state_pub.get_subscription_count() >= 1
                and hmi_node._joint_pub.get_subscription_count() >= 1
            ):
                break
            time.sleep(0.02)

        assert state_pub.get_subscription_count() >= 1
        assert hmi_node._joint_pub.get_subscription_count() >= 1

        sample_deg = (12.5, -90.0, 85.0, -40.0, -90.0, 180.0)
        state_pub.publish(_make_nonrt_state(sample_deg))
        assert received_event.wait(timeout=3.0)

        assert len(received) == 1
        out = received[0]
        assert out.header.stamp.sec > 0 or out.header.stamp.nanosec > 0
        assert list(out.name) == ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        assert list(out.position) == pytest.approx(
            [math.radians(val) for val in sample_deg]
        )
        assert list(out.velocity) == []
        assert list(out.effort) == []

        # reconnect_flag=1 프레임 수신 시 추가 발행이 없어야 한다.
        state_pub.publish(
            _make_nonrt_state((0.0, 0.0, 0.0, 0.0, 0.0, 0.0), reconnect_flag=1)
        )
        time.sleep(0.15)
        assert len(received) == 1
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        peer_node.destroy_node()
        hmi_node.destroy_node()
