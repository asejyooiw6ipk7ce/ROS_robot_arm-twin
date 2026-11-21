"""Unit and integration tests for HmiBridgeNode mirroring and caching."""

import math
import os
import threading
import time

from builtin_interfaces.msg import Time
from fairino_msgs.msg import RobotNonrtState
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros2run_interfaces.msg import (
    DetectedObject3D,
    DetectedPallet,
    SceneState,
    SystemStatus,
    TaskStatus,
)
from sensor_msgs.msg import JointState

from ros2run_hmi_bridge.hmi_bridge_node import (
    HMI_SCENE_TOPIC,
    HmiBridgeNode,
    JOINT_NAMES,
    JOINT_STATES_TOPIC,
    LATCHED_QOS,
    PERCEPTION_SCENE_TOPIC,
    ROBOT_STATE_TOPIC,
    SYSTEM_STATUS_TOPIC,
    TASK_STATUS_TOPIC,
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


def _make_block(
    color: str = 'RED',
    x: float = 120.0,
    y: float = -45.0,
    z: float = 15.0,
    theta: float = 12.5,
    confidence: float = 0.95,
) -> DetectedObject3D:
    """Create a DetectedObject3D test message."""
    return DetectedObject3D(
        color=color,
        x=float(x),
        y=float(y),
        z=float(z),
        theta=float(theta),
        confidence=float(confidence),
    )


def _make_pallet(
    color: str = 'RED',
    marker_id: int = 1,
    x: float = 250.0,
    y: float = 80.0,
    z: float = 5.0,
    theta: float = -10.0,
) -> DetectedPallet:
    """Create a DetectedPallet test message."""
    return DetectedPallet(
        color=color,
        marker_id=int(marker_id),
        x=float(x),
        y=float(y),
        z=float(z),
        theta=float(theta),
    )


def _make_perception_scene(
    *,
    blocks=(),
    pallets=(),
    sec: int = 100,
    nanosec: int = 500,
    mission_id: int = 0,
    placed_colors=(),
    placed_marker_ids=(),
) -> SceneState:
    """Create a SceneState perception snapshot message."""
    return SceneState(
        mission_id=int(mission_id),
        blocks=list(blocks),
        pallets=list(pallets),
        placed_colors=list(placed_colors),
        placed_marker_ids=list(placed_marker_ids),
        stamp=Time(sec=int(sec), nanosec=int(nanosec)),
    )


def _make_task_status(
    *,
    mission_id: int = 1,
    step: int = TaskStatus.STEP_DETECT,
    event: int = TaskStatus.EV_PROGRESS,
    placed_colors=(),
    placed_marker_ids=(),
    sec: int = 200,
    nanosec: int = 0,
) -> TaskStatus:
    """Create a TaskStatus test message."""
    return TaskStatus(
        mission_id=int(mission_id),
        mission_type=4,
        step=int(step),
        event=int(event),
        reason='',
        placed_count=len(placed_colors),
        total=1,
        stamp=Time(sec=int(sec), nanosec=int(nanosec)),
        placed_colors=list(placed_colors),
        placed_marker_ids=list(placed_marker_ids),
    )


def _make_system_status(
    *,
    state: int = SystemStatus.IDLE,
    error_code: str = SystemStatus.ERR_NONE,
    last_event: str = '',
    message: str = '',
    mission_id: int = 0,
    sec: int = 300,
    nanosec: int = 123,
) -> SystemStatus:
    """Create a SystemStatus test message."""
    return SystemStatus(
        state=int(state),
        error_code=error_code,
        last_event=last_event,
        message=message,
        mission_id=int(mission_id),
        stamp=Time(sec=int(sec), nanosec=int(nanosec)),
    )


def test_scene_merge_combines_perception_and_task_status_and_preserves_ownership():
    """Verify perception and task updates merge without overwriting the other's fields."""
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    published: list[SceneState] = []
    node._scene_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        # perception 입력의 mission_id/placed_*는 무시되고 task_status가 전담한다.
        node.on_perception_scene(
            _make_perception_scene(
                blocks=[_make_block('RED', x=10.0)],
                pallets=[_make_pallet('RED', marker_id=3)],
                sec=10,
                nanosec=20,
                mission_id=999,
                placed_colors=['IGNORED'],
                placed_marker_ids=[99],
            )
        )
        assert len(published) == 1
        assert published[0].mission_id == 0
        assert len(published[0].blocks) == 1
        assert published[0].blocks[0].color == 'RED'
        assert len(published[0].pallets) == 1
        assert published[0].pallets[0].marker_id == 3
        assert list(published[0].placed_colors) == []
        assert list(published[0].placed_marker_ids) == []
        assert (published[0].stamp.sec, published[0].stamp.nanosec) == (10, 20)

        node.on_task_status(
            _make_task_status(
                mission_id=5,
                placed_colors=['RED'],
                placed_marker_ids=[3],
            )
        )
        assert len(published) == 2
        assert published[1].mission_id == 5
        assert len(published[1].blocks) == 1
        assert len(published[1].pallets) == 1
        assert list(published[1].placed_colors) == ['RED']
        assert list(published[1].placed_marker_ids) == [3]
        assert (published[1].stamp.sec, published[1].stamp.nanosec) == (10, 20)

        # 빈 블록 스냅샷이 오면 perception 영역만 덮어쓰고 task 필드는 유지한다.
        node.on_perception_scene(
            _make_perception_scene(
                blocks=[],
                pallets=[_make_pallet('BLUE', marker_id=2)],
                sec=15,
                nanosec=0,
            )
        )
        assert len(published) == 3
        assert published[2].mission_id == 5
        assert list(published[2].blocks) == []
        assert len(published[2].pallets) == 1
        assert published[2].pallets[0].marker_id == 2
        assert list(published[2].placed_colors) == ['RED']
        assert list(published[2].placed_marker_ids) == [3]
        assert (published[2].stamp.sec, published[2].stamp.nanosec) == (15, 0)

        # 새 미션이 placed 목록을 비우면 perception 영역은 유지한 채 placed_*만 초기화한다.
        node.on_task_status(
            _make_task_status(
                mission_id=6,
                placed_colors=[],
                placed_marker_ids=[],
            )
        )
        assert len(published) == 4
        assert published[3].mission_id == 6
        assert len(published[3].pallets) == 1
        assert published[3].pallets[0].marker_id == 2
        assert list(published[3].placed_colors) == []
        assert list(published[3].placed_marker_ids) == []
    finally:
        node.destroy_node()


def test_scene_publishes_immediately_only_when_merged_inputs_change():
    """Verify duplicate perception/task updates do not trigger extra immediate publishes."""
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    published: list[SceneState] = []
    node._scene_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        perception_msg = _make_perception_scene(
            blocks=[_make_block('GREEN', x=50.0)],
            pallets=[_make_pallet('GREEN', marker_id=4)],
            sec=25,
            nanosec=100,
        )
        node.on_perception_scene(perception_msg)
        node.on_perception_scene(perception_msg)
        assert len(published) == 1

        node.on_task_status(
            _make_task_status(
                mission_id=2,
                step=TaskStatus.STEP_OBSERVE,
                placed_colors=['GREEN'],
                placed_marker_ids=[4],
                sec=100,
            )
        )
        # step과 TaskStatus.stamp만 달라도 병합 필드가 같으면 즉시 재발행하지 않는다.
        node.on_task_status(
            _make_task_status(
                mission_id=2,
                step=TaskStatus.STEP_APPROACH,
                placed_colors=['GREEN'],
                placed_marker_ids=[4],
                sec=101,
            )
        )
        assert len(published) == 2

        # stamp 또는 placed_* 등 병합 필드 변경 시 즉시 재발행한다.
        node.on_perception_scene(
            _make_perception_scene(
                blocks=[_make_block('GREEN', x=50.0)],
                pallets=[_make_pallet('GREEN', marker_id=4)],
                sec=26,
                nanosec=0,
            )
        )
        assert len(published) == 3

        node.on_task_status(
            _make_task_status(
                mission_id=2,
                step=TaskStatus.STEP_DONE if hasattr(TaskStatus, 'STEP_DONE') else 7,
                placed_colors=['GREEN', 'RED'],
                placed_marker_ids=[4, 1],
                sec=102,
            )
        )
        assert len(published) == 4
    finally:
        node.destroy_node()


def test_scene_validation_rejects_mismatched_placed_arrays_and_non_finite_values():
    """Verify invalid TaskStatus/SceneState payloads are dropped and inputs are copied."""
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    published: list[SceneState] = []
    node._scene_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        valid_block = _make_block('BLUE', x=42.0)
        valid_scene = _make_perception_scene(blocks=[valid_block], sec=30, nanosec=1)
        node.on_perception_scene(valid_scene)
        assert len(published) == 1

        # 입력 객체 사후 변경이 노드 내부 캐시를 오염시키지 않아야 한다.
        valid_block.x = 999.0
        assert node._blocks[0].x == pytest.approx(42.0)

        # 비유한 좌표를 포함한 perception 메시지는 무시하고 기존 상태를 유지한다.
        node.on_perception_scene(
            _make_perception_scene(
                blocks=[_make_block('RED', x=math.nan)],
                sec=31,
            )
        )
        node.on_perception_scene(
            _make_perception_scene(
                pallets=[_make_pallet('RED', y=math.inf)],
                sec=32,
            )
        )
        assert len(published) == 1
        assert len(node._blocks) == 1
        assert node._blocks[0].color == 'BLUE'

        # placed_colors와 placed_marker_ids 길이가 다르면 무시한다.
        node.on_task_status(
            _make_task_status(
                mission_id=9,
                placed_colors=['RED', 'BLUE'],
                placed_marker_ids=[1],
            )
        )
        assert len(published) == 1
        assert node._mission_id == 0
    finally:
        node.destroy_node()


def test_on_system_status_caches_latest_status_without_relay_publisher():
    """Verify on_system_status caches defensive copies without creating a relay topic."""
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    try:
        assert node.system_status is None
        pub_topics = [pub.topic_name for pub in node.publishers]
        assert '/fr5/hmi/system_status' not in pub_topics

        status_msg = _make_system_status(
            state=SystemStatus.RUNNING,
            error_code=SystemStatus.ERR_NONE,
            last_event='',
            message='working',
            mission_id=4,
            sec=500,
            nanosec=77,
        )
        node.on_system_status(status_msg)
        status_msg.state = SystemStatus.ERROR
        status_msg.message = 'mutated'

        cached = node.system_status
        assert cached is not None
        assert cached.state == SystemStatus.RUNNING
        assert cached.message == 'working'
        assert cached.mission_id == 4
        assert (cached.stamp.sec, cached.stamp.nanosec) == (500, 77)

        cached.message = 'caller mutated'
        assert node.system_status.message == 'working'
    finally:
        node.destroy_node()


def test_ros_pubsub_merges_scene_and_caches_system_status():
    """Verify ROS 2 pub/sub merges perception/task inputs and caches SystemStatus."""
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0)
    peer_node = Node('test_hmi_scene_peer')
    received: list[SceneState] = []
    lock = threading.Lock()
    received_cond = threading.Condition(lock)

    def _on_hmi_scene(msg: SceneState) -> None:
        with received_cond:
            received.append(msg)
            received_cond.notify_all()

    unity_sub_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    perception_pub = peer_node.create_publisher(
        SceneState,
        PERCEPTION_SCENE_TOPIC,
        10,
    )
    task_pub = peer_node.create_publisher(
        TaskStatus,
        TASK_STATUS_TOPIC,
        LATCHED_QOS,
    )
    system_pub = peer_node.create_publisher(
        SystemStatus,
        SYSTEM_STATUS_TOPIC,
        LATCHED_QOS,
    )
    peer_node.create_subscription(
        SceneState,
        HMI_SCENE_TOPIC,
        _on_hmi_scene,
        unity_sub_qos,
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
                perception_pub.get_subscription_count() >= 1
                and task_pub.get_subscription_count() >= 1
                and system_pub.get_subscription_count() >= 1
                and hmi_node._scene_pub.get_subscription_count() >= 1
            ):
                break
            time.sleep(0.02)

        assert perception_pub.get_subscription_count() >= 1
        assert task_pub.get_subscription_count() >= 1
        assert system_pub.get_subscription_count() >= 1
        assert hmi_node._scene_pub.get_subscription_count() >= 1

        perception_pub.publish(
            _make_perception_scene(
                blocks=[_make_block('YELLOW', x=111.0, y=22.0, z=33.0)],
                pallets=[_make_pallet('YELLOW', marker_id=2)],
                sec=70,
                nanosec=400,
            )
        )
        with received_cond:
            assert received_cond.wait_for(lambda: len(received) >= 1, timeout=3.0)

        task_pub.publish(
            _make_task_status(
                mission_id=12,
                placed_colors=['YELLOW'],
                placed_marker_ids=[2],
            )
        )
        with received_cond:
            assert received_cond.wait_for(
                lambda: any(m.mission_id == 12 for m in received),
                timeout=3.0,
            )
            latest = received[-1]

        assert latest.mission_id == 12
        assert len(latest.blocks) == 1
        assert latest.blocks[0].color == 'YELLOW'
        assert latest.blocks[0].x == pytest.approx(111.0)
        assert len(latest.pallets) == 1
        assert latest.pallets[0].marker_id == 2
        assert list(latest.placed_colors) == ['YELLOW']
        assert list(latest.placed_marker_ids) == [2]
        assert (latest.stamp.sec, latest.stamp.nanosec) == (70, 400)

        system_pub.publish(
            _make_system_status(
                state=SystemStatus.E_STOP,
                error_code=SystemStatus.ERR_LINK_LOST,
                last_event=SystemStatus.EVT_MISSION_STOPPED,
                message='estop pressed',
                mission_id=12,
                sec=80,
                nanosec=99,
            )
        )
        sys_deadline = time.monotonic() + 3.0
        while time.monotonic() < sys_deadline:
            cached = hmi_node.system_status
            if cached is not None and cached.mission_id == 12:
                break
            time.sleep(0.02)

        cached = hmi_node.system_status
        assert cached is not None
        assert cached.state == SystemStatus.E_STOP
        assert cached.error_code == SystemStatus.ERR_LINK_LOST
        assert cached.last_event == SystemStatus.EVT_MISSION_STOPPED
        assert cached.message == 'estop pressed'
        assert cached.mission_id == 12
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        peer_node.destroy_node()
        hmi_node.destroy_node()


def test_ros_scene_publishes_periodically_at_1hz():
    """Verify /fr5/hmi/scene publishes periodically at 1 Hz even without new inputs."""
    hmi_node = HmiBridgeNode()
    peer_node = Node('test_hmi_periodic_peer')
    received: list[SceneState] = []
    lock = threading.Lock()
    received_cond = threading.Condition(lock)

    def _on_hmi_scene(msg: SceneState) -> None:
        with received_cond:
            received.append(msg)
            received_cond.notify_all()

    perception_pub = peer_node.create_publisher(
        SceneState,
        PERCEPTION_SCENE_TOPIC,
        10,
    )
    peer_node.create_subscription(
        SceneState,
        HMI_SCENE_TOPIC,
        _on_hmi_scene,
        LATCHED_QOS,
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
                perception_pub.get_subscription_count() >= 1
                and hmi_node._scene_pub.get_subscription_count() >= 1
            ):
                break
            time.sleep(0.02)

        assert perception_pub.get_subscription_count() >= 1
        assert hmi_node._scene_pub.get_subscription_count() >= 1

        perception_pub.publish(
            _make_perception_scene(
                blocks=[_make_block('ORANGE', x=88.0)],
                sec=90,
                nanosec=10,
            )
        )
        with received_cond:
            assert received_cond.wait_for(
                lambda: any(len(m.blocks) == 1 for m in received),
                timeout=3.0,
            )
            baseline = len(received)
            assert received_cond.wait_for(
                lambda: len(received) >= baseline + 2,
                timeout=2.8,
            )
            assert all(
                len(m.blocks) == 1 and m.blocks[0].color == 'ORANGE'
                for m in received[baseline:]
            )
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        peer_node.destroy_node()
        hmi_node.destroy_node()


def test_ros_hmi_scene_transient_local_delivers_to_late_subscriber():
    """Verify TRANSIENT_LOCAL QoS delivers latest /fr5/hmi/scene to a late subscriber."""
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0)
    peer_node = Node('test_hmi_latched_source')
    initial_received: list[SceneState] = []
    initial_cond = threading.Condition()

    def _on_initial(msg: SceneState) -> None:
        with initial_cond:
            initial_received.append(msg)
            initial_cond.notify_all()

    perception_pub = peer_node.create_publisher(
        SceneState,
        PERCEPTION_SCENE_TOPIC,
        10,
    )
    task_pub = peer_node.create_publisher(
        TaskStatus,
        TASK_STATUS_TOPIC,
        LATCHED_QOS,
    )
    peer_node.create_subscription(
        SceneState,
        HMI_SCENE_TOPIC,
        _on_initial,
        LATCHED_QOS,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(hmi_node)
    executor.add_node(peer_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    late_node = None
    late_executor = None
    late_thread = None
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if (
                perception_pub.get_subscription_count() >= 1
                and task_pub.get_subscription_count() >= 1
                and hmi_node._scene_pub.get_subscription_count() >= 1
            ):
                break
            time.sleep(0.02)

        assert perception_pub.get_subscription_count() >= 1
        assert task_pub.get_subscription_count() >= 1
        assert hmi_node._scene_pub.get_subscription_count() >= 1

        perception_pub.publish(
            _make_perception_scene(
                blocks=[_make_block('PURPLE', x=64.0)],
                pallets=[_make_pallet('PURPLE', marker_id=5)],
                sec=120,
                nanosec=7,
            )
        )
        task_pub.publish(
            _make_task_status(
                mission_id=7,
                placed_colors=['RED'],
                placed_marker_ids=[1],
            )
        )
        with initial_cond:
            assert initial_cond.wait_for(
                lambda: any(
                    m.mission_id == 7
                    and len(m.blocks) == 1
                    and list(m.placed_colors) == ['RED']
                    for m in initial_received
                ),
                timeout=3.0,
            )

        # 초기 발행 이후 늦게 붙은 구독자도 추가 입력/타이머 없이 마지막 SceneState를 수신해야 한다.
        late_received: list[SceneState] = []
        late_event = threading.Event()
        late_node = Node('test_hmi_late_subscriber')

        def _on_late(msg: SceneState) -> None:
            late_received.append(msg)
            late_event.set()

        late_node.create_subscription(
            SceneState,
            HMI_SCENE_TOPIC,
            _on_late,
            LATCHED_QOS,
        )
        late_executor = SingleThreadedExecutor()
        late_executor.add_node(late_node)
        late_thread = threading.Thread(target=late_executor.spin, daemon=True)
        late_thread.start()

        assert late_event.wait(timeout=3.0)
        assert len(late_received) >= 1
        latched = late_received[-1]
        assert latched.mission_id == 7
        assert len(latched.blocks) == 1
        assert latched.blocks[0].color == 'PURPLE'
        assert len(latched.pallets) == 1
        assert latched.pallets[0].marker_id == 5
        assert list(latched.placed_colors) == ['RED']
        assert list(latched.placed_marker_ids) == [1]
        assert (latched.stamp.sec, latched.stamp.nanosec) == (120, 7)
    finally:
        if late_executor is not None:
            late_executor.shutdown()
        if late_thread is not None:
            late_thread.join(timeout=2.0)
        if late_node is not None:
            late_node.destroy_node()
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        peer_node.destroy_node()
        hmi_node.destroy_node()
