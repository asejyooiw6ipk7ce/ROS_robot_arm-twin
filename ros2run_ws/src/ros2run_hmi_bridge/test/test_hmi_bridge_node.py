"""Unit and integration tests for HmiBridgeNode mirroring, relay, and namespace."""

import contextlib
import math
import os
import threading
import time

from builtin_interfaces.msg import Time
from fairino_msgs.msg import RobotNonrtState
import pytest
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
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
    GripperState,
    RobotState,
    SceneState,
    SystemStatus,
    TaskStatus,
    TaskTarget,
)
from ros2run_interfaces.srv import PlaceRequest, SystemCommand
from sensor_msgs.msg import JointState

import ros2run_hmi_bridge.hmi_bridge_node as hmi_bridge_mod
from ros2run_hmi_bridge.hmi_bridge_node import (
    DEFAULT_NAMESPACE,
    ERR_SERVICE_FAILED,
    ERR_SERVICE_TIMEOUT,
    ERR_SERVICE_UNAVAILABLE,
    ERR_UNSUPPORTED_COMMAND,
    EXECUTOR_NUM_THREADS,
    HMI_COMMAND_SERVICE,
    HMI_PLACE_SERVICE,
    HMI_ROBOT_STATE_TOPIC,
    HMI_SCENE_TOPIC,
    HMI_TARGET_TOPIC,
    HMI_TASK_STATUS_TOPIC,
    HmiBridgeNode,
    JOINT_NAMES,
    JOINT_STATES_TOPIC,
    LATCHED_QOS,
    MIRROR_PERIOD_S,
    PERCEPTION_SCENE_TOPIC,
    ROBOT_STATE_TOPIC,
    SYSTEM_COMMAND_SERVICE,
    SYSTEM_PLACE_SERVICE,
    SYSTEM_STATUS_TOPIC,
    TASK_STATUS_TOPIC,
    TASK_TARGET_TOPIC,
)


# =============================================================================
# [공통 픽스처 및 테스트 메시지 빌더]
# =============================================================================


def _fr5_name(relative_name: str) -> str:
    """Resolve an internal relative topic/service name under DEFAULT_NAMESPACE."""
    # 루트 네임스페이스의 테스트 피어/목 노드가 /fr5/... 전체 이름에 연결하도록 조합한다.
    return f'{DEFAULT_NAMESPACE}/{relative_name}'


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """Initialize rclpy on an isolated localhost domain away from live FR5."""
    # 실기 FR5 로봇과 DDS 트래픽이 섞이지 않도록 로컬 격리 도메인(99 또는 98)으로 초기화한다.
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


# =============================================================================
# [1. 관절 미러링 테스트] /nonrt_state_data(deg) -> /fr5/hmi/joint_states(rad)
# =============================================================================


def test_to_joint_state_converts_degrees_to_radians_and_populates_fields():
    """Verify _to_joint_state converts deg to rad and fills standard JointState fields."""
    # 목적: deg->rad 변환, URDF 6축 이름 순서, 빈 velocity/effort 배열 채움 확인.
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
    # 목적: NaN/Inf 관절값이 변환 단계에서 차단되는지 확인.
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
    # 목적: 비상정지·수동모드·알람 상태에서도 디지털 트윈 관절 추적은 중단되지 않아야 함.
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
    # 목적: 드라이버 연결 끊김 더미 프레임(0 초기화)을 무시하고 재연결 시 발행을 재개하는지 확인.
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
    # 목적: 비정상 센서 프레임 수신 시 콜백이 예외로 죽지 않고 조용히 폐기하는지 확인.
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
    # 목적: 실제 DDS pub/sub 경로로 /nonrt_state_data -> /fr5/hmi/joint_states 미러링 검증.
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
        _fr5_name(JOINT_STATES_TOPIC),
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


# =============================================================================
# [2. 배치·시스템 상태 미러링 테스트] perception/task 병합, 1 Hz 발행, system/status 캐싱
# =============================================================================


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
    # 목적: perception(blocks/pallets/stamp)과 task(mission_id/placed_*)가
    # 서로의 소유 필드를 덮어쓰지 않고 병합되는지 확인.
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
    # 목적: 동일 입력 반복 시 즉시 재발행을 억제하고 병합 필드 변경 시에만 즉시 발행함을 검증.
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
                step=TaskStatus.STEP_VERIFY,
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
    # 목적: NaN/Inf 좌표, placed 배열 길이 불일치, 사후 외부 수정으로부터 캐시를 보호.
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
    # 목적: system_status 내부 캐싱 및 방어적 복사, 별도 중계 토픽 미생성 확인.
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
    # 목적: 실제 DDS 상에서 Unity VOLATILE 구독자 수신 및 SystemStatus 캐시 갱신 검증.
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
        _fr5_name(PERCEPTION_SCENE_TOPIC),
        10,
    )
    task_pub = peer_node.create_publisher(
        TaskStatus,
        _fr5_name(TASK_STATUS_TOPIC),
        LATCHED_QOS,
    )
    system_pub = peer_node.create_publisher(
        SystemStatus,
        _fr5_name(SYSTEM_STATUS_TOPIC),
        LATCHED_QOS,
    )
    peer_node.create_subscription(
        SceneState,
        _fr5_name(HMI_SCENE_TOPIC),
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
    # 목적: 입력 변화가 없어도 기본 1.0 s 주기 타이머가 /fr5/hmi/scene을 계속 재발행하는지 확인.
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
        _fr5_name(PERCEPTION_SCENE_TOPIC),
        10,
    )
    peer_node.create_subscription(
        SceneState,
        _fr5_name(HMI_SCENE_TOPIC),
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
    # 목적: 초기 발행이 끝난 뒤 뒤늦게 붙은 구독자가 추가 입력이나 주기 타이머 없이도
    # DDS TRANSIENT_LOCAL(depth=1) 래치로 직전 SceneState를 즉시 받는지 검증한다.
    # 주기 타이머가 시험 중 끼어들지 않도록 scene_publish_period_s=60.0으로 설정한다.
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
        _fr5_name(PERCEPTION_SCENE_TOPIC),
        10,
    )
    task_pub = peer_node.create_publisher(
        TaskStatus,
        _fr5_name(TASK_STATUS_TOPIC),
        LATCHED_QOS,
    )
    peer_node.create_subscription(
        SceneState,
        _fr5_name(HMI_SCENE_TOPIC),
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

        # 초기 발행 이후 별도 실행기에서 늦게 구독 노드를 올려 실제 DDS 래치 재전송을 검증한다.
        late_received: list[SceneState] = []
        late_event = threading.Event()
        late_node = Node('test_hmi_late_subscriber')

        def _on_late(msg: SceneState) -> None:
            late_received.append(msg)
            late_event.set()

        late_node.create_subscription(
            SceneState,
            _fr5_name(HMI_SCENE_TOPIC),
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


# =============================================================================
# [3. Unity 명령 중계 테스트] /fr5/hmi/place, /fr5/hmi/command(START·STOP·HOME·RESET) 동기 중계
# =============================================================================


def _wait_ready(*clients, timeout_s: float = 3.0) -> None:
    """Poll until every ROS 2 service client discovers its server."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if all(client.service_is_ready() for client in clients):
            return
        time.sleep(0.02)
    for client in clients:
        assert client.service_is_ready()


def _wait_future(future, timeout_s: float = 3.0) -> bool:
    """Poll a ROS 2 service future until done or timeout expires."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and not future.done():
        time.sleep(0.01)
    return future.done()


@contextlib.contextmanager
def _spinning(executor, on_shutdown=None):
    """Spin an executor on a daemon thread and shut it down cleanly on exit."""
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield
    finally:
        if on_shutdown is not None:
            on_shutdown()
        executor.shutdown(timeout_sec=1.0)
        thread.join(timeout=2.5)


@pytest.mark.parametrize('bad_timeout', [0.0, -1.0, math.nan, math.inf])
def test_service_timeout_validation_rejects_invalid_values(bad_timeout):
    """Verify HmiBridgeNode rejects non-finite or non-positive service_timeout_s."""
    # 목적: 잘못된 타임아웃 설정(0/음수/NaN/Inf)을 노드 초기화 시점에 차단.
    with pytest.raises(ValueError):
        HmiBridgeNode(service_timeout_s=bad_timeout)


def test_t1_unity_place_relays_upstream_accept_and_reject():
    """Verify /fr5/hmi/place relays accepted and rejected /fr5/system/place replies."""
    # T1 목적: 가짜 system/place의 수락·거부 응답이 그대로 중계됨을 검증.
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=0.5)
    peer_node = Node('test_t1_place_peer')
    captured_requests: list[tuple[str, int]] = []
    next_reply = {'accepted': True, 'message': 'OK'}

    def _on_system_place(req, res):
        captured_requests.append((str(req.color), int(req.marker_id)))
        res.accepted = next_reply['accepted']
        res.message = next_reply['message']
        return res

    peer_node.create_service(PlaceRequest, _fr5_name(SYSTEM_PLACE_SERVICE), _on_system_place)
    hmi_place_client = peer_node.create_client(PlaceRequest, _fr5_name(HMI_PLACE_SERVICE))

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    peer_executor = SingleThreadedExecutor()
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(peer_executor),
        ):
            _wait_ready(hmi_place_client, hmi_node._system_place_client)

            future_ok = hmi_place_client.call_async(
                PlaceRequest.Request(color='RED', marker_id=3)
            )
            assert _wait_future(future_ok)
            res_ok = future_ok.result()
            assert res_ok.accepted is True
            assert res_ok.message == 'OK'

            next_reply['accepted'] = False
            next_reply['message'] = 'BUSY'

            future_rej = hmi_place_client.call_async(
                PlaceRequest.Request(color='BLUE', marker_id=1)
            )
            assert _wait_future(future_rej)
            res_rej = future_rej.result()
            assert res_rej.accepted is False
            assert res_rej.message == 'BUSY'
            assert captured_requests == [('RED', 3), ('BLUE', 1)]
    finally:
        peer_node.destroy_node()
        hmi_node.destroy_node()


def test_t2_unity_command_stop_normalizes_param_and_relays_response():
    """Verify /fr5/hmi/command(STOP) clears param and relays upstream replies."""
    # T2 목적: Unity STOP 중계 시 param='' 정규화 및 상위 수락·거부 응답 전달을 검증.
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=0.5)
    peer_node = Node('test_t2_command_peer')
    captured_requests: list[tuple[int, str]] = []
    next_reply = {'accepted': True, 'message': 'STOPPED'}

    def _on_system_command(req, res):
        captured_requests.append((int(req.cmd), str(req.param)))
        res.accepted = next_reply['accepted']
        res.message = next_reply['message']
        return res

    peer_node.create_service(
        SystemCommand,
        _fr5_name(SYSTEM_COMMAND_SERVICE),
        _on_system_command,
    )
    hmi_command_client = peer_node.create_client(SystemCommand, _fr5_name(HMI_COMMAND_SERVICE))

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    peer_executor = SingleThreadedExecutor()
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(peer_executor),
        ):
            _wait_ready(hmi_command_client, hmi_node._system_command_client)

            fut_ok = hmi_command_client.call_async(
                SystemCommand.Request(cmd=SystemCommand.Request.STOP, param='ignored')
            )
            assert _wait_future(fut_ok)
            res_ok = fut_ok.result()
            assert res_ok.accepted is True
            assert res_ok.message == 'STOPPED'

            next_reply['accepted'] = False
            next_reply['message'] = 'ALREADY_STOPPED'

            fut_rej = hmi_command_client.call_async(
                SystemCommand.Request(cmd=SystemCommand.Request.STOP, param='{"force": true}')
            )
            assert _wait_future(fut_rej)
            res_rej = fut_rej.result()
            assert res_rej.accepted is False
            assert res_rej.message == 'ALREADY_STOPPED'
            assert captured_requests == [
                (SystemCommand.Request.STOP, ''),
                (SystemCommand.Request.STOP, ''),
            ]
    finally:
        peer_node.destroy_node()
        hmi_node.destroy_node()


@pytest.mark.parametrize(
    'cmd',
    [
        SystemCommand.Request.START,
        SystemCommand.Request.HOME,
        SystemCommand.Request.RESET,
    ],
)
def test_t2b_unity_command_relays_start_home_reset_with_cleared_param(cmd):
    """START·HOME·RESET 명령을 param=''으로 정규화해 중계하고 응답을 그대로 반환하는지 검증한다."""
    # T2b 목적: 허용 집합(START·HOME·RESET) 명령이 받은 cmd 그대로 상위에 전달되고
    # param='' 정규화 및 state_manager의 수락·거부 응답 중계가 동작함을 검증한다.
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=0.5)
    peer_node = Node(f'test_t2b_command_peer_{cmd}')
    captured_requests: list[tuple[int, str]] = []
    next_reply = {'accepted': True, 'message': 'ACCEPTED'}

    def _on_system_command(req, res):
        captured_requests.append((int(req.cmd), str(req.param)))
        res.accepted = next_reply['accepted']
        res.message = next_reply['message']
        return res

    peer_node.create_service(
        SystemCommand,
        _fr5_name(SYSTEM_COMMAND_SERVICE),
        _on_system_command,
    )
    hmi_command_client = peer_node.create_client(SystemCommand, _fr5_name(HMI_COMMAND_SERVICE))

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    peer_executor = SingleThreadedExecutor()
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(peer_executor),
        ):
            _wait_ready(hmi_command_client, hmi_node._system_command_client)

            fut_ok = hmi_command_client.call_async(
                SystemCommand.Request(cmd=cmd, param='ignored')
            )
            assert _wait_future(fut_ok)
            res_ok = fut_ok.result()
            assert res_ok.accepted is True
            assert res_ok.message == 'ACCEPTED'

            next_reply['accepted'] = False
            next_reply['message'] = 'INVALID_STATE'

            fut_rej = hmi_command_client.call_async(
                SystemCommand.Request(cmd=cmd, param='{"x": 1}')
            )
            assert _wait_future(fut_rej)
            res_rej = fut_rej.result()
            assert res_rej.accepted is False
            assert res_rej.message == 'INVALID_STATE'
            assert captured_requests == [(cmd, ''), (cmd, '')]
    finally:
        peer_node.destroy_node()
        hmi_node.destroy_node()


def test_t3_unity_command_rejects_unsupported_without_calling_upstream():
    """MANUAL과 미정의 명령이 상위 호출 없이 UNSUPPORTED_COMMAND로 거부되는지 검증한다."""
    # T3 목적: 미구현인 MANUAL(7)과 정의 밖 cmd 값이 상위 system/command 호출 없이
    # UNSUPPORTED_COMMAND로 거부됨을 검증한다.
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=0.5)
    peer_node = Node('test_t3_reject_peer')
    upstream_calls: list[tuple[int, str]] = []

    def _on_system_command(req, res):
        upstream_calls.append((int(req.cmd), str(req.param)))
        res.accepted = True
        res.message = 'SHOULD_NOT_BE_CALLED'
        return res

    peer_node.create_service(
        SystemCommand,
        _fr5_name(SYSTEM_COMMAND_SERVICE),
        _on_system_command,
    )
    hmi_command_client = peer_node.create_client(SystemCommand, _fr5_name(HMI_COMMAND_SERVICE))

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    peer_executor = SingleThreadedExecutor()
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(peer_executor),
        ):
            _wait_ready(hmi_command_client, hmi_node._system_command_client)

            for unsupported_cmd in (
                SystemCommand.Request.MANUAL,
                99,
            ):
                future = hmi_command_client.call_async(
                    SystemCommand.Request(cmd=unsupported_cmd, param='{}')
                )
                assert _wait_future(future)
                res = future.result()
                assert res.accepted is False
                assert res.message == ERR_UNSUPPORTED_COMMAND

            assert upstream_calls == []
    finally:
        peer_node.destroy_node()
        hmi_node.destroy_node()


def test_t4_missing_upstream_service_returns_unavailable_immediately():
    """Verify missing upstream servers yield SERVICE_UNAVAILABLE without waiting."""
    # T4 목적: 상위 서비스 미기동 시 타임아웃 대기 없이 즉시 SERVICE_UNAVAILABLE 반환을 검증.
    timeout_s = 0.5
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=timeout_s)
    peer_node = Node('test_t4_unavailable_peer')

    hmi_place_client = peer_node.create_client(PlaceRequest, _fr5_name(HMI_PLACE_SERVICE))
    hmi_command_client = peer_node.create_client(SystemCommand, _fr5_name(HMI_COMMAND_SERVICE))

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    peer_executor = SingleThreadedExecutor()
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(peer_executor),
        ):
            _wait_ready(hmi_place_client, hmi_command_client)

            t_place = time.monotonic()
            place_fut = hmi_place_client.call_async(
                PlaceRequest.Request(color='RED', marker_id=1)
            )
            assert _wait_future(place_fut, timeout_s=1.0)
            place_elapsed = time.monotonic() - t_place
            place_res = place_fut.result()
            assert place_elapsed < timeout_s / 2
            assert place_res.accepted is False
            assert place_res.message == ERR_SERVICE_UNAVAILABLE

            t_cmd = time.monotonic()
            cmd_fut = hmi_command_client.call_async(
                SystemCommand.Request(cmd=SystemCommand.Request.STOP, param='')
            )
            assert _wait_future(cmd_fut, timeout_s=1.0)
            cmd_elapsed = time.monotonic() - t_cmd
            cmd_res = cmd_fut.result()
            assert cmd_elapsed < timeout_s / 2
            assert cmd_res.accepted is False
            assert cmd_res.message == ERR_SERVICE_UNAVAILABLE
    finally:
        peer_node.destroy_node()
        hmi_node.destroy_node()


def test_t5_slow_upstream_times_out_and_clears_pending_requests():
    """Verify slow upstream calls return TIMEOUT and remove client pending requests."""
    # T5 목적: 상위 응답 지연 시 TIMEOUT 반환 및 client._pending_requests 누수 없음을 검증.
    timeout_s = 0.5
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=timeout_s)
    mock_node = Node('test_t5_slow_upstream')
    peer_node = Node('test_t5_timeout_peer')

    mock_place_group = MutuallyExclusiveCallbackGroup()
    mock_cmd_group = MutuallyExclusiveCallbackGroup()

    def _slow_place(req, res):
        time.sleep(0.9)
        res.accepted = True
        res.message = 'LATE_PLACE'
        return res

    def _slow_command(req, res):
        time.sleep(0.9)
        res.accepted = True
        res.message = 'LATE_STOP'
        return res

    mock_node.create_service(
        PlaceRequest,
        _fr5_name(SYSTEM_PLACE_SERVICE),
        _slow_place,
        callback_group=mock_place_group,
    )
    mock_node.create_service(
        SystemCommand,
        _fr5_name(SYSTEM_COMMAND_SERVICE),
        _slow_command,
        callback_group=mock_cmd_group,
    )
    hmi_place_client = peer_node.create_client(PlaceRequest, _fr5_name(HMI_PLACE_SERVICE))
    hmi_command_client = peer_node.create_client(SystemCommand, _fr5_name(HMI_COMMAND_SERVICE))

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    mock_executor = MultiThreadedExecutor(num_threads=2)
    mock_executor.add_node(mock_node)
    peer_executor = SingleThreadedExecutor()
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(mock_executor),
            _spinning(peer_executor),
        ):
            _wait_ready(
                hmi_place_client,
                hmi_command_client,
                hmi_node._system_place_client,
                hmi_node._system_command_client,
            )

            place_fut = hmi_place_client.call_async(
                PlaceRequest.Request(color='RED', marker_id=2)
            )
            assert _wait_future(place_fut, timeout_s=2.0)
            place_res = place_fut.result()
            assert place_res.accepted is False
            assert place_res.message == ERR_SERVICE_TIMEOUT
            assert len(hmi_node._system_place_client._pending_requests) == 0

            cmd_fut = hmi_command_client.call_async(
                SystemCommand.Request(cmd=SystemCommand.Request.STOP, param='')
            )
            assert _wait_future(cmd_fut, timeout_s=2.0)
            cmd_res = cmd_fut.result()
            assert cmd_res.accepted is False
            assert cmd_res.message == ERR_SERVICE_TIMEOUT
            assert len(hmi_node._system_command_client._pending_requests) == 0
    finally:
        peer_node.destroy_node()
        mock_node.destroy_node()
        hmi_node.destroy_node()


def test_t6_stop_and_joint_mirroring_proceed_while_place_is_blocked():
    """Verify STOP relay and joint mirroring proceed promptly while Place is waiting."""
    # T6 목적: Place가 상위 응답 대기로 Event.wait 중인 동안에도
    # 별도 콜백 그룹의 STOP 중계와 관절 미러링이 Place 타임아웃보다 먼저 완료됨을 검증.
    timeout_s = 0.8
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=timeout_s)
    mock_place_node = Node('test_t6_slow_place')
    peer_node = Node('test_t6_peer')

    place_entered = threading.Event()
    stop_requests: list[tuple[int, str]] = []
    joint_received: list[JointState] = []
    joint_event = threading.Event()

    def _slow_system_place(req, res):
        place_entered.set()
        time.sleep(1.2)
        res.accepted = True
        res.message = 'TOO_LATE'
        return res

    def _fast_system_command(req, res):
        stop_requests.append((int(req.cmd), str(req.param)))
        res.accepted = True
        res.message = 'STOPPED'
        return res

    def _on_joint_state(msg: JointState) -> None:
        joint_received.append(msg)
        joint_event.set()

    mock_place_node.create_service(
        PlaceRequest,
        _fr5_name(SYSTEM_PLACE_SERVICE),
        _slow_system_place,
    )
    peer_node.create_service(
        SystemCommand,
        _fr5_name(SYSTEM_COMMAND_SERVICE),
        _fast_system_command,
    )
    hmi_place_client = peer_node.create_client(PlaceRequest, _fr5_name(HMI_PLACE_SERVICE))
    hmi_command_client = peer_node.create_client(SystemCommand, _fr5_name(HMI_COMMAND_SERVICE))
    state_pub = peer_node.create_publisher(RobotNonrtState, ROBOT_STATE_TOPIC, 10)
    peer_node.create_subscription(
        JointState,
        _fr5_name(JOINT_STATES_TOPIC),
        _on_joint_state,
        10,
    )

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    mock_place_executor = SingleThreadedExecutor()
    mock_place_executor.add_node(mock_place_node)
    peer_executor = MultiThreadedExecutor(num_threads=2)
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(mock_place_executor),
            _spinning(peer_executor),
        ):
            _wait_ready(
                hmi_place_client,
                hmi_command_client,
                hmi_node._system_place_client,
                hmi_node._system_command_client,
            )
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and (
                state_pub.get_subscription_count() < 1
                or hmi_node._joint_pub.get_subscription_count() < 1
            ):
                time.sleep(0.02)
            assert state_pub.get_subscription_count() >= 1
            assert hmi_node._joint_pub.get_subscription_count() >= 1

            place_future = hmi_place_client.call_async(
                PlaceRequest.Request(color='GREEN', marker_id=2)
            )
            assert place_entered.wait(timeout=2.0)

            t_stop = time.monotonic()
            stop_future = hmi_command_client.call_async(
                SystemCommand.Request(cmd=SystemCommand.Request.STOP, param='ignored')
            )
            assert _wait_future(stop_future, timeout_s=timeout_s / 2)
            stop_elapsed = time.monotonic() - t_stop
            stop_res = stop_future.result()
            assert stop_elapsed < timeout_s / 2
            assert stop_res.accepted is True
            assert stop_res.message == 'STOPPED'
            assert stop_requests == [(SystemCommand.Request.STOP, '')]
            assert not place_future.done()

            sample_deg = (10.0, -20.0, 30.0, -40.0, 50.0, -60.0)
            state_pub.publish(_make_nonrt_state(sample_deg))
            assert joint_event.wait(timeout=timeout_s / 2)
            assert list(joint_received[-1].position) == pytest.approx(
                [math.radians(val) for val in sample_deg]
            )

            assert _wait_future(place_future, timeout_s=2.0)
            place_res = place_future.result()
            assert place_res.accepted is False
            assert place_res.message == ERR_SERVICE_TIMEOUT
            assert len(hmi_node._system_place_client._pending_requests) == 0
    finally:
        peer_node.destroy_node()
        mock_place_node.destroy_node()
        hmi_node.destroy_node()


def test_t7_request_shutdown_unblocks_waiting_place_immediately():
    """Verify request_shutdown() wakes a waiting Place call with SERVICE_CALL_FAILED."""
    # T7 목적: Place 대기 중 request_shutdown() 호출 시 타임아웃 전에 즉시 해제되고
    # SERVICE_CALL_FAILED를 반환하며 pending request가 남지 않음을 검증.
    timeout_s = 1.0
    hmi_node = HmiBridgeNode(scene_publish_period_s=60.0, service_timeout_s=timeout_s)
    mock_node = Node('test_t7_slow_place')
    peer_node = Node('test_t7_peer')
    place_entered = threading.Event()

    def _slow_system_place(req, res):
        place_entered.set()
        time.sleep(1.4)
        res.accepted = True
        res.message = 'TOO_LATE'
        return res

    mock_node.create_service(
        PlaceRequest,
        _fr5_name(SYSTEM_PLACE_SERVICE),
        _slow_system_place,
    )
    hmi_place_client = peer_node.create_client(PlaceRequest, _fr5_name(HMI_PLACE_SERVICE))

    hmi_executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    hmi_executor.add_node(hmi_node)
    mock_executor = SingleThreadedExecutor()
    mock_executor.add_node(mock_node)
    peer_executor = SingleThreadedExecutor()
    peer_executor.add_node(peer_node)

    try:
        with (
            _spinning(hmi_executor, on_shutdown=hmi_node.request_shutdown),
            _spinning(mock_executor),
            _spinning(peer_executor),
        ):
            _wait_ready(hmi_place_client, hmi_node._system_place_client)

            place_future = hmi_place_client.call_async(
                PlaceRequest.Request(color='RED', marker_id=4)
            )
            assert place_entered.wait(timeout=2.0)
            time.sleep(0.05)

            t_shutdown = time.monotonic()
            hmi_node.request_shutdown()
            assert _wait_future(place_future, timeout_s=timeout_s / 2)
            unblock_elapsed = time.monotonic() - t_shutdown
            place_res = place_future.result()

            assert unblock_elapsed < timeout_s / 2
            assert place_res.accepted is False
            assert place_res.message == ERR_SERVICE_FAILED
            assert len(hmi_node._system_place_client._pending_requests) == 0
    finally:
        peer_node.destroy_node()
        mock_node.destroy_node()
        hmi_node.destroy_node()


# =============================================================================
# [4. 전역 네임스페이스(/fr5) 해석 테스트] 기본 /fr5, 오버라이드, __ns 리매핑 검증
# =============================================================================


def _wait_node_services(
    node: Node,
    expected_names: set[str],
    timeout_s: float = 2.0,
) -> dict[str, list[str]]:
    """Poll ROS graph discovery until all expected services appear on node."""
    # 노드 생성 직후 DDS 그래프에 서비스 엔드포인트가 등록될 때까지 폴링한다.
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
    """Poll ROS graph discovery until all expected service clients appear on node."""
    # 상위 시스템 서비스 클라이언트(/fr5/system/*) 역시 네임스페이스 하위로 해석되는지 확인한다.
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


def test_default_namespace_resolves_internal_interfaces_under_fr5_and_keeps_driver_topic_global():
    """Verify default namespace /fr5 prefixes internal topics/services but not driver topic."""
    # 목적: 기본 실행 시 내부 토픽·서비스·클라이언트는 전부 /fr5 아래에 묶이고
    # 외부 드라이버 토픽(/nonrt_state_data)만 루트에 유지됨을 검증한다.
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    try:
        assert node.get_namespace() == '/fr5'
        assert node.get_fully_qualified_name() == '/fr5/hmi_bridge_node'
        assert node._joint_pub.topic_name == '/fr5/hmi/joint_states'
        assert node._scene_pub.topic_name == '/fr5/hmi/scene'
        assert node._robot_state_sub.topic_name == '/nonrt_state_data'
        assert node._perception_scene_sub.topic_name == '/fr5/perception/scene'
        assert node._task_status_sub.topic_name == '/fr5/task/status'
        assert node._system_status_sub.topic_name == '/fr5/system/status'

        services = _wait_node_services(
            node,
            {'/fr5/hmi/place', '/fr5/hmi/command'},
        )
        assert '/fr5/hmi/place' in services
        assert '/fr5/hmi/command' in services

        clients = _wait_node_clients(
            node,
            {'/fr5/system/place', '/fr5/system/command'},
        )
        assert '/fr5/system/place' in clients
        assert '/fr5/system/command' in clients
    finally:
        node.destroy_node()


def test_custom_namespace_override_and_ros_args_remap_preserve_external_driver_topic():
    """Verify namespace override and __ns remap move internal names without duplicating /fr5."""
    # 목적: 커스텀 네임스페이스(/fr5_alt) 오버라이드와 __ns:=/fr5 리매핑 시에도
    # /fr5/fr5 중첩 없이 내부 인터페이스만 이동하고 /nonrt_state_data는 전역 유지됨을 검증한다.
    node_custom = HmiBridgeNode(namespace='/fr5_alt', scene_publish_period_s=60.0)
    node_remap = None
    try:
        assert node_custom.get_namespace() == '/fr5_alt'
        assert node_custom._joint_pub.topic_name == '/fr5_alt/hmi/joint_states'
        assert node_custom._scene_pub.topic_name == '/fr5_alt/hmi/scene'
        assert node_custom._perception_scene_sub.topic_name == '/fr5_alt/perception/scene'
        assert node_custom._task_status_sub.topic_name == '/fr5_alt/task/status'
        assert node_custom._system_status_sub.topic_name == '/fr5_alt/system/status'
        assert node_custom._robot_state_sub.topic_name == '/nonrt_state_data'

        services = _wait_node_services(
            node_custom,
            {'/fr5_alt/hmi/place', '/fr5_alt/hmi/command'},
        )
        assert '/fr5_alt/hmi/place' in services
        assert '/fr5_alt/hmi/command' in services

        clients = _wait_node_clients(
            node_custom,
            {'/fr5_alt/system/place', '/fr5_alt/system/command'},
        )
        assert '/fr5_alt/system/place' in clients
        assert '/fr5_alt/system/command' in clients

        node_remap = HmiBridgeNode(
            cli_args=['--ros-args', '-r', '__ns:=/fr5'],
            scene_publish_period_s=60.0,
        )
        assert node_remap.get_namespace() == '/fr5'
        assert node_remap._joint_pub.topic_name == '/fr5/hmi/joint_states'
        assert node_remap._robot_state_sub.topic_name == '/nonrt_state_data'
    finally:
        if node_remap is not None:
            node_remap.destroy_node()
        node_custom.destroy_node()


# =============================================================================
# [5. DT 상태 미러링 확장 테스트] robot_state·20 Hz 제한·task_status·target 중계
# =============================================================================


def test_robot_state_mirrors_nonrt_fields():
    """유효한 RobotNonrtState의 TCP·토크·상태·에러·그리퍼 원시 필드가 robot_state로 복사된다."""
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    published: list[RobotState] = []
    node._robot_state_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        nrt = _make_nonrt_state(emg=1, robot_mode=1, main_error_code=42)
        nrt.cart_x_cur_pos = 110.5
        nrt.cart_y_cur_pos = -220.25
        nrt.cart_z_cur_pos = 330.0
        nrt.cart_a_cur_pos = 179.0
        nrt.cart_b_cur_pos = -1.5
        nrt.cart_c_cur_pos = 45.25
        nrt.j1_cur_tor = 1.1
        nrt.j2_cur_tor = 2.2
        nrt.j3_cur_tor = 3.3
        nrt.j4_cur_tor = -4.4
        nrt.j5_cur_tor = -5.5
        nrt.j6_cur_tor = 6.6
        nrt.robot_motion_done = 1
        nrt.tool_num = 2
        nrt.sub_error_code = 7
        nrt.grip_motion_done = 2
        nrt.grippererro = 1
        nrt.gripperfaultnum = 9

        node.on_robot_state(nrt)

        assert len(published) == 1
        out = published[0]
        assert out.tcp_x == pytest.approx(110.5)
        assert out.tcp_y == pytest.approx(-220.25)
        assert out.tcp_z == pytest.approx(330.0)
        assert out.tcp_rx == pytest.approx(179.0)
        assert out.tcp_ry == pytest.approx(-1.5)
        assert out.tcp_rz == pytest.approx(45.25)
        assert list(out.joint_torque) == pytest.approx([1.1, 2.2, 3.3, -4.4, -5.5, 6.6])
        assert out.robot_mode == 1
        assert out.estop is True
        assert out.motion_done is True
        assert out.tool_num == 2
        assert out.main_error_code == 42
        assert out.sub_error_code == 7
        assert out.grip_motion_done == 2
        assert out.gripper_error == 1
        assert out.gripper_fault_num == 9
    finally:
        node.destroy_node()


def test_robot_state_uses_cached_gripper_state_and_unknown_default(monkeypatch):
    """그리퍼 상태 수신 전 기본값은 GRIP_UNKNOWN이고 수신 후 캐시 값이 반영된다."""
    clock = {'t': 10.0}
    monkeypatch.setattr(hmi_bridge_mod.time, 'monotonic', lambda: clock['t'])
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    published: list[RobotState] = []
    node._robot_state_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(published.append)},
    )()
    try:
        node.on_robot_state(_make_nonrt_state())
        assert len(published) == 1
        assert published[0].grip_state == GripperState.GRIP_UNKNOWN
        assert published[0].grip_last_cmd == GripperState.CMD_NONE
        assert published[0].grip_pos == pytest.approx(0.0)

        node.on_gripper_state(
            GripperState(
                grip_state=GripperState.GRIP_HOLDING,
                last_cmd=GripperState.CMD_CLOSE,
                pos=35.0,
                result_code=0,
            )
        )
        clock['t'] += MIRROR_PERIOD_S + 0.001
        node.on_robot_state(_make_nonrt_state())

        assert len(published) == 2
        assert published[1].grip_state == GripperState.GRIP_HOLDING
        assert published[1].grip_last_cmd == GripperState.CMD_CLOSE
        assert published[1].grip_pos == pytest.approx(35.0)
    finally:
        node.destroy_node()


def test_on_robot_state_throttles_joint_and_robot_state_at_20hz(monkeypatch):
    """MIRROR_PERIOD_S 이내 연속 샘플은 억제되고 주기 경과 후 다시 함께 발행된다."""
    clock = {'t': 100.0}
    monkeypatch.setattr(hmi_bridge_mod.time, 'monotonic', lambda: clock['t'])
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    joint_pub: list[JointState] = []
    robot_pub: list[RobotState] = []
    node._joint_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(joint_pub.append)},
    )()
    node._robot_state_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(robot_pub.append)},
    )()
    try:
        node.on_robot_state(_make_nonrt_state())
        clock['t'] += MIRROR_PERIOD_S * 0.5
        node.on_robot_state(_make_nonrt_state())
        assert len(joint_pub) == 1
        assert len(robot_pub) == 1

        clock['t'] += MIRROR_PERIOD_S * 0.6
        node.on_robot_state(_make_nonrt_state())
        assert len(joint_pub) == 2
        assert len(robot_pub) == 2
    finally:
        node.destroy_node()


def test_on_robot_state_suppresses_robot_state_on_reconnect_flag():
    """연결 끊김 프레임(reconnect_flag != 0)은 robot_state도 발행하지 않는다."""
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    joint_pub: list[JointState] = []
    robot_pub: list[RobotState] = []
    node._joint_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(joint_pub.append)},
    )()
    node._robot_state_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(robot_pub.append)},
    )()
    try:
        node.on_robot_state(_make_nonrt_state(reconnect_flag=1))
        assert joint_pub == []
        assert robot_pub == []
    finally:
        node.destroy_node()


def test_task_status_and_task_target_relay_to_hmi_topics():
    """유효한 task/status와 task/target이 hmi/task_status·hmi/target으로 중계된다."""
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    relayed_status: list[TaskStatus] = []
    relayed_target: list[TaskTarget] = []
    node._task_status_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(relayed_status.append)},
    )()
    node._target_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(relayed_target.append)},
    )()
    try:
        status_msg = _make_task_status(
            mission_id=7,
            step=TaskStatus.STEP_APPROACH,
            event=TaskStatus.EV_PROGRESS,
            placed_colors=['RED'],
            placed_marker_ids=[3],
        )
        node.on_task_status(status_msg)
        # placed 배열 길이가 불일치하는 잘못된 샘플은 중계하지 않는다.
        node.on_task_status(
            _make_task_status(
                mission_id=8,
                placed_colors=['RED', 'BLUE'],
                placed_marker_ids=[1],
            )
        )
        assert relayed_status == [status_msg]

        target_msg = TaskTarget(
            mission_id=7,
            step=TaskStatus.STEP_APPROACH,
            mode=TaskTarget.MODE_J,
            x=150.0,
            y=-200.0,
            z=120.0,
            rz=30.0,
            active=True,
            stamp=Time(sec=10, nanosec=20),
        )
        node.on_task_target(target_msg)
        assert relayed_target == [target_msg]
        assert node._robot_state_pub.topic_name == _fr5_name(HMI_ROBOT_STATE_TOPIC)
        assert node._gripper_state_sub.topic_name == _fr5_name('control/gripper_state')
        assert node._task_target_sub.topic_name == _fr5_name(TASK_TARGET_TOPIC)
        assert HMI_TASK_STATUS_TOPIC == 'hmi/task_status'
        assert HMI_TARGET_TOPIC == 'hmi/target'
    finally:
        node.destroy_node()


def test_invalid_robot_state_fields_still_publish_joint_states_and_recover(monkeypatch):
    """관절이 정상이면 TCP NaN 시 joint_states만 발행되고, 정상 복구 후 둘 다 발행된다."""
    clock = {'t': 10.0}
    monkeypatch.setattr(hmi_bridge_mod.time, 'monotonic', lambda: clock['t'])
    node = HmiBridgeNode(scene_publish_period_s=60.0)
    joint_pub: list[JointState] = []
    robot_pub: list[RobotState] = []
    node._joint_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(joint_pub.append)},
    )()
    node._robot_state_pub = type(
        'SpyPub',
        (),
        {'publish': staticmethod(robot_pub.append)},
    )()
    try:
        bad_tcp_nrt = _make_nonrt_state()
        bad_tcp_nrt.cart_x_cur_pos = math.nan
        node.on_robot_state(bad_tcp_nrt)

        assert len(joint_pub) == 1
        assert len(robot_pub) == 0

        clock['t'] += MIRROR_PERIOD_S + 0.001
        node.on_robot_state(_make_nonrt_state())

        assert len(joint_pub) == 2
        assert len(robot_pub) == 1
    finally:
        node.destroy_node()
