"""ROS 2 HMI bridge node for FR5 digital twin synchronization."""

# [신규 2026-11-20] hmi_bridge: Unity와 로봇 시스템 사이의 중계 노드
# 스펙: §2(system/place 클라이언트), §3.1(관절 미러링), §3.2(배치 미러링),
#       §3.3(DT 상태 미러링), §5(PlaceRequest 중계)
# 담당: Unity 담당 (본인)
#
# 구현 범위 (기본 namespace='/fr5', 내부 통신은 상대 경로, 외부 /nonrt_state_data는 절대 경로):
#   - [완료/커밋 1] 1. 관절 미러링: /nonrt_state_data(deg) -> hmi/joint_states(rad)
#   - [완료/커밋 2] 2. 배치·상태 미러링: perception/scene + task/status
#                        -> hmi/scene, system/status 내부 캐싱
#   - [완료/커밋 3] 3. Unity 명령 중계: hmi/place(PlaceRequest) -> system/place,
#                        hmi/command(SystemCommand) -> system/command
#   - [완료/커밋 4] 4. 전역 네임스페이스(/fr5) 지정 및 내부 상대 경로 통일
#   - [리팩터 2026-11-21] 실행 모델: SingleThreaded+async
#                        -> MultiThreadedExecutor(4) + MutuallyExclusive 그룹 4개
#   - [완료/2026-11-24] 5. DT 상태 미러링 확장:
#                        /nonrt_state_data + control/gripper_state -> hmi/robot_state,
#                        hmi/joint_states·hmi/robot_state 20 Hz 제한(MIRROR_PERIOD_S),
#                        task/status -> hmi/task_status, task/target -> hmi/target 중계

import math
import threading
import time
from typing import Any, Optional

from builtin_interfaces.msg import Time
from fairino_msgs.msg import RobotNonrtState
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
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

# 전역 기본 네임스페이스: 내부 인터페이스에만 적용되고 /nonrt_state_data에는 붙지 않는다.
DEFAULT_NAMESPACE = '/fr5'
# 외부 Fairino 드라이버 토픽은 전역 루트에 고정 발행되므로 절대 경로를 유지한다.
ROBOT_STATE_TOPIC = '/nonrt_state_data'

# 내부 토픽(상대 경로): 실행 시 노드 네임스페이스 아래 /fr5/... 로 자동 해석된다.
JOINT_STATES_TOPIC = 'hmi/joint_states'
HMI_ROBOT_STATE_TOPIC = 'hmi/robot_state'  # 로봇 원시 상태 + 그리퍼 캐시 미러링
HMI_TASK_STATUS_TOPIC = 'hmi/task_status'  # task/status 중계
HMI_TARGET_TOPIC = 'hmi/target'            # task/target 중계
PERCEPTION_SCENE_TOPIC = 'perception/scene'
TASK_STATUS_TOPIC = 'task/status'
TASK_TARGET_TOPIC = 'task/target'
GRIPPER_STATE_TOPIC = 'control/gripper_state'
SYSTEM_STATUS_TOPIC = 'system/status'
HMI_SCENE_TOPIC = 'hmi/scene'
SCENE_PUBLISH_PERIOD_S = 1.0
# joint_states·robot_state 공통 발행 주기 하한(20 Hz)
MIRROR_PERIOD_S = 0.05

# 내부 서비스(상대 경로): Unity <-> system_manager 명령 중계 경로.
HMI_PLACE_SERVICE = 'hmi/place'
HMI_COMMAND_SERVICE = 'hmi/command'
SYSTEM_PLACE_SERVICE = 'system/place'
SYSTEM_COMMAND_SERVICE = 'system/command'
SERVICE_TIMEOUT_S = 3.0
EXECUTOR_NUM_THREADS = 4  # 콜백 그룹 4개와 맞춤. 그룹을 추가하면 함께 늘릴 것

# 서비스 중계 실패 시 Unity에 반환하는 표준 오류 사유 문자열.
ERR_SERVICE_UNAVAILABLE = 'SERVICE_UNAVAILABLE'
ERR_SERVICE_TIMEOUT = 'TIMEOUT'
ERR_SERVICE_FAILED = 'SERVICE_CALL_FAILED'
ERR_UNSUPPORTED_COMMAND = 'UNSUPPORTED_COMMAND'

# Unity(/fr5/hmi/command)에서 상위로 중계를 허용하는 SystemCommand 집합.
# MANUAL은 state_manager·task_manager 모두 미구현이므로 제외하고 거부 유지한다.
UNITY_ALLOWED_COMMANDS: frozenset[int] = frozenset({
    SystemCommand.Request.START,
    SystemCommand.Request.STOP,
    SystemCommand.Request.HOME,
    SystemCommand.Request.RESET,
})

# 지연 합류 구독자(Unity/ROS-TCP-Endpoint 등)도 직전 상태를 즉시 받도록 래치 QoS 적용.
LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
# perception 발행자가 VOLATILE/TRANSIENT_LOCAL 어느 쪽이든 모두 호환되도록 VOLATILE 구독.
PERCEPTION_SCENE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
# ROS-TCP-Endpoint 기본 구독 QoS(reliable, volatile)와 맞추고 최신 1개만 유지한다.
ROBOT_STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# fairino5_v6.urdf 회전 관절 이름 및 순서 (그리퍼 관절 없음)
JOINT_NAMES: tuple[str, ...] = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')
_JOINT_POS_ATTRS: tuple[str, ...] = (
    'j1_cur_pos',
    'j2_cur_pos',
    'j3_cur_pos',
    'j4_cur_pos',
    'j5_cur_pos',
    'j6_cur_pos',
)
# RobotNonrtState TCP 위치/자세(mm, deg)와 관절 토크 필드 순서
_TCP_POS_ATTRS: tuple[str, ...] = (
    'cart_x_cur_pos',
    'cart_y_cur_pos',
    'cart_z_cur_pos',
    'cart_a_cur_pos',
    'cart_b_cur_pos',
    'cart_c_cur_pos',
)
_JOINT_TOR_ATTRS: tuple[str, ...] = (
    'j1_cur_tor',
    'j2_cur_tor',
    'j3_cur_tor',
    'j4_cur_tor',
    'j5_cur_tor',
    'j6_cur_tor',
)


def _copy_time(stamp: Time) -> Time:
    """Return a defensive copy of a builtin_interfaces/Time message."""
    # uint32 범위를 미리 검증해 잘못된 스탬프가 내부 캐시로 유입되는 것을 막는다.
    sec = int(stamp.sec)
    nanosec = int(stamp.nanosec)
    if nanosec < 0 or nanosec >= 4294967296:
        raise ValueError(f'Invalid Time.nanosec value: {nanosec}')
    return Time(sec=sec, nanosec=nanosec)


def _copy_block(block: DetectedObject3D) -> DetectedObject3D:
    """Return a validated defensive copy of a DetectedObject3D message."""
    # NaN/Inf가 포함되면 Unity 렌더 깨짐 및 NaN!=NaN 비교로 중복 재발행이 발생하므로 차단.
    x = float(block.x)
    y = float(block.y)
    z = float(block.z)
    theta = float(block.theta)
    confidence = float(block.confidence)
    if not all(math.isfinite(val) for val in (x, y, z, theta, confidence)):
        raise ValueError(
            'Non-finite field in DetectedObject3D: '
            f'({x!r}, {y!r}, {z!r}, {theta!r}, {confidence!r})'
        )
    return DetectedObject3D(
        color=str(block.color),
        x=x,
        y=y,
        z=z,
        theta=theta,
        confidence=confidence,
    )


def _copy_pallet(pallet: DetectedPallet) -> DetectedPallet:
    """Return a validated defensive copy of a DetectedPallet message."""
    # 방어적 복사 + 비유한 좌표 차단(송신 측 사후 변경 및 NaN 비교 오동작 방지).
    x = float(pallet.x)
    y = float(pallet.y)
    z = float(pallet.z)
    theta = float(pallet.theta)
    if not all(math.isfinite(val) for val in (x, y, z, theta)):
        raise ValueError(
            'Non-finite field in DetectedPallet: '
            f'({x!r}, {y!r}, {z!r}, {theta!r})'
        )
    return DetectedPallet(
        color=str(pallet.color),
        marker_id=int(pallet.marker_id),
        x=x,
        y=y,
        z=z,
        theta=theta,
    )


def _copy_system_status(msg: SystemStatus) -> SystemStatus:
    """Return a defensive copy of a SystemStatus message."""
    # 외부 호출자의 사후 수정이 내부 캐시를 오염시키지 않도록 새 메시지 인스턴스로 복사한다.
    return SystemStatus(
        state=int(msg.state),
        error_code=str(msg.error_code),
        last_event=str(msg.last_event),
        message=str(msg.message),
        mission_id=int(msg.mission_id),
        stamp=_copy_time(msg.stamp),
    )


class HmiBridgeNode(Node):
    """Bridge FR5 robot state and task interfaces for the Unity digital twin."""

    # [모듈 개요 및 동시성 모델]
    # 1. 로봇 상태 미러링: /nonrt_state_data + control/gripper_state
    #    -> hmi/joint_states(rad), hmi/robot_state (20 Hz 주기 제한)
    # 2. 씬 병합/발행: /fr5/perception/scene + /fr5/task/status -> /fr5/hmi/scene (변경 즉시 + 1 Hz)
    # 3. 작업/목표 중계: task/status -> hmi/task_status, task/target -> hmi/target (latched)
    # 4. 시스템 상태 캐싱: /fr5/system/status 내부 보관 (Unity는 직접 구독하므로 중계 생략)
    # 5. Unity 명령 중계: /fr5/hmi/place -> /fr5/system/place,
    #    /fr5/hmi/command(START·STOP·HOME·RESET) -> /fr5/system/command
    #    (MANUAL 등 미지원 명령은 거부, Unity STOP은 소프트 스탑이며 안전 정지는 물리 E-Stop이 담당)
    # - 실행기 모델: MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS) +
    #   MutuallyExclusiveCallbackGroup 4개 (control_node.py와 동일한 패턴):
    #   * _mirror_group: 구독 6개 + 1 Hz 씬 타이머 (직렬 실행 -> 씬/관절/그리퍼 캐시 락 불필요)
    #   * _place_group: hmi/place 서비스 (요청 직렬 처리, 연타 시 스레드 1개만 점유)
    #   * _stop_group: hmi/command 서비스 (Place 대기 중에도 별도 스레드에서 STOP 등 명령 처리)
    #   * _client_group: system/place, system/command 클라이언트 (응답 수신과 대기 분리)
    # - 서비스 콜백은 _mirror_group 상태를 읽거나 쓰지 않아 추가 락이 필요 없다.

    def __init__(
        self,
        *,
        scene_publish_period_s: float = SCENE_PUBLISH_PERIOD_S,
        service_timeout_s: float = SERVICE_TIMEOUT_S,
        **kwargs: Any,
    ) -> None:
        """Initialize HmiBridgeNode publishers, subscriptions, services, and clients."""
        period_s = float(scene_publish_period_s)
        if not math.isfinite(period_s) or period_s <= 0.0:
            raise ValueError(
                f'scene_publish_period_s must be finite and > 0, got {scene_publish_period_s!r}'
            )

        timeout_s = float(service_timeout_s)
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError(
                f'service_timeout_s must be finite and > 0, got {service_timeout_s!r}'
            )

        # 단독 실행(ros2 run)에서도 내부 토픽·서비스가 /fr5 아래에 묶이도록 기본 네임스페이스 지정.
        kwargs.setdefault('namespace', DEFAULT_NAMESPACE)
        super().__init__('hmi_bridge_node', **kwargs)
        self._link_lost_logged = False
        # RobotState 부가 필드 변환 실패 경고가 100 Hz로 반복 출력되지 않도록 상태 기억
        self._robot_state_invalid_logged = False
        self._last_mirror_mono: Optional[float] = None
        # 그리퍼 토픽 수신 전 기본값: GRIP_UNKNOWN, CMD_NONE, 0.0
        self._grip_state: int = int(GripperState.GRIP_UNKNOWN)
        self._grip_last_cmd: int = int(GripperState.CMD_NONE)
        self._grip_pos: float = 0.0
        self._mission_id = 0
        self._blocks: list[DetectedObject3D] = []
        self._pallets: list[DetectedPallet] = []
        self._placed_colors: list[str] = []
        self._placed_marker_ids: list[int] = []
        self._scene_stamp = Time()
        self._last_scene_fingerprint: Optional[tuple[Any, ...]] = None
        self._system_status: Optional[SystemStatus] = None
        self._service_timeout_s = timeout_s
        # 종료 시 Event.wait 대기 중인 중계 콜백을 즉시 깨우기 위한 상태와 락.
        self._shutting_down = False
        self._pending_lock = threading.Lock()
        self._pending_events: set[threading.Event] = set()

        self._mirror_group = MutuallyExclusiveCallbackGroup()
        self._place_group = MutuallyExclusiveCallbackGroup()
        self._stop_group = MutuallyExclusiveCallbackGroup()
        self._client_group = MutuallyExclusiveCallbackGroup()

        self._joint_pub = self.create_publisher(
            JointState,
            JOINT_STATES_TOPIC,
            10,
        )
        self._robot_state_pub = self.create_publisher(
            RobotState,
            HMI_ROBOT_STATE_TOPIC,
            ROBOT_STATE_QOS,
        )
        self._scene_pub = self.create_publisher(
            SceneState,
            HMI_SCENE_TOPIC,
            LATCHED_QOS,
        )
        self._task_status_pub = self.create_publisher(
            TaskStatus,
            HMI_TASK_STATUS_TOPIC,
            LATCHED_QOS,
        )
        self._target_pub = self.create_publisher(
            TaskTarget,
            HMI_TARGET_TOPIC,
            LATCHED_QOS,
        )

        self._robot_state_sub = self.create_subscription(
            RobotNonrtState,
            ROBOT_STATE_TOPIC,
            self.on_robot_state,
            10,
            callback_group=self._mirror_group,
        )
        self._gripper_state_sub = self.create_subscription(
            GripperState,
            GRIPPER_STATE_TOPIC,
            self.on_gripper_state,
            LATCHED_QOS,
            callback_group=self._mirror_group,
        )
        self._perception_scene_sub = self.create_subscription(
            SceneState,
            PERCEPTION_SCENE_TOPIC,
            self.on_perception_scene,
            PERCEPTION_SCENE_QOS,
            callback_group=self._mirror_group,
        )
        self._task_status_sub = self.create_subscription(
            TaskStatus,
            TASK_STATUS_TOPIC,
            self.on_task_status,
            LATCHED_QOS,
            callback_group=self._mirror_group,
        )
        self._task_target_sub = self.create_subscription(
            TaskTarget,
            TASK_TARGET_TOPIC,
            self.on_task_target,
            LATCHED_QOS,
            callback_group=self._mirror_group,
        )
        self._system_status_sub = self.create_subscription(
            SystemStatus,
            SYSTEM_STATUS_TOPIC,
            self.on_system_status,
            LATCHED_QOS,
            callback_group=self._mirror_group,
        )
        self._scene_timer = self.create_timer(
            period_s,
            self._on_scene_timer,
            callback_group=self._mirror_group,
        )

        self._system_place_client = self.create_client(
            PlaceRequest,
            SYSTEM_PLACE_SERVICE,
            callback_group=self._client_group,
        )
        self._system_command_client = self.create_client(
            SystemCommand,
            SYSTEM_COMMAND_SERVICE,
            callback_group=self._client_group,
        )
        self._hmi_place_srv = self.create_service(
            PlaceRequest,
            HMI_PLACE_SERVICE,
            self.on_unity_place,
            callback_group=self._place_group,
        )
        self._hmi_command_srv = self.create_service(
            SystemCommand,
            HMI_COMMAND_SERVICE,
            self.on_unity_command,
            callback_group=self._stop_group,
        )

    @property
    def system_status(self) -> Optional[SystemStatus]:
        """Return a defensive copy of the latest cached SystemStatus, if any."""
        if self._system_status is None:
            return None
        return _copy_system_status(self._system_status)

    def _resolved_name(self, name: str) -> str:
        """Return the fully qualified ROS name for logging."""
        if name.startswith('/'):
            return name
        ns = self.get_namespace().rstrip('/')
        return f'{ns}/{name}' if ns else f'/{name}'

    def request_shutdown(self) -> None:
        """Wake any blocked service relay waits prior to executor shutdown."""
        # 메인/종료 스레드와 실행기 스레드가 동시에 set을 순회·수정하지 않도록 스냅샷 후 깨움.
        with self._pending_lock:
            self._shutting_down = True
            events = list(self._pending_events)
        for ev in events:
            ev.set()

    def _call_service(
        self,
        client: Any,
        request: Any,
        *,
        service_name: str,
    ) -> tuple[Optional[Any], Optional[str]]:
        """Call an upstream service and wait up to the configured timeout."""
        # 상위 서비스 서버가 내려가 있으면 대기하지 않고 즉시 SERVICE_UNAVAILABLE을 반환한다.
        if not client.service_is_ready():
            self.get_logger().warning(f'Upstream service {service_name} is unavailable')
            return (None, ERR_SERVICE_UNAVAILABLE)

        try:
            future = client.call_async(request)
        except Exception as exc:
            self.get_logger().warning(f'Failed to invoke upstream service {service_name}: {exc}')
            return (None, ERR_SERVICE_FAILED)

        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if future.done():
            done.set()
        with self._pending_lock:
            if self._shutting_down:
                done.set()
            else:
                self._pending_events.add(done)
        try:
            done.wait(timeout=self._service_timeout_s)
        finally:
            with self._pending_lock:
                self._pending_events.discard(done)

        if not future.done():
            # 타임아웃 또는 종료 요청: 대기 중인 시퀀스 번호가 누수되지 않게 제거
            try:
                client.remove_pending_request(future)
            except Exception:
                pass
            if self._shutting_down:
                return (None, ERR_SERVICE_FAILED)
            self.get_logger().warning(
                f'Upstream service {service_name} timed out after '
                f'{self._service_timeout_s:.2f}s'
            )
            return (None, ERR_SERVICE_TIMEOUT)

        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().warning(f'Upstream service {service_name} raised error: {exc}')
            return (None, ERR_SERVICE_FAILED)
        if result is None:
            self.get_logger().warning(f'Upstream service {service_name} returned empty response')
            return (None, ERR_SERVICE_FAILED)
        return (result, None)

    def on_unity_place(
        self,
        request: PlaceRequest.Request,
        response: Optional[PlaceRequest.Response] = None,
    ) -> PlaceRequest.Response:
        """Relay Unity PlaceRequest to /fr5/system/place synchronously."""
        if response is None:
            response = PlaceRequest.Response()

        # 색상/마커 존재 여부와 로봇 상태 가드는 state_manager·task_manager가 판정하므로
        # 브리지 노드는 요청 필드를 그대로 전달하고 수락/거부 사유를 투명하게 중계한다.
        upstream_req = PlaceRequest.Request(
            color=str(request.color),
            marker_id=int(request.marker_id),
        )
        upstream_res, err = self._call_service(
            self._system_place_client,
            upstream_req,
            service_name=self._resolved_name(SYSTEM_PLACE_SERVICE),
        )
        if err is not None or upstream_res is None:
            response.accepted = False
            response.message = err or ERR_SERVICE_FAILED
            return response

        response.accepted = bool(upstream_res.accepted)
        response.message = str(upstream_res.message)
        return response

    def on_unity_command(
        self,
        request: SystemCommand.Request,
        response: Optional[SystemCommand.Response] = None,
    ) -> SystemCommand.Response:
        """Unity의 허용 SystemCommand(START·STOP·HOME·RESET)를 /fr5/system/command로 동기 중계한다."""
        if response is None:
            response = SystemCommand.Response()

        # 허용 집합(START·STOP·HOME·RESET)만 중계하고 MANUAL 등 미지원 명령은 거부한다.
        # 상태 전이·가드 판단은 state_manager가 담당하며 브리지는 응답만 그대로 중계한다.
        # Unity STOP은 소프트 스탑이며 안전 정지는 물리 E-Stop이 담당한다.
        cmd = int(request.cmd)
        if cmd not in UNITY_ALLOWED_COMMANDS:
            self.get_logger().warning(
                f'Rejecting unsupported Unity command cmd={cmd}; '
                'allowed commands are START, STOP, HOME, RESET'
            )
            response.accepted = False
            response.message = ERR_UNSUPPORTED_COMMAND
            return response

        # param은 MANUAL 전용 필드이므로 허용 명령 중계 시 빈 문자열로 정규화해 전달한다.
        upstream_req = SystemCommand.Request(
            cmd=cmd,
            param='',
        )
        upstream_res, err = self._call_service(
            self._system_command_client,
            upstream_req,
            service_name=self._resolved_name(SYSTEM_COMMAND_SERVICE),
        )
        if err is not None or upstream_res is None:
            response.accepted = False
            response.message = err or ERR_SERVICE_FAILED
            return response

        response.accepted = bool(upstream_res.accepted)
        response.message = str(upstream_res.message)
        return response

    def on_perception_scene(self, msg: SceneState) -> None:
        """Cache latest perception blocks/pallets/stamp and publish merged SceneState."""
        # perception/scene은 blocks·pallets·stamp의 최신 스냅샷만 소유한다.
        # 같은 메시지 타입의 mission_id·placed_* 필드는 task_status 전용이므로 의도적으로 무시한다.
        try:
            blocks = [_copy_block(block) for block in msg.blocks]
            pallets = [_copy_pallet(pallet) for pallet in msg.pallets]
            stamp = _copy_time(msg.stamp)
        except (AttributeError, TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid perception SceneState sample: {exc}'
            )
            return

        self._blocks = blocks
        self._pallets = pallets
        self._scene_stamp = stamp
        self._publish_scene_if_changed()

    def on_task_status(self, msg: TaskStatus) -> None:
        """검증된 TaskStatus로 씬 병합 상태를 갱신하고 hmi/task_status로 중계한다."""
        # task/status는 mission_id·placed_colors·placed_marker_ids만 소유한다.
        # perception이 채운 blocks·pallets·stamp는 덮어쓰지 않고 병합 상태만 갱신한다.
        try:
            if isinstance(msg.placed_colors, (str, bytes)):
                raise TypeError('TaskStatus.placed_colors must be a sequence of strings')
            mission_id = int(msg.mission_id)
            placed_colors = [str(color) for color in msg.placed_colors]
            placed_marker_ids = [int(marker_id) for marker_id in msg.placed_marker_ids]
        except (AttributeError, TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid TaskStatus sample: {exc}'
            )
            return

        if len(placed_colors) != len(placed_marker_ids):
            self.get_logger().warning(
                'Ignoring TaskStatus with mismatched placed arrays: '
                f'len(placed_colors)={len(placed_colors)} != '
                f'len(placed_marker_ids)={len(placed_marker_ids)}'
            )
            return

        self._mission_id = mission_id
        self._placed_colors = placed_colors
        self._placed_marker_ids = placed_marker_ids
        self._publish_scene_if_changed()
        self._task_status_pub.publish(msg)

    def on_task_target(self, msg: TaskTarget) -> None:
        """수신한 이동 목표(task/target)를 hmi/target으로 그대로 중계한다."""
        self._target_pub.publish(msg)

    def on_gripper_state(self, msg: GripperState) -> None:
        """수신한 그리퍼 상태를 검증 후 내부 캐시에 저장한다."""
        try:
            grip_state = int(msg.grip_state)
            last_cmd = int(msg.last_cmd)
            pos = float(msg.pos)
            if not math.isfinite(pos):
                raise ValueError(f'Non-finite GripperState.pos: {pos!r}')
        except (AttributeError, TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid GripperState sample: {exc}'
            )
            return

        self._grip_state = grip_state
        self._grip_last_cmd = last_cmd
        self._grip_pos = pos

    def on_system_status(self, msg: SystemStatus) -> None:
        """Cache latest SystemStatus internally without relaying to Unity."""
        # Unity는 /fr5/system/status를 직접 구독하므로 별도 /fr5/hmi/system_status는 발행하지 않는다.
        # 1 Hz 재발행으로 로그가 도배되지 않도록 state 또는 error_code가 바뀔 때만 기록한다.
        try:
            copied = _copy_system_status(msg)
        except (AttributeError, TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid SystemStatus sample: {exc}'
            )
            return

        prev = self._system_status
        if prev is None or (prev.state, prev.error_code) != (copied.state, copied.error_code):
            summary = (
                f'SystemStatus updated: state={copied.state}, '
                f'error_code={copied.error_code!r}, mission_id={copied.mission_id}'
            )
            if copied.state in (SystemStatus.E_STOP, SystemStatus.ERROR):
                self.get_logger().warning(summary)
            else:
                self.get_logger().info(summary)

        self._system_status = copied

    def _on_scene_timer(self) -> None:
        """Publish the latest merged SceneState at the periodic 1 Hz cadence."""
        # 1 Hz 주기 발행은 _last_scene_fingerprint를 갱신하지 않아,
        # 첫 입력 수신 전 타이머가 먼저 돌더라도 이후 첫 실제 입력 시 즉시 발행을 보장한다.
        self._publish_scene()

    def _scene_fingerprint(self) -> tuple[Any, ...]:
        """Build a comparable snapshot key for change-based SceneState publishing."""
        # TaskStatus의 step·stamp 등 씬에 포함되지 않는 필드가 1 Hz마다 바뀌어도
        # 병합 대상(mission_id, blocks, pallets, placed_*, scene_stamp)이 같으면 즉시 재발행을 막는다.
        return (
            self._mission_id,
            tuple(
                (b.color, b.x, b.y, b.z, b.theta, b.confidence)
                for b in self._blocks
            ),
            tuple(
                (p.color, p.marker_id, p.x, p.y, p.z, p.theta)
                for p in self._pallets
            ),
            tuple(self._placed_colors),
            tuple(self._placed_marker_ids),
            (int(self._scene_stamp.sec), int(self._scene_stamp.nanosec)),
        )

    def _build_scene_state(self) -> SceneState:
        """Build a merged SceneState message from cached perception and task state."""
        return SceneState(
            mission_id=self._mission_id,
            blocks=[_copy_block(block) for block in self._blocks],
            pallets=[_copy_pallet(pallet) for pallet in self._pallets],
            placed_colors=list(self._placed_colors),
            placed_marker_ids=list(self._placed_marker_ids),
            stamp=_copy_time(self._scene_stamp),
        )

    def _publish_scene(self) -> None:
        """Publish the current merged SceneState message to /fr5/hmi/scene."""
        self._scene_pub.publish(self._build_scene_state())

    def _publish_scene_if_changed(self) -> None:
        """Publish merged SceneState immediately when merged inputs change."""
        fingerprint = self._scene_fingerprint()
        if fingerprint != self._last_scene_fingerprint:
            self._last_scene_fingerprint = fingerprint
            self._publish_scene()

    def on_robot_state(self, msg: RobotNonrtState) -> None:
        """유효한 관절 상태는 20 Hz로 계속 발행하고 RobotState 변환 오류는 격리한다."""
        # command_server는 연결/수신 실패 시 reconnect_flag!=0과 0 초기화된 관절값을 발행한다.
        # 이를 무시해야 Unity가 마지막 관절 포즈와 로봇 상태를 유지한다.
        if int(getattr(msg, 'reconnect_flag', 0)) != 0:
            if not self._link_lost_logged:
                joint_topic = self._resolved_name(JOINT_STATES_TOPIC)
                robot_topic = self._resolved_name(HMI_ROBOT_STATE_TOPIC)
                self.get_logger().warning(
                    'FR5 /nonrt_state_data reconnect_flag != 0; '
                    f'pausing {joint_topic} and {robot_topic} publish'
                )
                self._link_lost_logged = True
            return

        if self._link_lost_logged:
            joint_topic = self._resolved_name(JOINT_STATES_TOPIC)
            robot_topic = self._resolved_name(HMI_ROBOT_STATE_TOPIC)
            self.get_logger().info(
                'FR5 /nonrt_state_data recovered; '
                f'resuming {joint_topic} and {robot_topic} publish'
            )
            self._link_lost_logged = False

        try:
            joint_state = self._to_joint_state(msg)
        except (AttributeError, TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid RobotNonrtState sample: {exc}'
            )
            return

        # 관절값이 정상이면 TCP·토크 등 부가 필드 오류로 joint_states 발행이 막히지 않게 분리한다.
        robot_state: Optional[RobotState] = None
        try:
            robot_state = self._to_robot_state(msg)
        except (AttributeError, TypeError, ValueError) as exc:
            # 부가 필드 오류가 100 Hz로 로그를 채우지 않도록 최초 1회만 경고한다.
            if not self._robot_state_invalid_logged:
                self.get_logger().warning(
                    f'Skipping invalid RobotState fields: {exc}'
                )
                self._robot_state_invalid_logged = True
        else:
            self._robot_state_invalid_logged = False

        now = time.monotonic()
        if (
            self._last_mirror_mono is not None
            and (now - self._last_mirror_mono) < MIRROR_PERIOD_S
        ):
            return
        self._last_mirror_mono = now

        # E_STOP, ERROR, 수동 모드와 무관하게 유효한 로봇 피드백은 계속 미러링한다.
        self._joint_pub.publish(joint_state)
        if robot_state is not None:
            self._robot_state_pub.publish(robot_state)

    def _to_joint_state(self, nrt: RobotNonrtState) -> JointState:
        """Convert RobotNonrtState joint angles (deg) to a JointState message (rad)."""
        deg_values = [float(getattr(nrt, attr)) for attr in _JOINT_POS_ATTRS]
        if not all(math.isfinite(val) for val in deg_values):
            raise ValueError(
                f'Non-finite joint position in RobotNonrtState: {deg_values!r}'
            )

        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = list(JOINT_NAMES)
        joint_state.position = [math.radians(val) for val in deg_values]
        joint_state.velocity = []
        joint_state.effort = []
        return joint_state

    def _to_robot_state(self, nrt: RobotNonrtState) -> RobotState:
        """원시 로봇 상태와 캐시된 그리퍼 상태를 묶어 RobotState 메시지로 변환한다."""
        tcp_values = [float(getattr(nrt, attr)) for attr in _TCP_POS_ATTRS]
        if not all(math.isfinite(val) for val in tcp_values):
            raise ValueError(
                f'Non-finite TCP pose in RobotNonrtState: {tcp_values!r}'
            )
        torque_values = [float(getattr(nrt, attr)) for attr in _JOINT_TOR_ATTRS]
        if not all(math.isfinite(val) for val in torque_values):
            raise ValueError(
                f'Non-finite joint torque in RobotNonrtState: {torque_values!r}'
            )

        robot_state = RobotState()
        robot_state.stamp = self.get_clock().now().to_msg()
        robot_state.tcp_x = tcp_values[0]
        robot_state.tcp_y = tcp_values[1]
        robot_state.tcp_z = tcp_values[2]
        robot_state.tcp_rx = tcp_values[3]
        robot_state.tcp_ry = tcp_values[4]
        robot_state.tcp_rz = tcp_values[5]
        robot_state.joint_torque = torque_values
        robot_state.robot_mode = int(nrt.robot_mode)
        robot_state.estop = int(nrt.emg) != 0
        robot_state.motion_done = int(nrt.robot_motion_done) == 1
        robot_state.tool_num = int(nrt.tool_num)
        robot_state.main_error_code = int(nrt.main_error_code)
        robot_state.sub_error_code = int(nrt.sub_error_code)
        robot_state.grip_state = self._grip_state
        robot_state.grip_last_cmd = self._grip_last_cmd
        robot_state.grip_pos = self._grip_pos
        robot_state.grip_motion_done = int(nrt.grip_motion_done)
        robot_state.gripper_error = int(nrt.grippererro)
        robot_state.gripper_fault_num = int(nrt.gripperfaultnum)
        return robot_state


def main(args: Optional[list[str]] = None) -> None:
    """Run HmiBridgeNode on a MultiThreadedExecutor."""
    rclpy.init(args=args)
    node: Optional[HmiBridgeNode] = None
    executor: Optional[MultiThreadedExecutor] = None
    try:
        node = HmiBridgeNode()
        executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 종료 시 Event.wait 대기 중인 중계 스레드를 먼저 깨워 executor.shutdown() 블로킹을 막는다.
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
