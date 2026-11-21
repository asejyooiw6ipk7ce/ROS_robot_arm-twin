"""ROS 2 HMI bridge node for FR5 digital twin synchronization."""

# [신규 2026-11-20] hmi_bridge: Unity와 로봇 시스템 사이의 중계 노드
# 스펙: §2(system/place 클라이언트), §3.1(관절 미러링), §3.2(배치 미러링), §5(PlaceRequest 중계)
# 담당: Unity 담당 (본인)
#
# 구현 범위:
#   - [완료/커밋 1] 1. 관절 미러링: /nonrt_state_data(deg) -> /fr5/hmi/joint_states(rad)
#   - [완료/현재 커밋] 2. 배치·상태 미러링: /fr5/perception/scene + /fr5/task/status
#                        -> /fr5/hmi/scene, /fr5/system/status 내부 캐싱
#   - [후속 커밋 예정] 3. Unity 명령 중계: /fr5/hmi/place(PlaceRequest) -> /fr5/system/place,
#                        /fr5/hmi/command(SystemCommand) -> /fr5/system/command
#   - [보류] 4. 하트비트 감시 및 그리퍼 상태 미러링: 이번 브랜치 범위에서 제외

import math
from typing import Any, Optional

from builtin_interfaces.msg import Time
from fairino_msgs.msg import RobotNonrtState
import rclpy
from rclpy.executors import ExternalShutdownException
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

ROBOT_STATE_TOPIC = '/nonrt_state_data'
JOINT_STATES_TOPIC = '/fr5/hmi/joint_states'
PERCEPTION_SCENE_TOPIC = '/fr5/perception/scene'
TASK_STATUS_TOPIC = '/fr5/task/status'
SYSTEM_STATUS_TOPIC = '/fr5/system/status'
HMI_SCENE_TOPIC = '/fr5/hmi/scene'
SCENE_PUBLISH_PERIOD_S = 1.0

LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
PERCEPTION_SCENE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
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


def _copy_time(stamp: Time) -> Time:
    """Return a defensive copy of a builtin_interfaces/Time message."""
    sec = int(stamp.sec)
    nanosec = int(stamp.nanosec)
    if nanosec < 0 or nanosec >= 4294967296:
        raise ValueError(f'Invalid Time.nanosec value: {nanosec}')
    return Time(sec=sec, nanosec=nanosec)


def _copy_block(block: DetectedObject3D) -> DetectedObject3D:
    """Return a validated defensive copy of a DetectedObject3D message."""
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

    def __init__(
        self,
        *,
        scene_publish_period_s: float = SCENE_PUBLISH_PERIOD_S,
        **kwargs: Any,
    ) -> None:
        """Initialize HmiBridgeNode publishers, subscriptions, and scene timer."""
        period_s = float(scene_publish_period_s)
        if not math.isfinite(period_s) or period_s <= 0.0:
            raise ValueError(
                f'scene_publish_period_s must be finite and > 0, got {scene_publish_period_s!r}'
            )

        super().__init__('hmi_bridge_node', **kwargs)
        self._link_lost_logged = False
        self._mission_id = 0
        self._blocks: list[DetectedObject3D] = []
        self._pallets: list[DetectedPallet] = []
        self._placed_colors: list[str] = []
        self._placed_marker_ids: list[int] = []
        self._scene_stamp = Time()
        self._last_scene_fingerprint: Optional[tuple[Any, ...]] = None
        self._system_status: Optional[SystemStatus] = None

        self._joint_pub = self.create_publisher(
            JointState,
            JOINT_STATES_TOPIC,
            10,
        )
        self._scene_pub = self.create_publisher(
            SceneState,
            HMI_SCENE_TOPIC,
            LATCHED_QOS,
        )

        self._robot_state_sub = self.create_subscription(
            RobotNonrtState,
            ROBOT_STATE_TOPIC,
            self.on_robot_state,
            10,
        )
        self._perception_scene_sub = self.create_subscription(
            SceneState,
            PERCEPTION_SCENE_TOPIC,
            self.on_perception_scene,
            PERCEPTION_SCENE_QOS,
        )
        self._task_status_sub = self.create_subscription(
            TaskStatus,
            TASK_STATUS_TOPIC,
            self.on_task_status,
            LATCHED_QOS,
        )
        self._system_status_sub = self.create_subscription(
            SystemStatus,
            SYSTEM_STATUS_TOPIC,
            self.on_system_status,
            LATCHED_QOS,
        )
        self._scene_timer = self.create_timer(period_s, self._on_scene_timer)

    @property
    def system_status(self) -> Optional[SystemStatus]:
        """Return a defensive copy of the latest cached SystemStatus, if any."""
        if self._system_status is None:
            return None
        return _copy_system_status(self._system_status)

    def on_perception_scene(self, msg: SceneState) -> None:
        """Cache latest perception blocks/pallets/stamp and publish merged SceneState."""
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
        """Cache task mission_id/placed arrays and publish merged SceneState."""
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

    def on_system_status(self, msg: SystemStatus) -> None:
        """Cache latest SystemStatus internally without relaying to Unity."""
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
        self._publish_scene()

    def _scene_fingerprint(self) -> tuple[Any, ...]:
        """Build a comparable snapshot key for change-based SceneState publishing."""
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
        """Mirror valid FR5 joint positions to /fr5/hmi/joint_states in radians."""
        # command_server는 연결/수신 실패 시 reconnect_flag!=0과 0 초기화된 관절값을 발행한다.
        # 이를 무시해야 Unity가 마지막 관절 포즈를 유지한다.
        if int(getattr(msg, 'reconnect_flag', 0)) != 0:
            if not self._link_lost_logged:
                self.get_logger().warning(
                    'FR5 /nonrt_state_data reconnect_flag != 0; '
                    'pausing /fr5/hmi/joint_states publish'
                )
                self._link_lost_logged = True
            return

        if self._link_lost_logged:
            self.get_logger().info(
                'FR5 /nonrt_state_data recovered; '
                'resuming /fr5/hmi/joint_states publish'
            )
            self._link_lost_logged = False

        try:
            joint_state = self._to_joint_state(msg)
        except (AttributeError, TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid RobotNonrtState sample: {exc}'
            )
            return

        # E_STOP, ERROR, 수동 모드와 무관하게 유효한 관절 피드백은 계속 미러링한다.
        self._joint_pub.publish(joint_state)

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


def main(args: Optional[list[str]] = None) -> None:
    """Run HmiBridgeNode."""
    rclpy.init(args=args)
    node: Optional[HmiBridgeNode] = None
    try:
        node = HmiBridgeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
