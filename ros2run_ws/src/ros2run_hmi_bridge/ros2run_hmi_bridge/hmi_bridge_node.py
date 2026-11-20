"""ROS 2 HMI bridge node for FR5 digital twin synchronization."""

# [신규 2026-11-20] hmi_bridge: Unity와 로봇 시스템 사이의 중계 노드
# 스펙: §2(system/place 클라이언트), §3.1(관절 미러링), §3.2(배치 미러링), §5(PlaceRequest 중계)
# 담당: Unity 담당 (본인)
#
# 구현 범위:
#   - [완료/현재 커밋] 1. 관절 미러링: /nonrt_state_data(deg) -> /fr5/hmi/joint_states(rad)
#   - [후속 커밋 예정] 2. 배치 미러링: /fr5/perception/scene + /fr5/task/status -> /fr5/hmi/scene
#   - [후속 커밋 예정] 3. 배치 요청 중계: Unity 요청 -> /fr5/system/place(PlaceRequest)
#   - [후속 커밋 예정] 4. 정지: Unity 정지 버튼 -> /fr5/system/command(STOP)
#   - [후속 커밋 예정] 5. 하트비트: Unity 연결 끊김 N초 감지 시 STOP 송신

import math
from typing import Any, Optional

from fairino_msgs.msg import RobotNonrtState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

ROBOT_STATE_TOPIC = '/nonrt_state_data'
JOINT_STATES_TOPIC = '/fr5/hmi/joint_states'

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


class HmiBridgeNode(Node):
    """Bridge FR5 robot state and task interfaces for the Unity digital twin."""

    def __init__(self, **kwargs: Any) -> None:
        """Initialize HmiBridgeNode publishers and subscriptions."""
        super().__init__('hmi_bridge_node', **kwargs)
        self._link_lost_logged = False
        self._joint_pub = self.create_publisher(
            JointState,
            JOINT_STATES_TOPIC,
            10,
        )
        self._robot_state_sub = self.create_subscription(
            RobotNonrtState,
            ROBOT_STATE_TOPIC,
            self.on_robot_state,
            10,
        )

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
