"""Integrated bringup launch file for ros2run_control and ros2run_hmi_bridge."""

# [신규 2026-11-21] ros2run_bringup 통합 런치
# - control_node + hmi_bridge_node를 함께 기동하되, ROS 2 그래프에 동일 노드가 이미
#   활성 상태면 중복 실행을 건너뛴다.

import math
import os
import time
from typing import Iterable

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rclpy.context import Context
from rclpy.node import Node as RclpyNode

DEFAULT_NAMESPACE = '/fr5'
DEFAULT_CHECK_TIMEOUT_S = 1.0
_POLL_INTERVAL_S = 0.05


def _format_fqn(namespace: str, name: str) -> str:
    """Normalize a ROS node namespace and name into a fully qualified name."""
    ns = '/' + namespace.strip('/')
    node_name = name.strip('/')
    if ns == '/':
        return f'/{node_name}'
    return f'{ns}/{node_name}'


def _find_running_nodes(target_fqns: Iterable[str], timeout_s: float) -> set[str]:
    """Return subset of target FQNs currently discovered on the active ROS 2 graph."""
    targets = set(target_fqns)
    if not targets:
        return set()

    found: set[str] = set()
    probe_name = f'_ros2run_bringup_probe_{os.getpid()}'
    # launch_ros 전역 rclpy 컨텍스트와 섞이지 않도록 독립 컨텍스트로 그래프만 조회한다.
    context = Context()
    context.init()
    probe = None
    try:
        probe = RclpyNode(probe_name, context=context)
        deadline = time.monotonic() + timeout_s
        while True:
            for node_name, node_ns in probe.get_node_names_and_namespaces():
                if node_name == probe_name:
                    continue
                fqn = _format_fqn(node_ns, node_name)
                if fqn in targets:
                    found.add(fqn)
            if targets.issubset(found) or time.monotonic() >= deadline:
                break
            time.sleep(_POLL_INTERVAL_S)
    finally:
        if probe is not None:
            probe.destroy_node()
        if context.ok():
            context.shutdown()

    return found


def _parse_bool(raw: str, arg_name: str) -> bool:
    """문자열 런치 인자를 불리언 값으로 변환한다."""
    val = raw.strip().lower()
    if val in ('true', '1', 'yes'):
        return True
    if val in ('false', '0', 'no'):
        return False
    raise ValueError(
        f'{arg_name} must be boolean (true/false), got {raw!r}'
    )


def _launch_setup(context: LaunchContext) -> list:
    """
    브링업 대상 노드를 결정하고 ROS 2 그래프에 이미 실행 중인 노드는 건너뛴다.

    무엇을/왜: use_mock·use_mock_control·use_mock_perception 인자에 따라 제어·인식 Mock
    노드와 자세·팔레트 YAML을 선택해 task_manager_node·state_manager_node와 함께 기동한다.
    인자:
        context: 런치 인자 값을 해석하기 위한 LaunchContext.
    반환:
        기동할 Node 액션 또는 중복 건너뛰기 LogInfo 액션 목록.
    """
    namespace = LaunchConfiguration('namespace').perform(context)
    timeout_raw = LaunchConfiguration('node_check_timeout_s').perform(context)
    timeout_s = float(timeout_raw)
    if not math.isfinite(timeout_s) or timeout_s < 0.0:
        raise ValueError(
            f'node_check_timeout_s must be finite and >= 0, got {timeout_raw!r}'
        )

    use_mock = _parse_bool(
        LaunchConfiguration('use_mock').perform(context), 'use_mock'
    )
    use_mock_control = use_mock or _parse_bool(
        LaunchConfiguration('use_mock_control').perform(context),
        'use_mock_control',
    )
    use_mock_perception = use_mock or _parse_bool(
        LaunchConfiguration('use_mock_perception').perform(context),
        'use_mock_perception',
    )
    mock_scene_file = LaunchConfiguration('mock_scene_file').perform(context)

    bringup_share = get_package_share_directory('ros2run_bringup')
    state_share = get_package_share_directory('ros2run_state_manager')
    task_share = get_package_share_directory('ros2run_task_manager')

    safety_yaml = os.path.join(bringup_share, 'config', 'safety.yaml')
    state_yaml = os.path.join(state_share, 'config', 'state.yaml')
    task_yaml = os.path.join(task_share, 'config', 'task.yaml')

    # Mock 제어 사용 시 가짜 자세·팔레트 YAML을 쓰고, 실기 제어 시 실제 티칭 YAML을 쓴다.
    if use_mock_control:
        mock_control_yaml = os.path.join(
            task_share, 'config', 'mock_control.yaml'
        )
        poses_yaml = os.path.join(bringup_share, 'config', 'poses_mock.yaml')
        pallets_yaml = os.path.join(
            bringup_share, 'config', 'pallets_mock.yaml'
        )
        control_entry = (
            _format_fqn(namespace, 'mock_control_node'),
            Node(
                package='ros2run_task_manager',
                executable='mock_control_node',
                name='mock_control_node',
                namespace=namespace,
                output='screen',
                parameters=[safety_yaml, mock_control_yaml],
            ),
        )
    else:
        control_yaml = os.path.join(
            get_package_share_directory('ros2run_control'),
            'config',
            'control.yaml',
        )
        poses_yaml = os.path.join(bringup_share, 'config', 'poses.yaml')
        pallets_yaml = os.path.join(bringup_share, 'config', 'pallets.yaml')
        control_entry = (
            _format_fqn(namespace, 'control_node'),
            Node(
                package='ros2run_control',
                executable='control_node',
                name='control_node',
                namespace=namespace,
                output='screen',
                parameters=[safety_yaml, control_yaml],
            ),
        )

    managed_nodes = [control_entry]

    # 실제 perception 노드는 아직 launch에 없으므로 use_mock_perception이 true일 때만 띄운다.
    if use_mock_perception:
        managed_nodes.append((
            _format_fqn(namespace, 'mock_perception_node'),
            Node(
                package='ros2run_task_manager',
                executable='mock_perception_node',
                name='mock_perception_node',
                namespace=namespace,
                output='screen',
                parameters=[{'scene_file': mock_scene_file}],
            ),
        ))

    managed_nodes.extend([
        (
            _format_fqn(namespace, 'task_manager_node'),
            Node(
                package='ros2run_task_manager',
                executable='task_node',
                name='task_manager_node',
                namespace=namespace,
                output='screen',
                parameters=[task_yaml, poses_yaml, pallets_yaml],
            ),
        ),
        (
            _format_fqn(namespace, 'state_manager_node'),
            Node(
                package='ros2run_state_manager',
                executable='state_node',
                name='state_manager_node',
                namespace=namespace,
                output='screen',
                # Mock 제어 시 /nonrt_state_data가 없으므로 로봇 상태 감시를 비활성화한다.
                parameters=[state_yaml, {'enable_robot_monitor': not use_mock_control}],
            ),
        ),
        (
            _format_fqn(namespace, 'hmi_bridge_node'),
            Node(
                package='ros2run_hmi_bridge',
                executable='hmi_bridge_node',
                name='hmi_bridge_node',
                namespace=namespace,
                output='screen',
            ),
        ),
    ])

    running = _find_running_nodes(
        (fqn for fqn, _action in managed_nodes),
        timeout_s=timeout_s,
    )

    actions = []
    for fqn, node_action in managed_nodes:
        if fqn in running:
            actions.append(
                LogInfo(msg=f'[ros2run_bringup] {fqn} already running; skipping launch')
            )
        else:
            actions.append(node_action)
    return actions


def generate_launch_description() -> LaunchDescription:
    """제어·인식(Mock 전환 포함)·태스크·상태 관리자·HMI 브리지 노드의 통합 LaunchDescription을 생성한다."""
    default_mock_scene = os.path.join(
        get_package_share_directory('ros2run_task_manager'),
        'config',
        'mock_scene.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value=DEFAULT_NAMESPACE,
            description='ROS 2 namespace shared by bringup nodes.',
        ),
        DeclareLaunchArgument(
            'node_check_timeout_s',
            default_value=str(DEFAULT_CHECK_TIMEOUT_S),
            description='Seconds to poll the ROS 2 graph for already-running nodes.',
        ),
        DeclareLaunchArgument(
            'use_mock',
            default_value='false',
            description='Run both mock_control_node and mock_perception_node.',
        ),
        DeclareLaunchArgument(
            'use_mock_control',
            default_value='false',
            description='Use mock_control_node and mock pose/pallet YAML instead of control_node.',
        ),
        DeclareLaunchArgument(
            'use_mock_perception',
            default_value='false',
            description='Launch mock_perception_node using mock_scene_file.',
        ),
        DeclareLaunchArgument(
            'mock_scene_file',
            default_value=default_mock_scene,
            description='Path to scene YAML loaded by mock_perception_node.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
