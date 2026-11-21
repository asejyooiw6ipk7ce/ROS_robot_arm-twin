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


def _launch_setup(context: LaunchContext) -> list:
    """Resolve bringup nodes and skip any node already active on the ROS 2 graph."""
    namespace = LaunchConfiguration('namespace').perform(context)
    timeout_raw = LaunchConfiguration('node_check_timeout_s').perform(context)
    timeout_s = float(timeout_raw)
    if not math.isfinite(timeout_s) or timeout_s < 0.0:
        raise ValueError(
            f'node_check_timeout_s must be finite and >= 0, got {timeout_raw!r}'
        )

    safety_yaml = os.path.join(
        get_package_share_directory('ros2run_bringup'),
        'config',
        'safety.yaml',
    )
    control_yaml = os.path.join(
        get_package_share_directory('ros2run_control'),
        'config',
        'control.yaml',
    )

    managed_nodes = [
        (
            _format_fqn(namespace, 'control_node'),
            Node(
                package='ros2run_control',
                executable='control_node',
                name='control_node',
                namespace=namespace,
                output='screen',
                parameters=[safety_yaml, control_yaml],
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
    ]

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
    """Build integrated LaunchDescription for control_node and hmi_bridge_node."""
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
        OpaqueFunction(function=_launch_setup),
    ])
