"""Standalone launch file for ros2run_control with safety and control YAML."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Build LaunchDescription for control_node with safety and control params."""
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

    control_node = Node(
        package='ros2run_control',
        executable='control_node',
        name='control_node',
        output='screen',
        parameters=[safety_yaml, control_yaml],
    )

    return LaunchDescription([control_node])
