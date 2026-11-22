"""MockPerceptionNode 필수 동작(M4) 단위 테스트."""

import os
from pathlib import Path
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros2run_interfaces.msg import SceneState
from ros2run_interfaces.srv import Detect

from ros2run_task_manager.mock_perception_node import (
    DEFAULT_NAMESPACE,
    MockPerceptionNode,
    PERCEPTION_SCENE_QOS,
    SCENE_TOPIC,
)

_SCENE_YAML = str(
    Path(__file__).resolve().parent.parent / 'config' / 'mock_scene.yaml'
)


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """격리된 ROS 2 도메인에서 테스트용 rclpy 컨텍스트를 초기화·정리한다."""
    live_domain = os.environ.get('ROS_DOMAIN_ID', '').strip()
    test_domain = 95 if live_domain != '95' else 94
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


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_s: float = 3.0) -> bool:
    """조건이 참이 될 때까지 executor를 짧게 돌리며 대기한다."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        executor.spin_once(timeout_sec=0.02)
    return predicate()


def test_m4_detect_pick_and_pallet_publishes_scene():
    """M4: PICK과 PALLET Detect가 각각 blocks·pallets만 반환하고 scene 토픽을 1회씩 발행한다."""
    mock_node = MockPerceptionNode(
        parameter_overrides=[
            Parameter('scene_file', value=_SCENE_YAML),
            Parameter('detect_delay_s', value=0.0),
        ]
    )
    sub_node = Node('test_mock_perception_sub', namespace=DEFAULT_NAMESPACE)
    received: list[SceneState] = []
    sub_node.create_subscription(
        SceneState,
        SCENE_TOPIC,
        received.append,
        PERCEPTION_SCENE_QOS,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(mock_node)
    executor.add_node(sub_node)
    try:
        # VOLATILE 구독이므로 DDS 그래프 매칭이 끝난 뒤 Detect를 호출한다.
        assert _spin_until(
            executor,
            lambda: (
                mock_node.count_subscribers(SCENE_TOPIC) >= 1
                and sub_node.count_publishers(SCENE_TOPIC) >= 1
            ),
        )

        pick_res = mock_node.on_detect(Detect.Request(scene=Detect.Request.PICK))
        assert pick_res.success is True
        assert [b.color for b in pick_res.blocks] == ['RED', 'BLUE', 'YELLOW']
        assert pick_res.pallets == []
        assert _spin_until(executor, lambda: len(received) >= 1)
        assert len(received) == 1
        assert [b.color for b in received[0].blocks] == ['RED', 'BLUE', 'YELLOW']
        assert received[0].pallets == []
        assert received[0].mission_id == 0
        assert list(received[0].placed_colors) == []
        assert list(received[0].placed_marker_ids) == []

        pallet_res = mock_node.on_detect(Detect.Request(scene=Detect.Request.PALLET))
        assert pallet_res.success is True
        assert pallet_res.blocks == []
        assert [p.marker_id for p in pallet_res.pallets] == [1, 2]
        assert _spin_until(executor, lambda: len(received) >= 2)
        assert len(received) == 2
        assert [b.color for b in received[1].blocks] == ['RED', 'BLUE', 'YELLOW']
        assert [p.marker_id for p in received[1].pallets] == [1, 2]
    finally:
        executor.shutdown()
        sub_node.destroy_node()
        mock_node.destroy_node()
