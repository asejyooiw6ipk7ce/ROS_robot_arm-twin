"""MockControlNode 필수 동작(M1~M3) 단위 테스트."""

import os
import threading
import time
from typing import Any, Optional

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros2run_interfaces.msg import GripperState
from ros2run_interfaces.srv import Gripper, MoveTo, Stop

from ros2run_task_manager.mock_control_node import (
    DEFAULT_NAMESPACE,
    GRIPPER_STATE_TOPIC,
    LATCHED_QOS,
    MockControlNode,
)


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """격리된 ROS 2 도메인에서 테스트용 rclpy 컨텍스트를 초기화·정리한다."""
    live_domain = os.environ.get('ROS_DOMAIN_ID', '').strip()
    test_domain = 97 if live_domain != '97' else 96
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


def _make_node(overrides: Optional[dict[str, Any]] = None) -> MockControlNode:
    """테스트용 기본 안전·지연 파라미터로 MockControlNode를 생성한다."""
    params: dict[str, Any] = {
        'z_min': -15.0,
        'xy_bounds': [-700.0, 700.0, -700.0, 700.0],
        'move_delay_s': 2.0,
        'gripper_delay_s': 0.05,
        'default_timeout_s': 65.0,
        'close_grip_state': 'HOLDING',
    }
    if overrides:
        params.update(overrides)
    return MockControlNode(
        parameter_overrides=[
            Parameter(name, value=val) for name, val in params.items()
        ]
    )


def test_m1_move_to_below_z_min_rejected_immediately():
    """M1: z_min 미만 MoveTo 요청은 지연 대기 없이 즉시 REJECTED를 반환한다."""
    node = _make_node({'z_min': -15.0, 'move_delay_s': 2.0})
    try:
        req = MoveTo.Request(
            x=400.0,
            y=-250.0,
            z=-20.0,
            rz=0.0,
            mode=MoveTo.Request.MODE_L,
            speed=30.0,
            timeout_s=0.0,
        )
        t0 = time.monotonic()
        res = node.on_move_to(req)
        elapsed = time.monotonic() - t0

        assert res.result_code == MoveTo.Response.REJECTED
        assert elapsed < 0.5
    finally:
        node.destroy_node()


def test_m2_stop_during_move_delay_returns_stopped():
    """M2: move_delay_s 대기 중 Stop을 호출하면 MoveTo가 지연 전에 STOPPED로 끝난다."""
    node = _make_node({'move_delay_s': 2.0})
    try:
        def _trigger_stop() -> None:
            time.sleep(0.15)
            node.on_stop(Stop.Request())

        stop_thread = threading.Thread(target=_trigger_stop, daemon=True)
        stop_thread.start()

        req = MoveTo.Request(
            x=400.0,
            y=-250.0,
            z=100.0,
            rz=0.0,
            mode=MoveTo.Request.MODE_J,
            speed=30.0,
            timeout_s=0.0,
        )
        t0 = time.monotonic()
        res = node.on_move_to(req)
        elapsed = time.monotonic() - t0
        stop_thread.join(timeout=1.0)

        assert res.result_code == MoveTo.Response.STOPPED
        assert elapsed < 1.5
    finally:
        node.request_shutdown()
        node.destroy_node()


def test_m3_gripper_close_with_empty_state():
    """M3: close_grip_state=EMPTY 설정 시 CLOSE 호출이 OK와 GRIP_EMPTY를 반환한다."""
    node = _make_node({'gripper_delay_s': 0.05, 'close_grip_state': 'EMPTY'})
    try:
        req = Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0)
        res = node.on_gripper(req)

        assert res.result_code == Gripper.Response.OK
        assert res.grip_state == Gripper.Response.GRIP_EMPTY
    finally:
        node.destroy_node()


def _spin_until(nodes, predicate, timeout_s: float = 2.0) -> bool:
    """조건이 참이 되거나 제한 시간이 지날 때까지 노드를 스핀한다."""
    executor = SingleThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline:
            if predicate():
                return True
            executor.spin_once(timeout_sec=0.02)
        return bool(predicate())
    finally:
        executor.shutdown()


def test_m4_gripper_state_publishes_holding_and_open():
    """M4: CLOSE 시 GRIP_HOLDING, OPEN 시 GRIP_OPEN이 gripper_state로 발행된다."""
    node = _make_node({'gripper_delay_s': 0.01, 'close_grip_state': 'HOLDING'})
    sub_node = Node('test_mock_gripper_state_sub')
    received: list[GripperState] = []
    sub_node.create_subscription(
        GripperState,
        f'{DEFAULT_NAMESPACE}/{GRIPPER_STATE_TOPIC}',
        received.append,
        LATCHED_QOS,
    )
    try:
        assert _spin_until([node, sub_node], lambda: len(received) >= 1)
        assert received[0].grip_state == GripperState.GRIP_UNKNOWN
        assert received[0].last_cmd == GripperState.CMD_NONE

        close_res = node.on_gripper(Gripper.Request(cmd=Gripper.Request.CLOSE, pos=0.0))
        assert close_res.result_code == Gripper.Response.OK
        assert _spin_until([node, sub_node], lambda: len(received) >= 2)
        assert received[-1].grip_state == GripperState.GRIP_HOLDING
        assert received[-1].last_cmd == GripperState.CMD_CLOSE
        assert received[-1].result_code == Gripper.Response.OK

        open_res = node.on_gripper(Gripper.Request(cmd=Gripper.Request.OPEN, pos=0.0))
        assert open_res.result_code == Gripper.Response.OK
        assert _spin_until([node, sub_node], lambda: len(received) >= 3)
        assert received[-1].grip_state == GripperState.GRIP_OPEN
        assert received[-1].last_cmd == GripperState.CMD_OPEN
        assert received[-1].result_code == Gripper.Response.OK
    finally:
        sub_node.destroy_node()
        node.destroy_node()
