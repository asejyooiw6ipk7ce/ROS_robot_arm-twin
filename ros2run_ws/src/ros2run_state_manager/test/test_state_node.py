"""StateManagerNode ROS 2 서비스·토픽·자동 HOME 연결 테스트."""

import os
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros2run_interfaces.msg import SystemStatus, TaskStatus
from ros2run_interfaces.srv import StartTask, SystemCommand, TaskControl

from ros2run_state_manager.state_constants import (
    REASON_TASK_TIMEOUT,
    REASON_TASK_UNAVAILABLE,
)
from ros2run_state_manager.state_node import (
    DEFAULT_NAMESPACE,
    LATCHED_QOS,
    StateManagerNode,
    SYSTEM_COMMAND_SERVICE,
    SYSTEM_STATUS_TOPIC,
    TASK_CONTROL_SERVICE,
    TASK_START_SERVICE,
    TASK_STATUS_TOPIC,
)


def _fr5_name(relative_name: str) -> str:
    """기본 네임스페이스(/fr5)를 붙인 전체 ROS 이름을 반환한다."""
    return f'{DEFAULT_NAMESPACE}/{relative_name}'


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """실기 로봇과 DDS 트래픽이 섞이지 않도록 격리 도메인에서 rclpy를 초기화한다."""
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


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_s: float = 3.0) -> bool:
    """조건이 참이 되거나 제한 시간이 지날 때까지 SingleThreadedExecutor를 회전시킨다."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        executor.spin_once(timeout_sec=0.02)
    return bool(predicate())


def test_startup_publishes_idle_latched():
    """기동 직후 system/status에 IDLE이 latched(TRANSIENT_LOCAL)로 발행되는지 검증한다."""
    state_node = StateManagerNode(
        parameter_overrides=[
            Parameter('enable_robot_monitor', Parameter.Type.BOOL, False),
            Parameter('status_period_s', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    late_node = Node('test_state_late_sub')
    received: list[SystemStatus] = []
    late_node.create_subscription(
        SystemStatus,
        _fr5_name(SYSTEM_STATUS_TOPIC),
        received.append,
        LATCHED_QOS,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(state_node)
    executor.add_node(late_node)
    try:
        assert _spin_until(executor, lambda: len(received) >= 1)
        assert received[-1].state == SystemStatus.IDLE
    finally:
        executor.shutdown()
        late_node.destroy_node()
        state_node.destroy_node()


def test_start_rejected_when_task_service_unavailable():
    """가용한 task/start 서버가 없을 때 START 요청이 TASK_UNAVAILABLE로 거부되는지 검증한다."""
    state_node = StateManagerNode(
        parameter_overrides=[
            Parameter('enable_robot_monitor', Parameter.Type.BOOL, False),
            Parameter('status_period_s', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    peer_node = Node('test_state_unavailable_peer')
    cmd_client = peer_node.create_client(SystemCommand, _fr5_name(SYSTEM_COMMAND_SERVICE))

    executor = SingleThreadedExecutor()
    executor.add_node(state_node)
    executor.add_node(peer_node)
    try:
        assert _spin_until(executor, cmd_client.service_is_ready)

        future = cmd_client.call_async(
            SystemCommand.Request(cmd=SystemCommand.Request.START, param='')
        )
        assert _spin_until(executor, future.done)
        res = future.result()
        assert res.accepted is False
        assert res.message == REASON_TASK_UNAVAILABLE
    finally:
        executor.shutdown()
        peer_node.destroy_node()
        state_node.destroy_node()


def test_start_command_transitions_to_running_with_fake_task_servers():
    """가짜 task 서버 연동 시 START 수락 후 SystemStatus가 RUNNING과 mission_id를 반영한다."""
    state_node = StateManagerNode(
        parameter_overrides=[
            Parameter('enable_robot_monitor', Parameter.Type.BOOL, False),
            Parameter('tick_period_s', Parameter.Type.DOUBLE, 0.05),
            Parameter('status_period_s', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    peer_node = Node('test_state_fake_task_peer')
    statuses: list[SystemStatus] = []
    task_status_pub = peer_node.create_publisher(
        TaskStatus,
        _fr5_name(TASK_STATUS_TOPIC),
        LATCHED_QOS,
    )

    def _on_task_start(req, res):
        if req.mission_type == StartTask.Request.HOME:
            res.accepted = True
            res.message = ''
            res.mission_id = 1
            return res
        if req.mission_type == StartTask.Request.PALLETIZING:
            res.accepted = True
            res.message = ''
            res.mission_id = 7
            return res
        res.accepted = False
        res.message = 'UNEXPECTED_MISSION'
        res.mission_id = 0
        return res

    def _on_task_control(req, res):
        res.accepted = True
        res.message = ''
        return res

    peer_node.create_service(StartTask, _fr5_name(TASK_START_SERVICE), _on_task_start)
    peer_node.create_service(TaskControl, _fr5_name(TASK_CONTROL_SERVICE), _on_task_control)
    peer_node.create_subscription(
        SystemStatus,
        _fr5_name(SYSTEM_STATUS_TOPIC),
        statuses.append,
        LATCHED_QOS,
    )
    cmd_client = peer_node.create_client(SystemCommand, _fr5_name(SYSTEM_COMMAND_SERVICE))

    executor = SingleThreadedExecutor()
    executor.add_node(state_node)
    executor.add_node(peer_node)
    try:
        assert _spin_until(executor, cmd_client.service_is_ready)
        assert _spin_until(
            executor,
            lambda: any(
                s.state == SystemStatus.HOMING and s.mission_id == 1 for s in statuses
            ),
        )
        task_status_pub.publish(
            TaskStatus(
                mission_id=1,
                mission_type=StartTask.Request.HOME,
                event=TaskStatus.EV_DONE,
                reason='',
            )
        )
        assert _spin_until(
            executor,
            lambda: any(
                s.state == SystemStatus.IDLE
                and s.last_event == SystemStatus.EVT_MISSION_DONE
                for s in statuses
            ),
        )

        future = cmd_client.call_async(
            SystemCommand.Request(cmd=SystemCommand.Request.START, param='')
        )
        assert _spin_until(executor, future.done)
        res = future.result()
        assert res.accepted is True
        assert res.message == ''

        assert _spin_until(
            executor,
            lambda: any(
                s.state == SystemStatus.RUNNING and s.mission_id == 7 for s in statuses
            ),
        )
    finally:
        executor.shutdown()
        peer_node.destroy_node()
        state_node.destroy_node()


def test_start_timeout_late_acceptance_sends_abort_and_keeps_idle():
    """가짜 StartTask가 타임아웃 후 늦게 수락할 때 TIMEOUT 기록·ABORT 전송·IDLE 유지를 검증한다."""
    state_node = StateManagerNode(
        parameter_overrides=[
            Parameter('enable_robot_monitor', Parameter.Type.BOOL, False),
            Parameter('start_task_timeout_s', Parameter.Type.DOUBLE, 0.3),
            Parameter('tick_period_s', Parameter.Type.DOUBLE, 0.05),
            Parameter('status_period_s', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    peer_node = Node('test_state_late_accept_peer')
    task_peer = Node('test_state_late_accept_task_peer')
    statuses: list[SystemStatus] = []
    control_cmds: list[int] = []
    task_status_pub = task_peer.create_publisher(
        TaskStatus,
        _fr5_name(TASK_STATUS_TOPIC),
        LATCHED_QOS,
    )

    def _on_task_start(req, res):
        if req.mission_type == StartTask.Request.HOME:
            res.accepted = True
            res.message = ''
            res.mission_id = 1
            return res
        if req.mission_type == StartTask.Request.PALLETIZING:
            # start_task_timeout_s(0.3s)보다 늦게 수락 응답을 돌려준다.
            time.sleep(0.6)
            res.accepted = True
            res.message = ''
            res.mission_id = 9
            return res
        res.accepted = False
        res.message = 'UNEXPECTED_MISSION'
        res.mission_id = 0
        return res

    def _on_task_control(req, res):
        control_cmds.append(int(req.cmd))
        res.accepted = True
        res.message = ''
        return res

    task_peer.create_service(StartTask, _fr5_name(TASK_START_SERVICE), _on_task_start)
    task_peer.create_service(TaskControl, _fr5_name(TASK_CONTROL_SERVICE), _on_task_control)
    peer_node.create_subscription(
        SystemStatus,
        _fr5_name(SYSTEM_STATUS_TOPIC),
        statuses.append,
        LATCHED_QOS,
    )
    cmd_client = peer_node.create_client(SystemCommand, _fr5_name(SYSTEM_COMMAND_SERVICE))

    executor = SingleThreadedExecutor()
    executor.add_node(state_node)
    executor.add_node(peer_node)
    task_executor = SingleThreadedExecutor()
    task_executor.add_node(task_peer)
    task_thread = threading.Thread(target=task_executor.spin, daemon=True)
    task_thread.start()

    try:
        assert _spin_until(executor, cmd_client.service_is_ready)
        assert _spin_until(
            executor,
            lambda: any(
                s.state == SystemStatus.HOMING and s.mission_id == 1 for s in statuses
            ),
        )
        task_status_pub.publish(
            TaskStatus(
                mission_id=1,
                mission_type=StartTask.Request.HOME,
                event=TaskStatus.EV_DONE,
                reason='',
            )
        )
        assert _spin_until(
            executor,
            lambda: any(
                s.state == SystemStatus.IDLE
                and s.last_event == SystemStatus.EVT_MISSION_DONE
                for s in statuses
            ),
        )

        base_idx = len(statuses)
        future = cmd_client.call_async(
            SystemCommand.Request(cmd=SystemCommand.Request.START, param='')
        )
        assert _spin_until(executor, future.done)
        assert future.result().accepted is True

        # 1) 타임아웃으로 COMMAND_REJECTED / TASK_TIMEOUT 및 IDLE 상태 확인
        assert _spin_until(
            executor,
            lambda: any(
                s.state == SystemStatus.IDLE
                and s.last_event == SystemStatus.EVT_COMMAND_REJECTED
                and s.message == REASON_TASK_TIMEOUT
                for s in statuses[base_idx:]
            ),
        )

        # 2) 지연된 수락 도착 후 TaskControl(ABORT) 전송 확인
        assert _spin_until(executor, lambda: TaskControl.Request.ABORT in control_cmds)

        # 3) ABORT 이후에도 상태는 IDLE로 유지됨을 확인
        assert all(s.state == SystemStatus.IDLE for s in statuses[base_idx:])
        assert statuses[-1].state == SystemStatus.IDLE
    finally:
        task_executor.shutdown()
        task_thread.join(timeout=2.0)
        executor.shutdown()
        task_peer.destroy_node()
        peer_node.destroy_node()
        state_node.destroy_node()
