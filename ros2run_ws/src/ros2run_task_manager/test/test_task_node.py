"""Integration tests for TaskManagerNode StartTask, TaskControl, and TaskStatus."""

import contextlib
import json
import math
import os
import threading
import time
from typing import Any, Optional

import pytest
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros2run_interfaces.msg import (
    DetectedObject3D,
    DetectedPallet,
    TaskStatus,
    TaskTarget,
)
from ros2run_interfaces.srv import (
    Detect,
    Gripper,
    MoveTo,
    Recover,
    StartTask,
    Stop,
    TaskControl,
)

from ros2run_task_manager.service_clients import (
    DETECT_SERVICE,
    GRIPPER_SERVICE,
    MOVE_TO_SERVICE,
    RECOVER_SERVICE,
    STOP_SERVICE,
)
from ros2run_task_manager.task_node import (
    CTRL_NO_ACTIVE_MISSION,
    CTRL_UNKNOWN_COMMAND,
    DEFAULT_NAMESPACE,
    EXECUTOR_NUM_THREADS,
    REASON_INTERNAL_ERROR,
    REJECT_BAD_PARAM,
    REJECT_BUSY,
    REJECT_GRIPPER_UNKNOWN,
    REJECT_NOT_IMPLEMENTED,
    REJECT_UNKNOWN_MISSION,
    START_TASK_SERVICE,
    TASK_CONTROL_SERVICE,
    TASK_STATUS_TOPIC,
    TASK_TARGET_TOPIC,
    TaskManagerNode,
)


def _fr5_name(relative_name: str) -> str:
    return f'{DEFAULT_NAMESPACE}/{relative_name}'


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """Initialize rclpy on an isolated localhost domain for node tests."""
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


def _valid_param_dict() -> dict[str, Any]:
    return {
        'poses.home.x': 0.0,
        'poses.home.y': -400.0,
        'poses.home.z': 300.0,
        'poses.home.rz': 0.0,
        'poses.observe_pick.x': -200.0,
        'poses.observe_pick.y': -250.0,
        'poses.observe_pick.z': 250.0,
        'poses.observe_pick.rz': 0.0,
        'poses.observe_place.x': 200.0,
        'poses.observe_place.y': -250.0,
        'poses.observe_place.z': 250.0,
        'poses.observe_place.rz': 0.0,
        'pallet.slot_offsets': [-25.0, -60.0, 25.0, -60.0, -25.0, -110.0, 25.0, -110.0],
        'pallet.layers': 2,
        'pallet.block_height': 25.0,
        'travel_z': 150.0,
        'grasp_depth': 10.0,
        'release_clearance': 2.0,
        'rz_offset': 0.0,
        'min_confidence': 0.5,
        'max_retries': 3,
        'speed_j': 30.0,
        'speed_l': 30.0,
        'speed_home': 15.0,
        'timeout_j_s': 1.0,
        'timeout_l_s': 1.0,
        'timeout_home_s': 1.0,
        'open_settle_s': 0.01,
        'abort_wait_s': 0.8,
        'detect_timeout_s': 1.0,
        'move_timeout_margin_s': 0.5,
        'gripper_timeout_s': 1.0,
        'recover_timeout_s': 1.0,
    }


def _make_param_overrides(
    *,
    overrides: Optional[dict[str, Any]] = None,
    omit: tuple[str, ...] = (),
) -> list[Parameter]:
    values = _valid_param_dict()
    if overrides:
        values.update(overrides)
    for key in omit:
        values.pop(key, None)
    return [Parameter(name, value=val) for name, val in values.items()]


def _wait_ready(*clients, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if all(client.service_is_ready() for client in clients):
            return
        time.sleep(0.02)
    for client in clients:
        assert client.service_is_ready()


def _wait_future(future, timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and not future.done():
        time.sleep(0.01)
    return future.done()


@contextlib.contextmanager
def _spinning(executor, on_shutdown=None):
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield
    finally:
        if on_shutdown is not None:
            on_shutdown()
        executor.shutdown(timeout_sec=1.0)
        thread.join(timeout=2.5)


class _FakeSystemServers:
    """Configurable fake control and perception servers for TaskManagerNode tests."""

    def __init__(self, node_name: str) -> None:
        self.node = Node(node_name)
        self.move_calls: list[Any] = []
        self.gripper_calls: list[int] = []
        self.recover_calls = 0
        self.stop_calls = 0
        self.detect_calls: list[int] = []

        self.move_entered = threading.Event()
        self.stop_received = threading.Event()
        self.move_release = threading.Event()
        self.move_release.set()

        self.move_handler = None
        self.move_result_code = MoveTo.Response.OK
        self.move_message = 'Arrived'
        self.gripper_open_state = Gripper.Response.GRIP_OPEN
        self.gripper_close_state = Gripper.Response.GRIP_HOLDING
        self.recover_result_code = Recover.Response.OK
        self.recover_message = 'Recovered'
        self.detect_pick_blocks = [
            DetectedObject3D(
                color='RED',
                x=100.0,
                y=-200.0,
                z=50.0,
                theta=10.0,
                confidence=0.95,
            )
        ]
        self.detect_pallet_markers = [
            DetectedPallet(
                color='RED',
                marker_id=3,
                x=220.0,
                y=-120.0,
                z=20.0,
                theta=0.0,
            )
        ]

        self._move_group = MutuallyExclusiveCallbackGroup()
        self._grip_group = MutuallyExclusiveCallbackGroup()
        self._recover_group = MutuallyExclusiveCallbackGroup()
        self._stop_group = MutuallyExclusiveCallbackGroup()
        self._detect_group = MutuallyExclusiveCallbackGroup()

        self.node.create_service(
            MoveTo,
            _fr5_name(MOVE_TO_SERVICE),
            self._on_move_to,
            callback_group=self._move_group,
        )
        self.node.create_service(
            Gripper,
            _fr5_name(GRIPPER_SERVICE),
            self._on_gripper,
            callback_group=self._grip_group,
        )
        self.node.create_service(
            Recover,
            _fr5_name(RECOVER_SERVICE),
            self._on_recover,
            callback_group=self._recover_group,
        )
        self.node.create_service(
            Stop,
            _fr5_name(STOP_SERVICE),
            self._on_stop,
            callback_group=self._stop_group,
        )
        self.node.create_service(
            Detect,
            _fr5_name(DETECT_SERVICE),
            self._on_detect,
            callback_group=self._detect_group,
        )

    def _on_move_to(self, req, res):
        self.move_calls.append((req.x, req.y, req.z, req.rz, req.mode))
        self.move_entered.set()
        self.move_release.wait(timeout=5.0)
        if self.move_handler is not None:
            return self.move_handler(req, res)
        res.result_code = self.move_result_code
        res.message = self.move_message
        return res

    def _on_gripper(self, req, res):
        self.gripper_calls.append(int(req.cmd))
        res.result_code = Gripper.Response.OK
        if int(req.cmd) == Gripper.Request.OPEN:
            res.grip_state = self.gripper_open_state
            res.message = 'Opened'
        else:
            res.grip_state = self.gripper_close_state
            res.message = 'Closed'
        return res

    def _on_recover(self, _req, res):
        self.recover_calls += 1
        res.result_code = self.recover_result_code
        res.message = self.recover_message
        return res

    def _on_stop(self, _req, res):
        self.stop_calls += 1
        self.stop_received.set()
        res.result_code = Stop.Response.OK
        res.message = 'Stopped'
        return res

    def _on_detect(self, req, res):
        self.detect_calls.append(int(req.scene))
        res.success = True
        res.message = 'ok'
        if int(req.scene) == Detect.Request.PICK:
            res.blocks = list(self.detect_pick_blocks)
        else:
            res.pallets = list(self.detect_pallet_markers)
        return res

    def release_all(self) -> None:
        """Unblock any pending server waits before executor shutdown."""
        self.move_release.set()


class _StatusCollector:
    """Thread-safe TaskStatus subscriber helper for integration tests."""

    def __init__(self, node: Node) -> None:
        self.messages: list[TaskStatus] = []
        self._cond = threading.Condition(threading.RLock())
        sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            TaskStatus,
            _fr5_name(TASK_STATUS_TOPIC),
            self._on_status,
            sub_qos,
        )

    def _on_status(self, msg: TaskStatus) -> None:
        with self._cond:
            self.messages.append(msg)
            self._cond.notify_all()

    def wait_for(self, predicate, *, timeout_s: float = 4.0) -> TaskStatus:
        """Wait until any received TaskStatus satisfies predicate and return it."""
        with self._cond:
            ok = self._cond.wait_for(
                lambda: any(predicate(msg) for msg in self.messages),
                timeout=timeout_s,
            )
            assert ok
            for msg in self.messages:
                if predicate(msg):
                    return msg
        raise AssertionError('Unreachable')

    def wait_count(
        self, predicate, count: int, *, timeout_s: float = 4.0
    ) -> list[TaskStatus]:
        """Wait until at least count received TaskStatus messages match predicate."""
        with self._cond:
            ok = self._cond.wait_for(
                lambda: sum(1 for msg in self.messages if predicate(msg)) >= count,
                timeout=timeout_s,
            )
            assert ok
            return [msg for msg in self.messages if predicate(msg)]

    def snapshot(self) -> list[TaskStatus]:
        """Return a shallow copy of received TaskStatus messages."""
        with self._cond:
            return list(self.messages)


@contextlib.contextmanager
def _running_task_node(
    name_prefix: str,
    *,
    status_publish_period_s: float = 60.0,
    param_overrides: Optional[dict[str, Any]] = None,
):
    """Spin TaskManagerNode, fake servers, and a peer test node together."""
    task_node = TaskManagerNode(
        status_publish_period_s=status_publish_period_s,
        parameter_overrides=_make_param_overrides(overrides=param_overrides),
    )
    servers = _FakeSystemServers(f'{name_prefix}_servers')
    peer = Node(f'{name_prefix}_peer')
    collector = _StatusCollector(peer)

    start_client = peer.create_client(
        StartTask, _fr5_name(START_TASK_SERVICE)
    )
    control_client = peer.create_client(
        TaskControl, _fr5_name(TASK_CONTROL_SERVICE)
    )

    task_exec = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
    task_exec.add_node(task_node)
    server_exec = MultiThreadedExecutor(num_threads=5)
    server_exec.add_node(servers.node)
    peer_exec = SingleThreadedExecutor()
    peer_exec.add_node(peer)

    try:
        with (
            _spinning(task_exec, on_shutdown=task_node.request_shutdown),
            _spinning(server_exec, on_shutdown=servers.release_all),
            _spinning(peer_exec),
        ):
            _wait_ready(
                start_client,
                control_client,
                task_node._control._move_client,
                task_node._control._gripper_client,
                task_node._control._recover_client,
                task_node._control._stop_client,
                task_node._perception._detect_client,
            )
            deadline = time.monotonic() + 3.0
            while (
                time.monotonic() < deadline
                and task_node._status_pub.get_subscription_count() < 1
            ):
                time.sleep(0.02)
            assert task_node._status_pub.get_subscription_count() >= 1
            yield (task_node, servers, peer, collector, start_client, control_client)
    finally:
        servers.release_all()
        peer.destroy_node()
        servers.node.destroy_node()
        task_node.destroy_node()


def _call_start(
    client,
    mission_type: int,
    param: str = '',
) -> StartTask.Response:
    fut = client.call_async(
        StartTask.Request(mission_type=int(mission_type), param=param)
    )
    assert _wait_future(fut)
    return fut.result()


def _call_control(client, cmd: int) -> TaskControl.Response:
    fut = client.call_async(TaskControl.Request(cmd=int(cmd)))
    assert _wait_future(fut)
    return fut.result()


# =============================================================================
# [N1 ~ N11 통합 테스트]
# =============================================================================


@pytest.mark.parametrize(
    'overrides, omit',
    [
        ({'poses.home.x': math.nan}, ()),
        (
            {
                'pallet.slot_offsets': [
                    math.nan, -60.0, 25.0, -60.0, -25.0, -110.0, 25.0, -110.0,
                ]
            },
            (),
        ),
        ({'detect_timeout_s': math.nan}, ()),
        (None, ('travel_z',)),
        (None, ('poses.observe_pick.z',)),
        (None, ('pallet.slot_offsets',)),
    ],
)
def test_n1_nan_or_missing_parameter_fails_startup(overrides, omit):
    """Verify N1: TaskManagerNode raises ValueError on .nan or missing parameters."""
    with pytest.raises(ValueError):
        TaskManagerNode(
            parameter_overrides=_make_param_overrides(
                overrides=overrides, omit=omit
            )
        )


def test_n2_place_one_at_startup_rejected_as_gripper_unknown():
    """Verify N2: PLACE_ONE right after startup returns GRIPPER_UNKNOWN and id=0."""
    with _running_task_node('n2') as (_node, _srv, _peer, _col, start_cli, _ctrl):
        res = _call_start(
            start_cli,
            StartTask.Request.PLACE_ONE,
            json.dumps({'color': 'RED', 'marker_id': 3}),
        )
        assert res.accepted is False
        assert res.message == REJECT_GRIPPER_UNKNOWN
        assert res.mission_id == 0


def test_n3_home_succeeds_and_enables_subsequent_place_one():
    """Verify N3: HOME completes with EV_DONE and opens gripper for PLACE_ONE."""
    with _running_task_node('n3') as (_node, _srv, _peer, col, start_cli, _ctrl):
        res_home = _call_start(start_cli, StartTask.Request.HOME)
        assert res_home.accepted is True
        assert res_home.mission_id == 1

        done_msg = col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )
        assert done_msg.step == TaskStatus.STEP_RETURN_HOME
        assert done_msg.total == 0
        assert done_msg.placed_count == 0

        res_place = _call_start(
            start_cli,
            StartTask.Request.PLACE_ONE,
            json.dumps({'color': 'RED', 'marker_id': 3}),
        )
        assert res_place.accepted is True
        assert res_place.mission_id == 2
        col.wait_for(
            lambda m: m.mission_id == 2 and m.event == TaskStatus.EV_DONE
        )


def test_n4_place_one_publishes_steps_in_order_and_finishes_done():
    """Verify N4: PLACE_ONE emits steps in order, updates placed arrays, and finishes."""
    with _running_task_node('n4') as (_node, _srv, _peer, col, start_cli, _ctrl):
        assert _call_start(start_cli, StartTask.Request.HOME).accepted is True
        col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )

        res = _call_start(
            start_cli,
            StartTask.Request.PLACE_ONE,
            json.dumps({'color': 'RED', 'marker_id': 3}),
        )
        assert res.accepted is True
        assert res.mission_id == 2

        done_msg = col.wait_for(
            lambda m: m.mission_id == 2 and m.event == TaskStatus.EV_DONE
        )
        assert done_msg.step == TaskStatus.STEP_RETURN_HOME
        assert list(done_msg.placed_colors) == ['RED']
        assert list(done_msg.placed_marker_ids) == [3]
        assert done_msg.placed_count == 1
        assert done_msg.total == 1

        m2_msgs = [m for m in col.snapshot() if m.mission_id == 2]
        observed_steps: list[int] = []
        for msg in m2_msgs:
            if not observed_steps or observed_steps[-1] != msg.step:
                observed_steps.append(msg.step)
        assert observed_steps == [
            TaskStatus.STEP_NONE,
            TaskStatus.STEP_OBSERVE,
            TaskStatus.STEP_DETECT,
            TaskStatus.STEP_OBSERVE,
            TaskStatus.STEP_DETECT,
            TaskStatus.STEP_APPROACH,
            TaskStatus.STEP_GRASP,
            TaskStatus.STEP_RETREAT,
            TaskStatus.STEP_PLACE,
            TaskStatus.STEP_VERIFY,
            TaskStatus.STEP_RETURN_HOME,
        ]


def test_n5_start_task_while_busy_rejected():
    """Verify N5: StartTask during an active mission returns BUSY and mission_id=0."""
    with _running_task_node('n5') as (_node, servers, _peer, col, start_cli, _ctrl):
        servers.move_release.clear()
        res1 = _call_start(start_cli, StartTask.Request.HOME)
        assert res1.accepted is True
        assert res1.mission_id == 1
        assert servers.move_entered.wait(timeout=3.0)

        res2 = _call_start(start_cli, StartTask.Request.HOME)
        assert res2.accepted is False
        assert res2.message == REJECT_BUSY
        assert res2.mission_id == 0

        servers.release_all()
        col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )


def test_n6_rejects_unimplemented_unknown_and_bad_param():
    """Verify N6: MANUAL, invalid mission_type, and bad param are rejected."""
    with _running_task_node('n6') as (_node, _srv, _peer, col, start_cli, _ctrl):
        res = _call_start(start_cli, StartTask.Request.MANUAL)
        assert res.accepted is False
        assert res.message == REJECT_NOT_IMPLEMENTED
        assert res.mission_id == 0

        for bad_type in (0, 99):
            res = _call_start(start_cli, bad_type)
            assert res.accepted is False
            assert res.message == REJECT_UNKNOWN_MISSION
            assert res.mission_id == 0

        assert _call_start(start_cli, StartTask.Request.HOME).accepted is True
        col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )

        for bad_param in (
            '{not json',
            json.dumps({'color': 'BLACK', 'marker_id': 1}),
            json.dumps({'color': 'RED', 'marker_id': -1}),
            json.dumps({'color': 'RED'}),
        ):
            res = _call_start(
                start_cli, StartTask.Request.PLACE_ONE, bad_param
            )
            assert res.accepted is False
            assert res.message == REJECT_BAD_PARAM
            assert res.mission_id == 0


def test_n7_stop_during_slow_move_replies_promptly_and_ends_stopped():
    """Verify N7: TaskControl(STOP) replies before MoveTo completes and ends EV_STOPPED."""
    with _running_task_node('n7') as (
        _node,
        servers,
        _peer,
        col,
        start_cli,
        ctrl_cli,
    ):
        move_delay_s = 0.7

        def _delayed_move(_req, res):
            time.sleep(move_delay_s)
            res.result_code = MoveTo.Response.OK
            res.message = 'Arrived'
            return res

        servers.move_handler = _delayed_move
        res_start = _call_start(start_cli, StartTask.Request.HOME)
        assert res_start.accepted is True
        assert servers.move_entered.wait(timeout=3.0)

        t0 = time.monotonic()
        res_ctrl = _call_control(ctrl_cli, TaskControl.Request.STOP)
        ctrl_elapsed = time.monotonic() - t0

        assert res_ctrl.accepted is True
        assert res_ctrl.message == ''
        assert ctrl_elapsed < move_delay_s / 2
        assert servers.stop_received.wait(timeout=2.0)
        assert servers.stop_calls == 1

        stopped_msg = col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_STOPPED
        )
        assert stopped_msg.reason == ''


def test_n8_interference_estop_followed_by_abort_stops_without_extra_motion():
    """Verify N8: FAILED/ESTOP + TaskControl(ABORT) ends EV_STOPPED/ESTOP cleanly."""
    with _running_task_node('n8') as (
        _node,
        servers,
        _peer,
        col,
        start_cli,
        ctrl_cli,
    ):
        assert _call_start(start_cli, StartTask.Request.HOME).accepted is True
        col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )

        moves_before = len(servers.move_calls)
        grips_before = len(servers.gripper_calls)
        estop_seen = threading.Event()

        def _estop_move(_req, res):
            res.result_code = MoveTo.Response.FAILED
            res.message = 'ESTOP'
            estop_seen.set()
            return res

        servers.move_handler = _estop_move
        res_place = _call_start(
            start_cli,
            StartTask.Request.PLACE_ONE,
            json.dumps({'color': 'RED', 'marker_id': 3}),
        )
        assert res_place.accepted is True
        assert res_place.mission_id == 2
        assert estop_seen.wait(timeout=3.0)

        res_abort = _call_control(ctrl_cli, TaskControl.Request.ABORT)
        assert res_abort.accepted is True
        assert res_abort.message == ''

        stopped_msg = col.wait_for(
            lambda m: m.mission_id == 2 and m.event == TaskStatus.EV_STOPPED
        )
        assert stopped_msg.reason == 'ESTOP'
        assert len(servers.move_calls) == moves_before + 1
        assert len(servers.gripper_calls) == grips_before


def test_n9_task_control_when_idle_and_unknown_command():
    """Verify N9: idle STOP returns NO_ACTIVE_MISSION; unknown cmd returns rejected."""
    with _running_task_node('n9') as (
        _node,
        servers,
        _peer,
        _col,
        _start_cli,
        ctrl_cli,
    ):
        res_idle = _call_control(ctrl_cli, TaskControl.Request.STOP)
        assert res_idle.accepted is True
        assert res_idle.message == CTRL_NO_ACTIVE_MISSION
        assert servers.stop_received.wait(timeout=2.0)

        for bad_cmd in (0, 1, 99):
            res_bad = _call_control(ctrl_cli, bad_cmd)
            assert res_bad.accepted is False
            assert res_bad.message == CTRL_UNKNOWN_COMMAND


def test_n10_terminal_status_republished_at_1hz():
    """Verify N10: terminal TaskStatus keeps republishing at 1 Hz."""
    with _running_task_node(
        'n10', status_publish_period_s=1.0
    ) as (_node, _srv, _peer, col, start_cli, _ctrl):
        assert _call_start(start_cli, StartTask.Request.HOME).accepted is True
        col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )

        done_msgs = col.wait_count(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE,
            2,
            timeout_s=3.0,
        )
        assert len(done_msgs) >= 2


def test_n11_unexpected_runner_exception_publishes_internal_error_and_recovers():
    """Verify N11: unexpected MissionRunner error emits EV_ERROR and clears busy."""
    with _running_task_node('n11') as (
        task_node,
        _srv,
        _peer,
        col,
        start_cli,
        _ctrl,
    ):
        original_run_home = task_node._runner.run_home

        def _crashing_run_home(_stop, _abort):
            raise RuntimeError('simulated runner crash')

        task_node._runner.run_home = _crashing_run_home  # type: ignore[method-assign]
        res1 = _call_start(start_cli, StartTask.Request.HOME)
        assert res1.accepted is True
        assert res1.mission_id == 1

        err_msg = col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_ERROR
        )
        assert err_msg.reason == REASON_INTERNAL_ERROR

        task_node._runner.run_home = original_run_home  # type: ignore[method-assign]
        res2 = _call_start(start_cli, StartTask.Request.HOME)
        assert res2.accepted is True
        assert res2.mission_id == 2
        col.wait_for(
            lambda m: m.mission_id == 2 and m.event == TaskStatus.EV_DONE
        )


def test_palletizing_accepted_updates_total_and_finishes_done():
    """N1: grip OPEN 상태에서 PALLETIZING 수락 후 total이 0에서 계산값으로 갱신되고 EV_DONE으로 끝난다."""
    with _running_task_node('pallet_n1') as (
        _node,
        servers,
        _peer,
        col,
        start_cli,
        _ctrl,
    ):
        assert _call_start(start_cli, StartTask.Request.HOME).accepted is True
        col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )

        servers.detect_pallet_markers = [
            DetectedPallet(
                color='RED', marker_id=1, x=400.0, y=200.0, z=-24.5, theta=0.0
            ),
            DetectedPallet(
                color='BLUE', marker_id=2, x=450.0, y=250.0, z=-24.5, theta=90.0
            ),
        ]
        servers.detect_pick_blocks = [
            DetectedObject3D(
                color='RED', x=400.0, y=-250.0, z=0.5, theta=10.0, confidence=0.95
            ),
            DetectedObject3D(
                color='BLUE', x=450.0, y=-200.0, z=0.5, theta=-30.0, confidence=0.90
            ),
        ]

        res = _call_start(start_cli, StartTask.Request.PALLETIZING)
        assert res.accepted is True
        assert res.mission_id == 2

        done_msg = col.wait_for(
            lambda m: m.mission_id == 2 and m.event == TaskStatus.EV_DONE,
            timeout_s=6.0,
        )
        m2_totals = [
            msg.total for msg in col.snapshot() if msg.mission_id == 2
        ]
        assert m2_totals[0] == 0
        assert 2 in m2_totals
        assert done_msg.total == 2
        assert done_msg.placed_count == 2
        assert list(done_msg.placed_colors) == ['RED', 'BLUE']
        assert list(done_msg.placed_marker_ids) == [1, 2]


def test_n12_mission_publishes_task_target_with_mission_id():
    """미션 실행 중 /fr5/task/target에 현재 mission_id가 담긴 TaskTarget이 발행된다."""
    with _running_task_node('n12') as (
        task_node,
        _servers,
        peer,
        col,
        start_cli,
        _ctrl,
    ):
        targets: list[TaskTarget] = []
        target_cond = threading.Condition()

        def _on_target(msg: TaskTarget) -> None:
            with target_cond:
                targets.append(msg)
                target_cond.notify_all()

        sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        peer.create_subscription(
            TaskTarget,
            _fr5_name(TASK_TARGET_TOPIC),
            _on_target,
            sub_qos,
        )
        deadline = time.monotonic() + 3.0
        while (
            time.monotonic() < deadline
            and task_node._target_pub.get_subscription_count() < 1
        ):
            time.sleep(0.02)
        assert task_node._target_pub.get_subscription_count() >= 1

        res = _call_start(start_cli, StartTask.Request.HOME)
        assert res.accepted is True
        assert res.mission_id == 1

        col.wait_for(
            lambda m: m.mission_id == 1 and m.event == TaskStatus.EV_DONE
        )
        with target_cond:
            ok = target_cond.wait_for(
                lambda: len(targets) >= 2,
                timeout=3.0,
            )
            assert ok
            snapshot = list(targets)

        assert all(msg.mission_id == 1 for msg in snapshot)
        assert snapshot[0].active is True
        assert snapshot[-1].active is False
