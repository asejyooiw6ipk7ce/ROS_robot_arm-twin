"""Unit and ROS 2 integration tests for ControlClient and PerceptionClient."""

import contextlib
import os
import threading
import time

import pytest
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from ros2run_interfaces.msg import DetectedObject3D, DetectedPallet
from ros2run_interfaces.srv import Detect, Gripper, MoveTo, Recover, Stop

from ros2run_task_manager.service_clients import (
    ControlClient,
    DETECT_SERVICE,
    ERR_CLIENT_TIMEOUT,
    ERR_SERVICE_CALL_FAILED,
    ERR_SERVICE_UNAVAILABLE,
    GRIPPER_SERVICE,
    MOVE_TO_SERVICE,
    MSG_STOP_REQUESTED,
    PerceptionClient,
    RECOVER_SERVICE,
    STOP_SERVICE,
    block_from_msg,
    build_detect_request,
    build_gripper_request,
    build_move_to_request,
    detect_result_from_response,
    grip_result_from_response,
    marker_from_msg,
    move_result_from_response,
    recover_result_from_response,
)
from ros2run_task_manager.task_config import ClientTimeouts
from ros2run_task_manager.task_constants import (
    GripperCmd,
    GripState,
    MoveMode,
    ResultCode,
    Scene,
)
from ros2run_task_manager.task_types import (
    Block,
    DetectResult,
    GripResult,
    Marker,
    MoveResult,
    Pose,
)


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """Initialize rclpy on an isolated localhost domain for client tests."""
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


def _make_timeouts(
    *,
    detect_timeout_s: float = 1.0,
    move_timeout_margin_s: float = 0.5,
    gripper_timeout_s: float = 1.0,
    recover_timeout_s: float = 1.0,
) -> ClientTimeouts:
    return ClientTimeouts(
        detect_timeout_s=detect_timeout_s,
        move_timeout_margin_s=move_timeout_margin_s,
        gripper_timeout_s=gripper_timeout_s,
        recover_timeout_s=recover_timeout_s,
    )


def _fr5_name(relative_name: str) -> str:
    return f'/fr5/{relative_name}'


def _wait_ready(*clients, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if all(client.service_is_ready() for client in clients):
            return
        time.sleep(0.02)
    for client in clients:
        assert client.service_is_ready()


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


# =============================================================================
# [1. 순수 변환 함수 테스트] rclpy 실행 없이 요청 생성 및 응답 변환 검증
# =============================================================================


def test_build_requests_populate_expected_fields():
    """Verify request builder functions copy pose, mode, speed, timeout, cmd, and scene."""
    move_req = build_move_to_request(
        Pose(100.5, -200.25, 150.0, 45.0),
        MoveMode.L,
        30.0,
        12.5,
    )
    assert move_req.x == pytest.approx(100.5)
    assert move_req.y == pytest.approx(-200.25)
    assert move_req.z == pytest.approx(150.0)
    assert move_req.rz == pytest.approx(45.0)
    assert move_req.mode == MoveTo.Request.MODE_L
    assert move_req.speed == pytest.approx(30.0)
    assert move_req.timeout_s == pytest.approx(12.5)

    grip_req = build_gripper_request(GripperCmd.CLOSE)
    assert grip_req.cmd == Gripper.Request.CLOSE
    assert grip_req.pos == pytest.approx(0.0)

    detect_req = build_detect_request(Scene.PALLET)
    assert detect_req.scene == Detect.Request.PALLET


def test_move_and_recover_result_conversions_handle_normal_and_unknown_codes():
    """Verify MoveTo and Recover response conversions handle valid and invalid codes."""
    ok_resp = MoveTo.Response(result_code=MoveTo.Response.OK, message='Arrived')
    assert move_result_from_response(ok_resp) == MoveResult(
        ResultCode.OK, 'Arrived'
    )

    rej_resp = MoveTo.Response(
        result_code=MoveTo.Response.REJECTED, message='Out of bounds'
    )
    assert move_result_from_response(rej_resp) == MoveResult(
        ResultCode.REJECTED, 'Out of bounds'
    )

    unknown_move = MoveTo.Response(result_code=99, message='weird')
    res_unknown = move_result_from_response(unknown_move)
    assert res_unknown.code == ResultCode.FAILED
    assert 'weird' in res_unknown.message
    assert '99' in res_unknown.message

    ok_rec = Recover.Response(result_code=Recover.Response.OK, message='Recovered')
    assert recover_result_from_response(ok_rec) == MoveResult(
        ResultCode.OK, 'Recovered'
    )

    bad_rec = Recover.Response(result_code=MoveTo.Response.STOPPED, message='unexpected')
    res_bad_rec = recover_result_from_response(bad_rec)
    assert res_bad_rec.code == ResultCode.FAILED
    assert 'unexpected' in res_bad_rec.message
    assert str(MoveTo.Response.STOPPED) in res_bad_rec.message


def test_grip_result_conversion_handles_normal_and_unknown_values():
    """Verify Gripper response conversion normalizes valid and out-of-range fields."""
    ok_resp = Gripper.Response(
        result_code=Gripper.Response.OK,
        grip_state=Gripper.Response.GRIP_HOLDING,
        message='Holding',
    )
    assert grip_result_from_response(ok_resp) == GripResult(
        ResultCode.OK, GripState.HOLDING, 'Holding'
    )

    bad_resp = Gripper.Response(
        result_code=77,
        grip_state=88,
        message='corrupt',
    )
    res_bad = grip_result_from_response(bad_resp)
    assert res_bad.code == ResultCode.FAILED
    assert res_bad.grip_state == GripState.UNKNOWN
    assert 'corrupt' in res_bad.message
    assert '77' in res_bad.message
    assert '88' in res_bad.message


def test_detect_result_conversion_maps_blocks_and_markers():
    """Verify DetectedObject3D, DetectedPallet, and Detect responses convert accurately."""
    block_msg = DetectedObject3D(
        color='RED', x=10.0, y=20.0, z=30.0, theta=-15.0, confidence=0.875
    )
    pallet_msg = DetectedPallet(
        color='BLUE', marker_id=4, x=250.0, y=-100.0, z=5.0, theta=12.0
    )
    assert block_from_msg(block_msg) == Block(
        color='RED', x=10.0, y=20.0, z=30.0, theta=-15.0, confidence=pytest.approx(0.875)
    )
    assert marker_from_msg(pallet_msg) == Marker(
        color='BLUE', marker_id=4, x=250.0, y=-100.0, z=5.0, theta=12.0
    )

    resp = Detect.Response(
        success=True,
        message='ok',
        blocks=[block_msg],
        pallets=[pallet_msg],
    )
    converted = detect_result_from_response(resp)
    assert converted.success is True
    assert converted.message == 'ok'
    assert len(converted.blocks) == 1
    assert converted.blocks[0].color == 'RED'
    assert converted.blocks[0].confidence == pytest.approx(0.875)
    assert converted.pallets == (
        Marker(color='BLUE', marker_id=4, x=250.0, y=-100.0, z=5.0, theta=12.0),
    )


# =============================================================================
# [2. ROS 2 서비스 클라이언트 통합 테스트] C1 ~ C7
# =============================================================================


def test_c1_control_clients_deliver_requests_and_return_ok():
    """Verify C1: MoveTo, Gripper, and Recover forward requests and return OK results."""
    client_node = Node('test_c1_client', namespace='/fr5')
    server_node = Node('test_c1_server')
    client_group = MutuallyExclusiveCallbackGroup()
    control = ControlClient(
        client_node,
        client_group,
        _make_timeouts(),
        threading.Lock(),
        lambda: False,
    )

    captured_move: list[tuple[float, float, float, float, int, float, float]] = []
    captured_grip: list[tuple[int, float]] = []
    recover_calls = 0

    def _on_move(req, res):
        captured_move.append((
            req.x,
            req.y,
            req.z,
            req.rz,
            req.mode,
            req.speed,
            req.timeout_s,
        ))
        res.result_code = MoveTo.Response.OK
        res.message = 'Arrived'
        return res

    def _on_grip(req, res):
        captured_grip.append((req.cmd, req.pos))
        res.result_code = Gripper.Response.OK
        res.grip_state = Gripper.Response.GRIP_HOLDING
        res.message = 'Holding'
        return res

    def _on_recover(_req, res):
        nonlocal recover_calls
        recover_calls += 1
        res.result_code = Recover.Response.OK
        res.message = 'Recovered'
        return res

    server_node.create_service(MoveTo, _fr5_name(MOVE_TO_SERVICE), _on_move)
    server_node.create_service(Gripper, _fr5_name(GRIPPER_SERVICE), _on_grip)
    server_node.create_service(Recover, _fr5_name(RECOVER_SERVICE), _on_recover)

    client_exec = MultiThreadedExecutor(num_threads=2)
    client_exec.add_node(client_node)
    server_exec = SingleThreadedExecutor()
    server_exec.add_node(server_node)

    try:
        with (
            _spinning(client_exec, on_shutdown=control.request_shutdown),
            _spinning(server_exec),
        ):
            _wait_ready(
                control._move_client,
                control._gripper_client,
                control._recover_client,
            )

            move_res = control.move_to(
                Pose(120.0, -240.0, 180.0, 15.0),
                MoveMode.J,
                35.0,
                10.0,
            )
            assert move_res == MoveResult(ResultCode.OK, 'Arrived')
            assert len(captured_move) == 1
            assert captured_move[0][:5] == (120.0, -240.0, 180.0, 15.0, MoveMode.J)
            assert captured_move[0][5] == pytest.approx(35.0)
            assert captured_move[0][6] == pytest.approx(10.0)

            grip_res = control.gripper(GripperCmd.CLOSE)
            assert grip_res == GripResult(
                ResultCode.OK, GripState.HOLDING, 'Holding'
            )
            assert captured_grip == [(Gripper.Request.CLOSE, 0.0)]

            rec_res = control.recover()
            assert rec_res == MoveResult(ResultCode.OK, 'Recovered')
            assert recover_calls == 1
    finally:
        server_node.destroy_node()
        client_node.destroy_node()


def test_c2_unavailable_servers_return_failed_immediately():
    """Verify C2: missing servers return SERVICE_UNAVAILABLE without waiting for timeout."""
    client_node = Node('test_c2_client', namespace='/fr5')
    client_group = MutuallyExclusiveCallbackGroup()
    timeouts = _make_timeouts(
        detect_timeout_s=1.0,
        move_timeout_margin_s=0.5,
        gripper_timeout_s=1.0,
        recover_timeout_s=1.0,
    )
    control = ControlClient(
        client_node,
        client_group,
        timeouts,
        threading.Lock(),
        lambda: False,
    )
    perception = PerceptionClient(client_node, client_group, timeouts)

    client_exec = MultiThreadedExecutor(num_threads=2)
    client_exec.add_node(client_node)

    def _shutdown_clients() -> None:
        control.request_shutdown()
        perception.request_shutdown()

    try:
        with _spinning(client_exec, on_shutdown=_shutdown_clients):
            t0 = time.monotonic()
            move_res = control.move_to(
                Pose(0.0, -300.0, 200.0, 0.0), MoveMode.J, 20.0, 0.5
            )
            grip_res = control.gripper(GripperCmd.OPEN)
            rec_res = control.recover()
            det_res = perception.detect(Scene.PICK)
            elapsed = time.monotonic() - t0

            assert elapsed < 0.5
            assert move_res == MoveResult(ResultCode.FAILED, ERR_SERVICE_UNAVAILABLE)
            assert grip_res == GripResult(
                ResultCode.FAILED, GripState.UNKNOWN, ERR_SERVICE_UNAVAILABLE
            )
            assert rec_res == MoveResult(ResultCode.FAILED, ERR_SERVICE_UNAVAILABLE)
            assert det_res == DetectResult(
                success=False, message=ERR_SERVICE_UNAVAILABLE
            )
    finally:
        client_node.destroy_node()


def test_c3_slow_move_times_out_and_removes_pending_request():
    """Verify C3: slow MoveTo returns TIMEOUT/CLIENT_TIMEOUT and clears pending requests."""
    client_node = Node('test_c3_client', namespace='/fr5')
    server_node = Node('test_c3_server')
    client_group = MutuallyExclusiveCallbackGroup()
    timeouts = _make_timeouts(move_timeout_margin_s=0.15)
    control = ControlClient(
        client_node,
        client_group,
        timeouts,
        threading.Lock(),
        lambda: False,
    )

    move_entered = threading.Event()
    release_gate = threading.Event()

    def _slow_move(_req, res):
        move_entered.set()
        release_gate.wait(timeout=5.0)
        res.result_code = MoveTo.Response.OK
        res.message = 'Too late'
        return res

    server_node.create_service(MoveTo, _fr5_name(MOVE_TO_SERVICE), _slow_move)

    client_exec = MultiThreadedExecutor(num_threads=2)
    client_exec.add_node(client_node)
    server_exec = MultiThreadedExecutor(num_threads=2)
    server_exec.add_node(server_node)

    try:
        with (
            _spinning(client_exec, on_shutdown=control.request_shutdown),
            _spinning(server_exec, on_shutdown=release_gate.set),
        ):
            _wait_ready(control._move_client)

            res = control.move_to(
                Pose(0.0, -300.0, 200.0, 0.0), MoveMode.J, 20.0, 0.15
            )
            assert move_entered.is_set()
            assert res == MoveResult(ResultCode.TIMEOUT, ERR_CLIENT_TIMEOUT)
            assert len(control._move_client._pending_requests) == 0
    finally:
        release_gate.set()
        server_node.destroy_node()
        client_node.destroy_node()


def test_c4_stop_requested_skips_move_and_gripper_calls():
    """Verify C4: is_stop_requested()=True skips sending MoveTo and Gripper requests."""
    client_node = Node('test_c4_client', namespace='/fr5')
    server_node = Node('test_c4_server')
    client_group = MutuallyExclusiveCallbackGroup()
    stop_requested = True
    control = ControlClient(
        client_node,
        client_group,
        _make_timeouts(),
        threading.Lock(),
        lambda: stop_requested,
    )

    received_calls: list[str] = []

    def _on_move(_req, res):
        received_calls.append('move_to')
        res.result_code = MoveTo.Response.OK
        return res

    def _on_grip(_req, res):
        received_calls.append('gripper')
        res.result_code = Gripper.Response.OK
        res.grip_state = Gripper.Response.GRIP_OPEN
        return res

    server_node.create_service(MoveTo, _fr5_name(MOVE_TO_SERVICE), _on_move)
    server_node.create_service(Gripper, _fr5_name(GRIPPER_SERVICE), _on_grip)

    client_exec = MultiThreadedExecutor(num_threads=2)
    client_exec.add_node(client_node)
    server_exec = SingleThreadedExecutor()
    server_exec.add_node(server_node)

    try:
        with (
            _spinning(client_exec, on_shutdown=control.request_shutdown),
            _spinning(server_exec),
        ):
            _wait_ready(control._move_client, control._gripper_client)

            move_res = control.move_to(
                Pose(0.0, -300.0, 200.0, 0.0), MoveMode.J, 20.0, 5.0
            )
            grip_res = control.gripper(GripperCmd.CLOSE)

            assert move_res == MoveResult(ResultCode.STOPPED, MSG_STOP_REQUESTED)
            assert grip_res == GripResult(
                ResultCode.STOPPED, GripState.UNKNOWN, MSG_STOP_REQUESTED
            )
            assert received_calls == []
    finally:
        server_node.destroy_node()
        client_node.destroy_node()


def test_c5_perception_detect_normal_and_unavailable():
    """Verify C5: PerceptionClient converts blocks/pallets and handles missing server."""
    missing_node = Node('test_c5_missing_client', namespace='/fr5')
    missing_group = MutuallyExclusiveCallbackGroup()
    missing_perception = PerceptionClient(
        missing_node, missing_group, _make_timeouts()
    )
    missing_exec = MultiThreadedExecutor(num_threads=2)
    missing_exec.add_node(missing_node)

    try:
        with _spinning(
            missing_exec, on_shutdown=missing_perception.request_shutdown
        ):
            missing_res = missing_perception.detect(Scene.PICK)
            assert missing_res == DetectResult(
                success=False, message=ERR_SERVICE_UNAVAILABLE
            )
    finally:
        missing_node.destroy_node()

    client_node = Node('test_c5_client', namespace='/fr5')
    server_node = Node('test_c5_server')
    client_group = MutuallyExclusiveCallbackGroup()
    perception = PerceptionClient(client_node, client_group, _make_timeouts())
    captured_scenes: list[int] = []

    def _on_detect(req, res):
        captured_scenes.append(int(req.scene))
        res.success = True
        res.message = 'detected'
        res.blocks = [
            DetectedObject3D(
                color='GREEN',
                x=11.0,
                y=22.0,
                z=33.0,
                theta=5.0,
                confidence=0.9,
            )
        ]
        res.pallets = [
            DetectedPallet(
                color='GREEN',
                marker_id=2,
                x=200.0,
                y=-50.0,
                z=0.0,
                theta=0.0,
            )
        ]
        return res

    server_node.create_service(Detect, _fr5_name(DETECT_SERVICE), _on_detect)
    server_exec = SingleThreadedExecutor()
    server_exec.add_node(server_node)
    client_exec = MultiThreadedExecutor(num_threads=2)
    client_exec.add_node(client_node)

    try:
        with (
            _spinning(client_exec, on_shutdown=perception.request_shutdown),
            _spinning(server_exec),
        ):
            _wait_ready(perception._detect_client)
            ok_res = perception.detect(Scene.PICK)
            assert captured_scenes == [Detect.Request.PICK]
            assert ok_res.success is True
            assert ok_res.message == 'detected'
            assert len(ok_res.blocks) == 1
            assert ok_res.blocks[0].color == 'GREEN'
            assert ok_res.blocks[0].confidence == pytest.approx(0.9)
            assert ok_res.pallets == (
                Marker(
                    color='GREEN', marker_id=2, x=200.0, y=-50.0, z=0.0, theta=0.0
                ),
            )
    finally:
        server_node.destroy_node()
        client_node.destroy_node()


def test_c6_request_shutdown_unblocks_waiting_calls_immediately():
    """Verify C6: request_shutdown() wakes blocked MoveTo and Detect waits cleanly."""
    client_node = Node('test_c6_client', namespace='/fr5')
    server_node = Node('test_c6_server')
    client_group = MutuallyExclusiveCallbackGroup()
    timeouts = _make_timeouts(
        detect_timeout_s=2.0,
        move_timeout_margin_s=1.0,
    )
    control = ControlClient(
        client_node,
        client_group,
        timeouts,
        threading.Lock(),
        lambda: False,
    )
    perception = PerceptionClient(client_node, client_group, timeouts)

    move_entered = threading.Event()
    detect_entered = threading.Event()
    release_gate = threading.Event()

    def _slow_move(_req, res):
        move_entered.set()
        release_gate.wait(timeout=5.0)
        res.result_code = MoveTo.Response.OK
        return res

    def _slow_detect(_req, res):
        detect_entered.set()
        release_gate.wait(timeout=5.0)
        res.success = True
        return res

    move_srv_group = MutuallyExclusiveCallbackGroup()
    detect_srv_group = MutuallyExclusiveCallbackGroup()
    server_node.create_service(
        MoveTo,
        _fr5_name(MOVE_TO_SERVICE),
        _slow_move,
        callback_group=move_srv_group,
    )
    server_node.create_service(
        Detect,
        _fr5_name(DETECT_SERVICE),
        _slow_detect,
        callback_group=detect_srv_group,
    )

    client_exec = MultiThreadedExecutor(num_threads=3)
    client_exec.add_node(client_node)
    server_exec = MultiThreadedExecutor(num_threads=2)
    server_exec.add_node(server_node)

    move_holder: list[MoveResult] = []
    detect_holder: list[DetectResult] = []

    def _shutdown_all() -> None:
        control.request_shutdown()
        perception.request_shutdown()

    try:
        with (
            _spinning(client_exec, on_shutdown=_shutdown_all),
            _spinning(server_exec, on_shutdown=release_gate.set),
        ):
            _wait_ready(control._move_client, perception._detect_client)

            t_move = threading.Thread(
                target=lambda: move_holder.append(
                    control.move_to(
                        Pose(0.0, -300.0, 200.0, 0.0), MoveMode.J, 20.0, 1.0
                    )
                ),
                daemon=True,
            )
            t_det = threading.Thread(
                target=lambda: detect_holder.append(
                    perception.detect(Scene.PALLET)
                ),
                daemon=True,
            )
            t_move.start()
            t_det.start()

            assert move_entered.wait(timeout=3.0)
            assert detect_entered.wait(timeout=3.0)
            time.sleep(0.05)

            t0 = time.monotonic()
            _shutdown_all()
            t_move.join(timeout=1.5)
            t_det.join(timeout=1.5)
            elapsed = time.monotonic() - t0

            assert not t_move.is_alive()
            assert not t_det.is_alive()
            assert elapsed < 1.0
            assert move_holder == [
                MoveResult(ResultCode.FAILED, ERR_SERVICE_CALL_FAILED)
            ]
            assert detect_holder == [
                DetectResult(success=False, message=ERR_SERVICE_CALL_FAILED)
            ]
            assert len(control._move_client._pending_requests) == 0
            assert len(perception._detect_client._pending_requests) == 0
    finally:
        release_gate.set()
        server_node.destroy_node()
        client_node.destroy_node()


def test_c7_send_stop_is_non_blocking_and_delivers_once():
    """Verify C7: send_stop() returns immediately and delivers one Stop request."""
    missing_node = Node('test_c7_missing_client', namespace='/fr5')
    missing_group = MutuallyExclusiveCallbackGroup()
    missing_control = ControlClient(
        missing_node,
        missing_group,
        _make_timeouts(),
        threading.Lock(),
        lambda: False,
    )
    missing_exec = MultiThreadedExecutor(num_threads=2)
    missing_exec.add_node(missing_node)
    try:
        with _spinning(missing_exec, on_shutdown=missing_control.request_shutdown):
            assert missing_control.send_stop() is False
    finally:
        missing_node.destroy_node()

    client_node = Node('test_c7_client', namespace='/fr5')
    server_node = Node('test_c7_server')
    client_group = MutuallyExclusiveCallbackGroup()
    control = ControlClient(
        client_node,
        client_group,
        _make_timeouts(),
        threading.Lock(),
        lambda: False,
    )

    stop_entered = threading.Event()
    release_gate = threading.Event()
    stop_count = 0

    def _slow_stop(_req, res):
        nonlocal stop_count
        stop_count += 1
        stop_entered.set()
        release_gate.wait(timeout=5.0)
        res.result_code = Stop.Response.OK
        res.message = 'Stopped'
        return res

    server_node.create_service(Stop, _fr5_name(STOP_SERVICE), _slow_stop)
    server_exec = SingleThreadedExecutor()
    server_exec.add_node(server_node)
    client_exec = MultiThreadedExecutor(num_threads=2)
    client_exec.add_node(client_node)

    try:
        with (
            _spinning(client_exec, on_shutdown=control.request_shutdown),
            _spinning(server_exec, on_shutdown=release_gate.set),
        ):
            _wait_ready(control._stop_client)

            t0 = time.monotonic()
            sent = control.send_stop()
            elapsed = time.monotonic() - t0

            assert sent is True
            assert elapsed < 0.2
            assert stop_entered.wait(timeout=2.0)
            assert stop_count == 1
            release_gate.set()
    finally:
        release_gate.set()
        server_node.destroy_node()
        client_node.destroy_node()
