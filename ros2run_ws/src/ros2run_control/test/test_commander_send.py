"""Unit tests for FairinoCommander async send and command methods."""

from concurrent.futures import Future
import math
import threading
from types import SimpleNamespace

import pytest

from ros2run_control.commander import (
    FairinoCommander,
    FR5Error,
    FR5TimeoutError,
    STOP_CMD,
)


class FakeClient:
    """Minimal service client test double."""

    def __init__(self, handler=None):
        """Initialize FakeClient with optional cmd_str handler."""
        self.commands: list[str] = []
        self.removed_futures: list[Future] = []
        self._handler = handler or (lambda _cmd: SimpleNamespace(cmd_res='0'))

    def call_async(self, req):
        """Record cmd_str and return a Future resolved by handler."""
        # handler(cmd_str)의 반환값에 따라 Future 상태를 결정한다:
        #   - 함수(callable)  : fut를 넘겨 직접 제어 (예: 타이머로 나중에 완료 → 지연 응답)
        #   - 예외 객체       : fut.set_exception → 전송 계층 오류 흉내
        #   - None            : 아무것도 안 함 → 영원히 미완료(타임아웃 시험용)
        #   - 그 외           : fut.set_result → 즉시 응답
        # rclpy Future 대신 concurrent.futures.Future를 쓰지만 사용 메서드는 동일하다.
        self.commands.append(req.cmd_str)
        fut: Future = Future()
        outcome = self._handler(req.cmd_str)
        if callable(outcome):
            outcome(fut)
        elif isinstance(outcome, BaseException):
            fut.set_exception(outcome)
        elif outcome is not None:
            fut.set_result(outcome)
        return fut

    def remove_pending_request(self, future: Future) -> None:
        """Record timed-out futures removed by FairinoCommander."""
        self.removed_futures.append(future)


class FakeLogger:
    """Minimal logger test double."""

    def __init__(self):
        """Initialize empty info log list."""
        self.infos: list[str] = []

    def info(self, msg):
        """Record an info log message."""
        self.infos.append(msg)


def _make_commander(handler=None, logger=None, **kwargs):
    # fairino_msgs 없이 돌도록 Request를 SimpleNamespace로 대체해 주입
    client = FakeClient(handler=handler)
    commander = FairinoCommander(
        client,
        logger=logger,
        request_factory=lambda: SimpleNamespace(cmd_str=''),
        **kwargs,
    )
    return commander, client


def test_send_immediate_success_and_logging():
    """Verify immediate future completion parses tokens and logs command."""
    logger = FakeLogger()
    cmd, client = _make_commander(
        handler=lambda _c: SimpleNamespace(cmd_res='0,3.7.9'),
        logger=logger,
    )

    tokens = cmd.send('GetRobotVersion()')

    assert tokens == ['3.7.9']
    assert client.commands == ['GetRobotVersion()']
    assert logger.infos == ['SERVICE: GetRobotVersion()']


def test_send_delayed_completion_via_background_thread():
    """Verify send waits on Event until callback fires from another thread."""
    # 20ms 뒤 다른 스레드에서 응답 완료 → 실제 executor 스레드가 응답을 넣는 상황 재현
    def delayed(fut):
        timer = threading.Timer(
            0.02,
            lambda: fut.set_result(SimpleNamespace(cmd_res='0,ok')),
        )
        timer.daemon = True
        timer.start()

    cmd, _ = _make_commander(handler=lambda _c: delayed)

    assert cmd.send('SlowCmd()', timeout=1.0) == ['ok']


def test_send_timeout_cleans_pending_request_and_raises():
    """Verify timeout removes pending request and raises FR5TimeoutError."""
    cmd, client = _make_commander(handler=lambda _c: None)

    assert issubclass(FR5TimeoutError, FR5Error)
    with pytest.raises(FR5TimeoutError):
        cmd.send('HangCmd()', timeout=0.02)

    assert len(client.removed_futures) == 1


def test_send_future_exception_raises_fr5_error():
    """Verify future exception raises FR5Error."""
    cmd, _ = _make_commander(handler=lambda _c: RuntimeError('transport lost'))

    with pytest.raises(FR5Error, match='transport lost'):
        cmd.send('BrokenCmd()')


@pytest.mark.parametrize('cmd_res', ['-1', '14', '', None])
def test_send_error_or_empty_response_raises_fr5_error(cmd_res):
    """Verify nonzero or empty responses raise FR5Error."""
    cmd, _ = _make_commander(handler=lambda _c: SimpleNamespace(cmd_res=cmd_res))

    with pytest.raises(FR5Error):
        cmd.send('FailCmd()')


def test_register_cart_sequential_slots_overwrite_and_number_format():
    """Verify CARTPoint uses 1-based sequential slots without sci notation."""
    cmd, client = _make_commander()

    ref1 = cmd.register_cart('target', [1e-5, -0.0, 250.5, 180.0, 0.0, -45.125])
    ref2 = cmd.register_cart('approach', [100, 200, 300, 180, 0, 0])
    ref1_again = cmd.register_cart('target', [10, 20, 30, 180, 0, 90])

    assert ref1 == 'CART1'
    assert ref2 == 'CART2'
    assert ref1_again == 'CART1'
    assert client.commands == [
        'CARTPoint(1,0.00001,0,250.5,180,0,-45.125)',
        'CARTPoint(2,100,200,300,180,0,0)',
        'CARTPoint(1,10,20,30,180,0,90)',
    ]


def test_register_cart_normalizes_small_negative_zero():
    """Verify -1e-8 rounding to zero formats as '0' instead of '-0'."""
    cmd, client = _make_commander()

    ref = cmd.register_cart('target', [-1e-8, -0.0, 100.0, 180.0, 0.0, -1e-9])

    assert ref == 'CART1'
    assert client.commands == ['CARTPoint(1,0,0,100,180,0,0)']


@pytest.mark.parametrize(
    'bad_pose',
    [
        [1.0, 2.0, 3.0],
        [1.0, 2.0, math.nan, 0.0, 0.0, 0.0],
        [1.0, 2.0, math.inf, 0.0, 0.0, 0.0],
    ],
)
def test_register_cart_rejects_invalid_pose_without_sending(bad_pose):
    """Verify invalid length or non-finite values fail before calling client."""
    cmd, client = _make_commander()

    with pytest.raises(ValueError):
        cmd.register_cart('bad', bad_pose)

    assert client.commands == []


def test_register_cart_failure_does_not_record_slot():
    """Verify failed CARTPoint send leaves slot registry clean."""
    # 첫 등록이 실패하면 1번 슬롯이 기록되지 않아야 하므로, 다음 등록이 다시 CART1을 받는다
    def handler(cmd_str):
        if cmd_str == 'CARTPoint(1,0,0,0,0,0,0)':
            return SimpleNamespace(cmd_res='-1')
        return SimpleNamespace(cmd_res='0')

    cmd, _ = _make_commander(handler=handler)

    with pytest.raises(FR5Error):
        cmd.register_cart('first', [0, 0, 0, 0, 0, 0])

    assert cmd.register_cart('second', [1, 2, 3, 4, 5, 6]) == 'CART1'


def test_register_joint_sequential_slots_and_overwrite():
    """Verify register_joint allocates sequential JNT slots and overwrites."""
    cmd, client = _make_commander()

    ref1 = cmd.register_joint('HOME', [0.0, -90.0, 90.0, -90.0, -90.0, 0.0])
    ref2 = cmd.register_joint('PICK', [-10.5, -97.8, 141.6, -130.8, -88.1, -8.0])
    ref1_again = cmd.register_joint('HOME', [1.0, 2.0, 3.0, 4.0, 5.0, 6.0])

    assert ref1 == 'JNT1'
    assert ref2 == 'JNT2'
    assert ref1_again == 'JNT1'
    assert client.commands == [
        'JNTPoint(1,0,-90,90,-90,-90,0)',
        'JNTPoint(2,-10.5,-97.8,141.6,-130.8,-88.1,-8)',
        'JNTPoint(1,1,2,3,4,5,6)',
    ]


def test_move_j_and_move_l_use_returned_point_refs():
    """Verify move_j and move_l send returned CART/JNT references."""
    cmd, client = _make_commander(tool_id=2, user_id=3)
    cart_ref = cmd.register_cart('target', [100, 0, 200, 180, 0, 0])
    jnt_ref = cmd.register_joint('home', [0, -90, 90, -90, -90, 0])

    cmd.move_j(cart_ref, 15)
    cmd.move_l(jnt_ref, 5)
    cmd.move_l('CART9', 8)

    assert client.commands[2:] == [
        'MoveJ(CART1,15,2,3)',
        'MoveL(JNT1,5,2,3)',
        'MoveL(CART9,8,2,3)',
    ]


def test_gripper_stop_enable_and_reset_commands():
    """Verify gripper, stop, enable, and reset_errors command sequences."""
    def handler(cmd_str):
        if cmd_str == 'GetGripperMotionDone()':
            return SimpleNamespace(cmd_res='0,0,2')
        return SimpleNamespace(cmd_res='0')

    cmd, client = _make_commander(handler=handler, gripper_index=1)

    cmd.enable(global_speed=15)
    cmd.act_gripper(0)
    cmd.act_gripper()
    cmd.move_gripper(80)
    assert cmd.get_gripper_motion_done() == (0, 2)
    cmd.stop()
    cmd.reset_errors()

    assert STOP_CMD == 'StopMotion()'
    assert client.commands == [
        'Mode(0)',
        'RobotEnable(1)',
        'SetSpeed(15)',
        'ActGripper(1,0)',
        'ActGripper(1,1)',
        'MoveGripper(1,80)',
        'GetGripperMotionDone()',
        'StopMotion()',
        'ResetAllError()',
    ]


@pytest.mark.parametrize('bad_act', [-1, 2])
def test_act_gripper_rejects_invalid_flag(bad_act):
    """Verify act_gripper raises ValueError for flags other than 0 or 1."""
    cmd, client = _make_commander()

    with pytest.raises(ValueError):
        cmd.act_gripper(bad_act)

    assert client.commands == []


@pytest.mark.parametrize('cmd_res', ['0,1', '0,1,2,3', '0,a,b'])
def test_get_gripper_motion_done_rejects_malformed_payload(cmd_res):
    """Verify GetGripperMotionDone raises FR5Error on unexpected token payload."""
    cmd, _ = _make_commander(handler=lambda _c: SimpleNamespace(cmd_res=cmd_res))

    with pytest.raises(FR5Error):
        cmd.get_gripper_motion_done()


@pytest.mark.parametrize(
    'cmd_res, expected',
    [
        ('0,0,0', False),
        ('0,0,1', True),
        ('0,0,2', True),
    ],
)
def test_is_gripper_activated_returns_boolean(cmd_res, expected):
    """Verify is_gripper_activated queries GetGripperActivateStatus and decodes it."""
    cmd, client = _make_commander(
        handler=lambda _c: SimpleNamespace(cmd_res=cmd_res)
    )

    assert cmd.is_gripper_activated() is expected
    assert client.commands == ['GetGripperActivateStatus()']


@pytest.mark.parametrize('cmd_res', ['-1', '0,1,1', '0,1'])
def test_is_gripper_activated_raises_on_error_or_malformed_payload(cmd_res):
    """Verify is_gripper_activated raises FR5Error on command/fault/format error."""
    cmd, _ = _make_commander(handler=lambda _c: SimpleNamespace(cmd_res=cmd_res))

    with pytest.raises(FR5Error):
        cmd.is_gripper_activated()
