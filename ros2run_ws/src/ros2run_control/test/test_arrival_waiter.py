"""Unit tests for ArrivalWaiter."""

import math
from types import SimpleNamespace

import pytest

from ros2run_control.arrival_waiter import (
    ArrivalWaiter,
    WAIT_FAILED,
    WAIT_OK,
    WAIT_STOPPED,
    WAIT_TIMEOUT,
)


class FakeClock:
    """Simulated monotonic clock whose advance() also serves as sleep_fn."""

    def __init__(self, initial: float = 0.0) -> None:
        """Initialize simulated clock."""
        self.now = float(initial)

    def __call__(self) -> float:
        """Return current simulated time."""
        return self.now

    def advance(self, delta: float) -> None:
        """Advance simulated time by delta seconds."""
        self.now += float(delta)


def _pose_msg(
    x: float = 100.0,
    y: float = 200.0,
    z: float = 300.0,
    c: float = 45.0,
    done: int = 1,
) -> SimpleNamespace:
    return SimpleNamespace(
        cart_x_cur_pos=x,
        cart_y_cur_pos=y,
        cart_z_cur_pos=z,
        cart_c_cur_pos=c,
        robot_motion_done=done,
    )


def test_arrival_after_moving_and_n_stable_samples():
    """Verify waiter returns WAIT_OK after motion_done=1 and 3 stable samples."""
    clock = FakeClock()
    samples = [
        _pose_msg(x=50.0, done=0),   # 이동 중
        _pose_msg(x=100.0, done=0),  # 좌표는 근처지만 아직 motion_done=0
        _pose_msg(x=99.5, done=1),   # 안정 1
        _pose_msg(x=100.2, done=1),  # 안정 2
        _pose_msg(x=100.0, done=1),  # 안정 3 -> 도착
    ]
    it = iter(samples)
    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=3,
        state_getter=lambda: next(it, samples[-1]),
        clock=clock,
        sleep_fn=clock.advance,
    )

    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=5.0) == WAIT_OK


def test_duplicate_message_instance_not_double_counted():
    """Verify identical message object is not counted multiple times toward n_stable."""
    clock = FakeClock()
    same_msg = _pose_msg(done=1)
    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=3,
        state_getter=lambda: same_msg,
        poll_interval=0.1,
        clock=clock,
        sleep_fn=clock.advance,
    )

    # 새 메시지 객체가 들어오지 않고 같은 인스턴스만 유지되면 stable이 1에서 멈춰 타임아웃
    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=0.5) == WAIT_TIMEOUT


def test_error_spike_or_moving_resets_stable_counter():
    """Verify an out-of-tolerance sample resets the consecutive stability count."""
    clock = FakeClock()
    samples = [
        _pose_msg(x=100.0, done=1),  # 안정 1
        _pose_msg(x=100.0, done=1),  # 안정 2
        _pose_msg(x=105.0, done=1),  # 오차 튐 -> 리셋
        _pose_msg(x=100.0, done=1),  # 안정 1
        _pose_msg(x=100.0, done=1),  # 안정 2 -> 아직 3 미만
    ]
    idx = {'i': 0}

    def getter():
        i = idx['i']
        if i < len(samples):
            idx['i'] += 1
            return samples[i]
        return samples[-1]

    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=3,
        state_getter=getter,
        poll_interval=0.1,
        clock=clock,
        sleep_fn=clock.advance,
    )

    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=0.5) == WAIT_TIMEOUT


def test_angle_wrap_around_near_180_degrees():
    """Verify +-180 degree boundary wrap-around is treated as small angular error."""
    clock = FakeClock()
    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=2,
        state_getter=lambda: _pose_msg(c=-179.7, done=1),
        poll_interval=0.05,
        clock=clock,
        sleep_fn=clock.advance,
    )

    # 목표 rz=179.8 과 현재 -179.7의 실제 각도 차는 0.5도 <= tol(1.0)
    assert waiter.wait([100.0, 200.0, 300.0, 179.8], timeout=1.0) == WAIT_OK


def test_stop_checker_interrupts_wait_immediately():
    """Verify stop_checker returning True aborts wait with WAIT_STOPPED."""
    clock = FakeClock()
    stopped = {'flag': False}

    def getter():
        if clock.now >= 0.15:
            stopped['flag'] = True
        return _pose_msg(x=0.0, done=0)

    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=3,
        state_getter=getter,
        stop_checker=lambda: stopped['flag'],
        poll_interval=0.05,
        clock=clock,
        sleep_fn=clock.advance,
    )

    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=5.0) == WAIT_STOPPED
    assert clock.now == pytest.approx(0.20)


def test_timeout_when_no_or_malformed_messages_received():
    """Verify waiter returns WAIT_TIMEOUT on None or missing-field messages."""
    clock = FakeClock()
    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=2,
        state_getter=lambda: SimpleNamespace(robot_motion_done=1),
        poll_interval=0.1,
        clock=clock,
        sleep_fn=clock.advance,
    )

    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=0.3) == WAIT_TIMEOUT


@pytest.mark.parametrize(
    'kwargs',
    [
        {'tol': 0.0},
        {'tol': -1.0},
        {'tol': math.nan},
        {'n_stable': 0},
        {'poll_interval': 0.0},
        {'poll_interval': math.inf},
    ],
)
def test_init_rejects_invalid_parameters(kwargs):
    """Verify ArrivalWaiter rejects non-positive or non-finite parameters."""
    with pytest.raises(ValueError):
        ArrivalWaiter(**kwargs)


@pytest.mark.parametrize('bad_timeout', [-0.1, math.nan, math.inf])
def test_wait_rejects_invalid_timeout(bad_timeout):
    """Verify wait raises ValueError for negative or non-finite timeout."""
    clock = FakeClock()
    waiter = ArrivalWaiter(clock=clock, sleep_fn=clock.advance)

    with pytest.raises(ValueError):
        waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=bad_timeout)


def test_interference_checker_aborts_immediately_with_reason():
    """Verify interference_checker triggers immediate WAIT_FAILED with reason."""
    clock = FakeClock()
    reason = {'val': None}

    def getter():
        if clock.now >= 0.15:
            reason['val'] = 'ESTOP'
        return _pose_msg(x=0.0, done=0)

    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=3,
        state_getter=getter,
        interference_checker=lambda: reason['val'],
        poll_interval=0.05,
        clock=clock,
        sleep_fn=clock.advance,
    )

    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=10.0) == WAIT_FAILED
    assert waiter.last_failure_reason == 'ESTOP'
    assert clock.now == pytest.approx(0.20)


def test_stop_checker_takes_precedence_over_interference():
    """Verify WAIT_STOPPED wins when stop_checker and interference are both active."""
    clock = FakeClock()
    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=3,
        state_getter=lambda: _pose_msg(x=0.0, done=0),
        stop_checker=lambda: True,
        interference_checker=lambda: 'ESTOP',
        poll_interval=0.05,
        clock=clock,
        sleep_fn=clock.advance,
    )

    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=5.0) == WAIT_STOPPED


def test_last_failure_reason_resets_on_next_wait():
    """Verify last_failure_reason clears when a subsequent wait succeeds."""
    clock = FakeClock()
    reason = {'val': 'MANUAL_MODE'}
    waiter = ArrivalWaiter(
        tol=1.0,
        n_stable=1,
        state_getter=lambda: _pose_msg(done=1),
        interference_checker=lambda: reason['val'],
        poll_interval=0.05,
        clock=clock,
        sleep_fn=clock.advance,
    )

    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=1.0) == WAIT_FAILED
    assert waiter.last_failure_reason == 'MANUAL_MODE'

    reason['val'] = None
    assert waiter.wait([100.0, 200.0, 300.0, 45.0], timeout=1.0) == WAIT_OK
    assert waiter.last_failure_reason is None
