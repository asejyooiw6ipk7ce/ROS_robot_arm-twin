"""Unit tests for pure-Python interference detection."""

import math
from types import SimpleNamespace

import pytest

from ros2run_control.interference import (
    interference_reason,
    REASON_ESTOP,
    REASON_LINK_LOST,
    REASON_MANUAL_MODE,
)


def _state(emg: int = 0, robot_mode: int = 0) -> SimpleNamespace:
    return SimpleNamespace(emg=emg, robot_mode=robot_mode)


def test_normal_fresh_state_returns_none():
    """Verify healthy automatic-mode state within max_age returns None."""
    assert interference_reason(_state(), last_rx=10.0, now=11.5, max_age=2.0) is None


def test_exact_max_age_boundary_is_accepted():
    """Verify age == max_age is not treated as LINK_LOST while > max_age is."""
    state = _state()
    assert interference_reason(state, last_rx=10.0, now=12.0, max_age=2.0) is None
    assert (
        interference_reason(state, last_rx=10.0, now=12.0001, max_age=2.0)
        == REASON_LINK_LOST
    )


def test_estop_and_manual_mode_and_priority():
    """Verify ESTOP and MANUAL_MODE detection and ESTOP precedence."""
    assert (
        interference_reason(_state(emg=1, robot_mode=0), 10.0, 10.5, 2.0)
        == REASON_ESTOP
    )
    assert (
        interference_reason(_state(emg=0, robot_mode=1), 10.0, 10.5, 2.0)
        == REASON_MANUAL_MODE
    )
    assert (
        interference_reason(_state(emg=1, robot_mode=1), 10.0, 10.5, 2.0)
        == REASON_ESTOP
    )


def test_missing_or_stale_state_returns_link_lost():
    """Verify None state, None timestamp, or stale state returns LINK_LOST."""
    assert interference_reason(None, last_rx=10.0, now=10.5, max_age=2.0) == REASON_LINK_LOST
    assert interference_reason(_state(), last_rx=None, now=10.5, max_age=2.0) == REASON_LINK_LOST
    assert (
        interference_reason(_state(emg=1), last_rx=10.0, now=13.0, max_age=2.0)
        == REASON_LINK_LOST
    )


@pytest.mark.parametrize(
    'state, last_rx, now, max_age',
    [
        (_state(), 10.0, 10.5, 0.0),
        (_state(), 10.0, 10.5, -1.0),
        (_state(), 10.0, 10.5, math.nan),
        (_state(), math.nan, 10.5, 2.0),
        (_state(), 10.0, math.inf, 2.0),
        (SimpleNamespace(robot_mode=0), 10.0, 10.5, 2.0),
        (SimpleNamespace(emg=0), 10.0, 10.5, 2.0),
        (SimpleNamespace(emg='bad', robot_mode=0), 10.0, 10.5, 2.0),
    ],
)
def test_invalid_inputs_or_missing_fields_return_link_lost(state, last_rx, now, max_age):
    """Verify malformed state or invalid timing parameters return LINK_LOST."""
    assert interference_reason(state, last_rx, now, max_age) == REASON_LINK_LOST
