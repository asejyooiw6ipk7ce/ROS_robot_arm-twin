"""Unit tests for pick and place pose calculations."""

import math

import pytest

from ros2run_task_manager.pick_place_poses import (
    grasp_poses,
    normalize_square,
    place_poses,
    slot_xy,
    wrap_180,
)
from ros2run_task_manager.task_config import TaskConfig
from ros2run_task_manager.task_types import Block, Marker, Pose


def _make_config(**overrides) -> TaskConfig:
    params = {
        'home': Pose(0.0, -400.0, 300.0, 0.0),
        'observe_pick': Pose(-200.0, -250.0, 250.0, 0.0),
        'observe_place': Pose(200.0, -250.0, 250.0, 0.0),
        'travel_z': 100.0,
        'grasp_depth': 10.0,
        'block_height': 25.0,
        'release_clearance': 2.0,
        'slot_offsets': (
            (40.0, -20.0),
            (90.0, -20.0),
            (40.0, -70.0),
            (90.0, -70.0),
        ),
        'layers': 2,
        'max_retries': 3,
        'rz_offset': 0.0,
        'min_confidence': 0.5,
        'speed_j': 30.0,
        'speed_l': 30.0,
        'speed_home': 10.0,
        'timeout_j_s': 65.0,
        'timeout_l_s': 65.0,
        'timeout_home_s': 65.0,
        'open_settle_s': 1.0,
        'abort_wait_s': 5.0,
    }
    params.update(overrides)
    return TaskConfig(**params)


@pytest.mark.parametrize(
    'theta_deg, expected',
    [
        (0.0, 0.0),
        (44.9, 44.9),
        (45.0, -45.0),
        (-45.0, -45.0),
        (90.0, 0.0),
        (-46.0, 44.0),
        (135.0, -45.0),
        (-90.0, 0.0),
        (-135.0, -45.0),
        (765.0, -45.0),
        (730.0, 10.0),
        (-725.0, -5.0),
        (-405.0, -45.0),
    ],
)
def test_normalize_square(theta_deg, expected):
    """Verify normalize_square folds angles into [-45, 45)."""
    result = normalize_square(theta_deg)
    assert -45.0 <= result < 45.0
    assert result == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize(
    'theta_deg, expected',
    [
        (0.0, 0.0),
        (180.0, -180.0),
        (-180.0, -180.0),
        (190.0, -170.0),
        (-190.0, 170.0),
        (360.0, 0.0),
        (-360.0, 0.0),
        (540.0, -180.0),
        (-540.0, -180.0),
    ],
)
def test_wrap_180(theta_deg, expected):
    """Verify wrap_180 wraps angles into [-180, 180)."""
    result = wrap_180(theta_deg)
    assert -180.0 <= result < 180.0
    assert result == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize(
    'theta_deg, expected_xy',
    [
        (0.0, (140.0, -220.0)),
        (90.0, (120.0, -160.0)),
        (-90.0, (80.0, -240.0)),
        (180.0, (60.0, -180.0)),
        (
            30.0,
            (
                100.0 + 40.0 * math.cos(math.radians(30.0))
                + 20.0 * math.sin(math.radians(30.0)),
                -200.0 + 40.0 * math.sin(math.radians(30.0))
                - 20.0 * math.cos(math.radians(30.0)),
            ),
        ),
    ],
)
def test_slot_xy_rotates_offset_by_marker_theta(theta_deg, expected_xy):
    """Verify slot_xy rotates marker-frame offset by full marker theta."""
    marker = Marker(
        color='RED',
        marker_id=1,
        x=100.0,
        y=-200.0,
        z=-24.5,
        theta=theta_deg,
    )
    x, y = slot_xy(marker, (40.0, -20.0))
    assert x == pytest.approx(expected_xy[0], abs=1e-9)
    assert y == pytest.approx(expected_xy[1], abs=1e-9)


def test_grasp_poses_computes_heights_and_normalized_wrapped_rz():
    """Verify grasp_poses uses travel_z, grasp_depth, and wrapped rz_offset."""
    cfg = _make_config(travel_z=120.0, grasp_depth=8.0, rz_offset=170.0)
    # normalize_square(110.0) == 20.0 -> 170 + 20 = 190 -> wrap_180 == -170.0
    block = Block(
        color='RED',
        x=-300.0,
        y=-220.0,
        z=5.5,
        theta=110.0,
        confidence=0.95,
    )
    above, grasp = grasp_poses(block, cfg)

    assert above == Pose(x=-300.0, y=-220.0, z=120.0, rz=-170.0)
    assert grasp == Pose(x=-300.0, y=-220.0, z=-2.5, rz=-170.0)


def test_place_poses_uses_full_marker_theta_for_slot_and_normalized_for_wrist():
    """Verify place_poses separates full-angle slot rotation from wrist normalization."""
    cfg = _make_config(
        travel_z=110.0,
        grasp_depth=10.0,
        block_height=25.0,
        release_clearance=2.0,
        slot_offsets=(
            (50.0, 0.0),
            (100.0, 0.0),
            (50.0, -50.0),
            (100.0, -50.0),
        ),
        rz_offset=-150.0,
    )
    # theta=95 -> slot_xy는 95도 회전, 손목은 normalize_square(95)=5 -> -150 + 5 = -145
    marker = Marker(
        color='BLUE',
        marker_id=2,
        x=200.0,
        y=-250.0,
        z=-24.5,
        theta=95.0,
    )
    above, release = place_poses(marker, 0, cfg)

    expected_x = 200.0 + 50.0 * math.cos(math.radians(95.0))
    expected_y = -250.0 + 50.0 * math.sin(math.radians(95.0))
    # block_top = -24.5 + 25.0 = 0.5 -> release_z = 0.5 - 10.0 + 2.0 = -7.5
    assert above.x == pytest.approx(expected_x, abs=1e-9)
    assert above.y == pytest.approx(expected_y, abs=1e-9)
    assert above.z == pytest.approx(110.0, abs=1e-9)
    assert above.rz == pytest.approx(-145.0, abs=1e-9)

    assert release.x == pytest.approx(expected_x, abs=1e-9)
    assert release.y == pytest.approx(expected_y, abs=1e-9)
    assert release.z == pytest.approx(-7.5, abs=1e-9)
    assert release.rz == pytest.approx(-145.0, abs=1e-9)


def test_place_poses_with_zero_release_clearance_and_180_marker_theta():
    """Verify place_poses handles release_clearance=0 and 180-degree marker rotation."""
    cfg = _make_config(
        travel_z=100.0,
        grasp_depth=10.0,
        block_height=25.0,
        release_clearance=0.0,
        slot_offsets=(
            (40.0, -10.0),
            (90.0, -10.0),
            (40.0, -60.0),
            (90.0, -60.0),
        ),
        rz_offset=180.0,
    )
    marker = Marker(
        color='GREEN',
        marker_id=3,
        x=200.0,
        y=-200.0,
        z=-20.0,
        theta=180.0,
    )
    above, release = place_poses(marker, 0, cfg)

    # theta=180 -> offset (40, -10) -> (-40, 10) -> (160, -190)
    # normalize_square(180)=0 -> rz = wrap_180(180 + 0) = -180
    # release_z = (-20.0 + 25.0) - 10.0 + 0.0 = -5.0
    assert above.x == pytest.approx(160.0, abs=1e-9)
    assert above.y == pytest.approx(-190.0, abs=1e-9)
    assert above.z == pytest.approx(100.0, abs=1e-9)
    assert above.rz == pytest.approx(-180.0, abs=1e-9)

    assert release.x == pytest.approx(160.0, abs=1e-9)
    assert release.y == pytest.approx(-190.0, abs=1e-9)
    assert release.z == pytest.approx(-5.0, abs=1e-9)
    assert release.rz == pytest.approx(-180.0, abs=1e-9)


def test_g1_place_poses_second_layer_rotated_marker():
    """G1: 마커 theta 90°, slot 5(2층 cell 1)일 때 90° 회전 xy와 2층 release z를 검증한다."""
    cfg = _make_config(
        travel_z=100.0,
        grasp_depth=10.0,
        block_height=25.0,
        release_clearance=2.0,
        slot_offsets=(
            (-25.0, -60.0),
            (25.0, -60.0),
            (-25.0, -110.0),
            (25.0, -110.0),
        ),
    )
    marker = Marker(
        color='BLUE',
        marker_id=2,
        x=450.0,
        y=250.0,
        z=-24.5,
        theta=90.0,
    )
    above, release = place_poses(marker, 5, cfg)

    # slot 5 -> layer=1, cell=1 -> offset (25, -60)을 90° 회전 -> (60, 25) -> (510, 275)
    # 2층 윗면 = -24.5 + 2 * 25.0 = 25.5 -> release_z = 25.5 - 10.0 + 2.0 = 17.5
    assert above.x == pytest.approx(510.0, abs=1e-9)
    assert above.y == pytest.approx(275.0, abs=1e-9)
    assert above.z == pytest.approx(100.0, abs=1e-9)
    assert release.x == pytest.approx(510.0, abs=1e-9)
    assert release.y == pytest.approx(275.0, abs=1e-9)
    assert release.z == pytest.approx(17.5, abs=1e-9)
