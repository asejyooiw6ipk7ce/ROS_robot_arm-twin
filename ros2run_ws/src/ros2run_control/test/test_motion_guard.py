"""Unit tests for MotionGuard."""

import math
from pathlib import Path

import pytest
import yaml

from ros2run_control.motion_guard import MotionGuard


def _make_guard() -> MotionGuard:
    # 예: z >= 50mm, x in [-500, -100], y in [-300, 300]
    return MotionGuard(z_min=50.0, xy_bounds=[-500.0, -100.0, -300.0, 300.0])


@pytest.mark.parametrize(
    'pose',
    [
        [-300.0, 0.0, 150.0, 45.0],     # 내부 정상 (x, y, z, rz)
        [-300.0, 0.0, 150.0],           # 내부 정상 (x, y, z)
        [-500.0, -300.0, 50.0, 0.0],    # 최소 경계값
        [-100.0, 300.0, 50.0, -180.0],  # 최대 경계값 + 최소 z
    ],
)
def test_validate_accepts_poses_inside_and_on_boundary(pose):
    """Verify valid poses inside bounds and on exact boundaries return True."""
    guard = _make_guard()
    assert guard.validate(pose) is True


@pytest.mark.parametrize(
    'pose',
    [
        [-300.0, 0.0, 49.99, 0.0],    # z_min 미만
        [-500.01, 0.0, 100.0, 0.0],   # x_min 미만
        [-99.99, 0.0, 100.0, 0.0],    # x_max 초과
        [-300.0, -300.01, 100.0, 0.0],  # y_min 미만
        [-300.0, 300.01, 100.0, 0.0],   # y_max 초과
        [-300.0, 0.0],                # 길이 부족 (< 3)
        [-300.0, math.nan, 100.0, 0.0],  # 좌표 NaN
        [-300.0, 0.0, 100.0, math.inf],  # rz inf
    ],
)
def test_validate_rejects_out_of_bounds_or_non_finite_poses(pose):
    """Verify out-of-range, short, or non-finite poses return False."""
    guard = _make_guard()
    assert guard.validate(pose) is False


@pytest.mark.parametrize(
    'z_min, xy_bounds',
    [
        (50.0, [-500.0, -100.0, -300.0]),          # 길이 != 4
        (50.0, [-100.0, -500.0, -300.0, 300.0]),   # x_min > x_max
        (50.0, [-100.0, -100.0, -300.0, 300.0]),   # x_min == x_max
        (50.0, [-500.0, -100.0, 300.0, -300.0]),   # y_min > y_max
        (math.nan, [-500.0, -100.0, -300.0, 300.0]),
        (50.0, [-500.0, math.inf, -300.0, 300.0]),
    ],
)
def test_init_rejects_invalid_guard_config(z_min, xy_bounds):
    """Verify invalid startup bounds configuration raises ValueError."""
    with pytest.raises(ValueError):
        MotionGuard(z_min=z_min, xy_bounds=xy_bounds)


def test_safety_yaml_bounds_are_valid_and_not_duplicated_in_control_yaml():
    """Verify bringup safety.yaml bounds are valid and absent in control.yaml."""
    pkg_root = Path(__file__).resolve().parents[1]
    safety_yaml_path = (
        pkg_root.parent / 'ros2run_bringup' / 'config' / 'safety.yaml'
    )
    safety_data = yaml.safe_load(safety_yaml_path.read_text(encoding='utf-8'))
    safety_params = safety_data['/**']['ros__parameters']

    guard = MotionGuard(
        z_min=safety_params['z_min'],
        xy_bounds=safety_params['xy_bounds'],
    )
    assert guard.validate([0.0, 0.0, safety_params['z_min'], 0.0]) is True

    control_yaml_path = pkg_root / 'config' / 'control.yaml'
    control_data = yaml.safe_load(control_yaml_path.read_text(encoding='utf-8'))
    control_params = control_data['/**']['ros__parameters']
    assert 'z_min' not in control_params
    assert 'xy_bounds' not in control_params
