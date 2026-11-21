"""Unit tests for TaskConfig validation, from_dict, and task.yaml schema."""

from dataclasses import FrozenInstanceError
import math
from pathlib import Path

import pytest
import yaml

from ros2run_task_manager.task_config import TASK_YAML_KEYS, TaskConfig
from ros2run_task_manager.task_types import Pose


def _valid_dict() -> dict:
    return {
        'home': {'x': 0.0, 'y': -400.0, 'z': 300.0, 'rz': 0.0},
        'observe_pick': {'x': -200.0, 'y': -250.0, 'z': 250.0, 'rz': 0.0},
        'observe_place': {'x': 200.0, 'y': -250.0, 'z': 250.0, 'rz': 0.0},
        'travel_z': 100.0,
        'grasp_depth': 10.0,
        'block_height': 25.0,
        'release_clearance': 2.0,
        'place_offset': [50.0, -30.0],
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


def _make_config(**overrides) -> TaskConfig:
    params = {
        'home': Pose(0.0, -400.0, 300.0, 0.0),
        'observe_pick': Pose(-200.0, -250.0, 250.0, 0.0),
        'observe_place': Pose(200.0, -250.0, 250.0, 0.0),
        'travel_z': 100.0,
        'grasp_depth': 10.0,
        'block_height': 25.0,
        'release_clearance': 2.0,
        'place_offset': (50.0, -30.0),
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


def test_valid_config_and_boundaries():
    """Verify TaskConfig accepts valid boundary values and stays immutable."""
    cfg = _make_config(
        travel_z=50.0,  # home(300), observe_pick(250)보다 낮아도 허용
        release_clearance=0.0,
        min_confidence=0.0,
        speed_j=1.0,
        speed_l=100.0,
        speed_home=1.0,
        place_offset=[10, -20],
    )
    assert cfg.place_offset == (10.0, -20.0)
    assert isinstance(cfg.travel_z, float)

    cfg_max_conf = _make_config(min_confidence=1.0)
    assert cfg_max_conf.min_confidence == 1.0

    with pytest.raises(FrozenInstanceError):
        cfg.travel_z = 200.0  # type: ignore[misc]


@pytest.mark.parametrize(
    'overrides',
    [
        {'travel_z': math.nan},
        {'travel_z': math.inf},
        {'travel_z': True},
        {'rz_offset': -math.inf},
        {'grasp_depth': 0.0},
        {'grasp_depth': -1.0},
        {'block_height': 0.0},
        {'block_height': -5.0},
        {'release_clearance': -0.1},
        {'min_confidence': -0.01},
        {'min_confidence': 1.01},
        {'speed_j': 0.99},
        {'speed_j': 100.01},
        {'speed_l': 0.0},
        {'speed_l': 101.0},
        {'speed_home': 0.5},
        {'speed_home': 120.0},
        {'timeout_j_s': 0.0},
        {'timeout_l_s': -1.0},
        {'timeout_home_s': 0.0},
        {'open_settle_s': 0.0},
        {'abort_wait_s': 0.0},
        {'abort_wait_s': math.nan},
        {'place_offset': (1.0,)},
        {'place_offset': (1.0, 2.0, 3.0)},
        {'place_offset': (math.nan, 0.0)},
        {'place_offset': (True, 0.0)},
        {'home': Pose(0.0, 0.0, math.nan, 0.0)},
        {'home': Pose(0.0, 0.0, 0.0, True)},  # type: ignore[arg-type]
        {'observe_pick': (0.0, 0.0, 0.0, 0.0)},
        {'observe_place': None},
    ],
)
def test_invalid_config_raises_value_error(overrides):
    """Verify TaskConfig rejects out-of-range, non-finite, or wrong-type fields."""
    with pytest.raises(ValueError):
        _make_config(**overrides)


def test_from_dict_valid():
    """Verify TaskConfig.from_dict converts pose dicts and numeric fields."""
    cfg = TaskConfig.from_dict(_valid_dict())
    assert cfg.home == Pose(0.0, -400.0, 300.0, 0.0)
    assert cfg.place_offset == (50.0, -30.0)
    assert cfg.abort_wait_s == 5.0


def test_from_dict_rejects_missing_and_unknown_keys():
    """Verify TaskConfig.from_dict rejects missing keys, extra keys, and bad types."""
    missing = _valid_dict()
    del missing['abort_wait_s']
    with pytest.raises(ValueError):
        TaskConfig.from_dict(missing)

    unknown = _valid_dict()
    unknown['extra_param'] = 123
    with pytest.raises(ValueError):
        TaskConfig.from_dict(unknown)

    with pytest.raises(ValueError):
        TaskConfig.from_dict(['not', 'a', 'mapping'])  # type: ignore[arg-type]


@pytest.mark.parametrize(
    'bad_pose',
    [
        {'x': 0.0, 'y': 0.0, 'z': 100.0},
        {'x': 0.0, 'y': 0.0, 'z': 100.0, 'rz': 0.0, 'rx': 180.0},
        {'x': 0.0, 'y': 0.0, 'z': 100.0, 'rz': False},
        {'x': 0.0, 'y': '0.0', 'z': 100.0, 'rz': 0.0},
        [0.0, 0.0, 100.0, 0.0],
    ],
)
def test_from_dict_rejects_invalid_pose_value(bad_pose):
    """Verify TaskConfig.from_dict rejects malformed pose structures."""
    data = _valid_dict()
    data['home'] = bad_pose
    with pytest.raises(ValueError):
        TaskConfig.from_dict(data)


def test_task_yaml_keys_match_expected_schema_and_load_into_config():
    """Verify config/task.yaml keys exactly match TASK_YAML_KEYS and load cleanly."""
    pkg_root = Path(__file__).resolve().parents[1]
    task_yaml_path = pkg_root / 'config' / 'task.yaml'
    yaml_data = yaml.safe_load(task_yaml_path.read_text(encoding='utf-8'))
    yaml_params = yaml_data['/**']['ros__parameters']

    assert set(yaml_params.keys()) == TASK_YAML_KEYS

    merged = _valid_dict()
    merged.update(yaml_params)
    cfg = TaskConfig.from_dict(merged)
    assert cfg.travel_z == yaml_params['travel_z']
    assert cfg.abort_wait_s == yaml_params['abort_wait_s']
