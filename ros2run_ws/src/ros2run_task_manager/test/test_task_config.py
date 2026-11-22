"""Unit tests for TaskConfig validation, from_dict, and task.yaml schema."""

from dataclasses import FrozenInstanceError
import math
from pathlib import Path

import pytest
import yaml

from ros2run_task_manager.task_config import (
    CLIENT_TIMEOUT_YAML_KEYS,
    ClientTimeouts,
    TASK_YAML_KEYS,
    TaskConfig,
)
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
        'slot_offsets': [50.0, -30.0, 100.0, -30.0, 50.0, -80.0, 100.0, -80.0],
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
            (50.0, -30.0),
            (100.0, -30.0),
            (50.0, -80.0),
            (100.0, -80.0),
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


def test_valid_config_and_boundaries():
    """Verify TaskConfig accepts valid boundary values and stays immutable."""
    cfg = _make_config(
        travel_z=50.0,  # home(300), observe_pick(250)보다 낮아도 허용
        release_clearance=0.0,
        min_confidence=0.0,
        speed_j=1.0,
        speed_l=100.0,
        speed_home=1.0,
        slot_offsets=[[10, -20], [30, -20], [10, -40], [30, -40]],
        layers=1,
        max_retries=0,
    )
    assert cfg.slot_offsets == (
        (10.0, -20.0),
        (30.0, -20.0),
        (10.0, -40.0),
        (30.0, -40.0),
    )
    assert cfg.layers == 1
    assert cfg.max_retries == 0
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
        {'layers': 0},
        {'layers': True},
        {'max_retries': -1},
        {'max_retries': True},
        {'slot_offsets': ((1.0, 2.0),)},
        {'slot_offsets': ((1.0, 2.0), (3.0,), (4.0, 5.0), (6.0, 7.0))},
        {'slot_offsets': ((math.nan, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0))},
        {'slot_offsets': ((True, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0))},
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
    assert cfg.slot_offsets == (
        (50.0, -30.0),
        (100.0, -30.0),
        (50.0, -80.0),
        (100.0, -80.0),
    )
    assert cfg.layers == 2
    assert cfg.max_retries == 3
    assert cfg.abort_wait_s == 5.0


def test_c1_from_dict_rejects_invalid_slot_offsets_and_layers():
    """C1: slot_offsets 길이 오류·비유한 값·layers<=0에 대해 ValueError를 낸다."""
    bad_len = _valid_dict()
    bad_len['slot_offsets'] = [0.0] * 6
    with pytest.raises(ValueError):
        TaskConfig.from_dict(bad_len)

    bad_nan = _valid_dict()
    bad_nan['slot_offsets'][3] = math.nan
    with pytest.raises(ValueError):
        TaskConfig.from_dict(bad_nan)

    bad_layers = _valid_dict()
    bad_layers['layers'] = 0
    with pytest.raises(ValueError):
        TaskConfig.from_dict(bad_layers)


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
    """Verify config/task.yaml keys match TaskConfig and ClientTimeouts schemas."""
    pkg_root = Path(__file__).resolve().parents[1]
    task_yaml_path = pkg_root / 'config' / 'task.yaml'
    yaml_data = yaml.safe_load(task_yaml_path.read_text(encoding='utf-8'))
    yaml_params = yaml_data['/**']['ros__parameters']

    assert set(yaml_params.keys()) == TASK_YAML_KEYS | CLIENT_TIMEOUT_YAML_KEYS

    merged = _valid_dict()
    merged.update({key: yaml_params[key] for key in TASK_YAML_KEYS})
    cfg = TaskConfig.from_dict(merged)
    assert cfg.travel_z == yaml_params['travel_z']
    assert cfg.abort_wait_s == yaml_params['abort_wait_s']

    timeouts = ClientTimeouts.from_dict(
        {key: yaml_params[key] for key in CLIENT_TIMEOUT_YAML_KEYS}
    )
    assert timeouts.detect_timeout_s == yaml_params['detect_timeout_s']
    assert timeouts.move_timeout_margin_s == yaml_params['move_timeout_margin_s']
    assert timeouts.gripper_timeout_s == yaml_params['gripper_timeout_s']
    assert timeouts.recover_timeout_s == yaml_params['recover_timeout_s']


def _valid_timeouts_dict() -> dict:
    return {
        'detect_timeout_s': 5.0,
        'move_timeout_margin_s': 2.0,
        'gripper_timeout_s': 7.0,
        'recover_timeout_s': 10.0,
    }


def test_client_timeouts_valid_and_immutable():
    """Verify ClientTimeouts normalizes numeric types and stays immutable."""
    timeouts = ClientTimeouts(
        detect_timeout_s=5,
        move_timeout_margin_s=2,
        gripper_timeout_s=7.5,
        recover_timeout_s=10,
    )
    assert timeouts.detect_timeout_s == 5.0
    assert isinstance(timeouts.detect_timeout_s, float)
    assert isinstance(timeouts.move_timeout_margin_s, float)
    assert timeouts.gripper_timeout_s == 7.5
    assert isinstance(timeouts.recover_timeout_s, float)

    with pytest.raises(FrozenInstanceError):
        timeouts.detect_timeout_s = 1.0  # type: ignore[misc]


@pytest.mark.parametrize(
    'overrides',
    [
        {'detect_timeout_s': 0.0},
        {'detect_timeout_s': -1.0},
        {'detect_timeout_s': math.nan},
        {'detect_timeout_s': math.inf},
        {'detect_timeout_s': -math.inf},
        {'detect_timeout_s': True},
        {'detect_timeout_s': '5.0'},
        {'move_timeout_margin_s': 0.0},
        {'move_timeout_margin_s': -0.5},
        {'move_timeout_margin_s': math.nan},
        {'gripper_timeout_s': 0.0},
        {'gripper_timeout_s': math.inf},
        {'recover_timeout_s': -2.0},
        {'recover_timeout_s': False},
    ],
)
def test_client_timeouts_rejects_invalid_values(overrides):
    """Verify ClientTimeouts rejects non-positive, non-finite, or wrong-type fields."""
    params = _valid_timeouts_dict()
    params.update(overrides)
    with pytest.raises(ValueError):
        ClientTimeouts(**params)


def test_client_timeouts_from_dict_valid_and_errors():
    """Verify ClientTimeouts.from_dict checks exact keys and mapping type."""
    timeouts = ClientTimeouts.from_dict(_valid_timeouts_dict())
    assert timeouts == ClientTimeouts(
        detect_timeout_s=5.0,
        move_timeout_margin_s=2.0,
        gripper_timeout_s=7.0,
        recover_timeout_s=10.0,
    )

    missing = _valid_timeouts_dict()
    del missing['recover_timeout_s']
    with pytest.raises(ValueError):
        ClientTimeouts.from_dict(missing)

    unknown = _valid_timeouts_dict()
    unknown['extra_timeout_s'] = 1.0
    with pytest.raises(ValueError):
        ClientTimeouts.from_dict(unknown)

    with pytest.raises(ValueError):
        ClientTimeouts.from_dict(['not', 'a', 'mapping'])  # type: ignore[arg-type]
