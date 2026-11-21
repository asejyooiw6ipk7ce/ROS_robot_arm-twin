"""Unit tests for PLACE_ONE JSON parameter parsing."""

import pytest

from ros2run_task_manager.mission_params import parse_place_one_param
from ros2run_task_manager.task_constants import COLORS


@pytest.mark.parametrize('color', COLORS)
def test_parse_place_one_param_accepts_all_valid_colors(color):
    """Verify valid JSON objects with each supported color and marker_id parse."""
    parsed_color, marker_id = parse_place_one_param(
        f'{{"color":"{color}","marker_id":3}}'
    )
    assert parsed_color == color
    assert marker_id == 3


def test_parse_place_one_param_accepts_zero_marker_and_ignores_extra_keys():
    """Verify marker_id=0 is allowed and unknown extra JSON keys are ignored."""
    color, marker_id = parse_place_one_param(
        '{"color": "BLUE", "marker_id": 0, "extra": "ignored"}'
    )
    assert color == 'BLUE'
    assert marker_id == 0


@pytest.mark.parametrize(
    'bad_param',
    [
        '',
        '{not json',
        '[]',
        '"RED"',
        '123',
        'null',
        'true',
        '{"marker_id": 1}',
        '{"color": "RED"}',
        '{"color": "CYAN", "marker_id": 1}',
        '{"color": "red", "marker_id": 1}',
        '{"color": " RED", "marker_id": 1}',
        '{"color": "RED ", "marker_id": 1}',
        '{"color": 123, "marker_id": 1}',
        '{"color": "RED", "marker_id": -1}',
        '{"color": "RED", "marker_id": 1.0}',
        '{"color": "RED", "marker_id": 1.5}',
        '{"color": "RED", "marker_id": "1"}',
        '{"color": "RED", "marker_id": true}',
        '{"color": "RED", "marker_id": false}',
        '{"color": "RED", "marker_id": null}',
        None,
        123,
    ],
)
def test_parse_place_one_param_rejects_invalid_inputs(bad_param):
    """Verify malformed JSON, unknown colors, and invalid marker_ids raise ValueError."""
    with pytest.raises(ValueError):
        parse_place_one_param(bad_param)  # type: ignore[arg-type]
