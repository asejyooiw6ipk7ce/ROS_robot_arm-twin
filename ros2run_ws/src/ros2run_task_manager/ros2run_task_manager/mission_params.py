"""JSON mission parameter parsers for StartTask requests."""

# [모듈 개요]
# StartTask.srv의 param(JSON 문자열)을 해석해 실행기에 전달할 값으로 검증·변환한다.
#   - PLACE_ONE은 {"color": "<COLOR>", "marker_id": <int>=0..} 형식을 요구한다.
#   - 형식 오류나 허용 범위 위반 시 ValueError를 발생시키며, ROS 노드는 이를 BAD_PARAM
#     거부 사유로 매핑한다.

import json

from ros2run_task_manager.task_constants import COLORS


def parse_place_one_param(param: str) -> tuple[str, int]:
    """Parse PLACE_ONE JSON param into (color, marker_id) or raise ValueError."""
    if not isinstance(param, str):
        raise ValueError(f'param must be a string, got {type(param).__name__}')

    try:
        data = json.loads(param)
    except json.JSONDecodeError as exc:
        raise ValueError(f'param is not valid JSON: {exc}') from exc

    if not isinstance(data, dict):
        raise ValueError('param JSON must be an object')

    if 'color' not in data or 'marker_id' not in data:
        raise ValueError('param must contain "color" and "marker_id"')

    color = data['color']
    if not isinstance(color, str) or color not in COLORS:
        raise ValueError(f'invalid color: {color!r}')

    marker_id = data['marker_id']
    # Python에서 bool은 int의 하위 클래스이므로 명시적으로 제외한다
    if isinstance(marker_id, bool) or not isinstance(marker_id, int):
        raise ValueError(f'marker_id must be an integer, got {marker_id!r}')
    if marker_id < 0:
        raise ValueError(f'marker_id must be >= 0, got {marker_id!r}')

    return (color, marker_id)
