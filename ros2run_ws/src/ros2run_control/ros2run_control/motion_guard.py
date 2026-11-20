"""Workspace boundary guard (Z_min and XY bounds) for FR5 TCP target poses."""

# [모듈 개요]
# 클래스 다이어그램의 MotionGuard 구현체.
# TaskManager가 MoveTo.srv로 요청한 목표 TCP 좌표가 안전 작업영역(테이블 충돌 방지 하한 z_min,
# 수평 작업 범위 xy_bounds) 안에 있는지 검증한다.
#   - 기동 시(__init__): 파라미터(z_min, xy_bounds) 자체의 유효성을 검사해 잘못된 설정이면
#     즉시 ValueError를 발생시켜 노드 기동을 중단시킨다.
#   - 실행 시(validate): 목표 좌표가 유한값이고 z >= z_min, x_min <= x <= x_max,
#     y_min <= y <= y_max 범위를 만족하면 True, 벗어나면 False(MoveTo REJECTED=2)를 반환한다.

from collections.abc import Sequence
import math


class MotionGuard:
    """Validate TCP target poses against minimum Z height and XY bounds."""

    def __init__(
        self,
        z_min: float,
        xy_bounds: Sequence[float],
    ) -> None:
        """Initialize MotionGuard with z_min (mm) and xy_bounds [x_min, x_max, y_min, y_max]."""
        if len(xy_bounds) != 4:
            raise ValueError(
                'xy_bounds must have 4 values: [x_min, x_max, y_min, y_max]'
            )
        z_val = float(z_min)
        x_min, x_max, y_min, y_max = (float(v) for v in xy_bounds)

        if not all(math.isfinite(v) for v in (z_val, x_min, x_max, y_min, y_max)):
            raise ValueError('z_min and xy_bounds must be finite numbers')
        if x_min >= x_max or y_min >= y_max:
            raise ValueError(
                f'Invalid xy_bounds: require x_min < x_max and y_min < y_max, '
                f'got {[x_min, x_max, y_min, y_max]}'
            )

        self._z_min = z_val
        self._xy_bounds = (x_min, x_max, y_min, y_max)

    def validate(self, pose: Sequence[float]) -> bool:
        """Return True if pose (x, y, z[, rz, ...]) is finite and within bounds."""
        if len(pose) < 3:
            return False
        try:
            vals = [float(v) for v in pose]
        except (TypeError, ValueError):
            return False

        # 좌표나 회전각(rz) 중 하나라도 NaN/inf이면 거부
        if not all(math.isfinite(v) for v in vals):
            return False

        x, y, z = vals[0], vals[1], vals[2]
        x_min, x_max, y_min, y_max = self._xy_bounds
        return (
            z >= self._z_min
            and x_min <= x <= x_max
            and y_min <= y <= y_max
        )
