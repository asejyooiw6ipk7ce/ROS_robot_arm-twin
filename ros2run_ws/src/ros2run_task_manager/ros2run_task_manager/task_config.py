"""Validated configuration dataclass for task_manager mission execution."""

# [모듈 개요]
# task_manager 실행기와 서비스 클라이언트가 사용하는 설정값 묶음(TaskConfig, ClientTimeouts)과
# 생성 시 검증·dict 변환을 제공한다.
#   - 기본값을 코드에 하드코딩하지 않고, task.yaml 및 bringup 설정(poses, pallets)에서
#     모아 주입한다.
#   - MotionGuard와 동일하게 비유한 값(NaN/inf)이나 범위 위반 시 ValueError를 발생시킨다.
#   - TASK_YAML_KEYS, CLIENT_TIMEOUT_YAML_KEYS는 config/task.yaml과 키 집합을 일치시키기 위한
#     참조 상수다.

from collections.abc import Mapping
from dataclasses import dataclass, fields
import math
from numbers import Real
from typing import Any

from ros2run_task_manager.task_types import Pose

TASK_YAML_KEYS = frozenset({
    'travel_z',
    'grasp_depth',
    'release_clearance',
    'rz_offset',
    'min_confidence',
    'max_retries',
    'speed_j',
    'speed_l',
    'speed_home',
    'timeout_j_s',
    'timeout_l_s',
    'timeout_home_s',
    'open_settle_s',
    'abort_wait_s',
})

CLIENT_TIMEOUT_YAML_KEYS = frozenset({
    'detect_timeout_s',
    'move_timeout_margin_s',
    'gripper_timeout_s',
    'recover_timeout_s',
})


def _require_finite_float(value: Any, name: str) -> float:
    """Validate that value is a finite non-boolean real number and return float."""
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f'{name} must be a finite number, got {value!r}')
    num = float(value)
    if not math.isfinite(num):
        raise ValueError(f'{name} must be finite, got {value!r}')
    return num


def _require_int(value: Any, name: str) -> int:
    """불리언이 아닌 정수인지 검증하고 int로 반환한다."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f'{name} must be an integer, got {value!r}')
    return int(value)


def _validate_pose(value: Any, name: str) -> Pose:
    """Validate Pose instance and normalize its coordinates to finite floats."""
    if not isinstance(value, Pose):
        raise ValueError(f'{name} must be a Pose instance, got {value!r}')
    return Pose(
        x=_require_finite_float(value.x, f'{name}.x'),
        y=_require_finite_float(value.y, f'{name}.y'),
        z=_require_finite_float(value.z, f'{name}.z'),
        rz=_require_finite_float(value.rz, f'{name}.rz'),
    )


def _validate_slot_offsets(value: Any) -> tuple[tuple[float, float], ...]:
    """마커 기준 1층 4칸 (dx, dy) 오프셋을 검증해 4쌍 튜플로 반환한다."""
    if not isinstance(value, (tuple, list)) or len(value) != 4:
        raise ValueError(
            f'slot_offsets must be a 4-element sequence of (dx, dy), got {value!r}'
        )
    pairs: list[tuple[float, float]] = []
    for idx, pair in enumerate(value):
        if not isinstance(pair, (tuple, list)) or len(pair) != 2:
            raise ValueError(
                f'slot_offsets[{idx}] must be a 2-element (dx, dy), got {pair!r}'
            )
        pairs.append((
            _require_finite_float(pair[0], f'slot_offsets[{idx}][0]'),
            _require_finite_float(pair[1], f'slot_offsets[{idx}][1]'),
        ))
    return tuple(pairs)


def _parse_slot_offsets(raw: Any) -> tuple[tuple[float, float], ...]:
    """길이 8의 평탄한 실수 시퀀스를 4개의 (dx, dy) 쌍으로 변환한다."""
    # ROS 파라미터가 중첩 목록을 지원하지 않으므로 길이 8 평탄 목록으로 받아 4쌍으로 나눈다
    if not isinstance(raw, (tuple, list)) or len(raw) != 8:
        raise ValueError(
            f'slot_offsets must be an 8-element sequence, got {raw!r}'
        )
    flat = [
        _require_finite_float(val, f'slot_offsets[{idx}]')
        for idx, val in enumerate(raw)
    ]
    return tuple((flat[i], flat[i + 1]) for i in range(0, 8, 2))


def _parse_pose(raw: Any, name: str) -> Pose:
    """Convert a Pose or {x, y, z, rz} mapping into a Pose."""
    if isinstance(raw, Pose):
        return raw
    if not isinstance(raw, Mapping):
        raise ValueError(f'{name} must be a mapping or Pose, got {raw!r}')
    expected = {'x', 'y', 'z', 'rz'}
    provided = set(raw.keys())
    if provided != expected:
        raise ValueError(
            f'{name} must have exact keys {sorted(expected)}, got {sorted(provided)}'
        )
    return Pose(
        x=_require_finite_float(raw['x'], f'{name}.x'),
        y=_require_finite_float(raw['y'], f'{name}.y'),
        z=_require_finite_float(raw['z'], f'{name}.z'),
        rz=_require_finite_float(raw['rz'], f'{name}.rz'),
    )


@dataclass(frozen=True)
class TaskConfig:
    """MissionRunner 실행에 사용하는 불변 검증 설정."""

    home: Pose
    observe_pick: Pose
    observe_place: Pose
    travel_z: float
    grasp_depth: float
    block_height: float
    release_clearance: float
    slot_offsets: tuple[tuple[float, float], ...]  # 마커 좌표계 기준 1층 4칸 (dx, dy) mm
    layers: int  # 쌓는 층 수 (1 이상)
    max_retries: int  # PALLETIZING 미션 전체에서 허용하는 파지 재시도 횟수 (0 이상)
    rz_offset: float
    min_confidence: float
    speed_j: float
    speed_l: float
    speed_home: float
    timeout_j_s: float
    timeout_l_s: float
    timeout_home_s: float
    open_settle_s: float
    abort_wait_s: float

    def __post_init__(self) -> None:
        """모든 설정 필드의 범위·유한성·타입을 검증하고 정규화한다."""
        object.__setattr__(self, 'home', _validate_pose(self.home, 'home'))
        object.__setattr__(
            self,
            'observe_pick',
            _validate_pose(self.observe_pick, 'observe_pick'),
        )
        object.__setattr__(
            self,
            'observe_place',
            _validate_pose(self.observe_place, 'observe_place'),
        )
        object.__setattr__(
            self,
            'slot_offsets',
            _validate_slot_offsets(self.slot_offsets),
        )
        object.__setattr__(
            self, 'layers', _require_int(self.layers, 'layers')
        )
        object.__setattr__(
            self, 'max_retries', _require_int(self.max_retries, 'max_retries')
        )

        scalar_names = (
            'travel_z',
            'grasp_depth',
            'block_height',
            'release_clearance',
            'rz_offset',
            'min_confidence',
            'speed_j',
            'speed_l',
            'speed_home',
            'timeout_j_s',
            'timeout_l_s',
            'timeout_home_s',
            'open_settle_s',
            'abort_wait_s',
        )
        for name in scalar_names:
            val = _require_finite_float(getattr(self, name), name)
            object.__setattr__(self, name, val)

        if self.layers < 1:
            raise ValueError(f'layers must be >= 1, got {self.layers!r}')
        if self.max_retries < 0:
            raise ValueError(
                f'max_retries must be >= 0, got {self.max_retries!r}'
            )
        if self.grasp_depth <= 0.0:
            raise ValueError(
                f'grasp_depth must be > 0, got {self.grasp_depth!r}'
            )
        if self.block_height <= 0.0:
            raise ValueError(
                f'block_height must be > 0, got {self.block_height!r}'
            )
        if self.release_clearance < 0.0:
            raise ValueError(
                f'release_clearance must be >= 0, got {self.release_clearance!r}'
            )
        if not 0.0 <= self.min_confidence <= 1.0:
            raise ValueError(
                f'min_confidence must be in [0, 1], got {self.min_confidence!r}'
            )

        for speed_name in ('speed_j', 'speed_l', 'speed_home'):
            speed_val = getattr(self, speed_name)
            if not 1.0 <= speed_val <= 100.0:
                raise ValueError(
                    f'{speed_name} must be in [1, 100], got {speed_val!r}'
                )

        positive_wait_names = (
            'timeout_j_s',
            'timeout_l_s',
            'timeout_home_s',
            'open_settle_s',
            'abort_wait_s',
        )
        for wait_name in positive_wait_names:
            wait_val = getattr(self, wait_name)
            if wait_val <= 0.0:
                raise ValueError(
                    f'{wait_name} must be > 0, got {wait_val!r}'
                )

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> 'TaskConfig':
        """평탄한 파라미터 딕셔너리에서 TaskConfig 인스턴스를 생성한다."""
        if not isinstance(data, Mapping):
            raise ValueError(
                f'TaskConfig data must be a mapping, got {type(data).__name__}'
            )

        expected_keys = {f.name for f in fields(cls)}
        provided_keys = set(data.keys())
        missing = expected_keys - provided_keys
        unknown = provided_keys - expected_keys
        if missing or unknown:
            raise ValueError(
                f'TaskConfig keys mismatch: missing={sorted(missing)}, '
                f'unknown={sorted(unknown)}'
            )

        kwargs: dict[str, Any] = dict(data)
        for pose_key in ('home', 'observe_pick', 'observe_place'):
            kwargs[pose_key] = _parse_pose(data[pose_key], pose_key)
        kwargs['slot_offsets'] = _parse_slot_offsets(data['slot_offsets'])

        return cls(**kwargs)


@dataclass(frozen=True)
class ClientTimeouts:
    """Immutable and validated timeout configuration for ROS service clients."""

    detect_timeout_s: float
    move_timeout_margin_s: float
    gripper_timeout_s: float
    recover_timeout_s: float

    def __post_init__(self) -> None:
        """Validate all client timeout fields as finite positive floats."""
        for f in fields(self):
            val = _require_finite_float(getattr(self, f.name), f.name)
            if val <= 0.0:
                raise ValueError(f'{f.name} must be > 0, got {val!r}')
            object.__setattr__(self, f.name, val)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> 'ClientTimeouts':
        """Build a ClientTimeouts from a flat dictionary of timeout values."""
        if not isinstance(data, Mapping):
            raise ValueError(
                'ClientTimeouts data must be a mapping, '
                f'got {type(data).__name__}'
            )

        expected_keys = {f.name for f in fields(cls)}
        provided_keys = set(data.keys())
        missing = expected_keys - provided_keys
        unknown = provided_keys - expected_keys
        if missing or unknown:
            raise ValueError(
                f'ClientTimeouts keys mismatch: missing={sorted(missing)}, '
                f'unknown={sorted(unknown)}'
            )

        return cls(**dict(data))
