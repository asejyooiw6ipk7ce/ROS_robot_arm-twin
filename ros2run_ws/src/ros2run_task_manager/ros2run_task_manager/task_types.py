"""Immutable data types used by task_manager core logic."""

# [모듈 개요]
# task_manager 내부의 좌표, 검출 대상, 서비스 응답 결과, 미션 종료 결과를 담는
# 불변(frozen) dataclass 모음이다.
#   - ROS 메시지/서비스 타입을 직접 쓰지 않고 순수 파이썬 값 객체로 변환해 다룬다.
#   - 모든 좌표는 base_link 기준 mm, 회전각은 deg 단위를 사용한다.

from dataclasses import dataclass

from ros2run_task_manager.task_constants import Event, GripState, ResultCode, Step


@dataclass(frozen=True)
class Pose:
    """TCP target or reference pose in base_link frame (mm, deg)."""

    x: float
    y: float
    z: float
    rz: float


@dataclass(frozen=True)
class Block:
    """Detected block in PICK scene corresponding to DetectedObject3D."""

    color: str
    x: float
    y: float
    z: float
    theta: float
    confidence: float


@dataclass(frozen=True)
class Marker:
    """Detected pallet marker in PALLET scene corresponding to DetectedPallet."""

    color: str
    marker_id: int
    x: float
    y: float
    z: float
    theta: float


@dataclass(frozen=True)
class DetectResult:
    """Result returned by PerceptionClient.detect()."""

    success: bool
    message: str = ''
    blocks: tuple[Block, ...] = ()
    pallets: tuple[Marker, ...] = ()


@dataclass(frozen=True)
class MoveResult:
    """Result returned by ControlClient.move_to() or recover()."""

    code: ResultCode
    message: str = ''


@dataclass(frozen=True)
class GripResult:
    """Result returned by ControlClient.gripper()."""

    code: ResultCode
    grip_state: GripState
    message: str = ''


@dataclass(frozen=True)
class MissionOutcome:
    """Terminal result of a mission execution."""

    event: Event
    step: Step
    reason: str = ''
    detail: str = ''
