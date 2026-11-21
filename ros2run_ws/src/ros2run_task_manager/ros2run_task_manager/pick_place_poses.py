"""Pure pose and wrist angle calculations for picking and placing blocks."""

# [모듈 개요]
# 검출된 블록/마커 좌표와 TaskConfig 설정을 바탕으로 파지(approach/grasp) 및
# 놓기(above/release) TCP 목표 좌표를 계산하는 순수 함수 모음이다.
#   - [가정] 마커 theta는 base_link x축 기준 반시계(+) 회전각으로 간주한다
#     (Vision 담당과 인터페이스 §4.7 확정 전 임시 가정).
#   - [가정] place_poses는 1층 고정 적재이며 marker.z를 책상 면 높이로 본다.

import math

from ros2run_task_manager.task_config import TaskConfig
from ros2run_task_manager.task_types import Block, Marker, Pose


def normalize_square(theta_deg: float) -> float:
    """Fold an angle into [-45, 45) using 90-degree symmetry of a square block."""
    folded = (float(theta_deg) + 45.0) % 90.0 - 45.0
    # 부동소수점 오차로 45.0 경계에 걸리면 -45.0으로 접는다
    return -45.0 if folded >= 45.0 else folded


def wrap_180(theta_deg: float) -> float:
    """Wrap an angle into [-180, 180)."""
    wrapped = (float(theta_deg) + 180.0) % 360.0 - 180.0
    return -180.0 if wrapped >= 180.0 else wrapped


def grasp_poses(block: Block, cfg: TaskConfig) -> tuple[Pose, Pose]:
    """Return (above, grasp) TCP poses for picking a block."""
    rz = wrap_180(cfg.rz_offset + normalize_square(block.theta))
    bx = float(block.x)
    by = float(block.y)
    above = Pose(x=bx, y=by, z=cfg.travel_z, rz=rz)
    grasp = Pose(x=bx, y=by, z=float(block.z) - cfg.grasp_depth, rz=rz)
    return (above, grasp)


def slot_xy(
    marker: Marker,
    offset: tuple[float, float],
) -> tuple[float, float]:
    """Rotate a marker-frame offset by the marker angle and add it to the marker position."""
    # [가정] marker.theta는 base_link x축 기준 반시계(+) 회전각
    rad = math.radians(float(marker.theta))
    cos_t = math.cos(rad)
    sin_t = math.sin(rad)
    dx, dy = float(offset[0]), float(offset[1])
    x = float(marker.x) + dx * cos_t - dy * sin_t
    y = float(marker.y) + dx * sin_t + dy * cos_t
    return (x, y)


def place_poses(marker: Marker, cfg: TaskConfig) -> tuple[Pose, Pose]:
    """Return (above, release) TCP poses for placing on the first slot of a marker."""
    # 오프셋 회전에는 마커 전체 각도(theta)를, 손목 회전에는 90도 대칭 정규화 각도를 사용한다
    x, y = slot_xy(marker, cfg.place_offset)
    rz = wrap_180(cfg.rz_offset + normalize_square(marker.theta))
    # [가정] 1층 고정 적재이며 marker.z를 책상 면 높이로 간주한다
    block_top_z = float(marker.z) + cfg.block_height
    release_z = block_top_z - cfg.grasp_depth + cfg.release_clearance
    above = Pose(x=x, y=y, z=cfg.travel_z, rz=rz)
    release = Pose(x=x, y=y, z=release_z, rz=rz)
    return (above, release)
