"""Pure pose and wrist angle calculations for picking and placing blocks."""

# [모듈 개요]
# 검출된 블록/마커 좌표와 TaskConfig 설정을 바탕으로 파지(approach/grasp) 및
# 놓기(above/release) TCP 목표 좌표를 계산하는 순수 함수 모음이다.
#   - [가정] 마커 theta는 base_link x축 기준 반시계(+) 회전각으로 간주한다
#     (Vision 담당과 인터페이스 §4.7 확정 전 임시 가정).
#   - [가정] place_poses는 마커 아래 2×2·다층 적재이며 marker.z를 책상 면 높이로 본다.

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


def place_poses(marker: Marker, slot: int, cfg: TaskConfig) -> tuple[Pose, Pose]:
    """
    마커와 슬롯 번호에 해당하는 놓기 위(above)·놓기(release) 자세를 계산한다.

    무엇을/왜: 마커 아래 2×2 칸 오프셋과 적층 층 높이를 반영해 목표 좌표를 구한다.
    인자:
        marker: 놓기 대상 팔레트 마커 정보.
        slot: 마커 내부 슬롯 번호 (0 ~ 4 * layers - 1).
        cfg: 슬롯 오프셋·층 수·블록 높이·그리퍼 깊이 설정.
    반환:
        (above, release) TCP 목표 Pose 튜플.
    주의:
        slot이 정수가 아니거나 유효 범위를 벗어나면 ValueError를 발생시킨다.
    """
    if isinstance(slot, bool) or not isinstance(slot, int):
        raise ValueError(f'slot must be an integer, got {slot!r}')
    total_slots = 4 * cfg.layers
    if not 0 <= slot < total_slots:
        raise ValueError(
            f'slot must be in [0, {total_slots - 1}], got {slot!r}'
        )
    layer, cell = divmod(slot, 4)
    # 오프셋 회전에는 마커 전체 각도(theta)를, 손목 회전에는 90도 대칭 정규화 각도를 사용한다
    x, y = slot_xy(marker, cfg.slot_offsets[cell])
    rz = wrap_180(cfg.rz_offset + normalize_square(marker.theta))
    # layer는 0부터 시작하므로 놓은 뒤 블록 윗면 높이는 (layer + 1) * block_height만큼 올라간다
    block_top_z = float(marker.z) + (layer + 1) * cfg.block_height
    release_z = block_top_z - cfg.grasp_depth + cfg.release_clearance
    above = Pose(x=x, y=y, z=cfg.travel_z, rz=rz)
    release = Pose(x=x, y=y, z=release_z, rz=rz)
    return (above, release)
