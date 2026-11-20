"""Pure-Python external interference detection from FR5 non-realtime state."""

# [모듈 개요]
# ControlNode가 로봇에 명령을 보내기 전(on_move_to·on_gripper·on_recover)과 대기 중에
# 외부 간섭이 발생했는지 판정하는 순수 파이썬 모듈이다.
#   - ROS 의존성이 없어 단위 테스트에서 RobotNonrtState나 rclpy 없이 바로 검증할 수 있다.
#   - 판정 우선순위:
#     1) LINK_LOST  : 상태 미수신, 비정상 시각값, 또는 마지막 수신 후 max_age 초과
#                     (경계값 now - last_rx == max_age는 정상으로 허용)
#     2) ESTOP      : 물리 비상정지 눌림 (emg != 0)
#     3) MANUAL_MODE: 웹앱 등 외부에서 수동 모드 전환 (robot_mode != 0, 0=자동)
#   - 위 세 가지 간섭이 모두 없으면 None을 반환한다.

import math
from typing import Any, Optional

# ControlNode 서비스 응답(message)에 그대로 실어 보내는 표준 간섭 사유 문자열
REASON_ESTOP = 'ESTOP'
REASON_MANUAL_MODE = 'MANUAL_MODE'
REASON_LINK_LOST = 'LINK_LOST'


def interference_reason(
    state: Any,
    last_rx: Optional[float],
    now: float,
    max_age: float,
) -> Optional[str]:
    """Return interference reason ('ESTOP', 'MANUAL_MODE', 'LINK_LOST') or None."""
    # 아직 첫 /nonrt_state_data를 받지 못했으면 연결 끊김으로 간주
    if state is None or last_rx is None:
        return REASON_LINK_LOST

    try:
        rx_time = float(last_rx)
        now_time = float(now)
        limit = float(max_age)
    except (TypeError, ValueError):
        return REASON_LINK_LOST

    # 비유한(NaN/inf) 시각·한도나 0 이하의 max_age는 정상 판정이 불가하므로 차단
    if (
        not (
            math.isfinite(rx_time)
            and math.isfinite(now_time)
            and math.isfinite(limit)
        )
        or limit <= 0.0
    ):
        return REASON_LINK_LOST

    # 오래된(stale) 상태 메시지의 emg/robot_mode를 믿지 않고 LINK_LOST를 우선 반환
    if (now_time - rx_time) > limit:
        return REASON_LINK_LOST

    # 상태 필드가 누락되었거나 숫자가 아니면 손상된 샘플로 보고 LINK_LOST 처리
    try:
        emg = int(getattr(state, 'emg'))
        robot_mode = int(getattr(state, 'robot_mode'))
    except (AttributeError, TypeError, ValueError):
        return REASON_LINK_LOST

    # 물리 E-Stop을 수동 모드보다 우선한다 (비상정지 시 robot_mode 값과 무관하게 ESTOP 보고)
    if emg != 0:
        return REASON_ESTOP
    if robot_mode != 0:
        return REASON_MANUAL_MODE
    return None
