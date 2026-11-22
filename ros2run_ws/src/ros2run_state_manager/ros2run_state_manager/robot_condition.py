"""FR5 비실시간 상태 메시지 기반 로봇 조건 순수 판정 함수."""

# [모듈 개요]
# /nonrt_state_data 마지막 수신 메시지와 시각을 바탕으로 로봇 연결·비상정지·모드 상태를
# 판정하는 순수 파이썬 모듈이다.
#   - ROS 의존성이 없어 RobotNonrtState나 rclpy 없이 단위 테스트로 검증할 수 있다.
#   - 판정 순서:
#     1) 미수신: startup_grace_s 이내면 WAITING, 초과하면 LINK_LOST
#     2) 수신 지연: now - last_rx > link_timeout_s 이면 LINK_LOST
#     3) 재연결 플래그: reconnect_flag != 0 이면 LINK_LOST
#     4) 필드 누락·변환 실패 시 LINK_LOST
#     5) emg != 0 이면 ESTOP
#     6) robot_mode != 0 이면 MANUAL_MODE
#     7) 그 외 OK

import math
from typing import Any, Optional

from ros2run_state_manager.state_constants import RobotCondition


def robot_condition(
    msg: Any,
    last_rx: Optional[float],
    now: float,
    started_at: float,
    link_timeout_s: float,
    startup_grace_s: float,
) -> RobotCondition:
    """
    수신된 로봇 상태와 시각 정보를 바탕으로 현재 로봇 조건을 판정한다.

    인자:
        msg: 마지막으로 수신한 RobotNonrtState 메시지(없으면 None).
        last_rx: 마지막 메시지 수신 시각(초). 미수신 시 None.
        now: 현재 판정 기준 시각(초).
        started_at: 노드 기동 시각(초).
        link_timeout_s: 상태 수신 허용 최대 지연 시간(초, 0보다 커야 함).
        startup_grace_s: 기동 직후 첫 메시지 대기 유예 시간(초, 0 이상).

    반환:
        RobotCondition 열거형 값(OK, WAITING, LINK_LOST, ESTOP, MANUAL_MODE).

    부작용:
        없음(순수 판정 함수).
    """
    try:
        now_time = float(now)
        started_time = float(started_at)
        timeout = float(link_timeout_s)
        grace = float(startup_grace_s)
    except (TypeError, ValueError):
        return RobotCondition.LINK_LOST

    # 비정상 수치나 유효하지 않은 시간 설정이면 안전을 위해 연결 끊김으로 간주한다.
    if (
        not (
            math.isfinite(now_time)
            and math.isfinite(started_time)
            and math.isfinite(timeout)
            and math.isfinite(grace)
        )
        or timeout <= 0.0
        or grace < 0.0
    ):
        return RobotCondition.LINK_LOST

    # 아직 첫 상태 메시지를 받지 못한 경우 기동 유예 시간 동안만 WAITING을 유지한다.
    if msg is None or last_rx is None:
        if (now_time - started_time) <= grace:
            return RobotCondition.WAITING
        return RobotCondition.LINK_LOST

    try:
        rx_time = float(last_rx)
    except (TypeError, ValueError):
        return RobotCondition.LINK_LOST

    if not math.isfinite(rx_time) or (now_time - rx_time) > timeout:
        return RobotCondition.LINK_LOST

    try:
        reconnect_flag = int(getattr(msg, 'reconnect_flag'))
        emg = int(getattr(msg, 'emg'))
        robot_mode = int(getattr(msg, 'robot_mode'))
    except (AttributeError, TypeError, ValueError):
        return RobotCondition.LINK_LOST

    # 드라이버는 로봇 연결을 잃어도 토픽을 계속 발행하며 나머지 필드를 0으로 채워 보낸다.
    if reconnect_flag != 0:
        return RobotCondition.LINK_LOST

    # 물리 비상정지는 수동 모드보다 우선 판정한다.
    if emg != 0:
        return RobotCondition.ESTOP
    if robot_mode != 0:
        return RobotCondition.MANUAL_MODE
    return RobotCondition.OK
