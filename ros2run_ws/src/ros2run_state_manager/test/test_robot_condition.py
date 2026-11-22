"""robot_condition 순수 판정 함수 단위 테스트."""

from types import SimpleNamespace

from ros2run_state_manager.robot_condition import robot_condition
from ros2run_state_manager.state_constants import RobotCondition


def test_robot_condition_grace_stale_reconnect_and_priority():
    """기동 유예·수신 지연·reconnect_flag·비상정지 우선순위 판정을 검증한다."""
    # 기동 유예 중에는 WAITING, 유예를 넘기면 LINK_LOST
    assert (
        robot_condition(
            None, None, now=3.0, started_at=0.0, link_timeout_s=2.0, startup_grace_s=5.0
        )
        == RobotCondition.WAITING
    )
    assert (
        robot_condition(
            None, None, now=6.0, started_at=0.0, link_timeout_s=2.0, startup_grace_s=5.0
        )
        == RobotCondition.LINK_LOST
    )

    ok_msg = SimpleNamespace(reconnect_flag=0, emg=0, robot_mode=0)
    assert (
        robot_condition(
            ok_msg, last_rx=9.0, now=10.5, started_at=0.0, link_timeout_s=2.0, startup_grace_s=5.0
        )
        == RobotCondition.OK
    )

    # 오래된 수신은 LINK_LOST
    assert (
        robot_condition(
            ok_msg, last_rx=7.0, now=10.5, started_at=0.0, link_timeout_s=2.0, startup_grace_s=5.0
        )
        == RobotCondition.LINK_LOST
    )

    # reconnect_flag != 0이면 emg/robot_mode가 0이어도 LINK_LOST
    reconnecting = SimpleNamespace(reconnect_flag=1, emg=0, robot_mode=0)
    assert (
        robot_condition(
            reconnecting,
            last_rx=10.0,
            now=10.5,
            started_at=0.0,
            link_timeout_s=2.0,
            startup_grace_s=5.0,
        )
        == RobotCondition.LINK_LOST
    )

    # emg와 manual 모드가 함께 켜져 있으면 ESTOP 우선
    estop_and_manual = SimpleNamespace(reconnect_flag=0, emg=1, robot_mode=1)
    assert (
        robot_condition(
            estop_and_manual,
            last_rx=10.0,
            now=10.5,
            started_at=0.0,
            link_timeout_s=2.0,
            startup_grace_s=5.0,
        )
        == RobotCondition.ESTOP
    )
