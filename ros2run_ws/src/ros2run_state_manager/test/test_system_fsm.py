"""SystemFsm 상태 전이 및 명령 가드 단위 테스트."""

import json

from ros2run_state_manager.state_constants import (
    ERR_LINK_LOST,
    ERR_NONE,
    ERR_ROBOT_MANUAL_MODE,
    ERR_TASK_ERROR,
    EVT_COMMAND_REJECTED,
    EVT_ESTOP_DETECTED,
    EVT_LINK_LOST_DETECTED,
    EVT_MISSION_DONE,
    EVT_MISSION_FAILED,
    EVT_MISSION_STARTED,
    EVT_MISSION_STOPPED,
    EVT_STOP_REQUESTED,
    EVT_TASK_ERROR,
    MissionType,
    REASON_BUSY,
    REASON_ESTOP,
    REASON_LINK_LOST,
    REASON_MANUAL_MODE,
    REASON_PENDING,
    REASON_ROBOT_NOT_READY,
    REASON_TASK_TIMEOUT,
    RobotCondition,
    SystemCmd,
    SystemState,
    TaskControlCmd,
    TaskEvent,
)
from ros2run_state_manager.system_fsm import SystemFsm


def test_idle_start_and_pending_guard():
    """IDLE에서 START 수락 시 PALLETIZING 요청을 생성하고 대기 중 HOME은 PENDING으로 거부한다."""
    fsm = SystemFsm()
    res = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True)
    assert res.accepted is True
    assert res.message == ''
    assert res.start is not None
    assert res.start.mission_type == MissionType.PALLETIZING
    assert res.start.param == ''
    assert fsm.pending_request_id == res.start.request_id

    pending_res = fsm.handle_command(SystemCmd.HOME, RobotCondition.OK, task_ready=True)
    assert pending_res.accepted is False
    assert pending_res.message == REASON_PENDING
    assert pending_res.start is None


def test_start_response_accept_and_reject():
    """비동기 StartTask 수락 시 RUNNING 전이 및 거부 시 사유 기록을 검증한다."""
    fsm = SystemFsm()
    req1 = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req1 is not None

    ctrl = fsm.on_start_response(
        req1.request_id,
        accepted=False,
        message='GRIPPER_HOLDING',
        mission_id=0,
    )
    assert ctrl is None
    assert fsm.state == SystemState.IDLE
    assert fsm.last_event == EVT_COMMAND_REJECTED
    assert fsm.message == 'GRIPPER_HOLDING'
    assert fsm.pending_request_id is None

    req2 = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req2 is not None
    ctrl = fsm.on_start_response(req2.request_id, accepted=True, message='', mission_id=42)
    assert ctrl is None
    assert fsm.state == SystemState.RUNNING
    assert fsm.mission_id == 42
    assert fsm.last_event == EVT_MISSION_STARTED
    assert fsm.message == ''


def test_late_acceptance_triggers_abort_without_transition():
    """타임아웃·간섭·대기 중 STOP 이후 늦은 수락이 오면 상태를 바꾸지 않고 ABORT를 반환한다."""
    # 1) 타임아웃 뒤 늦은 수락
    fsm_timeout = SystemFsm()
    req = fsm_timeout.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req is not None
    fsm_timeout.on_start_timeout(req.request_id)
    assert fsm_timeout.state == SystemState.IDLE
    assert fsm_timeout.last_event == EVT_COMMAND_REJECTED
    assert fsm_timeout.message == REASON_TASK_TIMEOUT
    assert fsm_timeout.on_start_response(req.request_id, True, '', 10) == TaskControlCmd.ABORT
    assert fsm_timeout.state == SystemState.IDLE

    # 2) E_STOP 간섭 뒤 늦은 수락
    fsm_estop = SystemFsm()
    req = fsm_estop.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req is not None
    assert fsm_estop.on_robot_condition(RobotCondition.ESTOP) == TaskControlCmd.ABORT
    assert fsm_estop.state == SystemState.E_STOP
    assert fsm_estop.on_start_response(req.request_id, True, '', 11) == TaskControlCmd.ABORT
    assert fsm_estop.state == SystemState.E_STOP

    # 3) 대기 중 STOP 뒤 늦은 수락
    fsm_stop = SystemFsm()
    req = fsm_stop.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req is not None
    stop_res = fsm_stop.handle_command(SystemCmd.STOP, RobotCondition.OK, task_ready=True)
    assert stop_res.accepted is True
    assert stop_res.control is None
    assert fsm_stop.last_event == EVT_STOP_REQUESTED
    assert fsm_stop.on_start_response(req.request_id, True, '', 12) == TaskControlCmd.ABORT
    assert fsm_stop.state == SystemState.IDLE


def test_running_busy_and_immediate_stop():
    """RUNNING 상태에서 START는 BUSY로 거부하고 STOP은 즉시 IDLE 전이 및 STOP 제어를 반환한다."""
    fsm = SystemFsm()
    req = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req is not None
    fsm.on_start_response(req.request_id, accepted=True, message='', mission_id=5)

    busy_res = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True)
    assert busy_res.accepted is False
    assert busy_res.message == REASON_BUSY

    stop_res = fsm.handle_command(SystemCmd.STOP, RobotCondition.OK, task_ready=True)
    assert stop_res.accepted is True
    assert stop_res.control == TaskControlCmd.STOP
    assert fsm.state == SystemState.IDLE
    assert fsm.last_event == EVT_STOP_REQUESTED


def test_place_builds_place_one_json_param():
    """PLACE 요청은 PLACE_ONE 미션과 color·marker_id JSON 파라미터를 생성한다."""
    fsm = SystemFsm()
    res = fsm.handle_place('RED', 3, RobotCondition.OK, task_ready=True)
    assert res.accepted is True
    assert res.start is not None
    assert res.start.mission_type == MissionType.PLACE_ONE
    assert json.loads(res.start.param) == {'color': 'RED', 'marker_id': 3}


def test_task_status_filtering_dedup_and_error():
    """TaskStatus는 다른 mission_id와 중복 종료를 무시하고 FAILED/ERROR를 상태에 반영한다."""
    fsm = SystemFsm()
    req = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req is not None
    fsm.on_start_response(req.request_id, accepted=True, message='', mission_id=7)

    # 다른 mission_id 무시
    fsm.on_task_status(mission_id=99, event=TaskEvent.DONE, reason='')
    assert fsm.state == SystemState.RUNNING

    # FAILED 처리 후 같은 mission_id의 재수신 이벤트 무시
    fsm.on_task_status(mission_id=7, event=TaskEvent.FAILED, reason='NO_PALLET')
    assert fsm.state == SystemState.IDLE
    assert fsm.last_event == EVT_MISSION_FAILED
    assert fsm.message == 'NO_PALLET'

    fsm.on_task_status(mission_id=7, event=TaskEvent.DONE, reason='')
    assert fsm.last_event == EVT_MISSION_FAILED
    assert fsm.message == 'NO_PALLET'

    # 새 미션에서 ERROR 수신 시 ERROR 전이 및 error_code=TASK_ERROR
    req2 = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req2 is not None
    fsm.on_start_response(req2.request_id, accepted=True, message='', mission_id=8)
    fsm.on_task_status(mission_id=8, event=TaskEvent.ERROR, reason='SAFE_FINISH_FAILED')
    assert fsm.state == SystemState.ERROR
    assert fsm.error_code == ERR_TASK_ERROR
    assert fsm.last_event == EVT_TASK_ERROR
    assert fsm.message == 'SAFE_FINISH_FAILED'


def test_robot_interference_priority():
    """ESTOP은 ERROR보다 우선하고 E_STOP 상태에서는 LINK_LOST가 상태를 덮어쓰지 않는다."""
    fsm = SystemFsm()
    req = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req is not None
    fsm.on_start_response(req.request_id, accepted=True, message='', mission_id=1)

    assert fsm.on_robot_condition(RobotCondition.ESTOP) == TaskControlCmd.ABORT
    assert fsm.state == SystemState.E_STOP
    assert fsm.error_code == ERR_NONE
    assert fsm.last_event == EVT_ESTOP_DETECTED

    # E_STOP 상태에서 LINK_LOST가 와도 E_STOP을 유지한다.
    assert fsm.on_robot_condition(RobotCondition.LINK_LOST) is None
    assert fsm.state == SystemState.E_STOP

    # ERROR 상태에서 ESTOP이 발생하면 E_STOP으로 격상한다.
    fsm_err = SystemFsm()
    assert fsm_err.on_robot_condition(RobotCondition.MANUAL_MODE) == TaskControlCmd.ABORT
    assert fsm_err.state == SystemState.ERROR
    assert fsm_err.error_code == ERR_ROBOT_MANUAL_MODE
    assert fsm_err.on_robot_condition(RobotCondition.ESTOP) == TaskControlCmd.ABORT
    assert fsm_err.state == SystemState.E_STOP


def test_reset_guard_and_homing_transition():
    """RESET은 로봇 조건이 OK가 아니면 해당 사유로 거부하고 OK이면 HOME 수락 시 HOMING이 된다."""
    fsm = SystemFsm()
    assert fsm.on_robot_condition(RobotCondition.LINK_LOST) == TaskControlCmd.ABORT
    assert fsm.state == SystemState.ERROR
    assert fsm.error_code == ERR_LINK_LOST
    assert fsm.last_event == EVT_LINK_LOST_DETECTED

    for cond, expected_reason in (
        (RobotCondition.WAITING, REASON_ROBOT_NOT_READY),
        (RobotCondition.LINK_LOST, REASON_LINK_LOST),
        (RobotCondition.ESTOP, REASON_ESTOP),
        (RobotCondition.MANUAL_MODE, REASON_MANUAL_MODE),
    ):
        rejected = fsm.handle_command(SystemCmd.RESET, cond, task_ready=True)
        assert rejected.accepted is False
        assert rejected.message == expected_reason

    ok_res = fsm.handle_command(SystemCmd.RESET, RobotCondition.OK, task_ready=True)
    assert ok_res.accepted is True
    assert ok_res.start is not None
    assert ok_res.start.mission_type == MissionType.HOME

    fsm.on_start_response(ok_res.start.request_id, accepted=True, message='', mission_id=9)
    assert fsm.state == SystemState.HOMING
    assert fsm.error_code == ERR_NONE
    fsm.on_task_status(mission_id=9, event=TaskEvent.DONE, reason='')
    assert fsm.state == SystemState.IDLE
    assert fsm.last_event == EVT_MISSION_DONE


def test_poll_auto_home_once_and_disarmed_on_error():
    """기동 자동 HOME은 조건 충족 시 1회만 반환되며 사전에 ERROR가 되면 실행되지 않는다."""
    fsm = SystemFsm()
    assert fsm.poll_auto_home(RobotCondition.WAITING, task_ready=True) is None
    assert fsm.poll_auto_home(RobotCondition.OK, task_ready=False) is None

    req = fsm.poll_auto_home(RobotCondition.OK, task_ready=True)
    assert req is not None
    assert req.mission_type == MissionType.HOME
    assert fsm.poll_auto_home(RobotCondition.OK, task_ready=True) is None

    fsm_err = SystemFsm()
    fsm_err.on_robot_condition(RobotCondition.LINK_LOST)
    assert fsm_err.poll_auto_home(RobotCondition.OK, task_ready=True) is None


def test_reused_mission_id_after_task_restart_handles_done():
    """노드 재기동으로 같은 mission_id가 다시 발급돼도 종료 이벤트(DONE)를 정상 처리한다."""
    fsm = SystemFsm()
    req1 = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req1 is not None
    fsm.on_start_response(req1.request_id, accepted=True, message='', mission_id=1)
    fsm.on_task_status(mission_id=1, event=TaskEvent.DONE, reason='')
    assert fsm.state == SystemState.IDLE
    assert fsm.last_event == EVT_MISSION_DONE

    # task_manager 재기동으로 mission_id=1이 재발급되는 상황
    req2 = fsm.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req2 is not None
    fsm.on_start_response(req2.request_id, accepted=True, message='', mission_id=1)
    assert fsm.state == SystemState.RUNNING
    assert fsm.last_event == EVT_MISSION_STARTED

    fsm.on_task_status(mission_id=1, event=TaskEvent.DONE, reason='')
    assert fsm.state == SystemState.IDLE
    assert fsm.last_event == EVT_MISSION_DONE


def test_task_stopped_preserves_cause_event_in_estop_and_error():
    """E_STOP·ERROR 상태에서는 STOPPED 보고가 원인 이벤트를 덮어쓰지 않고 IDLE에서만 갱신한다."""
    # 1) E_STOP 전이 뒤 STOPPED 보고 도착 시 ESTOP_DETECTED 유지
    fsm_estop = SystemFsm()
    req1 = fsm_estop.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req1 is not None
    fsm_estop.on_start_response(req1.request_id, accepted=True, message='', mission_id=1)
    assert fsm_estop.on_robot_condition(RobotCondition.ESTOP) == TaskControlCmd.ABORT
    fsm_estop.on_task_status(mission_id=1, event=TaskEvent.STOPPED, reason='ESTOP')
    assert fsm_estop.state == SystemState.E_STOP
    assert fsm_estop.last_event == EVT_ESTOP_DETECTED
    assert fsm_estop.message == ''

    # 2) LINK_LOST ERROR 전이 뒤 STOPPED 보고 도착 시 LINK_LOST_DETECTED 유지
    fsm_err = SystemFsm()
    req2 = fsm_err.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req2 is not None
    fsm_err.on_start_response(req2.request_id, accepted=True, message='', mission_id=1)
    assert fsm_err.on_robot_condition(RobotCondition.LINK_LOST) == TaskControlCmd.ABORT
    fsm_err.on_task_status(mission_id=1, event=TaskEvent.STOPPED, reason='')
    assert fsm_err.state == SystemState.ERROR
    assert fsm_err.error_code == ERR_LINK_LOST
    assert fsm_err.last_event == EVT_LINK_LOST_DETECTED

    # 3) STOP 명령으로 IDLE 전이 뒤 STOPPED 보고 도착 시 MISSION_STOPPED 갱신 유지
    fsm_stop = SystemFsm()
    req3 = fsm_stop.handle_command(SystemCmd.START, RobotCondition.OK, task_ready=True).start
    assert req3 is not None
    fsm_stop.on_start_response(req3.request_id, accepted=True, message='', mission_id=1)
    stop_res = fsm_stop.handle_command(SystemCmd.STOP, RobotCondition.OK, task_ready=True)
    assert stop_res.accepted is True
    fsm_stop.on_task_status(mission_id=1, event=TaskEvent.STOPPED, reason='')
    assert fsm_stop.state == SystemState.IDLE
    assert fsm_stop.last_event == EVT_MISSION_STOPPED
