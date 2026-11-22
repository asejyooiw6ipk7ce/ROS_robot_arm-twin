"""state_constants 상수와 ros2run_interfaces 정의의 일치 여부 교차 검증."""

from ros2run_interfaces.msg import SystemStatus, TaskStatus
from ros2run_interfaces.srv import StartTask, SystemCommand, TaskControl

from ros2run_state_manager.state_constants import (
    ERR_LINK_LOST,
    ERR_NONE,
    ERR_ROBOT_MANUAL_MODE,
    ERR_TASK_ERROR,
    EVT_COMMAND_REJECTED,
    EVT_MISSION_DONE,
    EVT_MISSION_FAILED,
    EVT_MISSION_STOPPED,
    MissionType,
    SystemCmd,
    SystemState,
    TaskControlCmd,
    TaskEvent,
)


def test_state_and_command_constants_match_interfaces():
    """SystemState와 SystemCmd가 SystemStatus·SystemCommand 상수와 일치하는지 검증한다."""
    assert SystemState.IDLE == SystemStatus.IDLE
    assert SystemState.RUNNING == SystemStatus.RUNNING
    assert SystemState.HOMING == SystemStatus.HOMING
    assert SystemState.E_STOP == SystemStatus.E_STOP
    assert SystemState.ERROR == SystemStatus.ERROR

    assert SystemCmd.START == SystemCommand.Request.START
    assert SystemCmd.STOP == SystemCommand.Request.STOP
    assert SystemCmd.HOME == SystemCommand.Request.HOME
    assert SystemCmd.RESET == SystemCommand.Request.RESET
    assert SystemCmd.MANUAL == SystemCommand.Request.MANUAL


def test_task_and_string_constants_match_interfaces():
    """MissionType·TaskEvent·TaskControlCmd 및 이벤트·오류 문자열 일치를 검증한다."""
    assert MissionType.PALLETIZING == StartTask.Request.PALLETIZING
    assert MissionType.HOME == StartTask.Request.HOME
    assert MissionType.PLACE_ONE == StartTask.Request.PLACE_ONE

    assert TaskEvent.PROGRESS == TaskStatus.EV_PROGRESS
    assert TaskEvent.DONE == TaskStatus.EV_DONE
    assert TaskEvent.FAILED == TaskStatus.EV_FAILED
    assert TaskEvent.STOPPED == TaskStatus.EV_STOPPED
    assert TaskEvent.ERROR == TaskStatus.EV_ERROR

    assert TaskControlCmd.STOP == TaskControl.Request.STOP
    assert TaskControlCmd.ABORT == TaskControl.Request.ABORT

    assert EVT_MISSION_DONE == SystemStatus.EVT_MISSION_DONE
    assert EVT_MISSION_FAILED == SystemStatus.EVT_MISSION_FAILED
    assert EVT_MISSION_STOPPED == SystemStatus.EVT_MISSION_STOPPED
    assert EVT_COMMAND_REJECTED == SystemStatus.EVT_COMMAND_REJECTED

    assert ERR_NONE == SystemStatus.ERR_NONE
    assert ERR_LINK_LOST == SystemStatus.ERR_LINK_LOST
    assert ERR_ROBOT_MANUAL_MODE == SystemStatus.ERR_ROBOT_MANUAL_MODE
    assert ERR_TASK_ERROR == SystemStatus.ERR_TASK_ERROR
