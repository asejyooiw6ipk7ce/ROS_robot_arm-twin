"""Cross-check task_constants against ros2run_interfaces definitions."""

from ros2run_interfaces.msg import DetectedObject3D, TaskStatus
from ros2run_interfaces.srv import Detect, Gripper, MoveTo, Recover, StartTask, Stop

from ros2run_task_manager.task_constants import (
    COLORS,
    Event,
    GripperCmd,
    GripState,
    INTERFERENCE_REASONS,
    MissionType,
    MoveMode,
    REASON_ABORT_TIMEOUT,
    REASON_DETECT_FAILED,
    REASON_GRIP_EMPTY,
    REASON_GRIPPER_FAILED,
    REASON_MOVE_FAILED,
    REASON_MOVE_REJECTED,
    REASON_MOVE_TIMEOUT,
    REASON_RECOVER_FAILED,
    REASON_SAFE_FINISH_FAILED,
    REASON_UNKNOWN_COLOR,
    REASON_UNKNOWN_MARKER,
    ResultCode,
    Scene,
    Step,
)


def test_step_constants_match_task_status():
    """Verify Step enum matches TaskStatus.STEP_* constants."""
    assert Step.NONE == TaskStatus.STEP_NONE
    assert Step.OBSERVE == TaskStatus.STEP_OBSERVE
    assert Step.DETECT == TaskStatus.STEP_DETECT
    assert Step.APPROACH == TaskStatus.STEP_APPROACH
    assert Step.GRASP == TaskStatus.STEP_GRASP
    assert Step.RETREAT == TaskStatus.STEP_RETREAT
    assert Step.PLACE == TaskStatus.STEP_PLACE
    assert Step.VERIFY == TaskStatus.STEP_VERIFY
    assert Step.SAFE_FINISH == TaskStatus.STEP_SAFE_FINISH
    assert Step.RETURN_HOME == TaskStatus.STEP_RETURN_HOME


def test_event_constants_match_task_status():
    """Verify Event enum matches TaskStatus.EV_* constants."""
    assert Event.PROGRESS == TaskStatus.EV_PROGRESS
    assert Event.DONE == TaskStatus.EV_DONE
    assert Event.FAILED == TaskStatus.EV_FAILED
    assert Event.STOPPED == TaskStatus.EV_STOPPED
    assert Event.ERROR == TaskStatus.EV_ERROR


def test_mission_type_constants_match_start_task():
    """Verify MissionType enum matches StartTask request constants."""
    assert MissionType.PALLETIZING == StartTask.Request.PALLETIZING
    assert MissionType.HOME == StartTask.Request.HOME
    assert MissionType.MANUAL == StartTask.Request.MANUAL
    assert MissionType.PLACE_ONE == StartTask.Request.PLACE_ONE


def test_result_code_constants_match_control_services():
    """Verify ResultCode enum matches MoveTo, Gripper, Stop, and Recover constants."""
    assert ResultCode.OK == MoveTo.Response.OK
    assert ResultCode.STOPPED == MoveTo.Response.STOPPED
    assert ResultCode.REJECTED == MoveTo.Response.REJECTED
    assert ResultCode.TIMEOUT == MoveTo.Response.TIMEOUT
    assert ResultCode.FAILED == MoveTo.Response.FAILED

    assert ResultCode.OK == Gripper.Response.OK
    assert ResultCode.STOPPED == Gripper.Response.STOPPED
    assert ResultCode.TIMEOUT == Gripper.Response.TIMEOUT
    assert ResultCode.FAILED == Gripper.Response.FAILED

    assert ResultCode.OK == Stop.Response.OK
    assert ResultCode.FAILED == Stop.Response.FAILED

    assert ResultCode.OK == Recover.Response.OK
    assert ResultCode.FAILED == Recover.Response.FAILED


def test_grip_state_and_cmd_constants_match_gripper_srv():
    """Verify GripState and GripperCmd match Gripper.srv constants."""
    assert GripState.UNKNOWN == Gripper.Response.GRIP_UNKNOWN
    assert GripState.OPEN == Gripper.Response.GRIP_OPEN
    assert GripState.HOLDING == Gripper.Response.GRIP_HOLDING
    assert GripState.EMPTY == Gripper.Response.GRIP_EMPTY

    assert GripperCmd.OPEN == Gripper.Request.OPEN
    assert GripperCmd.CLOSE == Gripper.Request.CLOSE


def test_move_mode_and_scene_constants_match_services():
    """Verify MoveMode and Scene enums match MoveTo and Detect constants."""
    assert MoveMode.J == MoveTo.Request.MODE_J
    assert MoveMode.L == MoveTo.Request.MODE_L

    assert Scene.PICK == Detect.Request.PICK
    assert Scene.PALLET == Detect.Request.PALLET


def test_colors_match_detected_object_3d():
    """Verify COLORS matches DetectedObject3D color string constants."""
    expected = {
        DetectedObject3D.RED,
        DetectedObject3D.GREEN,
        DetectedObject3D.BLUE,
        DetectedObject3D.YELLOW,
        DetectedObject3D.PURPLE,
        DetectedObject3D.ORANGE,
    }
    assert set(COLORS) == expected
    assert len(COLORS) == len(expected)


def test_reason_and_interference_string_constants():
    """Verify failure reason and interference reason string constants."""
    assert INTERFERENCE_REASONS == frozenset({'ESTOP', 'MANUAL_MODE', 'LINK_LOST'})
    assert REASON_UNKNOWN_MARKER == 'UNKNOWN_MARKER'
    assert REASON_UNKNOWN_COLOR == 'UNKNOWN_COLOR'
    assert REASON_DETECT_FAILED == 'DETECT_FAILED'
    assert REASON_GRIP_EMPTY == 'GRIP_EMPTY'
    assert REASON_MOVE_REJECTED == 'MOVE_REJECTED'
    assert REASON_MOVE_TIMEOUT == 'MOVE_TIMEOUT'
    assert REASON_MOVE_FAILED == 'MOVE_FAILED'
    assert REASON_GRIPPER_FAILED == 'GRIPPER_FAILED'
    assert REASON_RECOVER_FAILED == 'RECOVER_FAILED'
    assert REASON_ABORT_TIMEOUT == 'ABORT_TIMEOUT'
    assert REASON_SAFE_FINISH_FAILED == 'SAFE_FINISH_FAILED'
