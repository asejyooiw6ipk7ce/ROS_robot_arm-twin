"""Constants and failure reason strings shared across task_manager modules."""

# [모듈 개요]
# ros2run_interfaces의 메시지/서비스 상수 값과 TaskStatus 실패 사유 문자열을 순수 파이썬으로 정의한다.
#   - rclpy와 ros2run_interfaces를 직접 import하지 않기 위해 정수/문자열 상수를 복제해 둔다.
#   - interfaces 값과의 일치 여부는 test_task_constants.py에서 교차 검증한다.
#   - TaskStatus.reason 계약 문자열(REASON_*)과 제어 간섭 사유 집합(INTERFERENCE_REASONS)을
#     한곳에서 관리한다.

from enum import IntEnum


class Step(IntEnum):
    """Execution steps matching ros2run_interfaces/msg/TaskStatus STEP_* constants."""

    NONE = 0
    OBSERVE = 1
    DETECT = 2
    APPROACH = 3
    GRASP = 4
    RETREAT = 5
    PLACE = 6
    VERIFY = 7
    SAFE_FINISH = 8
    RETURN_HOME = 9


class Event(IntEnum):
    """Task status events matching ros2run_interfaces/msg/TaskStatus EV_* constants."""

    PROGRESS = 0
    DONE = 1
    FAILED = 2
    STOPPED = 3
    ERROR = 4


class MissionType(IntEnum):
    """Mission types matching ros2run_interfaces/srv/StartTask constants."""

    PALLETIZING = 1
    HOME = 2
    MANUAL = 3
    PLACE_ONE = 4


class ResultCode(IntEnum):
    """Control service result codes matching MoveTo/Gripper/Stop/Recover constants."""

    OK = 0
    STOPPED = 1
    REJECTED = 2
    TIMEOUT = 3
    FAILED = 4


class GripState(IntEnum):
    """Gripper states matching ros2run_interfaces/srv/Gripper GRIP_* constants."""

    UNKNOWN = 0
    OPEN = 1
    HOLDING = 2
    EMPTY = 3


class MoveMode(IntEnum):
    """Motion modes matching ros2run_interfaces/srv/MoveTo MODE_* constants."""

    J = 1
    L = 2


class GripperCmd(IntEnum):
    """Gripper commands matching ros2run_interfaces/srv/Gripper OPEN/CLOSE constants."""

    OPEN = 1
    CLOSE = 2


class Scene(IntEnum):
    """Perception scenes matching ros2run_interfaces/srv/Detect PICK/PALLET constants."""

    PICK = 1
    PALLET = 2


# DetectedObject3D.msg에 정의된 허용 블록 색상 목록
COLORS = ('RED', 'GREEN', 'BLUE', 'YELLOW', 'PURPLE', 'ORANGE')

# control_node가 외부 간섭 종료 시 message에 실어 보내는 표준 사유 (스펙 §8.5)
INTERFERENCE_REASONS = frozenset({'ESTOP', 'MANUAL_MODE', 'LINK_LOST'})

# TaskStatus.reason 표준 실패 사유 문자열
REASON_UNKNOWN_MARKER = 'UNKNOWN_MARKER'
REASON_UNKNOWN_COLOR = 'UNKNOWN_COLOR'
REASON_DETECT_FAILED = 'DETECT_FAILED'
REASON_GRIP_EMPTY = 'GRIP_EMPTY'
REASON_MOVE_REJECTED = 'MOVE_REJECTED'
REASON_MOVE_TIMEOUT = 'MOVE_TIMEOUT'
REASON_MOVE_FAILED = 'MOVE_FAILED'
REASON_GRIPPER_FAILED = 'GRIPPER_FAILED'
REASON_RECOVER_FAILED = 'RECOVER_FAILED'
REASON_ABORT_TIMEOUT = 'ABORT_TIMEOUT'
REASON_SAFE_FINISH_FAILED = 'SAFE_FINISH_FAILED'
REASON_SLOTS_FULL = 'SLOTS_FULL'  # PLACE_ONE 대상 마커의 슬롯이 모두 찬 경우
REASON_NO_PALLET = 'NO_PALLET'  # PALLETIZING에서 인식된 마커가 하나도 없는 경우
REASON_NO_PICKABLE_BLOCK = 'NO_PICKABLE_BLOCK'  # PALLETIZING 첫 인식에서 옮길 블록이 없음
