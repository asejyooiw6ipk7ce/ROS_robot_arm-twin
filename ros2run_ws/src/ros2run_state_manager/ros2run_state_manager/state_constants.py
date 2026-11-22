"""상태 관리자 모듈에서 공통으로 사용하는 상수와 사유 문자열."""

# [모듈 개요]
# ros2run_interfaces의 메시지/서비스 상수 값과 state_manager 내부 상태·이벤트·사유 문자열을
# 순수 파이썬으로 정의한다.
#   - rclpy와 ros2run_interfaces를 직접 import하지 않기 위해 정수/문자열 상수를 복제해 둔다.
#   - interfaces 값과의 일치 여부는 test_state_constants.py에서 교차 검증한다.

from enum import Enum, IntEnum


class SystemState(IntEnum):
    """ros2run_interfaces/msg/SystemStatus 상태 상수와 일치하는 시스템 상태."""

    IDLE = 0
    RUNNING = 1
    # 2(PAUSED)는 삭제되었으며 번호를 재사용하지 않는다.
    HOMING = 3
    E_STOP = 4
    ERROR = 5


class SystemCmd(IntEnum):
    """ros2run_interfaces/srv/SystemCommand 명령 상수와 일치하는 시스템 명령."""

    START = 1
    # 2(PAUSE), 3(RESUME)은 삭제되었으며 번호를 재사용하지 않는다.
    STOP = 4
    HOME = 5
    RESET = 6
    MANUAL = 7


class MissionType(IntEnum):
    """state_manager가 StartTask 요청에 사용하는 미션 유형 상수."""

    PALLETIZING = 1
    HOME = 2
    PLACE_ONE = 4


class TaskEvent(IntEnum):
    """ros2run_interfaces/msg/TaskStatus EV_* 상수와 일치하는 작업 이벤트."""

    PROGRESS = 0
    DONE = 1
    FAILED = 2
    STOPPED = 3
    ERROR = 4


class TaskControlCmd(IntEnum):
    """ros2run_interfaces/srv/TaskControl 명령 상수와 일치하는 작업 제어 명령."""

    STOP = 3
    ABORT = 4


class RobotCondition(str, Enum):
    """로봇 상태 토픽(/nonrt_state_data) 감시 판정 결과."""

    OK = 'OK'
    WAITING = 'WAITING'
    LINK_LOST = 'LINK_LOST'
    ESTOP = 'ESTOP'
    MANUAL_MODE = 'MANUAL_MODE'


# SystemStatus.msg에 정의된 last_event 표준 문자열
EVT_MISSION_DONE = 'MISSION_DONE'
EVT_MISSION_FAILED = 'MISSION_FAILED'
EVT_MISSION_STOPPED = 'MISSION_STOPPED'
EVT_COMMAND_REJECTED = 'COMMAND_REJECTED'

# state_manager가 추가로 발행하는 last_event 문자열
EVT_MISSION_STARTED = 'MISSION_STARTED'
EVT_STOP_REQUESTED = 'STOP_REQUESTED'
EVT_ESTOP_DETECTED = 'ESTOP_DETECTED'
EVT_LINK_LOST_DETECTED = 'LINK_LOST_DETECTED'
EVT_MANUAL_MODE_DETECTED = 'MANUAL_MODE_DETECTED'
EVT_TASK_ERROR = 'TASK_ERROR'

# SystemStatus.msg에 정의된 error_code 표준 문자열
ERR_NONE = ''
ERR_LINK_LOST = 'LINK_LOST'
ERR_ROBOT_MANUAL_MODE = 'ROBOT_MANUAL_MODE'
ERR_TASK_ERROR = 'TASK_ERROR'

# 명령 거부 및 제어 문제 기록용 사유 문자열
REASON_PENDING = 'PENDING'
REASON_BUSY = 'BUSY'
REASON_NOT_ALLOWED = 'NOT_ALLOWED'
REASON_NOT_IMPLEMENTED = 'NOT_IMPLEMENTED'
REASON_UNKNOWN_COMMAND = 'UNKNOWN_COMMAND'
REASON_ROBOT_NOT_READY = 'ROBOT_NOT_READY'
REASON_ESTOP = 'ESTOP'
REASON_MANUAL_MODE = 'MANUAL_MODE'
REASON_LINK_LOST = 'LINK_LOST'
REASON_TASK_UNAVAILABLE = 'TASK_UNAVAILABLE'
REASON_TASK_TIMEOUT = 'TASK_TIMEOUT'
REASON_TASK_CONTROL_REJECTED = 'TASK_CONTROL_REJECTED'
REASON_TASK_CONTROL_TIMEOUT = 'TASK_CONTROL_TIMEOUT'
REASON_TASK_CONTROL_UNAVAILABLE = 'TASK_CONTROL_UNAVAILABLE'
