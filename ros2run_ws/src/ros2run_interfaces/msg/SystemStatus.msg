uint8 IDLE=0
uint8 RUNNING=1
# 2(PAUSED) 삭제. 번호 재사용 금지
uint8 HOMING=3
uint8 E_STOP=4
uint8 ERROR=5
uint8 state

string EVT_MISSION_DONE="MISSION_DONE"
string EVT_MISSION_FAILED="MISSION_FAILED"
string EVT_MISSION_STOPPED="MISSION_STOPPED"
string EVT_COMMAND_REJECTED="COMMAND_REJECTED"

string ERR_NONE=""
string ERR_LINK_LOST="LINK_LOST"
string ERR_ROBOT_MANUAL_MODE="ROBOT_MANUAL_MODE"
# 안전 마무리 또는 홈 이동 실패
string ERR_TASK_ERROR="TASK_ERROR"
string error_code

# MISSION_DONE, MISSION_FAILED, MISSION_STOPPED, ESTOP_DETECTED, COMMAND_REJECTED 등
string last_event
# 사람이 읽을 설명 (실패 원인 등)
string message
# 현재 또는 마지막 미션
uint32 mission_id
builtin_interfaces/Time stamp
