# 그리퍼 상태 (control → hmi_bridge). 그리퍼 상태의 원본은 control이다.
uint8 GRIP_UNKNOWN=0   # Gripper.srv와 같은 값
uint8 GRIP_OPEN=1
uint8 GRIP_HOLDING=2   # 닫았고 물체 있음
uint8 GRIP_EMPTY=3     # 닫았는데 물체 없음
uint8 grip_state

uint8 CMD_NONE=0       # 기동 후 아직 명령 없음
uint8 CMD_OPEN=1       # Gripper.srv OPEN과 같은 값
uint8 CMD_CLOSE=2
uint8 last_cmd

float32 pos            # %, 마지막 명령의 실제 목표 위치 (요청 pos=0이면 YAML 기본값으로 바꾼 값). 명령 없음이면 0
uint8 result_code      # 마지막 Gripper 응답 result_code (OK=0, STOPPED=1, TIMEOUT=3, FAILED=4). 명령 없음이면 0
builtin_interfaces/Time stamp
