# task가 control에 보내는 이동 목표 (task → hmi_bridge). Unity 목표 미리보기용
uint32 mission_id
uint8 step             # TaskStatus STEP_* 값
uint8 MODE_J=1         # MoveTo.srv와 같은 값
uint8 MODE_L=2
uint8 mode
float64 x              # mm, base_link, TCP 목표
float64 y
float64 z
float64 rz             # deg
bool active            # true: 이 목표로 이동 중. false: 이동이 끝남(결과와 무관)
builtin_interfaces/Time stamp
