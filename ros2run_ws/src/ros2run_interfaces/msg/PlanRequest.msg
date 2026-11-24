# task_manager → hmi_bridge(hmi/plan_request) → Unity: 선반 칸까지 경로 계산 요청
# pick을 끝내고 선반 앞 관찰 자세에서 마커를 검출한 뒤 발행. 이후 task_manager는 SubmitPath를 기다린다.
uint32 mission_id
uint32 order_id
string slot_id             # "S-1" ~ "S-3"
uint8 level                # 층 1~3

# 칸에 놓을 TCP 목표 (마커 pose + 층 오프셋, 또는 폴백 절대 좌표)
float64 x                  # mm, base_link
float64 y
float64 z
float64 rz                 # deg

# 선반 기준 마커 pose. Unity가 선반 위치·충돌체를 맞추는 데 사용
bool marker_valid          # false면 ArUco 검출 실패 → 절대 티칭 좌표(shelves.yaml)로 계산된 목표
float64 marker_x           # mm, base_link, 마커 중심
float64 marker_y
float64 marker_z
float64 marker_theta       # deg

float32 timeout_s          # 이 시간 안에 SubmitPath가 없으면 PLAN_TIMEOUT 실패. 0이면 기본값
builtin_interfaces/Time stamp
