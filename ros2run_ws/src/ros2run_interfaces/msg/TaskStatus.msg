uint32 mission_id
uint8 mission_type  # StartTask 상수와 같음

uint8 STEP_NONE=0
uint8 STEP_OBSERVE=1
uint8 STEP_DETECT=2
uint8 STEP_APPROACH=3
uint8 STEP_GRASP=4
uint8 STEP_RETREAT=5
uint8 STEP_PLACE=6
uint8 STEP_VERIFY=7
uint8 STEP_SAFE_FINISH=8  # 실패 후 안전 높이 상승 → 홈
uint8 STEP_RETURN_HOME=9  # 전체 완료 후 홈 복귀 (성공 경로). 실패 경로는 SAFE_FINISH
uint8 STEP_OBSERVE_SHELF=10  # 입고: 선반 앞 관찰 자세에서 ArUco 검출
uint8 STEP_WAIT_PATH=11      # 입고: Unity의 SubmitPath 대기 (PlanRequest 발행 후)
uint8 step

uint8 EV_PROGRESS=0  # 진행 중 (종료 아님)
uint8 EV_DONE=1
uint8 EV_FAILED=2
uint8 EV_STOPPED=3
uint8 EV_ERROR=4
uint8 event

string reason                 # EV_FAILED일 때 사유: UNKNOWN_COLOR, UNKNOWN_MARKER 등
                              # 입고: SLOT_FULL, SKU_MISMATCH, NO_ITEM, NO_SHELF_MARKER, NO_PATH, PLAN_TIMEOUT, PATH_REJECTED
uint32 order_id               # 입고 주문 ID. 입고가 아니면 0
string slot_id                # 입고 목표 칸. 입고가 아니면 ""
uint16 placed_count
uint16 total
builtin_interfaces/Time stamp

string[] placed_colors        # 이번 미션에서 놓은 블록의 색 (놓은 순서)
int32[] placed_marker_ids     # 놓은 마커 id, placed_colors와 같은 순서