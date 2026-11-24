# 팀 합의서 (인터페이스)

> 상태 표기: ⬜ 미정 · 🟨 논의 중 · ✅ 확정
> 확정된 항목을 바꿀 때는 팀 전체에 알리고 이 문서를 먼저 수정합니다.
> 추측으로 채우지 말고, 모르면 ⬜ 그대로 둡니다.

## 0. 참여자 / 담당

| 역할 | 담당자 | 연락처 |
|---|---|---|
| 로봇팔 제어 | | |
| 카메라 인식 | | |
| Unity 디지털트윈 | | |

## 1. 통신 방식 ⬜

- [ ] ROS2 토픽 (Unity ↔ ROS2 연결 수단: ROS-TCP-Connector / rosbridge / 기타: ____)
- [ ] 소켓 (프로토콜: TCP / UDP / WebSocket, 포트: ____)
- [ ] 메시지 인코딩: JSON / ROS 메시지(CDR) / 기타: ____
- [ ] 네트워크: Unity PC IP ____ / ROS2 PC IP ____ / 도메인 ID(ROS_DOMAIN_ID) ____

## 2. 좌표계 ⬜

- [ ] 기준 프레임 (로봇 베이스 기준 / 테이블 기준 / 마커 기준): ____
- [ ] 축 방향 (X, Y, Z 방향 정의, 오른손 좌표계 여부): ____
- [ ] Unity 좌표와의 변환 규칙 (Y-up / Z-up, 축 뒤집기 여부): ____
- [ ] 캘리브레이션 방법 (핸드아이 / ArUco 기반 / 기타): ____ → 결과 저장 위치: `calibration.json`

## 3. 단위 ⬜

- [ ] 위치 단위: mm / m (권장: mm, 로봇 SDK와 동일 여부 확인): ____
- [ ] 각도 단위: deg / rad: ____
- [ ] 회전 표현: Euler(순서: ____) / 쿼터니언 / 회전행렬: ____
- [ ] 관절 순서 J1 ~ J6 및 부호 방향, 영점 기준: ____

## 4. 메시지 필드 ⬜

### 4-1. 관절 상태 (`JointMsg`)
| 필드 | 타입 | 단위 | 발행 주기 | 비고 |
|---|---|---|---|---|
| | | | | |

### 4-2. TCP 위치 (필요 여부: ⬜)
| 필드 | 타입 | 단위 | 기준 프레임 | 비고 |
|---|---|---|---|---|
| | | | | |

### 4-3. 조각 관측 (`PieceObs`, 카메라팀 → Unity)
| 필드 | 타입 | 단위 | 비고 |
|---|---|---|---|
| id | | | 같은 색 여러 개일 때 식별 방법 ⬜ |
| color | | | 6색 값 목록: ____ |
| position | | | |
| rotation | | | |
| timestamp | | | |

### 4-4. 마커 관측 (`MarkerObs`, 카메라팀 → Unity)
| 필드 | 타입 | 단위 | 비고 |
|---|---|---|---|
| markerId | | | ArUco 사전(dictionary) 종류: ____ |
| position | | | |
| rotation | | | |

### 4-5. 로봇 상태 (`RobotStatusMsg`, 제어팀 → Unity)
| 필드 | 타입 | 비고 |
|---|---|---|
| state | | idle / moving / error 등 값 목록 ⬜ |
| errorCode | | |
| timestamp | | |

### 4-6. 배치 명령 (`PlaceCommand`, Unity → 제어팀) 🟨

> 🟨 논의 중. `feature/changmin/interfaces` 브랜치의 `ros2run_interfaces` 정의를 참고한 후보안입니다. 확정 전입니다.
> 후보: Unity는 로봇 관절을 직접 명령하지 않고, 제어팀의 `StartTask`(미션 단위)를 호출하는 구조.

| 필드 | 타입 | 비고 |
|---|---|---|
| commandId | | 명령 식별자. 후보: `StartTask` 응답의 `mission_id` 사용 🟨 |
| mission_type | uint8 | 후보: `PALLETIZING=1`, `HOME=2`, `MANUAL=3`(선택) 🟨 |
| param | string | `MANUAL`일 때만 JSON. 스키마 ⬜ 🟨 |
| color | | ⬜ (`MANUAL` JSON에 포함할지 미정) |
| pieceId | | ⬜ 누가 정하는지 (6번 참고) |
| markerId | | ⬜ 마커 ID 체계 (7번 참고) |
| targetPose | | 후보: `MoveTo`의 x, y, z(mm, base_link 기준), rz(도). rx, ry는 제어팀 고정값 🟨 |

## 5. 명령 흐름 / 완료 신호 ⬜ (후보 🟨 포함)

- [ ] 명령 수신 확인 응답(ACK): 후보 - `StartTask` 응답의 `accepted`, `message`(거부 사유: BUSY 등) 🟨
- [ ] 완료 신호: 후보 - `TaskStatus`의 `event`가 `EV_DONE`(완료) 🟨
- [ ] 실패·오류 신호: 후보 - `TaskStatus`의 `EV_FAILED`, `EV_ERROR`, `EV_STOPPED` 및 `MoveTo`/`Gripper`의 `result_code` 🟨
- [ ] 명령 타임아웃 시간: ____ 초 ⬜
- [ ] 한 번에 명령 1개만 허용 여부: 후보 - `StartTask`가 `BUSY`로 거부 🟨

## 6. 조각을 집을 위치는 누가 정하는가 ⬜

- [ ] 카메라팀이 조각 위치를 발행하고 제어팀이 그 위치로 집기
- [ ] Unity 명령에 집을 위치를 포함
- [ ] 제어팀이 자체적으로 탐색 후 집기 (후보 🟨: `TaskStatus`의 `STEP_DETECT`가 제어팀 미션 단계에 있음)
- 결정자: ____ / 근거: ____

## 7. 마커 ID 체계 ⬜

- [ ] 마커 ID 목록과 위치 매핑: ____
- [ ] 마커 각도 기준 (마커 X축 방향 정의): ____
- [ ] 마커 크기(mm): ____

## 8. 도달 가능 여부 / 검증 책임 ⬜

- [ ] Unity 사전검증 범위: 작업 반경 / 관절 한계 / 충돌 (순서: ____)
- [ ] IK 계산 위치: Unity / 제어팀 / 둘 다
- [ ] 검증 실패 시 처리: 명령 거부 / 경고 후 진행 / 기타 ____

## 9. 시간 동기화 ⬜

- [ ] 타임스탬프 기준: ROS 시간 / PC 시간 / UTC
- [ ] 허용 지연 (ms): ____
- [ ] 로그 기록용 타임스탬프 필드 포함 여부: ____

## 10. 안전 ⬜

- [ ] 비상정지(E-Stop) 담당: 물리 버튼 / 컨트롤러 (Unity는 대체하지 않음 확인: ☐)
- [ ] 속도·가속도 제한 값: ____
- [ ] 작업 공간 경계 값: ____
- [ ] 연결 끊김 시 로봇 동작: 정지 / 마지막 명령 유지 / 기타 ____

## 11. 로그 / 데이터 저장

- [ ] ros2 bag 토픽 목록: ____
- [ ] Unity 로그 형식: `.jsonl` (필드 합의 필요 여부: ____)
- [ ] 측정 기록 양식 (`data/measurements/`): ____

## 11-1. 입고(Inbound) 인터페이스 ✅ (2026-11-25 확정, 정의: `ros2run_ws/src/ros2run_interfaces`)

**결정 사항**
- 경유점 형식: **직교 좌표** `(x,y,z,rz,mode,speed)` — `MoveTo`와 같은 의미, rx/ry는 control YAML 고정값. Unity가 FK로 변환해 보낸다.
- 경로 실행 요청 경로: **Unity → task_manager → control**. Unity는 계획만 하고 상태머신·실패 처리·E-Stop은 ROS에 둔다.
- 선반: 1열 3층 3칸, 칸 ID `S-1`~`S-3`(숫자=층), 칸당 capacity 3. 품목: SKU-001/002/003(빨강/파랑/초록).

**흐름과 인터페이스**
| 단계 | 방향 | 이름 | 타입 |
|---|---|---|---|
| 입고 요청 | Unity → hmi_bridge | `hmi/place` | `PlaceRequest` (sku, slot_id 추가) |
| 미션 시작 | state_manager → task_manager | `task/start` | `StartTask` PLACE_ONE, param `{"sku","slot_id"}` |
| 주문 생성·검증 | task_manager → inventory | `inbound/create` | `CreateInbound` |
| 경로 계산 요청 | task_manager → Unity | `hmi/plan_request` (토픽) | `PlanRequest` |
| 경로 제출 | Unity → hmi_bridge → task_manager | `hmi/submit_path` → `task/submit_path` | `SubmitPath` (`Waypoint[]`) |
| 경로 실행 | task_manager → control | `/fr5/control/execute_path` | `ExecutePath` |
| 결과 반영 | task_manager → inventory | `inbound/complete` | `CompleteInbound` (성공 시에만 qty+1) |
| 재고 발행 | inventory → hmi_bridge → Unity | `inventory/state` → `hmi/inventory` (토픽) | `InventoryState` |
| 재고 조회 | Unity → hmi_bridge → inventory | `hmi/inventory_get` → `inventory/get` | `GetInventory` |

**입고 미션 단계**: OBSERVE → DETECT → APPROACH → GRASP → RETREAT → OBSERVE_SHELF(10) → WAIT_PATH(11) → PLACE → RETURN_HOME (실패 시 SAFE_FINISH)

**실패 사유(`TaskStatus.reason`)**: SLOT_FULL, SKU_MISMATCH, NO_ITEM, NO_SHELF_MARKER, NO_PATH, PLAN_TIMEOUT, PATH_REJECTED

**미결정(이 결정과 별개)**: 마커 사전·크기·ID(7절), 마커·선반 오프셋 실측값, 선반 높이 실측값.

## 12. 변경 이력

| 날짜 | 변경 내용 | 변경자 | 합의 확인 |
|---|---|---|---|
| 2026-11-19 | 4-6, 5, 6번에 `feature/changmin/interfaces`의 ROS 서비스/메시지 정의를 🟨 후보로 반영 | Unity 디지털트윈 | ⬜ 제어팀 확인 필요 |
| 2026-11-25 | 11-1 입고 인터페이스 추가 (PlaceRequest·TaskStatus 확장, SubmitPath·ExecutePath·CreateInbound·CompleteInbound·GetInventory·PlanRequest·Waypoint·SlotStock·StockMovement·InventoryState 신규) | Claude Code(사용자 결정 반영) | ⬜ 팀 확인 필요 |
