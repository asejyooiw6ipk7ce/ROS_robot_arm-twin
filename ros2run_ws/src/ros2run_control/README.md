# ros2run_control

Fairino FR5 로봇 팔과 DH Robotics PGEA-100-40 그리퍼를 제어하는 ROS 2 패키지.

## 개요 및 기동

제공 서비스(`ControlNode`):
- `/fr5/control/move_to` (`ros2run_interfaces/srv/MoveTo`)
- `/fr5/control/gripper` (`ros2run_interfaces/srv/Gripper`)
- `/fr5/control/stop` (`ros2run_interfaces/srv/Stop`)
- `/fr5/control/recover` (`ros2run_interfaces/srv/Recover`)

기동 명령:
```bash
ros2 launch ros2run_bringup bringup.launch.py
```
- `ros2run_bringup/config/safety.yaml`(`z_min`, `xy_bounds`)과 `config/control.yaml`을 함께 주입한다.
- 안전 가드 파라미터 없이 `ros2 run ros2run_control control_node`만 단독 실행하면 `ValueError`로 기동이 거부된다.

---

## 외부 간섭 시 반환 (`FAILED = 4`)

`/nonrt_state_data` 토픽을 감시해 아래 세 가지 외부 간섭을 판정한다.

| 간섭 | 판정 조건 | 반환 사유(`message`) |
|---|---|---|
| 물리 E-Stop | `emg != 0` | `ESTOP` |
| 웹앱 수동 모드 | `robot_mode != 0` (`0` = 자동) | `MANUAL_MODE` |
| 연결 끊김 | 상태 미수신, 비정상 시각값, 또는 마지막 수신 후 `feedback_max_age_s` 초과 (`control.yaml` 기본 `2.0s`, 경계값 `==` 허용) | `LINK_LOST` |

우선순위: `LINK_LOST` > `ESTOP` > `MANUAL_MODE`

서비스별 동작:
- **`/fr5/control/move_to`, `/fr5/control/gripper`**
  - 명령 송신 전 간섭 감지 시 드라이버에 명령을 보내지 않고 즉시 `result_code = FAILED(4)`와 위 사유 문자열을 반환한다.
  - 이동 도착 대기(`ArrivalWaiter`) 및 그리퍼 완료 대기(`_wait_gripper_done`) 중 간섭 감지 시 `StopMotion()`을 짧은 타임아웃(`0.5s`)으로 1회 시도(실패 시 경고 로그만 기록)하고 `timeout_s`까지 기다리지 않고 즉시 `FAILED(4)`와 사유를 반환한다.
  - `/fr5/control/stop`과 동시에 발생하면 `STOPPED(1)`이 우선한다.
- **`/fr5/control/recover`**
  - `ESTOP` 또는 `MANUAL_MODE`면 `FAILED(4)`와 사유를 반환한다.
  - `LINK_LOST`는 `ros2_cmd_server` 지연 기동 후 복구 경로 유지를 위해 허용한다.

---

## 물리 E-Stop 복구 절차

실기 확인 결과 FR5 v3.9.7 제어박스는 물리 E-Stop이 눌린 뒤 소프트웨어 복구(`/fr5/control/recover`)만으로 해제되지 않는다(`Mode(0) failed: 14`, 웹 UI에 제어박스 전원 종료 안내 표시).

복구 순서:
1. 물리 E-Stop 버튼을 돌려서 해제한다.
2. **제어박스 전원을 껐다가 다시 켠다(재부팅 필수).**
3. `ros2_cmd_server` 자동 재연결(`/nonrt_state_data` 및 XML-RPC 복구)을 확인한다.
4. **웹 UI에서 자동 모드(`robot_mode: 0`)로 전환한다.** (제어박스는 재부팅 직후 기본 수동 모드 `robot_mode: 1`로 부팅되며, 수동 상태에서는 `/fr5/control/recover`가 `MANUAL_MODE`로 차단된다.)
5. **그리퍼에 물려 있는 물체를 미리 제거한다.** (재부팅 후 그리퍼 미활성 `'0,0,0'` 상태이므로 초기화 시 `ActGripper(1,1)`이 실행되며 그리퍼가 열린다.)
6. 상위 시스템 `RESET` (`-> /fr5/control/recover -> HOMING`)을 실행한다.

참고: 제어박스 재부팅 없이 `control_node`만 재기동하거나 `/fr5/control/recover`를 호출할 때는 `GetGripperActivateStatus()`(실기 확인: 미활성 `'0,0,0'`, 활성 `'0,0,1'`)로 이미 활성화된 그리퍼의 `ActGripper` 재호출을 생략해 파지 물체 낙하를 막는다(명령 미지원·파싱 실패 시 경고 로그 후 기존 `ActGripper`를 실행).

---

## 웹앱 수동 모드 티칭 주의사항

- 웹앱 수동 모드(`robot_mode: 1`)로 티칭하는 동안에는 **`control_node`를 새로 기동하거나 `/fr5/control/recover`를 호출하지 않는다.** (기동 초기화의 `Mode(0)`이 컨트롤러를 자동 모드로 전환하며, 이미 실행 중인 노드의 `/fr5/control/recover`는 `MANUAL_MODE`로 차단된다.)
- 실기 확인 결과 FR5 v3.9.7 웹앱은 자동 이동 중 수동 모드 전환을 즉시 적용하지 않고 현재 이동 종료 후 `robot_mode: 1`로 전환하며, 전환 직후부터 `control_node`가 후속 `/fr5/control/move_to`·`/fr5/control/gripper`·`/fr5/control/recover`를 `FAILED(4), MANUAL_MODE`로 차단한다.
- 실기 확인 결과 FR5 v3.9.7은 수동 모드(`robot_mode: 1`)에서도 XML-RPC `MoveJ`를 차단하지 않고 실제로 이동시킨다. 따라서 `control_node`는 `robot_mode != 0` 상태에서 `/fr5/control/move_to`와 `/fr5/control/gripper`를 사전 차단하고 대기 중에는 즉시 중단한다.

---

## 이동 속도 및 타임아웃 운용

- 권장 기본 이동 속도: **`speed: 30`** (`control.yaml`의 `global_speed: 10` 기준 실효 속도 `3%`)
- FR5는 전역 속도(`global_speed`)와 명령 속도(`speed`)가 곱해져 동작한다. `speed: 5`(실효 `0.5%`)처럼 낮은 속도를 줄 때는 이동 거리에 맞게 `timeout_s`를 충분히 늘려야 한다(실기 확인: 110mm `MoveL`에서 `speed: 5`, `timeout_s: 20` 시 타임아웃 발생, `speed: 30`에서 정상 도착).
