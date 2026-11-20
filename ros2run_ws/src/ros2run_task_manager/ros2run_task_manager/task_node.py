"""task_manager 노드 (골격). 아직 구현 전이라 실행하면 NotImplementedError가 난다."""

# [신규 2026-11-20] task_manager: 미션 순서(찾기, 집기, 놓기, 확인)를 실행하고 진행 상황을 발행
# 스펙: §2, §4.3(StartTask 서버), §4.4(TaskControl 서버), §4.5(TaskStatus), §4.6(Detect 호출),
#       §4.8(MoveTo 호출), §4.9(Gripper·Stop 호출), §5(StartTask 규칙)
# 담당: 미정 (확인 필요)
#
# 이 노드가 할 일:
#
#   [A] 미션 시작 (/fr5/task/start, StartTask)
#     1. 거부 조건을 먼저 확인하고 바로 응답한다.
#        - 이미 실행 중이면 BUSY
#        - PALLETIZING, PLACE_ONE이고 그리퍼에 블록이 있으면 GRIPPER_HOLDING
#        - PALLETIZING, PLACE_ONE이고 그리퍼 상태가 GRIP_UNKNOWN이면 GRIPPER_UNKNOWN
#        - HOME은 그리퍼 상태로 거부하지 않는다.
#        - PLACE_ONE인데 param JSON을 읽을 수 없으면 BAD_PARAM
#     2. 수락하면 mission_id를 새로 발급해 응답한다. 거부면 mission_id=0이다.
#     3. 실행기는 별도 콜백 그룹에서 시작한다. 서비스 콜백 안에서 미션 전체를 돌리지 않는다.
#     4. 새 미션을 시작할 때 placed 목록(placed_colors, placed_marker_ids)을 비운다.
#
#   [B] PLACE_ONE 미션 실행 순서 (블록 하나를 지정한 마커에 놓기)
#     1. OBSERVE: 카메라 자세로 이동하거나, 이동 없이 바로 다음 단계로 간다. 자세 값은 YAML [TBD].
#     2. DETECT:
#        - /fr5/perception/detect를 scene=PICK으로 호출해 요청한 색 블록을 찾는다.
#          없으면 EV_FAILED, reason=UNKNOWN_COLOR로 끝낸다.
#        - scene=PALLET으로 호출해 요청한 마커를 찾는다. 없으면 EV_FAILED, reason=UNKNOWN_MARKER.
#        - 이 검증은 수락 후 이 단계에서 한다. StartTask 응답 시간(2 s) 안에 끝내지 않는다.
#        - Detect 타임아웃은 5 s다.
#     3. APPROACH: 블록 위 접근 지점으로 MoveTo(MODE_J 또는 MODE_L)를 보낸다.
#        - 타임아웃은 timeout_s + 2 s다. 접근 높이는 YAML [TBD].
#     4. GRASP: Gripper(CLOSE)를 보낸다. 응답의 grip_state가 GRIP_HOLDING이어야 다음으로 간다.
#        GRIP_EMPTY이면 실패로 처리한다.
#     5. RETREAT: 블록을 든 채 안전 높이로 올라간다(MoveTo).
#     6. PLACE: 마커 위 지점으로 MoveTo를 보낸 뒤 Gripper(OPEN)을 보낸다.
#     7. VERIFY: 그리퍼 상태로 놓였는지 확인한다.
#     8. 성공하면 placed_colors와 placed_marker_ids에 추가하고 placed_count를 늘린 뒤 EV_DONE을 보낸다.
#
#   [C] 실패 처리
#     1. MoveTo나 Gripper의 result_code가 OK가 아니면 실패로 본다.
#     2. 실패하면 STEP_SAFE_FINISH: 안전 높이로 올린 뒤 홈으로 간다. 그다음 EV_FAILED를 보낸다.
#     3. HOME 미션은 실패해도 EV_FAILED를 보내지 않는다. 대신 EV_ERROR를 보낸다.
#        (FAILED는 "안전 마무리 성공"을 뜻하므로 HOME 미션에는 쓰지 않는다.)
#
#   [D] 정지 (/fr5/task/control, TaskControl)
#     1. STOP: /fr5/control/stop을 호출하고 종료한다. 종료 이벤트는 EV_STOPPED다.
#     2. ABORT: /fr5/control/stop을 시도만 하고, 실패해도 무시하고 즉시 종료한다.
#        E-Stop, 연결 끊김, 수동 모드에서 쓴다.
#     3. 두 경우 모두 응답은 accepted와 message로 돌려준다.
#
#   [E] 그리퍼 상태 저장
#     - 마지막 Gripper 응답의 grip_state를 저장해 두고 다음 StartTask 판단에 쓴다.
#     - 기동 직후에는 GRIP_UNKNOWN이다. 이때 PALLETIZING과 PLACE_ONE은 거부된다.
#
#   [F] 진행 상황 발행 (/fr5/task/status, TaskStatus)
#     1. 단계가 바뀔 때와 1 Hz로 발행한다. QoS는 reliable, transient_local, depth 1.
#     2. placed_count는 placed_colors 배열의 길이와 같아야 한다.
#
# 호출하는 곳:
#   - state_manager가 StartTask, TaskControl을 호출한다.
#   - 이 노드는 perception(Detect)과 control(MoveTo, Gripper, Stop, Recover)을 호출한다.
#   - control 서비스 이름은 스펙 기준 /fr5/control/* 다. 현재 control_node는 /control/*를 쓰므로
#     통합 전에 맞춰야 한다.
#
# 완료 조건 (각각 확인):
#   - mock_perception, mock_control로 PLACE_ONE 한 번이 EV_DONE까지 간다.
#   - 없는 색을 요청하면 EV_FAILED, reason=UNKNOWN_COLOR로 끝난다.


def main(args=None):
    raise NotImplementedError('task_node는 아직 구현 전입니다. 주석의 할 일을 먼저 확인하세요.')


if __name__ == '__main__':
    main()
