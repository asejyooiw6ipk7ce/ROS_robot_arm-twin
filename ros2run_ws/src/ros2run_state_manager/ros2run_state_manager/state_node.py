"""state_manager 노드 (골격). 아직 구현 전이라 실행하면 NotImplementedError가 난다."""

# [신규 2026-11-20] state_manager: 시스템 상태(IDLE, RUNNING, E_STOP, ERROR 등)와 명령 가드를 관리
# 스펙: §2, §4.1(SystemCommand), §4.2(SystemStatus), §4.3(StartTask 호출), §4.4(TaskControl 호출),
#       §4.10(PlaceRequest), §5(호출·처리 규칙)
# 담당: 미정 (확인 필요)
#
# 이 노드가 할 일 (장면 순서대로):
#
#   [A] 시작 명령 (/fr5/system/command, START·HOME·RESET)
#     1. 요청을 받으면 전이표와 가드만 확인한다. 작업이 끝나기를 기다리지 않는다.
#        - 상태가 IDLE이 아니면 accepted=false, message="BUSY"로 바로 거부한다.
#        - E_STOP이거나 수동 모드이면 거부한다.
#     2. 통과하면 accepted=true로 바로 응답한다. 이것은 "접수"일 뿐이다.
#     3. 이어서 /fr5/task/start에 StartTask를 call_async로 보낸다. 타임아웃은 2 s.
#        - 응답을 기다리는 동안 들어온 START·HOME·RESET·PlaceRequest는 "처리 중"으로 거부한다.
#     4. task가 수락하면 상태를 RUNNING으로 바꾸고 SystemStatus를 발행한다.
#        task가 거부하거나 2 s 안에 응답이 없으면 상태는 그대로 두고,
#        SystemStatus의 last_event=COMMAND_REJECTED, message=거부 사유를 발행한다.
#     5. 늦은 수락: 응답을 기다리는 사이 E-Stop, 연결 끊김, 수동 모드로 상태가 바뀌었는데
#        수락 응답이 오면 전이하지 않고 /fr5/task/control에 TaskControl(ABORT)를 보낸다.
#
#   [B] 배치 요청 (/fr5/system/place, PlaceRequest)
#     1. [A]와 같은 가드를 확인한다.
#     2. StartTask(mission_type=PLACE_ONE, param={"color": ..., "marker_id": ...})를 call_async로 보낸다.
#        param은 JSON 문자열이다. 예: {"color":"RED","marker_id":3}
#     3. 수락이면 accepted=true, mission_id=발급된 값을 돌려준다.
#        거부면 accepted=false와 거부 사유를 돌려준다.
#     4. 색과 마커가 실제 검출 결과에 있는지는 여기서 확인하지 않는다. task_manager가 확인한다.
#
#   [C] 정지 (/fr5/task/control, TaskControl)
#     1. STOP을 보내면 응답과 관계없이 상태를 IDLE로 바꾼다.
#     2. 거부나 타임아웃이 와도 STOP은 되돌리지 않는다. 대신 SystemStatus.message에 기록한다.
#     3. STOP을 수락한 직후 START가 오면 task가 아직 끝나지 않았을 수 있다.
#        그때 task가 BUSY로 거부하고, 그 사유를 GUI에 전달한다.
#
#   [D] 진행 상황 받기 (/fr5/task/status)
#     1. mission_id가 현재 미션과 다르면 무시한다.
#     2. 종료 이벤트(DONE, FAILED, STOPPED, ERROR)는 미션당 한 번만 처리한다.
#        이 토픽은 1 Hz로 다시 나오므로 중복 처리하지 않는다.
#
#   [E] 상태 발행 (/fr5/system/status)
#     1. 상태가 바뀔 때와 1 Hz로 발행한다. QoS는 reliable, transient_local, depth 1.
#
#   [F] 실행기
#     1. SingleThreadedExecutor를 쓴다. 서비스 응답을 기다리는 동안 다른 콜백이 막히면 안 되므로
#        응답 대기는 콜백 밖에서 call_async로 처리한다.
#
#   [G] mock 실행 시
#     - use_mock:=true이면 enable_robot_monitor를 false로 둔다.
#     - 이때 RESET 가드의 E-Stop·수동 모드 조건은 통과로 처리한다.
#
# 완료 조건 (각각 확인):
#   - mock task_manager 없이도 START 요청에 accepted 응답이 돌아온다.
#   - RUNNING 상태에서 같은 요청을 보내면 "BUSY"로 거부된다.


def main(args=None):
    raise NotImplementedError('state_node는 아직 구현 전입니다. 주석의 할 일을 먼저 확인하세요.')


if __name__ == '__main__':
    main()
