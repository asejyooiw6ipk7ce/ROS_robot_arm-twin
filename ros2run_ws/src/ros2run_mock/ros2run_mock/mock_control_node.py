"""mock_control 노드 (골격). 아직 구현 전이라 실행하면 NotImplementedError가 난다."""

# [신규 2026-11-20] mock_control: 실제 control을 대신해 로봇 없이 명령을 받아 응답한다
# 스펙: §6 Mock 계약, §4.8, §4.9
# 담당: 미정 (확인 필요)
#
# 이 노드가 할 일:
#
#   1. 이름과 타입을 실제 노드와 똑같이 쓴다. 이름은 스펙대로 /fr5/control/* 이다.
#      - /fr5/control/move_to (MoveTo)
#      - /fr5/control/gripper (Gripper)
#      - /fr5/control/stop (Stop)
#      - /fr5/control/recover (Recover)
#
#   2. move_to 요청이 오면:
#      a. 목표 좌표가 작업 범위 밖이면 REJECTED로 바로 응답한다.
#         범위 값은 실제 control과 같은 YAML을 읽어서 검사한다 (z_min, xy_bounds).
#      b. 범위 안이면 YAML의 지연 시간만큼 기다린 뒤 OK로 응답한다.
#      c. 요청한 좌표를 로그로 남긴다. 실제로 움직이지는 않는다.
#
#   3. gripper 요청이 오면:
#      - CLOSE이면 GRIP_HOLDING을 돌려준다. 이것은 "물체를 잡았다"는 뜻이다.
#      - OPEN이면 GRIP_OPEN을 돌려준다.
#      - 지연 시간은 YAML 값을 따른다.
#
#   4. stop, recover 요청이 오면 OK로 응답한다.
#
#   5. 가드 값을 실제 노드와 다르게 두지 않는다. 다르면 mock 테스트가 실기에서 깨진다.
#
# 완료 조건 (각각 확인):
#   - 범위 밖 좌표로 move_to를 보내면 REJECTED가 돌아온다.
#   - gripper CLOSE 후 응답의 grip_state가 GRIP_HOLDING이다.
#   - 현재 control_node는 /control/*를 쓰므로, 이 노드와 이름이 다르다. 통합 전에 맞춰야 한다.


def main(args=None):
    raise NotImplementedError('mock_control_node는 아직 구현 전입니다.')


if __name__ == '__main__':
    main()
