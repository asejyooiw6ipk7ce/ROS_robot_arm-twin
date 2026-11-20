"""mock_perception 노드 (골격). 아직 구현 전이라 실행하면 NotImplementedError가 난다."""

# [신규 2026-11-20] mock_perception: 실제 perception을 대신해 고정된 블록과 마커 목록을 돌려준다
# 스펙: §6 Mock 계약
# 담당: 미정 (확인 필요)
#
# 이 노드가 할 일:
#
#   1. 이름과 타입을 실제 노드와 똑같이 쓴다. 다른 노드는 이 노드가 mock인지 모른다.
#      - /fr5/perception/detect (Detect 서버)
#      - /fr5/perception/overlay, /fr5/perception/snapshot (이미지 발행)
#      - /fr5/perception/scene (Detect 결과 토픽)
#
#   2. Detect 요청이 오면 YAML 파일에 적힌 고정 목록을 돌려준다.
#      - scene=PICK이면 블록 목록을, scene=PALLET이면 마커 목록을 돌려준다.
#      - 목록에 없는 색이나 마커를 특별히 만들지 않는다. 목록에 있는 것만 있다고 한다.
#      - YAML 파일 경로와 형식은 아직 정하지 않았다 [TBD].
#
#   3. 이미지는 빈 프레임이거나 고정된 이미지 한 장을 보낸다.
#
#   4. 응답 시간은 YAML에 적힌 지연 시간을 따른다. 일부러 기다렸다가 응답한다.
#
# 완료 조건 (각각 확인):
#   - ros2 service call /fr5/perception/detect 에서 YAML의 고정 목록이 돌아온다.
#   - task_manager가 이 노드를 실제 노드처럼 호출해도 코드 변경이 없다.


def main(args=None):
    raise NotImplementedError('mock_perception_node는 아직 구현 전입니다.')


if __name__ == '__main__':
    main()
