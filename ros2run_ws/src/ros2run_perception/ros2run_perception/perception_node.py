"""perception 노드 (골격). 아직 구현 전이라 실행하면 NotImplementedError가 난다."""

# [신규 2026-11-20] perception: 카메라로 블록과 마커를 찾아 좌표를 돌려주는 노드
# 스펙: §2(Detect 서버), §3(overlay, snapshot, scene 발행), §3.2(Detect 결과 토픽), §4.6, §4.7
# 담당: 카메라팀
#
# 주의: 이 파일은 카메라팀 영역이다. 카메라팀이 확인하기 전에는 구현하지 않는다.
#       이 골격은 할 일의 목록을 공유하기 위한 것이다.
#
# 이 노드가 할 일:
#
#   [A] Detect 서비스 (/fr5/perception/detect)
#     1. 요청의 scene 값에 따라 다른 것을 찾는다.
#        - scene=PICK: 블록을 찾아 blocks 배열을 채운다.
#        - scene=PALLET: 마커를 찾아 pallets 배열을 채운다.
#     2. 여러 프레임을 모아 위치의 중앙값을 낸다. 한 프레임의 값을 그대로 쓰지 않는다.
#     3. 응답은 두 경우를 구분한다.
#        - 카메라나 처리에 실패했으면 success=false, message에 원인을 쓴다.
#        - 찾은 것이 없으면 success=true, 빈 배열을 보낸다. 실패가 아니다.
#     4. 응답 시간은 5 s 안이어야 한다. 프레임 수집이 오래 걸리면 중간에 실패로 응답한다.
#
#   [B] 값의 형식 (스펙 §4.7)
#     - 색 이름은 DetectedObject3D의 상수 문자열만 쓴다 (RED, GREEN, BLUE, YELLOW, PURPLE, ORANGE).
#     - x, y, z는 mm 단위, base_link 기준이다. 블록은 윗면 중심, 마커는 마커 중심이다.
#     - theta는 deg 단위이고 -45 ~ +45로 정규화한다. 블록은 정사각형이라 이 범위면 충분하다.
#     - confidence는 0.0 ~ 1.0이다.
#
#   [C] 검출 결과 발행 (/fr5/perception/scene)
#     - 스펙 §3.2에 따라 Detect 결과를 토픽으로도 발행한다.
#     - hmi_bridge가 이 토픽을 받아 SceneState를 만든다. Unity는 이 토픽을 직접 받지 않는다.
#     - 주기는 Detect를 호출할 때마다다. 스펙의 주기 표에는 아직 이 토픽이 없다(보완 필요).
#
#   [D] 이미지 (스펙 §3)
#     - /fr5/perception/snapshot: Detect 호출마다 한 장을 발행한다. QoS는 reliable, transient_local, depth 1.
#     - /fr5/perception/overlay: 5 Hz로 발행한다. QoS는 sensor_data(best_effort, depth 1).
#       주기 5 Hz는 [TBD]다.
#
# 완료 조건 (각각 확인):
#   - ros2 service call /fr5/perception/detect 에서 success와 빈 배열이 구분되어 돌아온다.
#   - 찾은 블록의 theta가 -45 ~ +45 안에 있다.


def main(args=None):
    raise NotImplementedError('perception_node는 아직 구현 전입니다. 카메라팀과 먼저 확인하세요.')


if __name__ == '__main__':
    main()
