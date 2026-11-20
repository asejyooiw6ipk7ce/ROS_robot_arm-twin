"""hmi_bridge 노드 (골격). 아직 구현 전이라 실행하면 NotImplementedError가 난다."""

# [신규 2026-11-20] hmi_bridge: Unity와 로봇 시스템 사이의 중계 노드
# 스펙: §2(system/place 클라이언트), §3.1(관절 미러링), §3.2(배치 미러링), §5(PlaceRequest 중계)
# 담당: Unity 담당 (본인)
#
# 이 노드가 할 일:
#   1. 관절 미러링
#      - /nonrt_state_data(RobotNonrtState, 단위 deg)를 받는다.
#      - /fr5/hmi/joint_states(JointState, 단위 rad)로 발행한다. 값은 deg × π/180.
#      - E_STOP, ERROR, 수동 모드 상태와 관계없이 계속 발행한다.
#      - 드라이버 토픽이 끊기면 발행도 멈춘다. Unity는 마지막 포즈를 유지한다.
#
#   2. 배치 미러링
#      - /fr5/perception/scene(Detect 결과)과 /fr5/task/status(placed 목록)를 받는다.
#      - 두 입력을 합쳐 /fr5/hmi/scene(SceneState)으로 발행한다.
#      - 입력이 바뀔 때마다, 그리고 1 Hz로 발행한다. QoS는 reliable, transient_local, depth 1.
#
#   3. 배치 요청 중계
#      - Unity의 요청(색, 마커 ID)을 받아 /fr5/system/place(PlaceRequest)를 호출한다.
#      - 호출은 call_async로 하고, 타임아웃은 3 s다. 콜백 안에서 동기로 기다리지 않는다.
#      - 응답(accepted, message, mission_id)을 Unity에 그대로 돌려준다.
#
#   4. 정지
#      - Unity의 정지 버튼은 /fr5/system/command에 SystemCommand(STOP)을 보낸다.
#
#   5. 하트비트
#      - Unity가 주기적으로 보내는 신호가 N초 동안 없으면 SystemCommand(STOP)을 보낸다.
#      - N은 스펙 §7 「Unity 연결 끊김 시 정지」에서 정한다. 아직 미정이다.
#
# 주의:
#   - Unity가 이 노드를 부를 서비스 이름과 통신 방식은 스펙에 없다(§7 「Unity 통신 방식」 잠정 ROS-TCP).
#   - 이 노드는 로봇을 직접 움직이지 않는다. 움직임은 state_manager와 task_manager가 맡는다.
#
# 완료 조건:
#   - ros2 topic echo /fr5/hmi/joint_states 에서 rad 값이 나온다.
#   - Unity 요청 한 번이 PlaceRequest 응답(accepted 또는 거부 사유)으로 돌아온다.


def main(args=None):
    raise NotImplementedError('hmi_bridge_node는 아직 구현 전입니다. 주석의 할 일을 먼저 확인하세요.')


if __name__ == '__main__':
    main()
