uint32 mission_id
ros2run_interfaces/DetectedObject3D[] blocks     # 마지막 PICK 검출 결과
ros2run_interfaces/DetectedPallet[] pallets      # 마지막 PALLET 검출 결과
string[] placed_colors                           # 팔레트에 놓은 블록의 색
int32[] placed_marker_ids                        # 놓은 위치(마커 id), placed_colors와 같은 순서
builtin_interfaces/Time stamp                    # 마지막 검출 시각

# 입력이 바뀔 때 hmi_bridge에서 발행
# 인터페이스 설계 3.2 참고