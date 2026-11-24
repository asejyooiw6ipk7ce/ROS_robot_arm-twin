# 재고 전체 상태 (inventory → hmi_bridge → Unity). 토픽 inventory/state, 변경 커밋 직후와 시작 시 발행
ros2run_interfaces/SlotStock[] slots              # 3칸 모두, slot_id 오름차순
ros2run_interfaces/StockMovement[] recent         # 최근 이력 최대 10건, 최신이 마지막
builtin_interfaces/Time stamp
