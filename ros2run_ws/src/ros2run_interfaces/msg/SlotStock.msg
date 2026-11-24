# 선반 한 칸의 재고 (inventory → hmi). 칸 ID: S-1(1층) ~ S-3(3층)
string slot_id      # "S-1", "S-2", "S-3"
uint8 level         # 층 1~3
uint8 capacity      # 칸당 최대 수량 (3)
uint8 qty           # 현재 수량 (0..capacity)
string sku          # 적재된 품목. 비어 있으면 "" (qty=0일 때만 비어 있을 수 있음)
