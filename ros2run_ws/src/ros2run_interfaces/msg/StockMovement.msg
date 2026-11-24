# 재고 변동 이력 한 건 (stock_movements 테이블 행)
uint32 id
uint32 order_id
string slot_id
string sku
int8 delta                    # 입고 +1
builtin_interfaces/Time stamp
