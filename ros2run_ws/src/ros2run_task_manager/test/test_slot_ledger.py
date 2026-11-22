"""SlotLedger 단위 테스트."""

from typing import Optional

from ros2run_task_manager.slot_ledger import SlotLedger


def test_l1_slot_ledger_sequential_fill_full_and_reset():
    """L1: 빈 기록에서 0~7 순차 채움, 가득 참(None), reset 후 0 복귀를 검증한다."""
    ledger = SlotLedger(8)

    assigned: list[Optional[int]] = []
    for _ in range(8):
        slot = ledger.next_free(1)
        assert slot is not None
        assigned.append(slot)
        ledger.mark_filled(1, slot)

    assert assigned == [0, 1, 2, 3, 4, 5, 6, 7]
    assert ledger.next_free(1) is None
    assert ledger.free_count(1) == 0

    ledger.reset()
    assert ledger.next_free(1) == 0
    assert ledger.free_count(1) == 8
