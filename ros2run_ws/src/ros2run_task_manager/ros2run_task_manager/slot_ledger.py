"""마커별 슬롯 점유 상태를 메모리에 기록하는 모듈."""

# [전제와 한계]
# - 노드가 다시 켜지면 기록은 비워진다.
# - PALLETIZING 시작 시 비운다(시작 전 놓기 책상에는 마커만 있다는 전제).
# - 사람이 블록을 치우거나 옮기면 기록과 실제가 어긋난다.
# - 나중에 비전 기반 확인(방식 (b))으로 바꿀 때 이 클래스 자리를 대체한다.
# - 스레드 안전 처리는 하지 않는다(미션 실행 스레드 하나에서만 쓴다).

from typing import Optional


class SlotLedger:
    """마커별로 이미 블록을 놓은 슬롯 번호를 기억한다 (슬롯 점유 판단 방식 (a))."""

    def __init__(self, slots_per_marker: int) -> None:
        """
        마커당 슬롯 수를 검증해 빈 기록 장부를 초기화한다.

        인자:
            slots_per_marker: 마커 하나당 사용할 전체 슬롯 수 (4 * layers, 1 이상).
        """
        if isinstance(slots_per_marker, bool) or not isinstance(
            slots_per_marker, int
        ):
            raise ValueError(
                'slots_per_marker must be an integer, '
                f'got {slots_per_marker!r}'
            )
        if slots_per_marker < 1:
            raise ValueError(
                f'slots_per_marker must be >= 1, got {slots_per_marker!r}'
            )
        self._slots_per_marker = slots_per_marker  # 마커당 총 슬롯 수 (4 * layers)
        self._filled: dict[int, set[int]] = {}  # marker_id -> 점유된 슬롯 번호 집합

    def reset(self) -> None:
        """모든 마커의 슬롯 점유 기록을 비운다."""
        self._filled.clear()

    def next_free(self, marker_id: int) -> Optional[int]:
        """가장 낮은 빈 슬롯 번호를 반환하고, 가득 차면 None을 반환한다."""
        occupied = self._filled.get(marker_id)
        if not occupied:
            return 0
        for slot in range(self._slots_per_marker):
            if slot not in occupied:
                return slot
        return None

    def mark_filled(self, marker_id: int, slot: int) -> None:
        """지정한 마커의 슬롯을 점유 상태로 기록한다."""
        if isinstance(slot, bool) or not isinstance(slot, int):
            raise ValueError(f'slot must be an integer, got {slot!r}')
        if not 0 <= slot < self._slots_per_marker:
            raise ValueError(
                f'slot must be in [0, {self._slots_per_marker - 1}], got {slot!r}'
            )
        self._filled.setdefault(marker_id, set()).add(slot)

    def free_count(self, marker_id: int) -> int:
        """지정한 마커에 남아 있는 빈 슬롯 수를 반환한다."""
        occupied = self._filled.get(marker_id)
        if not occupied:
            return self._slots_per_marker
        return self._slots_per_marker - len(occupied)
