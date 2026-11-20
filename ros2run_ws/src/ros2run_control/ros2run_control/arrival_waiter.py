"""Pure-Python TCP arrival waiter based on FR5 non-realtime state feedback."""

# [모듈 개요]
# 클래스 다이어그램의 ArrivalWaiter 구현체.
# FairinoCommander가 MoveJ/MoveL 명령을 전송한 뒤, RobotNonrtState 토픽으로 들어오는
# 현재 TCP 좌표(cart_x/y/z, cart_c)와 robot_motion_done(정지 상태) 플래그를 확인해
# 실제로 목표 위치(x, y, z, rz)에 도달했는지 판정한다.
#   - ROS Node를 상속하지 않는 순수 파이썬 클래스다. 최신 상태 조회 함수(state_getter)와
#     시계(clock)·대기 함수(sleep_fn)를 주입받아 ROS 없이 pytest로 즉시 검증할 수 있다.
#   - 반환 코드는 MoveTo.srv의 result_code 상수
#     (OK=0, STOPPED=1, TIMEOUT=3, FAILED=4)와 일치한다.

from collections.abc import Callable, Sequence
import math
import time
from typing import Any, Optional

# MoveTo.srv result_code와 동일한 반환 상수
WAIT_OK = 0
WAIT_STOPPED = 1
WAIT_TIMEOUT = 3
WAIT_FAILED = 4


def _angle_diff_deg(a: float, b: float) -> float:
    """Return shortest angular difference in degrees within [0, 180]."""
    # +179.5도와 -179.8도의 실제 차이는 359.3도가 아니라 0.7도이므로
    # [-180, +180) 구간으로 접어서 최단 회전각 차이를 구한다.
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _is_arrived_sample(msg: Any, target: Sequence[float], tol: float) -> bool:
    """Return True if msg reports robot_motion_done == 1 and pose error <= tol."""
    # robot_motion_done == 1(정지 상태)이고 현재 TCP (x, y, z, rz)와 목표의 오차가
    # 모두 tol 이하인지 확인한다. 필드 누락·비숫자·NaN이면 False를 반환한다.
    try:
        if int(getattr(msg, 'robot_motion_done')) != 1:
            return False
        tx, ty, tz, trz = target
        cur_x = float(getattr(msg, 'cart_x_cur_pos'))
        cur_y = float(getattr(msg, 'cart_y_cur_pos'))
        cur_z = float(getattr(msg, 'cart_z_cur_pos'))
        cur_c = float(getattr(msg, 'cart_c_cur_pos'))
    except (AttributeError, TypeError, ValueError):
        return False

    errors = (
        abs(cur_x - tx),
        abs(cur_y - ty),
        abs(cur_z - tz),
        _angle_diff_deg(cur_c, trz),
    )
    # all(err <= tol)을 쓰면 좌표에 NaN이 섞여 있어도 비교 결과가 False가 되어 걸러진다
    return all(err <= tol for err in errors)


class ArrivalWaiter:
    """Wait until the robot TCP reaches the target pose within tolerance."""

    # [동작 원리]
    # 1. 폴링 루프마다 state_getter()로 최신 RobotNonrtState 메시지를 읽는다.
    # 2. 이전에 검사한 것과 동일한 메시지 객체(msg is last_msg)면 아직 새 토픽 샘플이
    #    도착하지 않은 것이므로 카운트를 올리지 않고 건너뛴다.
    # 3. robot_motion_done == 1 이고 (x, y, z, rz) 오차가 모두 tol 이하인 새 메시지가
    #    연속 n_stable번 확인되면 WAIT_OK(0)를 반환한다.
    # 4. 대기 중 stop_checker()가 True면 즉시 WAIT_STOPPED(1),
    #    interference_checker()가 사유를 반환하면 WAIT_FAILED(4),
    #    시간 초과 시 WAIT_TIMEOUT(3)를 반환한다.

    def __init__(
        self,
        tol: float = 2.0,
        n_stable: int = 3,
        state_getter: Optional[Callable[[], Any]] = None,
        stop_checker: Optional[Callable[[], bool]] = None,
        interference_checker: Optional[Callable[[], Optional[str]]] = None,
        poll_interval: float = 0.05,
        clock: Callable[[], float] = time.monotonic,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> None:
        """Initialize ArrivalWaiter with tolerance, stability count, and callbacks."""
        tol_val = float(tol)
        if not math.isfinite(tol_val) or tol_val <= 0.0:
            raise ValueError(f'tol must be finite and > 0, got {tol!r}')
        n_stable_val = int(n_stable)
        if n_stable_val < 1:
            raise ValueError(f'n_stable must be >= 1, got {n_stable!r}')
        poll_val = float(poll_interval)
        if not math.isfinite(poll_val) or poll_val <= 0.0:
            raise ValueError(
                f'poll_interval must be finite and > 0, got {poll_interval!r}'
            )

        self._tol = tol_val
        self._n_stable = n_stable_val
        self._state_getter = state_getter or (lambda: None)
        self._stop_checker = stop_checker
        self._interference_checker = interference_checker
        self._last_failure_reason: Optional[str] = None
        self._poll_interval = poll_val
        self._clock = clock
        self._sleep = sleep_fn

    @property
    def last_failure_reason(self) -> Optional[str]:
        """Return interference reason from the most recent WAIT_FAILED result."""
        return self._last_failure_reason

    def wait(self, target: Sequence[float], timeout: float) -> int:
        """Wait for target arrival and return WAIT_* status code."""
        timeout_val = float(timeout)
        if not math.isfinite(timeout_val) or timeout_val < 0.0:
            raise ValueError(f'Invalid timeout: {timeout!r}')

        self._last_failure_reason = None
        goal = [float(v) for v in target]
        deadline = float(self._clock()) + timeout_val
        stable = 0
        last_msg: Any = None

        while True:
            # 외부(Stop.srv 등)에서 정지 요청이 들어오면 즉시 대기 중단
            if self._stop_checker is not None and self._stop_checker():
                return WAIT_STOPPED

            # 외부 간섭(ESTOP·MANUAL_MODE·LINK_LOST) 감지 시 즉시 중단 (Stop 우선 유지)
            if self._interference_checker is not None:
                reason = self._interference_checker()
                if reason is not None:
                    if self._stop_checker is not None and self._stop_checker():
                        return WAIT_STOPPED
                    self._last_failure_reason = reason
                    return WAIT_FAILED

            msg = self._state_getter()
            # 새 메시지 객체가 도착했을 때만 판정 수행 (같은 샘플 중복 카운트 방지)
            if msg is not None and msg is not last_msg:
                last_msg = msg
                if _is_arrived_sample(msg, goal, self._tol):
                    stable += 1
                    if stable >= self._n_stable:
                        return WAIT_OK
                else:
                    stable = 0

            if float(self._clock()) >= deadline:
                return WAIT_TIMEOUT

            self._sleep(self._poll_interval)
