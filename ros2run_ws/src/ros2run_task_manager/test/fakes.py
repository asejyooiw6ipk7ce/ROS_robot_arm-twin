"""Simple fake control and perception ports for MissionRunner unit tests."""

from collections import deque
from collections.abc import Callable
from typing import Any, Optional

from ros2run_task_manager.task_constants import (
    GripperCmd,
    GripState,
    MoveMode,
    ResultCode,
    Scene,
)
from ros2run_task_manager.task_types import (
    DetectResult,
    GripResult,
    MoveResult,
    Pose,
)


class FakeControl:
    """Fake control port recording calls and injecting scripted responses."""

    def __init__(self) -> None:
        """Initialize FakeControl with empty call log and default OK responses."""
        self.calls: list[tuple[Any, ...]] = []
        self._move_count = 0
        self._gripper_count = 0
        self._recover_count = 0
        self._move_results: dict[int, MoveResult] = {}
        self._gripper_queues: dict[GripperCmd, deque[GripResult]] = {
            GripperCmd.OPEN: deque(),
            GripperCmd.CLOSE: deque(),
        }
        self._recover_queue: deque[MoveResult] = deque()
        self._move_hooks: dict[int, Callable[[], None]] = {}
        self._gripper_hooks: dict[int, Callable[[], None]] = {}
        self._recover_hooks: dict[int, Callable[[], None]] = {}

    def set_move_result(self, index: int, result: MoveResult) -> None:
        """Configure MoveResult for the 0-based index-th move_to call."""
        self._move_results[index] = result

    def queue_gripper_result(self, cmd: GripperCmd, result: GripResult) -> None:
        """Enqueue a GripResult for the next gripper call matching cmd."""
        self._gripper_queues[cmd].append(result)

    def queue_recover_result(self, result: MoveResult) -> None:
        """Enqueue a MoveResult for the next recover call."""
        self._recover_queue.append(result)

    def set_move_hook(self, index: int, hook: Callable[[], None]) -> None:
        """Register a callback invoked immediately after the index-th move_to call."""
        self._move_hooks[index] = hook

    def set_gripper_hook(self, index: int, hook: Callable[[], None]) -> None:
        """Register a callback invoked immediately after the index-th gripper call."""
        self._gripper_hooks[index] = hook

    def set_recover_hook(self, index: int, hook: Callable[[], None]) -> None:
        """Register a callback invoked immediately after the index-th recover call."""
        self._recover_hooks[index] = hook

    def move_to(
        self,
        pose: Pose,
        mode: MoveMode,
        speed: float,
        timeout_s: float,
    ) -> MoveResult:
        """Record move_to call and return configured or default OK MoveResult."""
        idx = self._move_count
        self._move_count += 1
        self.calls.append(('move_to', pose, mode, speed, timeout_s))
        result = self._move_results.get(idx, MoveResult(ResultCode.OK))
        hook = self._move_hooks.get(idx)
        if hook is not None:
            hook()
        return result

    def gripper(self, cmd: GripperCmd) -> GripResult:
        """Record gripper call and return queued or default OK GripResult."""
        idx = self._gripper_count
        self._gripper_count += 1
        self.calls.append(('gripper', cmd))
        queue = self._gripper_queues[cmd]
        if queue:
            result = queue.popleft()
        elif cmd == GripperCmd.OPEN:
            result = GripResult(ResultCode.OK, GripState.OPEN)
        else:
            result = GripResult(ResultCode.OK, GripState.HOLDING)
        hook = self._gripper_hooks.get(idx)
        if hook is not None:
            hook()
        return result

    def recover(self) -> MoveResult:
        """Record recover call and return queued or default OK MoveResult."""
        idx = self._recover_count
        self._recover_count += 1
        self.calls.append(('recover',))
        if self._recover_queue:
            result = self._recover_queue.popleft()
        else:
            result = MoveResult(ResultCode.OK)
        hook = self._recover_hooks.get(idx)
        if hook is not None:
            hook()
        return result


class FakePerception:
    """Fake perception port returning fixed DetectResult values per scene."""

    def __init__(
        self,
        *,
        pick: Optional[DetectResult] = None,
        pallet: Optional[DetectResult] = None,
    ) -> None:
        """Initialize FakePerception with optional per-scene DetectResult."""
        self.calls: list[Scene] = []
        self._results: dict[Scene, DetectResult] = {}
        if pick is not None:
            self._results[Scene.PICK] = pick
        if pallet is not None:
            self._results[Scene.PALLET] = pallet
        self._hooks: dict[Scene, Callable[[], None]] = {}

    def set_result(self, scene: Scene, result: DetectResult) -> None:
        """Set fixed DetectResult returned for scene."""
        self._results[scene] = result

    def set_hook(self, scene: Scene, hook: Callable[[], None]) -> None:
        """Register a callback invoked immediately after detect(scene)."""
        self._hooks[scene] = hook

    def detect(self, scene: Scene) -> DetectResult:
        """Record detect call and return configured or empty success DetectResult."""
        self.calls.append(scene)
        result = self._results.get(scene, DetectResult(success=True))
        hook = self._hooks.get(scene)
        if hook is not None:
            hook()
        return result
