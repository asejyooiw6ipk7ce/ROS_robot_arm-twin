"""FR5 RemoteCmdInterface command builder, response parser, and async client."""

from collections.abc import Callable, Sequence
import math
import threading
from typing import Any, Optional

STOP_CMD = 'StopMotion()'  # TODO(실기 확인 R2): 정지 명령명 및 실기 정지 동작 확인 필요


class FR5Error(RuntimeError):
    """Error raised when an FR5 command fails or returns an invalid response."""


class FR5TimeoutError(FR5Error):
    """Error raised when a RemoteCmdInterface service call times out."""


def build_command(name: str, *args: Any) -> str:
    """Build an FR5 remote command string."""
    return name + '(' + ','.join(str(arg) for arg in args) + ')'


def parse_response(instruction: str, cmd_res: Optional[str]) -> list[str]:
    """Parse a RemoteCmdInterface response string and return data tokens."""
    if cmd_res is None or not cmd_res.strip():
        raise FR5Error(f'Empty response: {instruction}')

    parts = [part.strip() for part in cmd_res.strip().split(',')]
    try:
        result_code = int(parts[0])
    except ValueError as exc:
        raise FR5Error(f'Unexpected response: {cmd_res!r}') from exc

    if result_code != 0:
        raise FR5Error(f'{instruction} failed: {cmd_res}')

    return parts[1:]


def _format_number(value: float) -> str:
    """Format a finite number without scientific notation for command_server regex."""
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f'Non-finite numeric value: {value!r}')
    if abs(val) < 1e-12:
        val = 0.0
    text = f'{val:.6f}'.rstrip('0').rstrip('.')
    return text if text and text != '-' else '0'


def _default_request_factory() -> Any:
    """Create a RemoteCmdInterface.Request instance lazily."""
    from fairino_msgs.srv import RemoteCmdInterface
    return RemoteCmdInterface.Request()


class FairinoCommander:
    """Non-spinning async wrapper around FR5 RemoteCmdInterface service."""

    def __init__(
        self,
        client: Any,
        logger: Any = None,
        tool_id: int = 0,
        user_id: int = 0,
        gripper_index: int = 1,
        default_timeout: float = 90.0,
        request_factory: Optional[Callable[[], Any]] = None,
    ) -> None:
        """Initialize FairinoCommander."""
        self._client = client
        self._logger = logger
        self.tool_id = int(tool_id)
        self.user_id = int(user_id)
        self.gripper_index = int(gripper_index)
        self.default_timeout = float(default_timeout)
        self._request_factory = request_factory
        self._point_slots: dict[str, int] = {}
        self._jnt_slots: dict[str, int] = {}

    def send(self, instruction: str, timeout: Optional[float] = None) -> list[str]:
        """Send an instruction via call_async and wait on an Event without spinning."""
        effective_timeout = (
            self.default_timeout if timeout is None else float(timeout)
        )
        if self._logger is not None:
            self._logger.info(f'SERVICE: {instruction}')

        req = (
            self._request_factory()
            if self._request_factory is not None
            else _default_request_factory()
        )
        req.cmd_str = instruction
        future = self._client.call_async(req)

        done_event = threading.Event()
        future.add_done_callback(lambda _fut: done_event.set())
        if future.done():
            done_event.set()

        if not done_event.wait(timeout=effective_timeout) or not future.done():
            if hasattr(self._client, 'remove_pending_request'):
                self._client.remove_pending_request(future)
            raise FR5TimeoutError(
                f'Service timeout ({effective_timeout}s): {instruction}'
            )

        exc = future.exception()
        if exc is not None:
            raise FR5Error(f'{instruction} exception: {exc}') from exc

        res = future.result()
        cmd_res = getattr(res, 'cmd_res', None) if res is not None else None
        return parse_response(instruction, cmd_res)

    def _register_point(
        self,
        cmd_name: str,
        prefix: str,
        slots: dict[str, int],
        slot_name: str,
        values: Sequence[float],
        expected_desc: str,
        timeout: float,
    ) -> str:
        if len(values) != 6:
            raise ValueError(expected_desc)
        formatted = [_format_number(val) for val in values]
        idx = slots.get(slot_name, len(slots) + 1)
        self.send(build_command(cmd_name, idx, *formatted), timeout=timeout)
        slots[slot_name] = idx
        return f'{prefix}{idx}'

    def register_cart(
        self,
        slot: str,
        pose: Sequence[float],
        timeout: float = 10.0,
    ) -> str:
        """Register a 6-DOF Cartesian pose (mm, deg) in a sequential 1-based slot."""
        return self._register_point(
            cmd_name='CARTPoint',
            prefix='CART',
            slots=self._point_slots,
            slot_name=slot,
            values=pose,
            expected_desc='pose must have 6 values: (x, y, z, rx, ry, rz)',
            timeout=timeout,
        )

    def register_joint(
        self,
        slot: str,
        joints: Sequence[float],
        timeout: float = 10.0,
    ) -> str:
        """Register a 6-axis joint target (deg) in a sequential 1-based slot."""
        return self._register_point(
            cmd_name='JNTPoint',
            prefix='JNT',
            slots=self._jnt_slots,
            slot_name=slot,
            values=joints,
            expected_desc='joints must have 6 values: (j1..j6)',
            timeout=timeout,
        )

    def move_j(
        self,
        name: str,
        speed: int,
        timeout: Optional[float] = None,
    ) -> list[str]:
        """Send MoveJ for a point reference such as CART1 or JNT1."""
        return self.send(
            build_command('MoveJ', name, int(speed), self.tool_id, self.user_id),
            timeout=timeout,
        )

    def move_l(
        self,
        name: str,
        speed: int,
        timeout: Optional[float] = None,
    ) -> list[str]:
        """Send MoveL for a point reference such as CART1 or JNT1."""
        return self.send(
            build_command('MoveL', name, int(speed), self.tool_id, self.user_id),
            timeout=timeout,
        )

    def act_gripper(self, timeout: float = 15.0) -> list[str]:
        """Activate the configured gripper."""
        return self.send(
            build_command('ActGripper', self.gripper_index, 1),
            timeout=timeout,
        )

    def move_gripper(self, pos: int, timeout: float = 35.0) -> list[str]:
        """Move the configured gripper to position 0..100."""
        return self.send(
            build_command('MoveGripper', self.gripper_index, int(pos)),
            timeout=timeout,
        )

    def get_gripper_motion_done(self, timeout: float = 5.0) -> tuple[int, int]:
        """Query gripper fault and motion status via GetGripperMotionDone()."""
        parts = self.send('GetGripperMotionDone()', timeout=timeout)
        if len(parts) != 2:
            raise FR5Error(f'Unexpected gripper feedback: {parts!r}')
        try:
            return int(parts[0]), int(parts[1])
        except ValueError as exc:
            raise FR5Error(f'Invalid gripper feedback: {parts!r}') from exc

    def stop(self, timeout: float = 3.0) -> list[str]:
        """Send robot motion stop command."""
        return self.send(STOP_CMD, timeout=timeout)

    def enable(self, global_speed: int = 10, timeout: float = 15.0) -> None:
        """Switch controller to auto mode, enable robot, and set global speed."""
        self.send('Mode(0)', timeout=timeout)
        self.send('RobotEnable(1)', timeout=timeout)
        self.send(
            build_command('SetSpeed', int(global_speed)),
            timeout=min(timeout, 10.0),
        )

    def reset_errors(self, timeout: float = 10.0) -> list[str]:
        """Clear controller alarms via ResetAllError()."""
        return self.send('ResetAllError()', timeout=timeout)
