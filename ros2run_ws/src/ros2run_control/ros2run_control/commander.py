"""FR5 RemoteCmdInterface command builder and response parser."""

from typing import Any, Optional


class FR5Error(RuntimeError):
    """Error raised when an FR5 command fails or returns an invalid response."""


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
