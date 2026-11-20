"""Unit tests for FR5 command building and response parsing."""

import pytest

from ros2run_control.commander import (
    build_command,
    FR5Error,
    parse_gripper_activate_status,
    parse_response,
)


def test_build_command_formats_arguments():
    """Verify command formatting with and without arguments."""
    assert build_command('MoveJ', 'JNT1', 10, 0, 0) == 'MoveJ(JNT1,10,0,0)'
    assert build_command('StopMotion') == 'StopMotion()'
    assert build_command('JNTPoint', 1, 0.0, -90.052) == 'JNTPoint(1,0.0,-90.052)'


@pytest.mark.parametrize(
    'raw, expected',
    [
        ('0', []),
        ('0,1,2', ['1', '2']),
        (' 0 \n', []),
        ('  0,1,2\r\n', ['1', '2']),
        (' 0 , 1 , 2 \n', ['1', '2']),
    ],
)
def test_parse_response_success(raw, expected):
    """Verify zero result code returns remaining tokens stripped."""
    assert parse_response('TestCmd()', raw) == expected


@pytest.mark.parametrize(
    'raw',
    [
        '-1',
        '14',
        ' -1 \n',
        '14,detail',
        '',
        None,
        '   \n\t ',
        'abc',
        'err,1',
        '0.5',
        ',1',
    ],
)
def test_parse_response_errors(raw):
    """Verify invalid, empty, or nonzero responses raise FR5Error."""
    with pytest.raises(FR5Error):
        parse_response('TestCmd()', raw)


@pytest.mark.parametrize(
    'tokens, gripper_index, expected',
    [
        (['0', '0'], 1, False),
        (['0', '1'], 1, True),
        (['0', '2'], 1, True),
        (['0', '3'], 1, True),
        (['0', '4'], 1, False),
        (['0', '4'], 2, True),
        (['0', '1'], 2, False),
    ],
)
def test_parse_gripper_activate_status_valid(tokens, gripper_index, expected):
    """Verify GetGripperActivateStatus tokens decode activation bit or flag."""
    assert parse_gripper_activate_status(tokens, gripper_index) is expected


@pytest.mark.parametrize(
    'tokens',
    [
        [],
        ['0'],
        ['0', '1', '2'],
        ['0', 'abc'],
        ['bad', '1'],
        ['1', '1'],
        ['0', '-1'],
    ],
)
def test_parse_gripper_activate_status_errors(tokens):
    """Verify malformed or nonzero-fault activation tokens raise FR5Error."""
    with pytest.raises(FR5Error):
        parse_gripper_activate_status(tokens, 1)
