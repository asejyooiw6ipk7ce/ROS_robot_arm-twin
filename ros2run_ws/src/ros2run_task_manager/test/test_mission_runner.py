"""Unit tests for MissionRunner PLACE_ONE and HOME execution and classification."""

import threading

import pytest

from fakes import FakeControl, FakePerception

from ros2run_task_manager.mission_runner import (
    CallClassification,
    CallStatus,
    classify_detect_result,
    classify_gripper_result,
    classify_move_result,
    classify_recover_result,
    MissionRunner,
)
from ros2run_task_manager.pick_place_poses import grasp_poses, place_poses
from ros2run_task_manager.task_config import TaskConfig
from ros2run_task_manager.task_constants import (
    Event,
    GripperCmd,
    GripState,
    MoveMode,
    REASON_ABORT_TIMEOUT,
    REASON_DETECT_FAILED,
    REASON_GRIP_EMPTY,
    REASON_GRIPPER_FAILED,
    REASON_MOVE_FAILED,
    REASON_MOVE_REJECTED,
    REASON_MOVE_TIMEOUT,
    REASON_NO_PALLET,
    REASON_NO_PICKABLE_BLOCK,
    REASON_RECOVER_FAILED,
    REASON_SAFE_FINISH_FAILED,
    REASON_SLOTS_FULL,
    REASON_UNKNOWN_COLOR,
    REASON_UNKNOWN_MARKER,
    ResultCode,
    Scene,
    Step,
)
from ros2run_task_manager.task_types import (
    Block,
    DetectResult,
    GripResult,
    Marker,
    MissionOutcome,
    MoveResult,
    Pose,
)


def _make_config(**overrides) -> TaskConfig:
    params = {
        'home': Pose(0.0, -400.0, 300.0, 0.0),
        'observe_pick': Pose(-200.0, -250.0, 250.0, 0.0),
        'observe_place': Pose(200.0, -250.0, 250.0, 0.0),
        'travel_z': 100.0,
        'grasp_depth': 10.0,
        'block_height': 25.0,
        'release_clearance': 2.0,
        'slot_offsets': (
            (40.0, 0.0),
            (90.0, 0.0),
            (40.0, -50.0),
            (90.0, -50.0),
        ),
        'layers': 2,
        'max_retries': 3,
        'rz_offset': 0.0,
        'min_confidence': 0.5,
        'speed_j': 30.0,
        'speed_l': 25.0,
        'speed_home': 10.0,
        'timeout_j_s': 65.0,
        'timeout_l_s': 60.0,
        'timeout_home_s': 70.0,
        'open_settle_s': 1.0,
        'abort_wait_s': 0.5,
    }
    params.update(overrides)
    return TaskConfig(**params)


def _default_block(
    *,
    color: str = 'RED',
    confidence: float = 0.9,
) -> Block:
    return Block(
        color=color,
        x=-300.0,
        y=-220.0,
        z=5.0,
        theta=15.0,
        confidence=confidence,
    )


def _default_marker(*, marker_id: int = 3) -> Marker:
    return Marker(
        color='RED',
        marker_id=marker_id,
        x=250.0,
        y=-200.0,
        z=-24.5,
        theta=90.0,
    )


def _default_perception() -> FakePerception:
    return FakePerception(
        pallet=DetectResult(
            success=True,
            pallets=(
                _default_marker(marker_id=1),
                _default_marker(marker_id=3),
            ),
        ),
        pick=DetectResult(
            success=True,
            blocks=(
                Block('BLUE', -250.0, -200.0, 5.0, 0.0, 0.99),
                Block('RED', -310.0, -210.0, 5.0, 10.0, 0.7),
                _default_block(color='RED', confidence=0.9),
            ),
        ),
    )


# ---------------------------------------------------------------------------
# Pure result classifiers
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    'result, stop_requested, expected',
    [
        (
            MoveResult(ResultCode.OK),
            False,
            CallClassification(CallStatus.OK),
        ),
        (
            MoveResult(ResultCode.OK, 'done'),
            True,
            CallClassification(CallStatus.STOPPED, '', 'done'),
        ),
        (
            MoveResult(ResultCode.STOPPED, 'stopped'),
            False,
            CallClassification(CallStatus.STOPPED, '', 'stopped'),
        ),
        (
            MoveResult(ResultCode.FAILED, 'ESTOP'),
            True,
            CallClassification(CallStatus.INTERFERENCE, 'ESTOP', 'ESTOP'),
        ),
        (
            MoveResult(ResultCode.FAILED, 'MANUAL_MODE'),
            False,
            CallClassification(
                CallStatus.INTERFERENCE, 'MANUAL_MODE', 'MANUAL_MODE'
            ),
        ),
        (
            MoveResult(ResultCode.FAILED, 'LINK_LOST'),
            False,
            CallClassification(
                CallStatus.INTERFERENCE, 'LINK_LOST', 'LINK_LOST'
            ),
        ),
        (
            MoveResult(ResultCode.REJECTED, 'out of bounds'),
            False,
            CallClassification(
                CallStatus.FAILED, REASON_MOVE_REJECTED, 'out of bounds'
            ),
        ),
        (
            MoveResult(ResultCode.TIMEOUT, 'timed out'),
            False,
            CallClassification(
                CallStatus.FAILED, REASON_MOVE_TIMEOUT, 'timed out'
            ),
        ),
        (
            MoveResult(ResultCode.FAILED, 'driver err'),
            False,
            CallClassification(
                CallStatus.FAILED, REASON_MOVE_FAILED, 'driver err'
            ),
        ),
    ],
)
def test_classify_move_result(result, stop_requested, expected):
    """Verify classify_move_result maps all MoveResult codes and stop flags."""
    assert (
        classify_move_result(result, stop_requested=stop_requested) == expected
    )


@pytest.mark.parametrize(
    'cmd, result, stop_requested, expected',
    [
        (
            GripperCmd.OPEN,
            GripResult(ResultCode.OK, GripState.OPEN),
            False,
            CallClassification(CallStatus.OK),
        ),
        (
            GripperCmd.CLOSE,
            GripResult(ResultCode.OK, GripState.HOLDING),
            False,
            CallClassification(CallStatus.OK),
        ),
        (
            GripperCmd.CLOSE,
            GripResult(ResultCode.OK, GripState.HOLDING),
            True,
            CallClassification(CallStatus.STOPPED),
        ),
        (
            GripperCmd.CLOSE,
            GripResult(ResultCode.OK, GripState.EMPTY, 'empty'),
            False,
            CallClassification(CallStatus.FAILED, REASON_GRIP_EMPTY, 'empty'),
        ),
        (
            GripperCmd.OPEN,
            GripResult(ResultCode.STOPPED, GripState.UNKNOWN, 'stop'),
            False,
            CallClassification(CallStatus.STOPPED, '', 'stop'),
        ),
        (
            GripperCmd.OPEN,
            GripResult(ResultCode.FAILED, GripState.UNKNOWN, 'ESTOP'),
            True,
            CallClassification(CallStatus.INTERFERENCE, 'ESTOP', 'ESTOP'),
        ),
        (
            GripperCmd.OPEN,
            GripResult(ResultCode.TIMEOUT, GripState.UNKNOWN, 'timeout'),
            False,
            CallClassification(
                CallStatus.FAILED, REASON_GRIPPER_FAILED, 'timeout'
            ),
        ),
    ],
)
def test_classify_gripper_result(cmd, result, stop_requested, expected):
    """Verify classify_gripper_result handles CLOSE HOLDING check and failures."""
    assert (
        classify_gripper_result(cmd, result, stop_requested=stop_requested)
        == expected
    )


@pytest.mark.parametrize(
    'result, stop_requested, expected',
    [
        (
            MoveResult(ResultCode.OK),
            False,
            CallClassification(CallStatus.OK),
        ),
        (
            MoveResult(ResultCode.OK),
            True,
            CallClassification(CallStatus.STOPPED),
        ),
        (
            MoveResult(ResultCode.STOPPED, 'stop'),
            False,
            CallClassification(CallStatus.STOPPED, '', 'stop'),
        ),
        (
            MoveResult(ResultCode.FAILED, 'LINK_LOST'),
            True,
            CallClassification(
                CallStatus.INTERFERENCE, 'LINK_LOST', 'LINK_LOST'
            ),
        ),
        (
            MoveResult(ResultCode.FAILED, 'fault'),
            False,
            CallClassification(
                CallStatus.FAILED, REASON_RECOVER_FAILED, 'fault'
            ),
        ),
    ],
)
def test_classify_recover_result(result, stop_requested, expected):
    """Verify classify_recover_result classifies Recover outcomes properly."""
    assert (
        classify_recover_result(result, stop_requested=stop_requested)
        == expected
    )


@pytest.mark.parametrize(
    'result, stop_requested, expected',
    [
        (
            DetectResult(success=True),
            False,
            CallClassification(CallStatus.OK),
        ),
        (
            DetectResult(success=True),
            True,
            CallClassification(CallStatus.STOPPED),
        ),
        (
            DetectResult(success=False, message='no cam'),
            True,
            CallClassification(
                CallStatus.FAILED, REASON_DETECT_FAILED, 'no cam'
            ),
        ),
    ],
)
def test_classify_detect_result(result, stop_requested, expected):
    """Verify classify_detect_result handles success, failure, and stop flag."""
    assert (
        classify_detect_result(result, stop_requested=stop_requested)
        == expected
    )


# ---------------------------------------------------------------------------
# PLACE_ONE scenarios R1 ~ R13
# ---------------------------------------------------------------------------


def test_r1_place_one_success_exact_sequence_and_callbacks():
    """R1: Verify normal PLACE_ONE call sequence, steps, on_placed, and DONE."""
    cfg = _make_config()
    control = FakeControl()
    first_marker = Marker('RED', 3, 250.0, -200.0, -24.5, 90.0)
    second_marker = Marker('RED', 3, 999.0, 999.0, 0.0, 0.0)
    best_block = _default_block(color='RED', confidence=0.95)
    perception = FakePerception(
        pallet=DetectResult(success=True, pallets=(first_marker, second_marker)),
        pick=DetectResult(
            success=True,
            blocks=(
                Block('BLUE', -250.0, -200.0, 5.0, 0.0, 0.99),
                Block('RED', -310.0, -210.0, 5.0, 10.0, 0.7),
                best_block,
            ),
        ),
    )

    steps: list[Step] = []
    placed: list[tuple[str, int]] = []
    sleeps: list[float] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=steps.append,
        on_placed=lambda c, m: placed.append((c, m)),
        sleep=sleeps.append,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    pick_above, grasp = grasp_poses(best_block, cfg)
    place_above, release = place_poses(first_marker, 0, cfg)

    assert outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert runner.grip_state == GripState.OPEN
    assert runner.last_target == cfg.home
    assert placed == [('RED', 3)]
    assert sleeps == [cfg.open_settle_s, cfg.open_settle_s]
    assert perception.calls == [Scene.PALLET, Scene.PICK]
    assert steps == [
        Step.OBSERVE,
        Step.DETECT,
        Step.OBSERVE,
        Step.DETECT,
        Step.APPROACH,
        Step.GRASP,
        Step.RETREAT,
        Step.PLACE,
        Step.VERIFY,
        Step.RETURN_HOME,
    ]
    assert control.calls == [
        ('move_to', cfg.observe_place, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', cfg.observe_pick, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', pick_above, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('gripper', GripperCmd.OPEN),
        ('move_to', grasp, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('gripper', GripperCmd.CLOSE),
        ('move_to', pick_above, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', place_above, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', release, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('gripper', GripperCmd.OPEN),
        ('move_to', place_above, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_r2_unknown_marker_skips_pick_and_runs_safe_finish():
    """R2: Verify missing marker skips PICK, gripper, and rise MoveL in SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    perception = FakePerception(
        pallet=DetectResult(
            success=True, pallets=(_default_marker(marker_id=1),)
        ),
        pick=DetectResult(success=True, blocks=(_default_block(),)),
    )
    steps: list[Step] = []
    placed: list[tuple[str, int]] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=steps.append,
        on_placed=lambda c, m: placed.append((c, m)),
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome.event == Event.FAILED
    assert outcome.step == Step.DETECT
    assert outcome.reason == REASON_UNKNOWN_MARKER
    assert placed == []
    assert perception.calls == [Scene.PALLET]
    assert not any(call[0] == 'gripper' for call in control.calls)
    assert steps == [Step.OBSERVE, Step.DETECT, Step.SAFE_FINISH]
    assert control.calls == [
        ('move_to', cfg.observe_place, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


@pytest.mark.parametrize(
    'blocks',
    [
        (Block('BLUE', -300.0, -220.0, 5.0, 0.0, 0.99),),
        (Block('RED', -300.0, -220.0, 5.0, 0.0, 0.49),),
    ],
)
def test_r3_unknown_color_or_low_confidence_runs_safe_finish(blocks):
    """R3: Verify missing color or sub-threshold confidence fails with UNKNOWN_COLOR."""
    cfg = _make_config(min_confidence=0.5)
    control = FakeControl()
    perception = FakePerception(
        pallet=DetectResult(success=True, pallets=(_default_marker(marker_id=3),)),
        pick=DetectResult(success=True, blocks=blocks),
    )
    steps: list[Step] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=steps.append,
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome.event == Event.FAILED
    assert outcome.step == Step.DETECT
    assert outcome.reason == REASON_UNKNOWN_COLOR
    assert not any(call[0] == 'gripper' for call in control.calls)
    assert steps == [
        Step.OBSERVE,
        Step.DETECT,
        Step.OBSERVE,
        Step.DETECT,
        Step.SAFE_FINISH,
    ]


@pytest.mark.parametrize('failed_scene', [Scene.PALLET, Scene.PICK])
def test_r4_detect_failure_returns_failed_detect_failed(failed_scene):
    """R4: Verify Detect success=False fails with DETECT_FAILED after SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    perception = _default_perception()
    perception.set_result(
        failed_scene, DetectResult(success=False, message='camera offline')
    )
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome == MissionOutcome(
        Event.FAILED, Step.DETECT, REASON_DETECT_FAILED, 'camera offline'
    )


def test_r5_grip_empty_runs_safe_finish_rising_from_grasp_pose():
    """R5: Verify CLOSE returning EMPTY triggers SAFE_FINISH rise from grasp XY."""
    cfg = _make_config()
    control = FakeControl()
    control.queue_gripper_result(
        GripperCmd.CLOSE,
        GripResult(ResultCode.OK, GripState.EMPTY, 'no block'),
    )
    perception = _default_perception()
    steps: list[Step] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=steps.append,
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    _, grasp = grasp_poses(_default_block(color='RED', confidence=0.9), cfg)
    expected_rise = Pose(grasp.x, grasp.y, cfg.travel_z, grasp.rz)

    assert outcome == MissionOutcome(
        Event.FAILED, Step.GRASP, REASON_GRIP_EMPTY, 'no block'
    )
    assert runner.grip_state == GripState.EMPTY
    assert steps[-1] == Step.SAFE_FINISH
    assert control.calls[-2] == (
        'move_to',
        expected_rise,
        MoveMode.L,
        cfg.speed_l,
        cfg.timeout_l_s,
    )
    assert control.calls[-1] == (
        'move_to',
        cfg.home,
        MoveMode.J,
        cfg.speed_home,
        cfg.timeout_home_s,
    )


@pytest.mark.parametrize(
    'code, message, expected_reason',
    [
        (ResultCode.REJECTED, 'out of bounds', REASON_MOVE_REJECTED),
        (ResultCode.TIMEOUT, 'move timed out', REASON_MOVE_TIMEOUT),
        (ResultCode.FAILED, 'driver error', REASON_MOVE_FAILED),
    ],
)
def test_r6_approach_move_failures_map_to_expected_reasons(
    code, message, expected_reason
):
    """R6: Verify APPROACH REJECTED, TIMEOUT, and non-interference FAILED reasons."""
    cfg = _make_config()
    control = FakeControl()
    # move_to 인덱스: 0=observe_place, 1=observe_pick, 2=approach
    control.set_move_result(2, MoveResult(code, message))
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome == MissionOutcome(
        Event.FAILED, Step.APPROACH, expected_reason, message
    )


@pytest.mark.parametrize('fail_move_idx', [4, 5])
def test_r7_safe_finish_move_failure_returns_error(fail_move_idx):
    """R7: Verify SAFE_FINISH rise MoveL or home MoveJ failure returns ERROR."""
    cfg = _make_config()
    control = FakeControl()
    # 인덱스: 0=obs_place, 1=obs_pick, 2=approach, 3=grasp(실패, z<travel_z), 4=SF rise, 5=SF home
    control.set_move_result(3, MoveResult(ResultCode.FAILED, 'grasp err'))
    control.set_move_result(fail_move_idx, MoveResult(ResultCode.TIMEOUT, 'sf fail'))
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    _, grasp = grasp_poses(_default_block(color='RED', confidence=0.9), cfg)
    expected_rise = Pose(grasp.x, grasp.y, cfg.travel_z, grasp.rz)

    assert outcome == MissionOutcome(
        Event.ERROR, Step.SAFE_FINISH, REASON_SAFE_FINISH_FAILED, 'sf fail'
    )
    if fail_move_idx == 4:
        assert control.calls[5:] == [
            ('move_to', expected_rise, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ]
    else:
        assert control.calls[5:] == [
            ('move_to', expected_rise, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
            ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ]


def test_r8_move_stopped_response_stops_immediately_without_safe_finish():
    """R8: Verify STOPPED result halts mission immediately with no extra calls."""
    cfg = _make_config()
    control = FakeControl()
    control.set_move_result(2, MoveResult(ResultCode.STOPPED, 'stopped'))
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome == MissionOutcome(
        Event.STOPPED, Step.APPROACH, '', 'stopped'
    )
    assert len(control.calls) == 3


def test_r9_stop_event_between_calls_prevents_next_port_call():
    """R9: Verify setting stop Event prevents any subsequent port invocation."""
    cfg = _make_config()
    stop = threading.Event()
    control = FakeControl()
    # observe_pick 완료 직후 stop set -> 다음 detect(PICK) 호출 금지
    control.set_move_hook(1, stop.set)
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_place_one('RED', 3, stop, threading.Event())

    assert outcome == MissionOutcome(Event.STOPPED, Step.OBSERVE, '', '')
    assert len(control.calls) == 2
    assert perception.calls == [Scene.PALLET]


def test_r9_stop_event_during_sleep_prevents_grasp_move():
    """R9: Verify setting stop Event during open_settle sleep skips grasp MoveL."""
    cfg = _make_config()
    stop = threading.Event()
    control = FakeControl()
    perception = _default_perception()

    def stop_during_sleep(_sec: float) -> None:
        stop.set()

    runner = MissionRunner(control, perception, cfg, sleep=stop_during_sleep)
    outcome = runner.run_place_one('RED', 3, stop, threading.Event())

    assert outcome == MissionOutcome(Event.STOPPED, Step.GRASP, '', '')
    assert control.calls[-1] == ('gripper', GripperCmd.OPEN)
    assert len(control.calls) == 4


def test_r10_interference_with_abort_returns_stopped_with_reason():
    """R10: Verify ESTOP interference + asynchronous ABORT ends with STOPPED('ESTOP')."""
    cfg = _make_config(abort_wait_s=1.0)
    stop = threading.Event()
    abort = threading.Event()
    control = FakeControl()
    control.set_move_result(2, MoveResult(ResultCode.FAILED, 'ESTOP'))

    def trigger_abort() -> None:
        abort.set()
        stop.set()

    timer = threading.Timer(0.02, trigger_abort)

    def schedule_abort() -> None:
        timer.start()

    control.set_move_hook(2, schedule_abort)
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    try:
        outcome = runner.run_place_one('RED', 3, stop, abort)
    finally:
        timer.join(timeout=1.0)

    assert outcome == MissionOutcome(
        Event.STOPPED, Step.APPROACH, 'ESTOP', 'ESTOP'
    )
    assert len(control.calls) == 3


def test_r11_interference_without_abort_times_out_to_error():
    """R11: Verify interference without ABORT within abort_wait_s yields ABORT_TIMEOUT."""
    cfg = _make_config(abort_wait_s=0.05)
    control = FakeControl()
    control.set_move_result(2, MoveResult(ResultCode.FAILED, 'LINK_LOST'))
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome == MissionOutcome(
        Event.ERROR, Step.APPROACH, REASON_ABORT_TIMEOUT, 'LINK_LOST'
    )
    assert len(control.calls) == 3


def test_r12_return_home_failure_keeps_on_placed_and_runs_safe_finish():
    """R12: Verify RETURN_HOME failure keeps on_placed and skips rise in SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    # 인덱스 8 = RETURN_HOME MoveJ
    control.set_move_result(8, MoveResult(ResultCode.FAILED, 'home blocked'))
    perception = _default_perception()
    placed: list[tuple[str, int]] = []
    steps: list[Step] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=steps.append,
        on_placed=lambda c, m: placed.append((c, m)),
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    place_above, _ = place_poses(_default_marker(marker_id=3), 0, cfg)

    assert outcome == MissionOutcome(
        Event.FAILED, Step.RETURN_HOME, REASON_MOVE_FAILED, 'home blocked'
    )
    assert placed == [('RED', 3)]
    assert steps[-2:] == [Step.RETURN_HOME, Step.SAFE_FINISH]
    assert control.calls[-3:] == [
        ('move_to', place_above, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_r13_safe_finish_while_holding_does_not_touch_gripper():
    """R13: Verify SAFE_FINISH after HOLDING rises and homes without touching gripper."""
    cfg = _make_config()
    control = FakeControl()
    # 인덱스: 0=obs_place, 1=obs_pick, 2=approach, 3=grasp MoveL, 4=retreat MoveL(실패)
    control.set_move_result(4, MoveResult(ResultCode.TIMEOUT, 'retreat stall'))
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    block = _default_block(color='RED', confidence=0.9)
    pick_above, _ = grasp_poses(block, cfg)
    expected_rise = Pose(block.x, block.y, cfg.travel_z, pick_above.rz)

    assert outcome == MissionOutcome(
        Event.FAILED, Step.RETREAT, REASON_MOVE_TIMEOUT, 'retreat stall'
    )
    assert runner.grip_state == GripState.HOLDING
    # RETREAT 실패 후 SAFE_FINISH는 상승 MoveL -> home MoveJ만 호출하고 그리퍼는 건드리지 않는다
    assert not any(c[0] == 'gripper' for c in control.calls[7:])
    assert control.calls[7:] == [
        ('move_to', expected_rise, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_verify_fails_when_open_leaves_non_open_grip_state():
    """Verify VERIFY checks grip_state == OPEN after PLACE OPEN."""
    cfg = _make_config()
    control = FakeControl()
    control.queue_gripper_result(
        GripperCmd.OPEN, GripResult(ResultCode.OK, GripState.OPEN)
    )
    control.queue_gripper_result(
        GripperCmd.OPEN, GripResult(ResultCode.OK, GripState.HOLDING)
    )
    perception = _default_perception()
    placed: list[tuple[str, int]] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_placed=lambda c, m: placed.append((c, m)),
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome.event == Event.FAILED
    assert outcome.step == Step.VERIFY
    assert outcome.reason == REASON_GRIPPER_FAILED
    assert placed == []


def test_safe_finish_interrupted_by_stop_and_interference():
    """Verify SAFE_FINISH handles STOPPED and ESTOP+ABORT at Step.SAFE_FINISH."""
    cfg = _make_config()
    pick_above, _ = grasp_poses(_default_block(color='RED', confidence=0.9), cfg)
    expected_calls = [
        ('move_to', cfg.observe_place, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', cfg.observe_pick, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', pick_above, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]

    control = FakeControl()
    control.set_move_result(2, MoveResult(ResultCode.FAILED, 'approach err'))
    control.set_move_result(3, MoveResult(ResultCode.STOPPED, 'user stop'))
    runner = MissionRunner(
        control, _default_perception(), cfg, sleep=lambda _s: None
    )

    stopped_outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )
    assert stopped_outcome == MissionOutcome(
        Event.STOPPED, Step.SAFE_FINISH, '', 'user stop'
    )
    assert control.calls == expected_calls

    control2 = FakeControl()
    control2.set_move_result(2, MoveResult(ResultCode.FAILED, 'approach err'))
    control2.set_move_result(3, MoveResult(ResultCode.FAILED, 'ESTOP'))
    stop2 = threading.Event()
    abort2 = threading.Event()
    control2.set_move_hook(3, lambda: (abort2.set(), stop2.set()))
    runner2 = MissionRunner(
        control2, _default_perception(), cfg, sleep=lambda _s: None
    )

    interfered_outcome = runner2.run_place_one('RED', 3, stop2, abort2)
    assert interfered_outcome == MissionOutcome(
        Event.STOPPED, Step.SAFE_FINISH, 'ESTOP', 'ESTOP'
    )
    assert control2.calls == expected_calls


def test_unexpected_port_exception_propagates():
    """Verify MissionRunner does not swallow unexpected exceptions from ports."""

    class BrokenControl(FakeControl):
        """FakeControl subclass raising RuntimeError on move_to."""

        def move_to(self, pose, mode, speed, timeout_s):
            """Raise RuntimeError to simulate a port contract violation."""
            raise RuntimeError('port bug')

    runner = MissionRunner(
        BrokenControl(), _default_perception(), _make_config()
    )
    with pytest.raises(RuntimeError, match='port bug'):
        runner.run_place_one('RED', 3, threading.Event(), threading.Event())


# ---------------------------------------------------------------------------
# HOME scenarios H1 ~ H5
# ---------------------------------------------------------------------------


def test_h1_home_without_last_target_skips_rise():
    """H1: Verify HOME without last_target calls recover, home MoveJ, and OPEN."""
    cfg = _make_config()
    control = FakeControl()
    perception = FakePerception()
    steps: list[Step] = []
    runner = MissionRunner(
        control, perception, cfg, on_step=steps.append, sleep=lambda _s: None
    )

    outcome = runner.run_home(threading.Event(), threading.Event())

    assert outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert steps == [Step.RETURN_HOME]
    assert runner.grip_state == GripState.OPEN
    assert runner.last_target == cfg.home
    assert perception.calls == []
    assert control.calls == [
        ('recover',),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ('gripper', GripperCmd.OPEN),
    ]


def test_h2_home_with_last_target_rises_before_home():
    """H2: Verify HOME with last_target rises to travel_z before moving home."""
    cfg = _make_config()
    control = FakeControl()
    runner = MissionRunner(
        control, FakePerception(), cfg, sleep=lambda _s: None
    )
    prior_target = Pose(-300.0, -220.0, -5.0, 15.0)
    runner.last_target = prior_target

    outcome = runner.run_home(threading.Event(), threading.Event())

    expected_rise = Pose(
        prior_target.x, prior_target.y, cfg.travel_z, prior_target.rz
    )
    assert outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert runner.grip_state == GripState.OPEN
    assert runner.last_target == cfg.home
    assert control.calls == [
        ('recover',),
        ('move_to', expected_rise, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ('gripper', GripperCmd.OPEN),
    ]


def test_h3_home_recover_failure_returns_error_not_failed():
    """H3: Verify recover failure in HOME returns ERROR without SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    control.queue_recover_result(MoveResult(ResultCode.FAILED, 'recover err'))
    steps: list[Step] = []
    runner = MissionRunner(
        control, FakePerception(), cfg, on_step=steps.append, sleep=lambda _s: None
    )
    runner.last_target = Pose(-300.0, -220.0, -5.0, 15.0)

    outcome = runner.run_home(threading.Event(), threading.Event())

    assert outcome == MissionOutcome(
        Event.ERROR, Step.RETURN_HOME, REASON_RECOVER_FAILED, 'recover err'
    )
    assert steps == [Step.RETURN_HOME]
    assert control.calls == [('recover',)]


def test_h3_home_move_failure_returns_error_not_failed():
    """H3: Verify home MoveJ failure in HOME returns ERROR without SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    control.set_move_result(0, MoveResult(ResultCode.TIMEOUT, 'home timeout'))
    steps: list[Step] = []
    runner = MissionRunner(
        control, FakePerception(), cfg, on_step=steps.append, sleep=lambda _s: None
    )

    outcome = runner.run_home(threading.Event(), threading.Event())

    assert outcome == MissionOutcome(
        Event.ERROR, Step.RETURN_HOME, REASON_MOVE_TIMEOUT, 'home timeout'
    )
    assert steps == [Step.RETURN_HOME]
    assert control.calls == [
        ('recover',),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_h3_home_gripper_open_failure_returns_error_not_failed():
    """H3: Verify gripper OPEN failure in HOME returns ERROR without SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    control.queue_gripper_result(
        GripperCmd.OPEN,
        GripResult(ResultCode.FAILED, GripState.UNKNOWN, 'open fail'),
    )
    steps: list[Step] = []
    runner = MissionRunner(
        control, FakePerception(), cfg, on_step=steps.append, sleep=lambda _s: None
    )

    outcome = runner.run_home(threading.Event(), threading.Event())

    assert outcome == MissionOutcome(
        Event.ERROR, Step.RETURN_HOME, REASON_GRIPPER_FAILED, 'open fail'
    )
    assert steps == [Step.RETURN_HOME]
    assert len(control.calls) == 3


def test_h4_home_stopped_and_interference_with_abort():
    """H4: Verify HOME returns STOPPED on STOPPED response, stop event, or ABORT."""
    cfg = _make_config(abort_wait_s=0.5)

    # 1) move_to STOPPED 응답
    control_stopped = FakeControl()
    control_stopped.set_move_result(
        0, MoveResult(ResultCode.STOPPED, 'user stop')
    )
    runner_stopped = MissionRunner(
        control_stopped, FakePerception(), cfg, sleep=lambda _s: None
    )
    assert runner_stopped.run_home(
        threading.Event(), threading.Event()
    ) == MissionOutcome(Event.STOPPED, Step.RETURN_HOME, '', 'user stop')
    assert len(control_stopped.calls) == 2

    # 2) recover 직후 stop Event set -> 다음 move_to 미호출
    control_hook = FakeControl()
    stop_hook = threading.Event()
    control_hook.set_recover_hook(0, stop_hook.set)
    runner_hook = MissionRunner(
        control_hook, FakePerception(), cfg, sleep=lambda _s: None
    )
    assert runner_hook.run_home(
        stop_hook, threading.Event()
    ) == MissionOutcome(Event.STOPPED, Step.RETURN_HOME, '', '')
    assert control_hook.calls == [('recover',)]

    # 3) 간섭 + ABORT 도착 -> STOPPED(reason=ESTOP)
    control_estop = FakeControl()
    control_estop.set_move_result(0, MoveResult(ResultCode.FAILED, 'ESTOP'))
    stop_estop = threading.Event()
    abort_estop = threading.Event()
    control_estop.set_move_hook(0, lambda: (abort_estop.set(), stop_estop.set()))
    runner_estop = MissionRunner(
        control_estop, FakePerception(), cfg, sleep=lambda _s: None
    )
    assert runner_estop.run_home(
        stop_estop, abort_estop
    ) == MissionOutcome(Event.STOPPED, Step.RETURN_HOME, 'ESTOP', 'ESTOP')
    assert len(control_estop.calls) == 2


def test_h4_home_interference_without_abort_times_out_to_error():
    """H4: Verify HOME interference without ABORT times out to ERROR/ABORT_TIMEOUT."""
    cfg = _make_config(abort_wait_s=0.05)
    control = FakeControl()
    control.queue_recover_result(MoveResult(ResultCode.FAILED, 'MANUAL_MODE'))
    runner = MissionRunner(
        control, FakePerception(), cfg, sleep=lambda _s: None
    )

    outcome = runner.run_home(threading.Event(), threading.Event())

    assert outcome == MissionOutcome(
        Event.ERROR, Step.RETURN_HOME, REASON_ABORT_TIMEOUT, 'MANUAL_MODE'
    )
    assert control.calls == [('recover',)]


def test_h5_home_after_stopped_place_one_reuses_last_target_for_rise():
    """H5: Verify HOME after STOPPED PLACE_ONE reuses retained last_target to rise."""
    cfg = _make_config()
    control = FakeControl()
    # 인덱스: 0=obs_place, 1=obs_pick, 2=approach, 3=grasp MoveL(STOPPED)
    control.set_move_result(3, MoveResult(ResultCode.STOPPED, 'stopped at grasp'))
    perception = _default_perception()
    runner = MissionRunner(
        control, perception, cfg, sleep=lambda _s: None
    )

    place_outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )
    _, grasp = grasp_poses(_default_block(color='RED', confidence=0.9), cfg)
    assert place_outcome == MissionOutcome(
        Event.STOPPED, Step.GRASP, '', 'stopped at grasp'
    )
    assert runner.last_target == grasp

    calls_before_home = len(control.calls)
    home_outcome = runner.run_home(threading.Event(), threading.Event())

    expected_rise = Pose(grasp.x, grasp.y, cfg.travel_z, grasp.rz)
    assert home_outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert runner.grip_state == GripState.OPEN
    assert runner.last_target == cfg.home
    assert control.calls[calls_before_home:] == [
        ('recover',),
        ('move_to', expected_rise, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ('gripper', GripperCmd.OPEN),
    ]


# ---------------------------------------------------------------------------
# Rise condition and REJECTED last_target scenarios R14 ~ R16, H6 ~ H7
# ---------------------------------------------------------------------------


def test_r14_unknown_marker_above_travel_z_skips_safe_finish_rise():
    """R14: Verify UNKNOWN_MARKER above travel_z skips rise MoveL in SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    perception = FakePerception(
        pallet=DetectResult(
            success=True, pallets=(_default_marker(marker_id=1),)
        ),
        pick=DetectResult(success=True, blocks=(_default_block(),)),
    )
    steps: list[Step] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=steps.append,
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome == MissionOutcome(
        Event.FAILED, Step.DETECT, REASON_UNKNOWN_MARKER, 'marker_id=3'
    )
    assert steps == [Step.OBSERVE, Step.DETECT, Step.SAFE_FINISH]
    assert control.calls == [
        ('move_to', cfg.observe_place, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_r15_place_above_rejected_keeps_pick_above_and_skips_safe_finish_rise():
    """R15: Verify REJECTED place_above preserves pick_above and skips rise MoveL."""
    cfg = _make_config()
    control = FakeControl()
    # 인덱스: 0=obs_place, 1=obs_pick, 2=pick_above, 3=grasp, 4=retreat, 5=place_above
    control.set_move_result(5, MoveResult(ResultCode.REJECTED, 'slot rejected'))
    perception = _default_perception()
    recorded_last_target: list[Pose] = []

    def on_step(step: Step) -> None:
        if step == Step.SAFE_FINISH and runner.last_target is not None:
            recorded_last_target.append(runner.last_target)

    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=on_step,
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    pick_above, _ = grasp_poses(_default_block(color='RED', confidence=0.9), cfg)
    place_above, _ = place_poses(_default_marker(marker_id=3), 0, cfg)

    assert outcome == MissionOutcome(
        Event.FAILED, Step.PLACE, REASON_MOVE_REJECTED, 'slot rejected'
    )
    assert recorded_last_target == [pick_above]
    assert runner.last_target == cfg.home
    assert control.calls[-2:] == [
        ('move_to', place_above, MoveMode.J, cfg.speed_j, cfg.timeout_j_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_r16_grasp_move_rejected_keeps_pick_above_and_skips_safe_finish_rise():
    """R16: Verify REJECTED grasp MoveL preserves pick_above and skips rise MoveL."""
    cfg = _make_config()
    control = FakeControl()
    # 인덱스: 0=obs_place, 1=obs_pick, 2=pick_above, 3=grasp
    control.set_move_result(3, MoveResult(ResultCode.REJECTED, 'grasp rejected'))
    perception = _default_perception()
    recorded_last_target: list[Pose] = []

    def on_step(step: Step) -> None:
        if step == Step.SAFE_FINISH and runner.last_target is not None:
            recorded_last_target.append(runner.last_target)

    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=on_step,
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    pick_above, grasp = grasp_poses(
        _default_block(color='RED', confidence=0.9), cfg
    )

    assert outcome == MissionOutcome(
        Event.FAILED, Step.GRASP, REASON_MOVE_REJECTED, 'grasp rejected'
    )
    assert recorded_last_target == [pick_above]
    assert runner.last_target == cfg.home
    assert control.calls[-2:] == [
        ('move_to', grasp, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_h6_home_immediately_after_place_one_done_skips_rise():
    """H6: Verify HOME immediately after PLACE_ONE DONE skips rise MoveL."""
    cfg = _make_config()
    control = FakeControl()
    runner = MissionRunner(
        control, _default_perception(), cfg, sleep=lambda _s: None
    )

    place_outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )
    assert place_outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert runner.last_target == cfg.home

    calls_before_home = len(control.calls)
    home_outcome = runner.run_home(threading.Event(), threading.Event())

    assert home_outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert runner.grip_state == GripState.OPEN
    assert control.calls[calls_before_home:] == [
        ('recover',),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ('gripper', GripperCmd.OPEN),
    ]


def test_h7_home_below_travel_z_rises_once_to_travel_z():
    """H7: Verify HOME with last_target.z < travel_z performs one rise MoveL."""
    cfg = _make_config()
    control = FakeControl()
    runner = MissionRunner(
        control, FakePerception(), cfg, sleep=lambda _s: None
    )
    runner.last_target = Pose(-300.0, -220.0, -5.0, 15.0)

    outcome = runner.run_home(threading.Event(), threading.Event())

    expected_rise = Pose(-300.0, -220.0, cfg.travel_z, 15.0)
    assert outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert runner.grip_state == GripState.OPEN
    assert control.calls == [
        ('recover',),
        ('move_to', expected_rise, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ('gripper', GripperCmd.OPEN),
    ]


def test_r17_retreat_timeout_records_grasp_z_and_rises_in_safe_finish():
    """R17: Verify RETREAT timeout records grasp z and rises once in SAFE_FINISH."""
    cfg = _make_config()
    control = FakeControl()
    # 인덱스: 0=obs_place, 1=obs_pick, 2=approach, 3=grasp MoveL, 4=retreat MoveL(TIMEOUT)
    control.set_move_result(4, MoveResult(ResultCode.TIMEOUT, 'retreat timeout'))
    recorded_last_target: list[Pose] = []

    def on_step(step: Step) -> None:
        if step == Step.SAFE_FINISH and runner.last_target is not None:
            recorded_last_target.append(runner.last_target)

    runner = MissionRunner(
        control,
        _default_perception(),
        cfg,
        on_step=on_step,
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    pick_above, grasp = grasp_poses(
        _default_block(color='RED', confidence=0.9), cfg
    )
    assert outcome == MissionOutcome(
        Event.FAILED, Step.RETREAT, REASON_MOVE_TIMEOUT, 'retreat timeout'
    )
    assert recorded_last_target == [
        Pose(pick_above.x, pick_above.y, grasp.z, pick_above.rz)
    ]
    assert control.calls[7:] == [
        ('move_to', pick_above, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
    ]


def test_h8_home_after_retreat_stopped_rises_once():
    """H8: Verify HOME after STOPPED during RETREAT performs one rise MoveL."""
    cfg = _make_config()
    control = FakeControl()
    control.set_move_result(
        4, MoveResult(ResultCode.STOPPED, 'stopped during retreat')
    )
    runner = MissionRunner(
        control, _default_perception(), cfg, sleep=lambda _s: None
    )

    place_outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )
    pick_above, grasp = grasp_poses(
        _default_block(color='RED', confidence=0.9), cfg
    )
    assert place_outcome == MissionOutcome(
        Event.STOPPED, Step.RETREAT, '', 'stopped during retreat'
    )
    assert runner.last_target == Pose(
        pick_above.x, pick_above.y, grasp.z, pick_above.rz
    )

    calls_before_home = len(control.calls)
    home_outcome = runner.run_home(threading.Event(), threading.Event())

    assert home_outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert runner.grip_state == GripState.OPEN
    assert control.calls[calls_before_home:] == [
        ('recover',),
        ('move_to', pick_above, MoveMode.L, cfg.speed_l, cfg.timeout_l_s),
        ('move_to', cfg.home, MoveMode.J, cfg.speed_home, cfg.timeout_home_s),
        ('gripper', GripperCmd.OPEN),
    ]


# ---------------------------------------------------------------------------
# PLACE_ONE slot ledger scenarios R1 ~ R2 (palletizing spec §7)
# ---------------------------------------------------------------------------


def test_place_one_second_call_uses_next_slot():
    """R1(슬롯 기록): 같은 runner로 같은 마커에 2회 PLACE_ONE 시 두 번째 release xy는 slot 1이다."""
    cfg = _make_config()
    control = FakeControl()
    marker = _default_marker(marker_id=3)
    perception = FakePerception(
        pallet=DetectResult(success=True, pallets=(marker,)),
        pick=DetectResult(
            success=True,
            blocks=(_default_block(color='RED', confidence=0.95),),
        ),
    )
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    first_outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )
    first_call_count = len(control.calls)
    second_outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert first_outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert second_outcome == MissionOutcome(
        Event.DONE, Step.RETURN_HOME, '', ''
    )

    second_moves = [
        call[1] for call in control.calls[first_call_count:] if call[0] == 'move_to'
    ]
    # move_to 순서: 0=obs_place, 1=obs_pick, 2=pick_above, 3=grasp, 4=pick_above,
    #               5=place_above, 6=release, 7=place_above, 8=home
    second_release = second_moves[6]
    _, expected_slot1_release = place_poses(marker, 1, cfg)

    assert second_release.x == pytest.approx(expected_slot1_release.x, abs=1e-9)
    assert second_release.y == pytest.approx(expected_slot1_release.y, abs=1e-9)
    assert second_release.z == pytest.approx(expected_slot1_release.z, abs=1e-9)


def test_place_one_slots_full_fails_without_gripper():
    """R2(슬롯 가득 참): 대상 마커 슬롯 8개가 모두 찼으면 그리퍼 호출 없이 FAILED/SLOTS_FULL이다."""
    cfg = _make_config()
    control = FakeControl()
    perception = _default_perception()
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    for slot in range(8):
        runner.slot_ledger.mark_filled(3, slot)

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome.event == Event.FAILED
    assert outcome.step == Step.DETECT
    assert outcome.reason == REASON_SLOTS_FULL
    assert perception.calls == [Scene.PALLET]
    assert not any(call[0] == 'gripper' for call in control.calls)


# ---------------------------------------------------------------------------
# PALLETIZING scenarios P1 ~ P5
# ---------------------------------------------------------------------------


def test_p1_palletizing_places_each_color_at_slot_0_and_finishes():
    """P1: 고정 장면에서 RED·BLUE 블록을 각 마커 slot 0에 놓고 DONE으로 종료한다."""
    cfg = _make_config()
    control = FakeControl()
    red_marker = Marker('RED', 1, 400.0, 200.0, -24.5, 0.0)
    blue_marker = Marker('BLUE', 2, 450.0, 250.0, -24.5, 90.0)
    perception = FakePerception(
        pallet=DetectResult(success=True, pallets=(red_marker, blue_marker)),
        pick=DetectResult(
            success=True,
            blocks=(
                Block('RED', 400.0, -250.0, 0.5, 10.0, 0.95),
                Block('BLUE', 450.0, -200.0, 0.5, -30.0, 0.90),
                Block('YELLOW', 350.0, -150.0, 0.5, 0.0, 0.40),
            ),
        ),
    )
    totals: list[int] = []
    placed: list[tuple[str, int]] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_placed=lambda c, m: placed.append((c, m)),
        on_total=totals.append,
        sleep=lambda _s: None,
    )

    outcome = runner.run_palletizing(threading.Event(), threading.Event())

    assert outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert totals == [2]
    assert placed == [('RED', 1), ('BLUE', 2)]
    assert perception.calls.count(Scene.PICK) == 2

    moves = [call[1] for call in control.calls if call[0] == 'move_to']
    _, expected_red_release = place_poses(red_marker, 0, cfg)
    _, expected_blue_release = place_poses(blue_marker, 0, cfg)
    assert moves[6] == expected_red_release
    assert moves[13] == expected_blue_release


def test_p2_palletizing_no_pallet_fails_without_pick_or_gripper():
    """P2: 마커가 없으면 PICK 인식·그리퍼 호출 없이 FAILED/NO_PALLET이다."""
    cfg = _make_config()
    control = FakeControl()
    perception = FakePerception(
        pallet=DetectResult(success=True, pallets=()),
        pick=DetectResult(success=True, blocks=(_default_block(),)),
    )
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_palletizing(threading.Event(), threading.Event())

    assert outcome.event == Event.FAILED
    assert outcome.step == Step.DETECT
    assert outcome.reason == REASON_NO_PALLET
    assert perception.calls == [Scene.PALLET]
    assert not any(call[0] == 'gripper' for call in control.calls)


def test_p3_palletizing_no_pickable_block_fails():
    """P3: 마커는 있지만 색에 맞는 옮길 블록이 없으면 FAILED/NO_PICKABLE_BLOCK이다."""
    cfg = _make_config()
    control = FakeControl()
    perception = FakePerception(
        pallet=DetectResult(
            success=True, pallets=(_default_marker(marker_id=1),)
        ),
        pick=DetectResult(
            success=True,
            blocks=(Block('BLUE', -250.0, -200.0, 5.0, 0.0, 0.99),),
        ),
    )
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_palletizing(threading.Event(), threading.Event())

    assert outcome.event == Event.FAILED
    assert outcome.step == Step.DETECT
    assert outcome.reason == REASON_NO_PICKABLE_BLOCK


def test_p4_palletizing_grip_empty_retries_after_rise_and_finishes():
    """P4: 첫 CLOSE가 EMPTY면 상승 MoveL 후 observe_pick으로 돌아가 재인식해 완료한다."""
    cfg = _make_config(max_retries=1)
    control = FakeControl()
    control.queue_gripper_result(
        GripperCmd.CLOSE,
        GripResult(ResultCode.OK, GripState.EMPTY, 'empty'),
    )
    block = _default_block(color='RED', confidence=0.95)
    marker = _default_marker(marker_id=1)
    perception = FakePerception(
        pallet=DetectResult(success=True, pallets=(marker,)),
        pick=DetectResult(success=True, blocks=(block,)),
    )
    runner = MissionRunner(control, perception, cfg, sleep=lambda _s: None)

    outcome = runner.run_palletizing(threading.Event(), threading.Event())

    _, grasp = grasp_poses(block, cfg)
    expected_rise = Pose(grasp.x, grasp.y, cfg.travel_z, grasp.rz)
    assert outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    assert perception.calls.count(Scene.PICK) == 2

    moves = [call for call in control.calls if call[0] == 'move_to']
    # 0=obs_place, 1=obs_pick, 2=pick_above, 3=grasp(EMPTY), 4=상승 MoveL, 5=재시도 obs_pick
    assert moves[4] == (
        'move_to',
        expected_rise,
        MoveMode.L,
        cfg.speed_l,
        cfg.timeout_l_s,
    )
    assert moves[5] == (
        'move_to',
        cfg.observe_pick,
        MoveMode.J,
        cfg.speed_j,
        cfg.timeout_j_s,
    )


def test_p5_palletizing_grip_empty_exhausts_retries_runs_safe_finish():
    """P5: max_retries=1에서 CLOSE가 두 번 연속 EMPTY면 SAFE_FINISH 후 FAILED/GRIP_EMPTY이다."""
    cfg = _make_config(max_retries=1)
    control = FakeControl()
    control.queue_gripper_result(
        GripperCmd.CLOSE,
        GripResult(ResultCode.OK, GripState.EMPTY, 'empty 1'),
    )
    control.queue_gripper_result(
        GripperCmd.CLOSE,
        GripResult(ResultCode.OK, GripState.EMPTY, 'empty 2'),
    )
    perception = FakePerception(
        pallet=DetectResult(
            success=True, pallets=(_default_marker(marker_id=1),)
        ),
        pick=DetectResult(
            success=True, blocks=(_default_block(color='RED', confidence=0.95),)
        ),
    )
    steps: list[Step] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_step=steps.append,
        sleep=lambda _s: None,
    )

    outcome = runner.run_palletizing(threading.Event(), threading.Event())

    assert outcome == MissionOutcome(
        Event.FAILED, Step.GRASP, REASON_GRIP_EMPTY, 'empty 2'
    )
    assert steps[-1] == Step.SAFE_FINISH


def test_target_callback_emits_active_true_false_pairs_for_place_one():
    """성공하는 PLACE_ONE에서 on_target이 MoveTo 순서대로 (True, False) 쌍으로 호출된다."""
    cfg = _make_config()
    control = FakeControl()
    perception = _default_perception()
    targets: list[tuple[Pose, MoveMode, bool]] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_target=lambda pose, mode, active: targets.append((pose, mode, active)),
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome == MissionOutcome(Event.DONE, Step.RETURN_HOME, '', '')
    expected_pairs = [
        item
        for call in control.calls
        if call[0] == 'move_to'
        for item in ((call[1], call[2], True), (call[1], call[2], False))
    ]
    assert targets == expected_pairs


def test_target_callback_emits_active_false_when_move_fails():
    """MoveTo가 FAILED를 반환해도 해당 이동의 active=False가 호출된다."""
    cfg = _make_config()
    control = FakeControl()
    control.set_move_result(0, MoveResult(ResultCode.FAILED, 'driver error'))
    perception = _default_perception()
    targets: list[tuple[Pose, MoveMode, bool]] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_target=lambda pose, mode, active: targets.append((pose, mode, active)),
        sleep=lambda _s: None,
    )

    outcome = runner.run_place_one(
        'RED', 3, threading.Event(), threading.Event()
    )

    assert outcome == MissionOutcome(
        Event.FAILED, Step.OBSERVE, REASON_MOVE_FAILED, 'driver error'
    )
    assert targets[:2] == [
        (cfg.observe_place, MoveMode.J, True),
        (cfg.observe_place, MoveMode.J, False),
    ]


def test_target_callback_emits_active_false_when_move_raises_exception():
    """move_to가 예외를 던져도 on_target(False)가 호출되고 예외가 그대로 전파된다."""
    cfg = _make_config()
    control = FakeControl()

    def _raise_move_error() -> None:
        raise RuntimeError('move boom')

    control.set_move_hook(0, _raise_move_error)
    perception = _default_perception()
    targets: list[tuple[Pose, MoveMode, bool]] = []
    runner = MissionRunner(
        control,
        perception,
        cfg,
        on_target=lambda pose, mode, active: targets.append((pose, mode, active)),
        sleep=lambda _s: None,
    )

    with pytest.raises(RuntimeError, match='move boom'):
        runner.run_place_one(
            'RED', 3, threading.Event(), threading.Event()
        )

    assert targets == [
        (cfg.observe_place, MoveMode.J, True),
        (cfg.observe_place, MoveMode.J, False),
    ]
