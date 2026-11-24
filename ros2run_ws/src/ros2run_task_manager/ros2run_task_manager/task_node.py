"""ROS 2 TaskManagerNode executing FR5 missions and publishing TaskStatus."""

# [모듈 개요]
# task_manager의 MissionRunner를 ROS 2 인터페이스에 연결하는 노드.
# 기본 namespace('/fr5') 아래 상대 경로 인터페이스를 제공한다:
#   - 서버: task/start (StartTask), task/control (TaskControl)
#   - 발행: task/status (TaskStatus, TRANSIENT_LOCAL + 1 Hz 재발행)
#           task/target (TaskTarget, TRANSIENT_LOCAL)
#   - 클라이언트: control/move_to, control/gripper, control/recover, control/stop,
#                 perception/detect
# 실행 모델: MultiThreadedExecutor(EXECUTOR_NUM_THREADS=5) +
#   MutuallyExclusiveCallbackGroup 5개(_start_group, _control_group,
#   _mission_group, _client_group, _status_group)로 수락·정지·미션·응답·주기 발행을
#   분리한다. 락 순서는 _send_lock -> _state_lock으로 고정한다.

import threading
import traceback
from typing import Any, Optional

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros2run_interfaces.msg import TaskStatus, TaskTarget
from ros2run_interfaces.srv import StartTask, TaskControl

from ros2run_task_manager.mission_params import parse_place_one_param
from ros2run_task_manager.mission_runner import MissionRunner
from ros2run_task_manager.service_clients import ControlClient, PerceptionClient
from ros2run_task_manager.task_config import (
    CLIENT_TIMEOUT_YAML_KEYS,
    ClientTimeouts,
    TASK_YAML_KEYS,
    TaskConfig,
)
from ros2run_task_manager.task_constants import (
    Event,
    GripState,
    MissionType,
    MoveMode,
    Step,
)
from ros2run_task_manager.task_types import MissionOutcome, Pose

DEFAULT_NAMESPACE = '/fr5'
NODE_NAME = 'task_manager_node'
EXECUTOR_NUM_THREADS = 5  # 콜백 그룹 5개와 맞춤

START_TASK_SERVICE = 'task/start'
TASK_CONTROL_SERVICE = 'task/control'
TASK_STATUS_TOPIC = 'task/status'
# Unity 목표 미리보기용 이동 목표 토픽(상대 경로 -> /fr5/task/target)
TASK_TARGET_TOPIC = 'task/target'

STATUS_PUBLISH_PERIOD_S = 1.0
MISSION_START_DELAY_S = 0.01

LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# StartTask 거부 사유 상수 (NOT_IMPLEMENTED는 인터페이스 설계 §4.3 반영 대상)
REJECT_BUSY = 'BUSY'
REJECT_UNKNOWN_MISSION = 'UNKNOWN_MISSION'
REJECT_NOT_IMPLEMENTED = 'NOT_IMPLEMENTED'
REJECT_GRIPPER_HOLDING = 'GRIPPER_HOLDING'
REJECT_GRIPPER_UNKNOWN = 'GRIPPER_UNKNOWN'
REJECT_BAD_PARAM = 'BAD_PARAM'

# TaskControl 응답 사유 상수
CTRL_UNKNOWN_COMMAND = 'UNKNOWN_COMMAND'
CTRL_NO_ACTIVE_MISSION = 'NO_ACTIVE_MISSION'
CTRL_STOP_SERVICE_UNAVAILABLE = 'STOP_SERVICE_UNAVAILABLE'

# 미션 내부 예기치 않은 예외 발생 시 TaskStatus.reason (인터페이스 설계 §4.5 반영 대상)
REASON_INTERNAL_ERROR = 'INTERNAL_ERROR'

_POSE_NAMES = ('home', 'observe_pick', 'observe_place')
_POSE_AXES = ('x', 'y', 'z', 'rz')
_PALLET_SLOT_OFFSETS_PARAM = 'pallet.slot_offsets'
_PALLET_LAYERS_PARAM = 'pallet.layers'
_PALLET_HEIGHT_PARAM = 'pallet.block_height'
_INT_TASK_YAML_KEYS = frozenset({'max_retries'})


class TaskManagerNode(Node):
    """Coordinate FR5 mission acceptance, execution, soft stop, and status publishing."""

    def __init__(
        self,
        *,
        status_publish_period_s: float = STATUS_PUBLISH_PERIOD_S,
        **kwargs: Any,
    ) -> None:
        """Initialize TaskManagerNode parameters, clients, runner, and ROS interfaces."""
        period_s = float(status_publish_period_s)
        if period_s <= 0.0:
            raise ValueError(
                f'status_publish_period_s must be > 0, got {status_publish_period_s!r}'
            )

        kwargs.setdefault('namespace', DEFAULT_NAMESPACE)
        super().__init__(NODE_NAME, **kwargs)

        self._cfg, self._timeouts = self._load_configs()

        self._state_lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._shutting_down = False
        self._busy = False
        self._mission_id = 0
        self._mission_type = 0
        self._step = int(Step.NONE)
        self._event = int(Event.PROGRESS)
        self._reason = ''
        self._placed_colors: list[str] = []
        self._placed_marker_ids: list[int] = []
        self._total = 0
        self._active_stop: Optional[threading.Event] = None
        self._active_abort: Optional[threading.Event] = None
        self._mission_timer: Optional[Any] = None

        self._start_group = MutuallyExclusiveCallbackGroup()
        self._control_group = MutuallyExclusiveCallbackGroup()
        self._mission_group = MutuallyExclusiveCallbackGroup()
        self._client_group = MutuallyExclusiveCallbackGroup()
        self._status_group = MutuallyExclusiveCallbackGroup()

        self._control = ControlClient(
            self,
            self._client_group,
            self._timeouts,
            self._send_lock,
            self._is_stop_requested,
        )
        self._perception = PerceptionClient(
            self,
            self._client_group,
            self._timeouts,
        )
        self._runner = MissionRunner(
            self._control,
            self._perception,
            self._cfg,
            on_step=self._on_step,
            on_placed=self._on_placed,
            on_total=self._on_total,
            on_target=self._on_target,
        )

        self._status_pub = self.create_publisher(
            TaskStatus,
            TASK_STATUS_TOPIC,
            LATCHED_QOS,
        )
        self._target_pub = self.create_publisher(
            TaskTarget,
            TASK_TARGET_TOPIC,
            LATCHED_QOS,
        )
        self._start_srv = self.create_service(
            StartTask,
            START_TASK_SERVICE,
            self.on_start_task,
            callback_group=self._start_group,
        )
        self._control_srv = self.create_service(
            TaskControl,
            TASK_CONTROL_SERVICE,
            self.on_task_control,
            callback_group=self._control_group,
        )
        self._status_timer = self.create_timer(
            period_s,
            self._on_status_timer,
            callback_group=self._status_group,
        )

    def _load_configs(self) -> tuple[TaskConfig, ClientTimeouts]:
        """필수 ROS 파라미터를 기본값 없이 선언하고 설정 객체를 검증해 반환한다."""
        declared: dict[str, Parameter] = {}

        for key in sorted(TASK_YAML_KEYS):
            param_type = (
                Parameter.Type.INTEGER
                if key in _INT_TASK_YAML_KEYS
                else Parameter.Type.DOUBLE
            )
            declared[key] = self.declare_parameter(key, param_type)
        for key in sorted(CLIENT_TIMEOUT_YAML_KEYS):
            declared[key] = self.declare_parameter(key, Parameter.Type.DOUBLE)
        for pose_name in _POSE_NAMES:
            for axis in _POSE_AXES:
                param_name = f'poses.{pose_name}.{axis}'
                declared[param_name] = self.declare_parameter(
                    param_name, Parameter.Type.DOUBLE
                )
        declared[_PALLET_SLOT_OFFSETS_PARAM] = self.declare_parameter(
            _PALLET_SLOT_OFFSETS_PARAM, Parameter.Type.DOUBLE_ARRAY
        )
        declared[_PALLET_LAYERS_PARAM] = self.declare_parameter(
            _PALLET_LAYERS_PARAM, Parameter.Type.INTEGER
        )
        declared[_PALLET_HEIGHT_PARAM] = self.declare_parameter(
            _PALLET_HEIGHT_PARAM, Parameter.Type.DOUBLE
        )

        missing = [
            name
            for name, param in declared.items()
            if param.type_ == Parameter.Type.NOT_SET
        ]
        if missing:
            msg = (
                'Required task_manager parameters were not provided: '
                f'{sorted(missing)}'
            )
            self.get_logger().error(msg)
            raise ValueError(msg)

        task_dict: dict[str, Any] = {
            key: (
                int(declared[key].value)
                if key in _INT_TASK_YAML_KEYS
                else float(declared[key].value)
            )
            for key in TASK_YAML_KEYS
        }
        for pose_name in _POSE_NAMES:
            task_dict[pose_name] = {
                axis: float(declared[f'poses.{pose_name}.{axis}'].value)
                for axis in _POSE_AXES
            }
        task_dict['slot_offsets'] = [
            float(val) for val in declared[_PALLET_SLOT_OFFSETS_PARAM].value
        ]
        task_dict['layers'] = int(declared[_PALLET_LAYERS_PARAM].value)
        task_dict['block_height'] = float(
            declared[_PALLET_HEIGHT_PARAM].value
        )

        timeout_dict = {
            key: float(declared[key].value) for key in CLIENT_TIMEOUT_YAML_KEYS
        }

        try:
            cfg = TaskConfig.from_dict(task_dict)
            timeouts = ClientTimeouts.from_dict(timeout_dict)
        except ValueError as exc:
            self.get_logger().error(f'Invalid task_manager parameter: {exc}')
            raise

        return (cfg, timeouts)

    def _is_stop_requested(self) -> bool:
        """Return whether the active mission has a pending stop request."""
        with self._state_lock:
            stop_ev = self._active_stop
            return bool(stop_ev is not None and stop_ev.is_set())

    def _build_status_msg_locked(self) -> TaskStatus:
        """Construct a TaskStatus snapshot while holding self._state_lock."""
        return TaskStatus(
            mission_id=self._mission_id,
            mission_type=self._mission_type,
            step=self._step,
            event=self._event,
            reason=self._reason,
            placed_count=len(self._placed_colors),
            total=self._total,
            stamp=self.get_clock().now().to_msg(),
            placed_colors=list(self._placed_colors),
            placed_marker_ids=list(self._placed_marker_ids),
        )

    def _on_status_timer(self) -> None:
        """Republish the latest TaskStatus at 1 Hz."""
        with self._state_lock:
            msg = self._build_status_msg_locked()
        self._status_pub.publish(msg)

    def _on_step(self, step: Step) -> None:
        """Update current step to PROGRESS and publish TaskStatus immediately."""
        with self._state_lock:
            self._step = int(step)
            self._event = int(Event.PROGRESS)
            msg = self._build_status_msg_locked()
        self._status_pub.publish(msg)

    def _on_placed(self, color: str, marker_id: int) -> None:
        """Append placed block info and publish TaskStatus immediately."""
        with self._state_lock:
            self._placed_colors.append(str(color))
            self._placed_marker_ids.append(int(marker_id))
            msg = self._build_status_msg_locked()
        self._status_pub.publish(msg)

    def _on_total(self, total: int) -> None:
        """계획된 총 블록 수(total)를 갱신하고 TaskStatus를 즉시 발행한다."""
        with self._state_lock:
            self._total = int(total)
            msg = self._build_status_msg_locked()
        self._status_pub.publish(msg)

    def _on_target(self, pose: Pose, mode: MoveMode, active: bool) -> None:
        """이동 목표(MoveTo) 전송 직전(active=True)·응답 직후(active=False)에 TaskTarget을 발행한다."""
        with self._state_lock:
            mission_id = self._mission_id
            step = self._step
        msg = TaskTarget(
            mission_id=mission_id,
            step=step,
            mode=int(mode),
            x=float(pose.x),
            y=float(pose.y),
            z=float(pose.z),
            rz=float(pose.rz),
            active=bool(active),
            stamp=self.get_clock().now().to_msg(),
        )
        self._target_pub.publish(msg)

    def on_start_task(
        self,
        request: StartTask.Request,
        response: Optional[StartTask.Response] = None,
    ) -> StartTask.Response:
        """작업 시작(StartTask) 요청의 미션 종류·그리퍼 상태·파라미터를 검사하고 실행을 예약한다."""
        if response is None:
            response = StartTask.Response()

        parsed_param: Optional[tuple[str, int]] = None
        initial_status: Optional[TaskStatus] = None

        with self._state_lock:
            if self._busy:
                response.accepted = False
                response.message = REJECT_BUSY
                response.mission_id = 0
                return response

            try:
                mission_type = MissionType(int(request.mission_type))
            except (TypeError, ValueError):
                response.accepted = False
                response.message = REJECT_UNKNOWN_MISSION
                response.mission_id = 0
                return response

            if mission_type == MissionType.MANUAL:
                response.accepted = False
                response.message = REJECT_NOT_IMPLEMENTED
                response.mission_id = 0
                return response

            if mission_type in (MissionType.PLACE_ONE, MissionType.PALLETIZING):
                if self._runner.grip_state == GripState.HOLDING:
                    response.accepted = False
                    response.message = REJECT_GRIPPER_HOLDING
                    response.mission_id = 0
                    return response
                if self._runner.grip_state == GripState.UNKNOWN:
                    response.accepted = False
                    response.message = REJECT_GRIPPER_UNKNOWN
                    response.mission_id = 0
                    return response

            if mission_type == MissionType.PLACE_ONE:
                try:
                    parsed_param = parse_place_one_param(str(request.param))
                except ValueError:
                    response.accepted = False
                    response.message = REJECT_BAD_PARAM
                    response.mission_id = 0
                    return response

            self._mission_id += 1
            mission_id = self._mission_id
            stop_ev = threading.Event()
            abort_ev = threading.Event()
            if self._shutting_down:
                stop_ev.set()

            self._busy = True
            self._active_stop = stop_ev
            self._active_abort = abort_ev
            self._mission_type = int(mission_type)
            self._step = int(Step.NONE)
            self._event = int(Event.PROGRESS)
            self._reason = ''
            self._placed_colors = []
            self._placed_marker_ids = []
            self._total = 1 if mission_type == MissionType.PLACE_ONE else 0
            initial_status = self._build_status_msg_locked()

        self._status_pub.publish(initial_status)
        self._schedule_mission(
            mission_id, mission_type, parsed_param, stop_ev, abort_ev
        )

        response.accepted = True
        response.message = ''
        response.mission_id = mission_id
        return response

    def _schedule_mission(
        self,
        mission_id: int,
        mission_type: MissionType,
        parsed_param: Optional[tuple[str, int]],
        stop_ev: threading.Event,
        abort_ev: threading.Event,
    ) -> None:
        """Create a one-shot timer on _mission_group to run the accepted mission."""
        timer_holder: list[Any] = []

        def _on_mission_timer() -> None:
            timer = timer_holder[0]
            timer.cancel()
            self.destroy_timer(timer)
            with self._state_lock:
                if self._mission_timer is timer:
                    self._mission_timer = None
            self._execute_mission(
                mission_id, mission_type, parsed_param, stop_ev, abort_ev
            )

        with self._state_lock:
            if self._shutting_down:
                self._active_stop = None
                self._active_abort = None
                self._busy = False
                return
            timer = self.create_timer(
                MISSION_START_DELAY_S,
                _on_mission_timer,
                callback_group=self._mission_group,
            )
            timer_holder.append(timer)
            self._mission_timer = timer

    def _execute_mission(
        self,
        mission_id: int,
        mission_type: MissionType,
        parsed_param: Optional[tuple[str, int]],
        stop_ev: threading.Event,
        abort_ev: threading.Event,
    ) -> None:
        """수락된 미션을 _mission_group에서 실행하고 최종 TaskStatus를 발행한다."""
        try:
            if mission_type == MissionType.PLACE_ONE:
                assert parsed_param is not None
                color, marker_id = parsed_param
                outcome = self._runner.run_place_one(
                    color, marker_id, stop_ev, abort_ev
                )
            elif mission_type == MissionType.PALLETIZING:
                outcome = self._runner.run_palletizing(stop_ev, abort_ev)
            else:
                outcome = self._runner.run_home(stop_ev, abort_ev)
        except Exception as exc:
            self.get_logger().error(
                f'Mission {mission_id} failed with unexpected exception: {exc}\n'
                f'{traceback.format_exc()}'
            )
            with self._state_lock:
                current_step = self._step
            outcome = MissionOutcome(
                event=Event.ERROR,
                step=Step(current_step),
                reason=REASON_INTERNAL_ERROR,
                detail=str(exc),
            )

        self._log_outcome(mission_id, outcome)

        with self._state_lock:
            self._step = int(outcome.step)
            self._event = int(outcome.event)
            self._reason = str(outcome.reason)
            terminal_status = self._build_status_msg_locked()

        self._status_pub.publish(terminal_status)

        with self._state_lock:
            self._active_stop = None
            self._active_abort = None
            self._busy = False

    def _log_outcome(self, mission_id: int, outcome: MissionOutcome) -> None:
        """Log terminal mission outcome with detail without leaking detail to TaskStatus."""
        summary = (
            f'Mission {mission_id} finished: event={outcome.event.name}, '
            f'step={outcome.step.name}, reason={outcome.reason!r}, '
            f'detail={outcome.detail!r}'
        )
        if outcome.event == Event.DONE:
            self.get_logger().info(summary)
        elif outcome.event in (Event.FAILED, Event.STOPPED):
            self.get_logger().warning(summary)
        else:
            self.get_logger().error(summary)

    def on_task_control(
        self,
        request: TaskControl.Request,
        response: Optional[TaskControl.Response] = None,
    ) -> TaskControl.Response:
        """Handle STOP/ABORT requests immediately without waiting for Stop response."""
        if response is None:
            response = TaskControl.Response()

        cmd = int(request.cmd)
        if cmd not in (TaskControl.Request.STOP, TaskControl.Request.ABORT):
            response.accepted = False
            response.message = CTRL_UNKNOWN_COMMAND
            return response

        # Stop 응답을 기다리지 않는 이유: state의 TaskControl 타임아웃은 1 s이지만
        # control의 StopMotion은 최대 3 s까지 걸릴 수 있어 즉시 응답해야 한다.
        with self._send_lock:
            with self._state_lock:
                has_active = self._busy
                stop_ev = self._active_stop
                abort_ev = self._active_abort
            if has_active:
                if cmd == TaskControl.Request.ABORT and abort_ev is not None:
                    abort_ev.set()
                if stop_ev is not None:
                    stop_ev.set()
            stop_sent = self._control.send_stop()

        response.accepted = True
        if not has_active:
            response.message = CTRL_NO_ACTIVE_MISSION
        elif not stop_sent:
            response.message = CTRL_STOP_SERVICE_UNAVAILABLE
        else:
            response.message = ''
        return response

    def request_shutdown(self) -> None:
        """Stop active mission waits and wake pending client waits before shutdown."""
        with self._state_lock:
            self._shutting_down = True
            stop_ev = self._active_stop
            timer = self._mission_timer
            self._mission_timer = None
        if timer is not None:
            try:
                timer.cancel()
                self.destroy_timer(timer)
            except Exception:
                pass
        if stop_ev is not None:
            stop_ev.set()
        self._control.request_shutdown()
        self._perception.request_shutdown()


def main(args: Optional[list[str]] = None) -> None:
    """Run TaskManagerNode on a MultiThreadedExecutor."""
    rclpy.init(args=args)
    node: Optional[TaskManagerNode] = None
    executor: Optional[MultiThreadedExecutor] = None
    try:
        node = TaskManagerNode()
        executor = MultiThreadedExecutor(num_threads=EXECUTOR_NUM_THREADS)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 종료 시 진행 중 미션과 Event.wait 대기 스레드를 먼저 깨워 shutdown 지연을 막는다.
        if node is not None:
            node.request_shutdown()
        if executor is not None:
            executor.shutdown(timeout_sec=1.0)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
