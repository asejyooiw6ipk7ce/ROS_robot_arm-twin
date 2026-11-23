"""Unity와 동일한 HMI 인터페이스로 로봇 제어 경로를 수동 시험하는 대화형 CLI."""

# [모듈 개요]
# - Unity 없이 /fr5/hmi/*, /fr5/system/status, /fr5/task/status만 사용해
#   hmi_bridge -> state_manager -> task_manager 전체 경로를 수동 시험한다.
# - 내부 서비스(/fr5/system/*, /fr5/task/*)는 직접 호출하지 않는다.
# - ament_python의 pytest가 test_*.py 파일과 Test* 클래스를 테스트로 수집하려 하므로
#   모듈 이름은 hmi_cli.py, 클래스 이름은 HmiTestCli로 두고 setup.py의 실행명만 test_cli로 둔다.

import time
from typing import Any, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros2run_interfaces.msg import SystemStatus, TaskStatus
from ros2run_interfaces.srv import PlaceRequest, StartTask, SystemCommand

# Unity와 동일한 절대 경로 HMI·상태 인터페이스 (hmi_bridge_node 상수와 일치).
HMI_COMMAND_SERVICE = '/fr5/hmi/command'
HMI_PLACE_SERVICE = '/fr5/hmi/place'
SYSTEM_STATUS_TOPIC = '/fr5/system/status'
TASK_STATUS_TOPIC = '/fr5/task/status'

# 서비스 디스커버리·응답 대기·응답 직후 상태 추적 시간(s).
WAIT_SERVICE_TIMEOUT_S = 1.0
# hmi_bridge_node 기본 SERVICE_TIMEOUT_S(3.0 s)보다 1.0 s 길게 잡아 브리지 TIMEOUT 응답을 먼저 받는다.
CALL_TIMEOUT_S = 4.0
# state_manager 접수 후 task_manager의 비동기 수락·거부가 SystemStatus로 반영될 때까지 대기.
FOLLOW_S = 1.5
FOLLOW_SPIN_STEP_S = 0.1
PRE_MENU_SPIN_COUNT = 3

# 지연 합류 시에도 직전 상태를 바로 받도록 hmi_bridge_node.LATCHED_QOS와 동일하게 맞춘다.
LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# SystemStatus.state 숫자를 사람이 읽을 수 있는 상수 이름으로 변환한다.
SYSTEM_STATE_NAMES: dict[int, str] = {
    SystemStatus.IDLE: 'IDLE',
    SystemStatus.RUNNING: 'RUNNING',
    SystemStatus.HOMING: 'HOMING',
    SystemStatus.E_STOP: 'E_STOP',
    SystemStatus.ERROR: 'ERROR',
}

# TaskStatus.mission_type 숫자를 StartTask 상수 이름으로 변환한다.
MISSION_TYPE_NAMES: dict[int, str] = {
    0: 'NONE',
    StartTask.Request.PALLETIZING: 'PALLETIZING',
    StartTask.Request.HOME: 'HOME',
    StartTask.Request.MANUAL: 'MANUAL',
    StartTask.Request.PLACE_ONE: 'PLACE_ONE',
}

# TaskStatus.step 숫자를 단계 이름으로 변환한다.
TASK_STEP_NAMES: dict[int, str] = {
    TaskStatus.STEP_NONE: 'NONE',
    TaskStatus.STEP_OBSERVE: 'OBSERVE',
    TaskStatus.STEP_DETECT: 'DETECT',
    TaskStatus.STEP_APPROACH: 'APPROACH',
    TaskStatus.STEP_GRASP: 'GRASP',
    TaskStatus.STEP_RETREAT: 'RETREAT',
    TaskStatus.STEP_PLACE: 'PLACE',
    TaskStatus.STEP_VERIFY: 'VERIFY',
    TaskStatus.STEP_SAFE_FINISH: 'SAFE_FINISH',
    TaskStatus.STEP_RETURN_HOME: 'RETURN_HOME',
}

# TaskStatus.event 숫자를 이벤트 이름으로 변환한다.
TASK_EVENT_NAMES: dict[int, str] = {
    TaskStatus.EV_PROGRESS: 'PROGRESS',
    TaskStatus.EV_DONE: 'DONE',
    TaskStatus.EV_FAILED: 'FAILED',
    TaskStatus.EV_STOPPED: 'STOPPED',
    TaskStatus.EV_ERROR: 'ERROR',
}

# 대화형 메뉴 항목: (입력 키, 표시 라벨 및 사용 인터페이스).
MENU_OPTIONS: tuple[tuple[str, str], ...] = (
    ('1', '미션 시작 (START, PALLETIZING)  [/fr5/hmi/command]'),
    ('2', '홈 이동 (HOME)                  [/fr5/hmi/command]'),
    ('3', '정지 (STOP)                     [/fr5/hmi/command]'),
    ('4', '복구 (RESET)                    [/fr5/hmi/command]'),
    ('5', '블록 배치 (PLACE_ONE)           [/fr5/hmi/place]'),
    ('s', '현재 상태 보기                  [/fr5/system/status, /fr5/task/status]'),
    ('q', '종료'),
)


class HmiTestCli(Node):
    """Unity와 동일한 HMI 토픽·서비스로 시스템을 시험하는 ROS 2 대화형 CLI 노드."""

    def __init__(self) -> None:
        """HMI 서비스 클라이언트와 래치 상태 구독자를 초기화한다."""
        super().__init__('hmi_test_cli')
        self._system_status: Optional[SystemStatus] = None
        self._task_status: Optional[TaskStatus] = None

        self._command_client = self.create_client(SystemCommand, HMI_COMMAND_SERVICE)
        self._place_client = self.create_client(PlaceRequest, HMI_PLACE_SERVICE)

        self._system_status_sub = self.create_subscription(
            SystemStatus,
            SYSTEM_STATUS_TOPIC,
            self._on_system_status,
            LATCHED_QOS,
        )
        self._task_status_sub = self.create_subscription(
            TaskStatus,
            TASK_STATUS_TOPIC,
            self._on_task_status,
            LATCHED_QOS,
        )

    def _on_system_status(self, msg: SystemStatus) -> None:
        """최신 SystemStatus 메시지를 내부 캐시에 저장한다."""
        self._system_status = msg

    def _on_task_status(self, msg: TaskStatus) -> None:
        """최신 TaskStatus 메시지를 내부 캐시에 저장한다."""
        self._task_status = msg

    def _drain_messages(self, count: int = PRE_MENU_SPIN_COUNT) -> None:
        """대기 중인 토픽 메시지를 짧은 spin_once 반복으로 비운다."""
        for _ in range(count):
            if not rclpy.ok():
                break
            rclpy.spin_once(self, timeout_sec=FOLLOW_SPIN_STEP_S)

    def _follow_status(self) -> None:
        """응답 직후 상태 전이 메시지를 수신해 마지막 SystemStatus를 출력한다."""
        deadline = time.monotonic() + FOLLOW_S
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=FOLLOW_SPIN_STEP_S)
        print(self._format_system_status())

    def _format_system_status(self) -> str:
        """최신 SystemStatus를 한 줄 상태 문자열로 포맷한다."""
        msg = self._system_status
        if msg is None:
            return '[상태] (수신 없음)'
        state_name = SYSTEM_STATE_NAMES.get(int(msg.state), str(msg.state))
        error_text = msg.error_code or '-'
        last_event = msg.last_event or '-'
        detail = msg.message or '-'
        return (
            f'[상태] {state_name}  error={error_text}  '
            f'last_event={last_event}  mission_id={msg.mission_id}  message={detail}'
        )

    def _format_task_status(self) -> str:
        """최신 TaskStatus를 한 줄 작업 진행 문자열로 포맷한다."""
        msg = self._task_status
        if msg is None:
            return '[작업] (수신 없음)'
        mtype = MISSION_TYPE_NAMES.get(int(msg.mission_type), str(msg.mission_type))
        step = TASK_STEP_NAMES.get(int(msg.step), str(msg.step))
        event = TASK_EVENT_NAMES.get(int(msg.event), str(msg.event))
        reason = msg.reason or '-'
        return (
            f'[작업] mission_id={msg.mission_id}  mission_type={mtype}  '
            f'step={step}  event={event}  reason={reason}  '
            f'placed={msg.placed_count}/{msg.total}'
        )

    def _call_service(self, client: Any, service_name: str, request: Any) -> Optional[Any]:
        """비동기 서비스 호출을 동기 대기해 응답을 반환하고 실패·타임아웃 시 None을 반환한다."""
        if not client.wait_for_service(timeout_sec=WAIT_SERVICE_TIMEOUT_S):
            print(f'[경고] 서비스 {service_name} 연결 불가 (hmi_bridge_node 실행 필요)')
            return None

        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=CALL_TIMEOUT_S)
        if not future.done():
            # 타임아웃 시 미완료 시퀀스 번호가 클라이언트 내부 테이블에 남지 않도록 정리한다.
            try:
                client.remove_pending_request(future)
            except Exception:
                pass
            print(f'[경고] 서비스 {service_name} 응답 없음 ({CALL_TIMEOUT_S:.1f}s 초과)')
            return None

        try:
            result = future.result()
        except Exception as exc:
            print(f'[경고] 서비스 {service_name} 호출 오류: {exc}')
            return None
        if result is None:
            print(f'[경고] 서비스 {service_name} 응답 비어 있음')
            return None
        return result

    def send_command(self, cmd: int, label: str) -> None:
        """지정한 SystemCommand를 /fr5/hmi/command로 전송하고 응답과 후속 상태를 출력한다."""
        # CLI는 현재 상태를 보고 미리 차단하지 않으며 state_manager의 가드 판정 결과를 확인한다.
        res = self._call_service(
            self._command_client,
            HMI_COMMAND_SERVICE,
            SystemCommand.Request(cmd=int(cmd), param=''),
        )
        if res is None:
            return
        print(f"[응답] {label}: accepted={res.accepted}  message={res.message or '-'}")
        self._follow_status()

    def send_place(self) -> None:
        """색상과 marker_id를 입력받아 /fr5/hmi/place를 호출하고 결과를 출력한다."""
        color = input('색상 (엔터: RED): ').strip() or 'RED'
        raw_marker = input('marker_id (엔터: 1): ').strip()
        if not raw_marker:
            marker_id = 1
        else:
            try:
                marker_id = int(raw_marker)
            except ValueError:
                print(f'[경고] marker_id는 정수여야 합니다: {raw_marker!r}')
                return

        res = self._call_service(
            self._place_client,
            HMI_PLACE_SERVICE,
            PlaceRequest.Request(color=color, marker_id=marker_id),
        )
        if res is None:
            return
        print(
            f'[응답] PLACE_ONE({color}, {marker_id}): '
            f"accepted={res.accepted}  message={res.message or '-'}"
        )
        self._follow_status()

    def print_status(self) -> None:
        """수신된 최신 SystemStatus와 TaskStatus를 화면에 출력한다."""
        self._drain_messages()
        print(self._format_system_status())
        print(self._format_task_status())

    def _print_menu(self) -> None:
        """대기 메시지를 처리한 뒤 현재 상태 한 줄과 대화형 메뉴를 출력한다."""
        self._drain_messages()
        print()
        print(self._format_system_status())
        print('=== FR5 HMI Test CLI ===')
        for key, label in MENU_OPTIONS:
            print(f'  {key}. {label}')

    def run(self) -> None:
        """사용자 입력을 받아 HMI 명령·상태 조회를 수행하는 대화형 루프를 실행한다."""
        while rclpy.ok():
            self._print_menu()
            choice = input('선택: ').strip().lower()
            if choice == '1':
                self.send_command(SystemCommand.Request.START, 'START')
            elif choice == '2':
                self.send_command(SystemCommand.Request.HOME, 'HOME')
            elif choice == '3':
                self.send_command(SystemCommand.Request.STOP, 'STOP')
            elif choice == '4':
                self.send_command(SystemCommand.Request.RESET, 'RESET')
            elif choice == '5':
                self.send_place()
            elif choice == 's':
                self.print_status()
            elif choice == 'q':
                print('종료합니다.')
                break
            else:
                print(f'[안내] 알 수 없는 메뉴입니다: {choice!r}')


def main(args: Optional[list[str]] = None) -> None:
    """HMI 테스트 CLI 노드를 초기화하고 대화형 루프를 실행한다."""
    rclpy.init(args=args)
    node: Optional[HmiTestCli] = None
    try:
        node = HmiTestCli()
        node.run()
    except (KeyboardInterrupt, EOFError):
        print('\n종료합니다.')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
