"""고정 장면 YAML을 읽어 Detect 서비스와 scene 토픽을 모사하는 MockPerceptionNode 모듈."""

# [모듈 개요]
# 실제 카메라·비전 노드 없이 task_manager의 PerceptionClient와 연동하기 위한 Mock 노드.
#   - 블록이 집혀도 목록에서 빼지 않는 고정 장면이다. PLACE_ONE은 미션 하나에 블록 하나라
#     고정 장면만으로 동작 검증에 충분하다.
#   - Detect 응답 직후 /fr5/perception/scene(SceneState)을 발행하므로, Mock만으로도
#     hmi_bridge를 통한 Unity 블록 미러링을 시험할 수 있다.
#   - 서비스가 하나뿐이므로 rclpy.spin(SingleThreadedExecutor)으로 실행한다.

import math
import time
from typing import Any, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros2run_interfaces.msg import (
    DetectedObject3D,
    DetectedPallet,
    SceneState,
)
from ros2run_interfaces.srv import Detect
import yaml

DEFAULT_NAMESPACE = '/fr5'  # task_manager·hmi_bridge와 맞추는 기본 네임스페이스
NODE_NAME = 'mock_perception_node'  # ROS 2 그래프에 등록되는 노드 이름
DETECT_SRV = 'perception/detect'  # task_manager 클라이언트가 호출하는 상대 서비스 경로
SCENE_TOPIC = 'perception/scene'  # hmi_bridge가 구독하는 상대 장면 토픽 경로
DEFAULT_DETECT_DELAY_S = 0.2  # 실제 추론 지연을 흉내 내는 기본 대기 시간(s)

# hmi_bridge_node.py의 PERCEPTION_SCENE_QOS와 동일한 설정을 맞춘다.
PERCEPTION_SCENE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


def _finite_float(item: dict[str, Any], key: str, label: str) -> float:
    """딕셔너리에서 필수 실수 필드를 꺼내 bool 여부와 유한값을 검증한다."""
    if key not in item:
        raise ValueError(f'{label} missing required key {key!r}')
    raw = item[key]
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f'{label}.{key} must be a number, got {raw!r}')
    val = float(raw)
    if not math.isfinite(val):
        raise ValueError(f'{label}.{key} must be finite, got {raw!r}')
    return val


def _parse_block(item: Any, index: int) -> DetectedObject3D:
    """장면 YAML의 블록 항목 하나를 검증해 DetectedObject3D 메시지로 변환한다."""
    label = f'blocks[{index}]'
    if not isinstance(item, dict):
        raise ValueError(f'{label} must be a mapping')
    raw_color = item.get('color')
    if not isinstance(raw_color, str) or not raw_color.strip():
        raise ValueError(f'{label}.color must be a non-empty string')
    confidence = _finite_float(item, 'confidence', label)
    if not (0.0 <= confidence <= 1.0):
        raise ValueError(
            f'{label}.confidence must be in [0.0, 1.0], got {confidence}'
        )
    return DetectedObject3D(
        color=raw_color,
        x=_finite_float(item, 'x', label),
        y=_finite_float(item, 'y', label),
        z=_finite_float(item, 'z', label),
        theta=_finite_float(item, 'theta', label),
        confidence=confidence,
    )


def _parse_pallet(item: Any, index: int) -> DetectedPallet:
    """장면 YAML의 팔레트 항목 하나를 검증해 DetectedPallet 메시지로 변환한다."""
    label = f'pallets[{index}]'
    if not isinstance(item, dict):
        raise ValueError(f'{label} must be a mapping')
    raw_color = item.get('color')
    if not isinstance(raw_color, str) or not raw_color.strip():
        raise ValueError(f'{label}.color must be a non-empty string')
    raw_marker = item.get('marker_id')
    if isinstance(raw_marker, bool) or not isinstance(raw_marker, int):
        raise ValueError(
            f'{label}.marker_id must be an integer, got {raw_marker!r}'
        )
    return DetectedPallet(
        color=raw_color,
        marker_id=raw_marker,
        x=_finite_float(item, 'x', label),
        y=_finite_float(item, 'y', label),
        z=_finite_float(item, 'z', label),
        theta=_finite_float(item, 'theta', label),
    )


def _load_scene_file(
    scene_file: str,
) -> tuple[list[DetectedObject3D], list[DetectedPallet]]:
    """
    장면 YAML 파일을 한 번 읽어 blocks·pallets 메시지 목록으로 파싱한다.

    무엇을/왜: 기동 시점에 파일 존재 여부와 필드 스키마를 검증해 잘못된 장면 파일로
    노드가 불완전한 상태로 뜨는 것을 막는다.
    인자:
        scene_file: blocks와 pallets 리스트가 정의된 YAML 파일 경로.
    반환:
        (DetectedObject3D 목록, DetectedPallet 목록) 튜플.
    예외:
        FileNotFoundError, yaml.YAMLError, ValueError: 파일이 없거나 형식이 잘못된 경우.
    """
    with open(scene_file, 'r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream)

    if not isinstance(data, dict):
        raise ValueError(f'Scene YAML root must be a mapping: {scene_file}')
    raw_blocks = data.get('blocks')
    raw_pallets = data.get('pallets')
    if not isinstance(raw_blocks, list) or not isinstance(raw_pallets, list):
        raise ValueError(
            f'Scene YAML must define blocks and pallets lists: {scene_file}'
        )

    blocks = [_parse_block(item, idx) for idx, item in enumerate(raw_blocks)]
    pallets = [_parse_pallet(item, idx) for idx, item in enumerate(raw_pallets)]
    return (blocks, pallets)


def _copy_blocks(blocks: list[DetectedObject3D]) -> list[DetectedObject3D]:
    """외부 변경이 내부 고정 장면을 오염시키지 않도록 블록 목록을 복제한다."""
    return [
        DetectedObject3D(
            color=b.color,
            x=b.x,
            y=b.y,
            z=b.z,
            theta=b.theta,
            confidence=b.confidence,
        )
        for b in blocks
    ]


def _copy_pallets(pallets: list[DetectedPallet]) -> list[DetectedPallet]:
    """외부 변경이 내부 고정 장면을 오염시키지 않도록 팔레트 목록을 복제한다."""
    return [
        DetectedPallet(
            color=p.color,
            marker_id=p.marker_id,
            x=p.x,
            y=p.y,
            z=p.z,
            theta=p.theta,
        )
        for p in pallets
    ]


class MockPerceptionNode(Node):
    """고정 장면 YAML 기반으로 Detect 서비스와 perception/scene을 제공하는 노드."""

    def __init__(self, **kwargs: Any) -> None:
        """
        장면 YAML을 읽어 고정 장면을 적재하고 Detect 서비스·SceneState 발행자를 만든다.

        인자:
            **kwargs: rclpy.node.Node 생성자에 전달할 키워드 인자(namespace 등).
        예외:
            ValueError, FileNotFoundError, yaml.YAMLError: scene_file이나 파라미터가 잘못된 경우.
        """
        kwargs.setdefault('namespace', DEFAULT_NAMESPACE)
        super().__init__(NODE_NAME, **kwargs)

        scene_param = self.declare_parameter('scene_file', Parameter.Type.STRING)
        if scene_param.type_ == Parameter.Type.NOT_SET or not str(scene_param.value).strip():
            msg = 'Required parameter scene_file must be provided'
            self.get_logger().error(msg)
            raise ValueError(msg)
        scene_file = str(scene_param.value)

        # Detect 응답 전 실제 인식 소요 시간을 흉내 내는 지연 시간(s)
        self._detect_delay_s = float(
            self.declare_parameter('detect_delay_s', DEFAULT_DETECT_DELAY_S).value
        )
        if not math.isfinite(self._detect_delay_s) or self._detect_delay_s < 0.0:
            msg = (
                'detect_delay_s must be finite and >= 0, '
                f'got {self._detect_delay_s}'
            )
            self.get_logger().error(msg)
            raise ValueError(msg)

        try:
            self._scene_blocks, self._scene_pallets = _load_scene_file(scene_file)
        except Exception as exc:
            self.get_logger().error(
                f'Failed to load scene_file {scene_file!r}: {exc}'
            )
            raise

        # scene 토픽 발행 시 직전 PICK/PALLET 검출 결과를 함께 담기 위한 캐시
        self._last_blocks: list[DetectedObject3D] = []
        self._last_pallets: list[DetectedPallet] = []

        self._scene_pub = self.create_publisher(
            SceneState,
            SCENE_TOPIC,
            PERCEPTION_SCENE_QOS,
        )
        self._detect_srv = self.create_service(
            Detect,
            DETECT_SRV,
            self.on_detect,
        )
        self.get_logger().info(
            f'Loaded mock scene ({len(self._scene_blocks)} blocks, '
            f'{len(self._scene_pallets)} pallets) from {scene_file}'
        )

    def on_detect(
        self,
        req: Detect.Request,
        res: Optional[Detect.Response] = None,
    ) -> Detect.Response:
        """
        장면 요청(PICK/PALLET)에 고정 검출 결과를 응답하고 perception/scene을 발행한다.

        무엇을/왜: PICK이면 blocks만, PALLET이면 pallets만 응답에 담아 돌려주고,
        성공 직후 누적된 마지막 blocks·pallets를 SceneState로 발행해 hmi_bridge 미러링을 구동한다.
        인자:
            req: Detect 서비스 요청(scene=PICK 또는 PALLET).
            res: 채워서 반환할 응답 객체(직접 호출 테스트 시 생략 가능).
        반환:
            검출 결과와 현재 시각 stamp가 채워진 Detect.Response.
        주의:
            SceneState의 mission_id·placed_* 필드는 hmi_bridge가 TaskStatus와 합치므로 비운다.
        """
        if res is None:
            res = Detect.Response()

        scene = int(req.scene)
        if scene not in (Detect.Request.PICK, Detect.Request.PALLET):
            res.success = False
            res.message = 'UNKNOWN_SCENE'
            res.blocks = []
            res.pallets = []
            res.stamp = self.get_clock().now().to_msg()
            self.get_logger().warning(f'Detect(scene={scene}) -> UNKNOWN_SCENE')
            return res

        if self._detect_delay_s > 0.0:
            time.sleep(self._detect_delay_s)

        stamp = self.get_clock().now().to_msg()
        if scene == Detect.Request.PICK:
            self._last_blocks = _copy_blocks(self._scene_blocks)
            res.blocks = _copy_blocks(self._last_blocks)
            res.pallets = []
        else:
            self._last_pallets = _copy_pallets(self._scene_pallets)
            res.blocks = []
            res.pallets = _copy_pallets(self._last_pallets)

        res.success = True
        res.message = ''
        res.stamp = stamp

        # mission_id·placed_*는 task/status 전용 필드이므로 비워 hmi_bridge 병합 규칙에 맞춘다.
        scene_msg = SceneState(
            mission_id=0,
            blocks=_copy_blocks(self._last_blocks),
            pallets=_copy_pallets(self._last_pallets),
            placed_colors=[],
            placed_marker_ids=[],
            stamp=stamp,
        )
        self._scene_pub.publish(scene_msg)

        self.get_logger().info(
            f'Detect(scene={scene}) -> success=True, '
            f'blocks={len(res.blocks)}, pallets={len(res.pallets)}'
        )
        return res


def main(args: Optional[list[str]] = None) -> None:
    """단일 스레드 실행기로 MockPerceptionNode를 실행하고 종료 시 정리한다."""
    rclpy.init(args=args)
    node: Optional[MockPerceptionNode] = None
    try:
        node = MockPerceptionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
