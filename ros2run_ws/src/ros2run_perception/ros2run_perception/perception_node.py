import math
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from fairino_msgs.msg import RobotNonrtState
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from ros2run_interfaces.msg import DetectedObject3D, SceneState
from ros2run_interfaces.srv import Detect
from sensor_msgs.msg import CameraInfo, Image


RGB_TOPIC = '/camera/camera/color/image_raw'
DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'
INFO_TOPIC = '/camera/camera/color/camera_info'
STATE_TOPIC = '/nonrt_state_data'

DETECT_SERVICE = 'perception/detect'
SCENE_TOPIC = 'perception/scene'
SNAPSHOT_TOPIC = 'perception/snapshot'
OVERLAY_TOPIC = 'perception/overlay'

HANDEYE_FILE = '/home/csm/handeye_data/handeye_candidate_retry.npz'

# Store frames quickly; perform color/depth/hand-eye processing only on Detect.
HISTORY_MAX_AGE_S = 4.0
HISTORY_SIZE = 30
MIN_FRAMES = 3
MAX_DETECT_FRAMES = 5
POSE_MAX_AGE_S = 0.5
DEPTH_MAX_AGE_S = 1.0

MIN_AREA = 350
DUPLICATE_DISTANCE_PX = 18
BLOCK_MATCH_DISTANCE_MM = 80.0

HSV_RANGES = {
    'RED': [
        ((0, 90, 45), (3, 255, 255)),
        ((173, 90, 45), (179, 255, 255)),
    ],
    'ORANGE': [((4, 90, 45), (11, 255, 255))],
    'YELLOW': [((14, 70, 45), (26, 255, 255))],
    'GREEN': [((27, 45, 30), (89, 255, 255))],
    'BLUE': [((90, 50, 25), (129, 255, 255))],
    'PURPLE': [((130, 40, 25), (172, 255, 255))],
}

SCENE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
CAMERA_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
SNAPSHOT_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def _rotation_x(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rotation_y(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rotation_z(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class PerceptionNode(Node):
    """RGB-D block detector with deferred Detect processing and hand-eye transform."""

    def __init__(self):
        super().__init__('perception_node', namespace='/fr5')
        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)
        self.classify_kernel = np.ones((7, 7), np.uint8)

        self.depth = None
        self.depth_time = 0.0
        self.camera_matrix = None
        self.flange_pose = None
        self.pose_time = 0.0
        self.latest_rgb = None
        self.latest_rgb_stamp = None
        self.overlay = None
        self.rgb_frame_count = 0
        self.rgb_callback_seen = False
        # Each entry pairs RGB with the depth, intrinsics, and flange pose
        # available when that RGB frame arrived.
        self.frame_history = deque(maxlen=HISTORY_SIZE)

        handeye = np.load(HANDEYE_FILE)
        self.R_camera_flange = np.asarray(
            handeye['R_camera_to_flange'], dtype=float
        )
        self.t_camera_flange = np.asarray(
            handeye['t_camera_to_flange_mm'], dtype=float
        ).reshape(3)

        self.scene_pub = self.create_publisher(
            SceneState, SCENE_TOPIC, SCENE_QOS
        )
        self.snapshot_pub = self.create_publisher(
            Image, SNAPSHOT_TOPIC, SNAPSHOT_QOS
        )
        self.overlay_pub = self.create_publisher(
            Image, OVERLAY_TOPIC, qos_profile_sensor_data
        )

        self.create_service(Detect, DETECT_SERVICE, self.on_detect)
        self.create_subscription(
            Image, RGB_TOPIC, self.on_rgb, CAMERA_QOS
        )
        self.create_subscription(
            Image, DEPTH_TOPIC, self.on_depth, CAMERA_QOS
        )
        self.create_subscription(CameraInfo, INFO_TOPIC, self.on_info, 10)
        self.create_subscription(
            RobotNonrtState,
            STATE_TOPIC,
            self.on_robot_state,
            qos_profile_sensor_data,
        )
        self.create_timer(0.2, self.publish_overlay)

        self.get_logger().info(
            f'Perception ready; hand-eye loaded from {HANDEYE_FILE}; '
            'RGB callback stores frames and Detect processes the recent buffer'
        )

    def on_depth(self, msg):
        try:
            depth = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough'
            )
            self.depth = np.array(depth, copy=True)
            self.depth_time = time.monotonic()
        except Exception as exc:
            self.get_logger().warning(f'Depth conversion failed: {exc}')

    def on_info(self, msg):
        try:
            self.camera_matrix = np.asarray(msg.k, dtype=float).reshape(3, 3)
        except Exception as exc:
            self.get_logger().warning(f'CameraInfo conversion failed: {exc}')

    def on_robot_state(self, msg):
        self.flange_pose = np.array([
            msg.flange_x_cur_pos,
            msg.flange_y_cur_pos,
            msg.flange_z_cur_pos,
            msg.flange_a_cur_pos,
            msg.flange_b_cur_pos,
            msg.flange_c_cur_pos,
        ], dtype=float)
        self.pose_time = time.monotonic()

    @staticmethod
    def color_from_hue(hue, fallback):
        if hue <= 3 or hue >= 173:
            return 'RED'
        if 4 <= hue <= 11:
            return 'ORANGE'
        if 14 <= hue <= 26:
            return 'YELLOW'
        if 27 <= hue <= 89:
            return 'GREEN'
        if 90 <= hue <= 129:
            return 'BLUE'
        if 130 <= hue <= 172:
            return 'PURPLE'
        return fallback

    def classify_contour(self, hsv, contour, fallback):
        # Work in the contour's bounding rectangle rather than allocating and
        # eroding a full 640x480 mask for every color candidate.
        x, y, w, h = cv2.boundingRect(contour)
        if w <= 0 or h <= 0:
            return fallback

        roi_hsv = hsv[y:y + h, x:x + w]
        local_contour = contour - np.array([[[x, y]]], dtype=np.int32)
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.drawContours(mask, [local_contour], -1, 255, thickness=-1)
        mask = cv2.erode(mask, self.classify_kernel, iterations=1)
        pixels = roi_hsv[mask > 0]
        if pixels.size == 0:
            return fallback
        pixels = pixels[(pixels[:, 1] > 45) & (pixels[:, 2] > 30)]
        if pixels.size == 0:
            return fallback
        hue = float(np.median(pixels[:, 0]))
        return self.color_from_hue(hue, fallback)

    @staticmethod
    def camera_point(cx, cy, depth, camera_matrix):
        if depth is None or camera_matrix is None or depth.ndim != 2:
            return None

        ix, iy = int(round(cx)), int(round(cy))
        if ix < 0 or iy < 0 or iy >= depth.shape[0] or ix >= depth.shape[1]:
            return None

        patch = depth[
            max(0, iy - 4):min(depth.shape[0], iy + 5),
            max(0, ix - 4):min(depth.shape[1], ix + 5),
        ]
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size == 0:
            return None

        z = float(np.median(valid))
        z_mm = z if depth.dtype == np.uint16 else (z * 1000.0 if z < 20.0 else z)
        fx, fy = camera_matrix[0, 0], camera_matrix[1, 1]
        px, py = camera_matrix[0, 2], camera_matrix[1, 2]
        if fx <= 0 or fy <= 0:
            return None

        return np.array([
            (cx - px) * z_mm / fx,
            (cy - py) * z_mm / fy,
            z_mm,
        ], dtype=float)

    def camera_to_base(self, point_camera, flange_pose):
        if point_camera is None or flange_pose is None:
            return None

        x, y, z, rx, ry, rz = flange_pose
        # Preserve the validated FAIRINO fixed-axis XYZ Euler convention.
        R_base_flange = (
            _rotation_z(rz) @ _rotation_y(ry) @ _rotation_x(rx)
        )
        p_base_flange = np.array([x, y, z], dtype=float)
        p_flange = self.R_camera_flange @ point_camera + self.t_camera_flange
        return R_base_flange @ p_flange + p_base_flange

    def detect_frame(self, frame, depth, camera_matrix, flange_pose):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        candidates = []

        for initial_color, ranges in HSV_RANGES.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in ranges:
                mask |= cv2.inRange(
                    hsv,
                    np.asarray(lower, dtype=np.uint8),
                    np.asarray(upper, dtype=np.uint8),
                )
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            for contour in contours:
                area = float(cv2.contourArea(contour))
                if area < MIN_AREA:
                    continue
                rect = cv2.minAreaRect(contour)
                (cx, cy), (w, h), angle = rect
                if w <= 1 or h <= 1:
                    continue
                if min(w, h) / max(w, h) < 0.55:
                    continue

                theta = angle + (90.0 if w < h else 0.0)
                theta = ((theta + 45.0) % 90.0) - 45.0
                color = self.classify_contour(hsv, contour, initial_color)
                candidates.append({
                    'color': color,
                    'cx': float(cx),
                    'cy': float(cy),
                    'theta': float(theta),
                    'area': area,
                    'box': cv2.boxPoints(rect).astype(np.int32),
                })

        # Remove duplicate detections from overlapping color masks.
        unique = []
        for item in sorted(candidates, key=lambda c: c['area'], reverse=True):
            is_duplicate = any(
                math.hypot(item['cx'] - old['cx'], item['cy'] - old['cy'])
                < DUPLICATE_DISTANCE_PX
                for old in unique
            )
            if not is_duplicate:
                unique.append(item)

        objects = []
        overlay = frame.copy()
        for item in unique:
            p_camera = self.camera_point(
                item['cx'], item['cy'], depth, camera_matrix
            )
            if p_camera is None:
                continue
            p_base = self.camera_to_base(p_camera, flange_pose)
            if p_base is None:
                continue

            obj = DetectedObject3D()
            obj.color = item['color']
            obj.x, obj.y, obj.z = map(float, p_base)
            obj.theta = item['theta']
            obj.confidence = float(min(1.0, item['area'] / 3000.0))
            objects.append(obj)

            cv2.drawContours(overlay, [item['box']], 0, (0, 255, 0), 2)
            center = (int(item['cx']), int(item['cy']))
            cv2.circle(overlay, center, 4, (255, 0, 255), -1)
            label = (
                f'{obj.color} ({obj.x:.0f},{obj.y:.0f},{obj.z:.0f}) '
                f'theta={obj.theta:.1f}'
            )
            pos = (center[0] - 70, center[1] - 10)
            cv2.putText(
                overlay, label, pos, cv2.FONT_HERSHEY_SIMPLEX,
                0.42, (0, 0, 0), 3
            )
            cv2.putText(
                overlay, label, pos, cv2.FONT_HERSHEY_SIMPLEX,
                0.42, (255, 255, 255), 1
            )

        return objects, overlay

    def on_rgb(self, msg):
        """Keep the camera callback short: convert, snapshot inputs, enqueue."""
        try:
            now = time.monotonic()
            rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            rgb = np.array(rgb, copy=True)

            depth_age = now - self.depth_time if self.depth is not None else None
            depth = None
            if depth_age is not None and 0.0 <= depth_age <= DEPTH_MAX_AGE_S:
                if self.depth.shape[:2] == rgb.shape[:2]:
                    depth = self.depth.copy()

            camera_matrix = (
                self.camera_matrix.copy()
                if self.camera_matrix is not None else None
            )
            pose_age = now - self.pose_time if self.flange_pose is not None else None
            flange_pose = None
            if pose_age is not None and 0.0 <= pose_age <= POSE_MAX_AGE_S:
                flange_pose = self.flange_pose.copy()

            self.latest_rgb = rgb
            self.latest_rgb_stamp = msg.header.stamp
            if self.overlay is None:
                self.overlay = rgb.copy()

            self.frame_history.append({
                'time': now,
                'rgb': rgb,
                'depth': depth,
                'depth_age': depth_age,
                'camera_matrix': camera_matrix,
                'flange_pose': flange_pose,
                'pose_age': pose_age,
                'stamp': msg.header.stamp,
            })
            self.rgb_frame_count += 1
            if not self.rgb_callback_seen:
                self.get_logger().info(
                    f'First RGB callback received: {rgb.shape[1]}x{rgb.shape[0]}'
                )
                self.rgb_callback_seen = True
            if self.rgb_frame_count % 10 == 0:
                recent_count = sum(
                    1 for item in self.frame_history
                    if 0.0 <= now - item['time'] <= HISTORY_MAX_AGE_S
                )
                self.get_logger().info(
                    f'RGB buffer diagnostic: received={self.rgb_frame_count}, '
                    f'recent={recent_count}, buffered={len(self.frame_history)}, '
                    f'depth_age={depth_age}, pose_age={pose_age}'
                )
        except Exception as exc:
            self.get_logger().error(f'RGB frame buffering failed: {exc}')

    @staticmethod
    def distance(a, b):
        return math.sqrt(
            (a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2
        )

    def median_blocks(self, frame_objects):
        if len(frame_objects) < MIN_FRAMES:
            return None

        reference = frame_objects[-1]
        result = []
        for ref in reference:
            matched = []
            for objects in frame_objects:
                same_color = [obj for obj in objects if obj.color == ref.color]
                if not same_color:
                    continue
                nearest = min(same_color, key=lambda obj: self.distance(obj, ref))
                if self.distance(nearest, ref) <= BLOCK_MATCH_DISTANCE_MM:
                    matched.append(nearest)

            if len(matched) < MIN_FRAMES:
                continue

            obj = DetectedObject3D()
            obj.color = ref.color
            obj.x = float(np.median([item.x for item in matched]))
            obj.y = float(np.median([item.y for item in matched]))
            obj.z = float(np.median([item.z for item in matched]))
            obj.theta = float(np.median([item.theta for item in matched]))
            obj.confidence = float(np.median([item.confidence for item in matched]))
            result.append(obj)

        return result

    def on_detect(self, req, res):
        res.stamp = self.get_clock().now().to_msg()
        res.blocks = []
        res.pallets = []

        if req.scene == Detect.Request.PALLET:
            res.success = False
            res.message = 'PALLET_ARUCO_NOT_IMPLEMENTED'
            return res
        if req.scene != Detect.Request.PICK:
            res.success = False
            res.message = 'UNKNOWN_SCENE'
            return res

        now = time.monotonic()
        recent = [
            item for item in self.frame_history
            if 0.0 <= now - item['time'] <= HISTORY_MAX_AGE_S
        ]
        usable = [
            item for item in recent
            if item['depth'] is not None
            and item['camera_matrix'] is not None
            and item['flange_pose'] is not None
            and item['pose_age'] is not None
            and item['pose_age'] <= POSE_MAX_AGE_S
            and item['depth_age'] is not None
            and item['depth_age'] <= DEPTH_MAX_AGE_S
        ]
        if len(usable) < MIN_FRAMES:
            depth_count = sum(1 for item in recent if item['depth'] is not None)
            pose_count = sum(1 for item in recent if item['flange_pose'] is not None)
            res.success = False
            res.message = (
                f'INSUFFICIENT_FRAMES: usable={len(usable)}/{MIN_FRAMES}, '
                f'recent_rgb={len(recent)}, depth={depth_count}, pose={pose_count}'
            )
            return res

        selected = usable[-MAX_DETECT_FRAMES:]
        frame_objects = []
        last_overlay = None
        processing_start = time.monotonic()
        try:
            for item in selected:
                objects, overlay = self.detect_frame(
                    item['rgb'],
                    item['depth'],
                    item['camera_matrix'],
                    item['flange_pose'],
                )
                frame_objects.append(objects)
                last_overlay = overlay
        except Exception as exc:
            res.success = False
            res.message = f'DETECTION_FAILED: {exc}'
            self.get_logger().error(res.message)
            return res

        blocks = self.median_blocks(frame_objects)
        if blocks is None:
            res.success = False
            res.message = f'INSUFFICIENT_FRAMES: processed={len(frame_objects)}'
            return res

        res.success = True
        res.message = ''
        res.blocks = blocks

        latest = selected[-1]
        snapshot = self.bridge.cv2_to_imgmsg(latest['rgb'], encoding='bgr8')
        snapshot.header.stamp = latest['stamp']
        snapshot.header.frame_id = 'camera_color_optical_frame'
        self.snapshot_pub.publish(snapshot)
        if last_overlay is not None:
            self.overlay = last_overlay

        scene = SceneState()
        scene.mission_id = 0
        scene.blocks = list(blocks)
        scene.pallets = []
        scene.placed_colors = []
        scene.placed_marker_ids = []
        scene.stamp = res.stamp
        self.scene_pub.publish(scene)

        elapsed = time.monotonic() - processing_start
        self.get_logger().info(
            f'PICK detect: processed {len(selected)} buffered frame(s) '
            f'in {elapsed:.3f}s; {len(blocks)} block(s)'
        )
        for obj in blocks:
            self.get_logger().info(
                f'{obj.color}: base_link=({obj.x:.1f},{obj.y:.1f},'
                f'{obj.z:.1f}) mm, theta={obj.theta:.1f} deg'
            )
        return res

    def publish_overlay(self):
        if self.overlay is None:
            return
        try:
            msg = self.bridge.cv2_to_imgmsg(self.overlay, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera_color_optical_frame'
            self.overlay_pub.publish(msg)
        except Exception as exc:
            self.get_logger().warning(f'Overlay publish failed: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()