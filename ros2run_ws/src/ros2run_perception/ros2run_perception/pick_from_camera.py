#!/usr/bin/env python3
"""Pick one color-selected block using the live perception Detect service.

This utility performs a single pick only: detect -> approach -> open -> descend
-> close -> verify holding -> lift. It deliberately has no place motion.
Run it only after the gripper is empty and the robot is in a clear, stable pose.
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from ros2run_interfaces.srv import Detect, Gripper, MoveTo


DETECT_SERVICE = '/fr5/perception/detect'
MOVE_SERVICE = '/fr5/control/move_to'
GRIPPER_SERVICE = '/fr5/control/gripper'

COLOR_CHOICES = ('RED', 'ORANGE', 'YELLOW', 'GREEN', 'BLUE', 'PURPLE')

# Project configuration values used for the supervised pick trial.
APPROACH_CLEARANCE_MM = 50.0
GRASP_DEPTH_MM = 10.0
RZ_OFFSET_DEG = 90.0
MIN_CONFIDENCE = 0.5
MIN_ALLOWED_Z_MM = -15.0
MOVE_SPEED_PERCENT = 7.0
MOVE_TIMEOUT_S = 65.0
SERVICE_WAIT_S = 15.0


class CameraPickClient(Node):
    def __init__(self):
        super().__init__('camera_pick_client')
        self.detect_client = self.create_client(Detect, DETECT_SERVICE)
        self.move_client = self.create_client(MoveTo, MOVE_SERVICE)
        self.gripper_client = self.create_client(Gripper, GRIPPER_SERVICE)

    def wait_for_service(self, client, name):
        deadline = time.monotonic() + SERVICE_WAIT_S
        while rclpy.ok() and time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=0.5):
                return True
        self.get_logger().error(f'Service unavailable: {name}')
        return False

    def call(self, client, request, label, timeout_s):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_s)
        if not future.done():
            self.get_logger().error(f'{label} timed out')
            return None
        try:
            return future.result()
        except Exception as exc:
            self.get_logger().error(f'{label} failed: {exc}')
            return None

    def detect_block(self, color):
        request = Detect.Request()
        request.scene = Detect.Request.PICK
        response = self.call(
            self.detect_client, request, 'Block detection', SERVICE_WAIT_S + 5.0
        )
        if response is None:
            return None
        if not response.success:
            self.get_logger().error(
                f'Detect rejected: {response.message or "unspecified failure"}'
            )
            return None

        matches = [
            block for block in response.blocks
            if block.color == color and block.confidence >= MIN_CONFIDENCE
        ]
        if len(matches) != 1:
            self.get_logger().error(
                f'Expected exactly one confident {color} block; got {len(matches)}. '
                'No robot motion commanded.'
            )
            return None
        return matches[0]

    def move_linear(self, x, y, z, rz, label):
        request = MoveTo.Request()
        request.x = float(x)
        request.y = float(y)
        request.z = float(z)
        request.rz = float(rz)
        request.mode = MoveTo.Request.MODE_L
        request.speed = float(MOVE_SPEED_PERCENT)
        request.timeout_s = float(MOVE_TIMEOUT_S)
        response = self.call(
            self.move_client, request, label, MOVE_TIMEOUT_S + 5.0
        )
        if response is None:
            return False
        if response.result_code != MoveTo.Response.OK:
            self.get_logger().error(
                f'{label} rejected: code={response.result_code}, '
                f'message={response.message}'
            )
            return False
        self.get_logger().info(
            f'{label} complete: ({x:.1f}, {y:.1f}, {z:.1f}) mm, rz={rz:.1f} deg'
        )
        return True

    def command_gripper(self, cmd, label):
        request = Gripper.Request()
        request.cmd = int(cmd)
        request.pos = 0.0  # Use the YAML open/close default positions.
        response = self.call(
            self.gripper_client, request, label, SERVICE_WAIT_S + 7.0
        )
        if response is None:
            return None
        if response.result_code != Gripper.Response.OK:
            self.get_logger().error(
                f'{label} failed: code={response.result_code}, '
                f'message={response.message}'
            )
            return None
        self.get_logger().info(
            f'{label}: grip_state={response.grip_state}, message={response.message}'
        )
        return response

    def pick(self, color):
        for client, name in (
            (self.detect_client, DETECT_SERVICE),
            (self.move_client, MOVE_SERVICE),
            (self.gripper_client, GRIPPER_SERVICE),
        ):
            if not self.wait_for_service(client, name):
                return False

        block = self.detect_block(color)
        if block is None:
            return False

        x, y, top_z = float(block.x), float(block.y), float(block.z)
        rz = (float(block.theta) + RZ_OFFSET_DEG + 180.0) % 360.0 - 180.0
        approach_z = top_z + APPROACH_CLEARANCE_MM
        grasp_z = top_z - GRASP_DEPTH_MM
        lift_z = approach_z

        if grasp_z < MIN_ALLOWED_Z_MM:
            self.get_logger().error(
                f'Computed grasp Z {grasp_z:.1f} mm is below configured '
                f'minimum {MIN_ALLOWED_Z_MM:.1f} mm. No robot motion commanded.'
            )
            return False

        self.get_logger().info(
            f'Camera target {color}: base_link=({x:.1f},{y:.1f},{top_z:.1f}) mm, '
            f'theta={block.theta:.1f} deg, confidence={block.confidence:.2f}'
        )
        self.get_logger().info(
            f'Plan: approach Z={approach_z:.1f}, grasp Z={grasp_z:.1f}, '
            f'lift Z={lift_z:.1f} mm; speed={MOVE_SPEED_PERCENT:.1f}%'
        )

        if not self.move_linear(x, y, approach_z, rz, 'Approach'):
            return False

        # Open only after reaching the approach height. The operator must start
        # with an empty gripper; the CLI requires an explicit confirmation.
        opened = self.command_gripper(Gripper.Request.OPEN, 'Open gripper')
        if opened is None:
            return False

        if not self.move_linear(x, y, grasp_z, rz, 'Descend to grasp'):
            return False

        closed = self.command_gripper(Gripper.Request.CLOSE, 'Close gripper')
        if closed is None:
            return False
        if closed.grip_state != 2:  # GRIP_HOLDING in the current interface.
            self.get_logger().error(
                f'Gripper did not report holding (state={closed.grip_state}); '
                'leaving the arm at the grasp position for operator inspection.'
            )
            return False

        if not self.move_linear(x, y, lift_z, rz, 'Lift'):
            return False

        self.get_logger().info(f'Pick complete: {color} block lifted and held.')
        return True


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Detect and pick exactly one selected block color.'
    )
    parser.add_argument('--color', required=True, choices=COLOR_CHOICES)
    parser.add_argument(
        '--confirm-gripper-empty',
        action='store_true',
        help='Confirm the gripper is empty before the script can open it.',
    )
    options = parser.parse_args(args=args)

    if not options.confirm_gripper_empty:
        print(
            'Refusing to run: first place the currently held block safely and '
            'verify the gripper is empty, then pass --confirm-gripper-empty.'
        )
        return 2

    rclpy.init(args=None)
    node = CameraPickClient()
    success = False
    try:
        success = node.pick(options.color)
    except KeyboardInterrupt:
        node.get_logger().warning(
            'Interrupted by operator. Use the robot stop control if motion continues.'
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    sys.exit(main())
