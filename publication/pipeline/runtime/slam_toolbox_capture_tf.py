#!/usr/bin/env python3
"""Capture SLAM Toolbox's map->odom transforms as JSON until interrupted."""
import json
import math
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_msgs.msg import TFMessage


class TransformCapture(Node):
    def __init__(self, transform_path):
        super().__init__("slam_toolbox_transform_capture")
        self.transforms = []
        self.create_subscription(TFMessage, "/tf", self._receive, 100)
        transform = json.loads(Path(transform_path).read_text())
        static = TransformStamped()
        static.header.frame_id = "base_footprint"
        static.child_frame_id = "laser"
        static.transform.translation.x, static.transform.translation.y, static.transform.translation.z = (
            transform["translation"])
        static.transform.rotation.z = math.sin(transform["yaw_rad"] / 2)
        static.transform.rotation.w = math.cos(transform["yaw_rad"] / 2)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.static_broadcaster.sendTransform(static)

    def _receive(self, message):
        for item in message.transforms:
            if item.header.frame_id != "map" or item.child_frame_id != "odom":
                continue
            stamp = item.header.stamp
            tr = item.transform.translation
            q = item.transform.rotation
            yaw = 2.0 * math.atan2(q.z, q.w)
            self.transforms.append([stamp.sec * 10**9 + stamp.nanosec, tr.x, tr.y, yaw])


def main():
    destination = Path(sys.argv[1])
    transform_path = Path(sys.argv[2])
    rclpy.init()
    node = TransformCapture(transform_path)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        destination.write_text(json.dumps(node.transforms) + "\n")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
