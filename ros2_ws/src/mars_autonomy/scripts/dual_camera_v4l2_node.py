#!/usr/bin/env python3
"""Lightweight Dual-Camera V4L2 Publisher for Raspberry Pi 4B/5 (Zero Extra ROS Pkg Deps)."""

import glob
import os
import time
from typing import Optional

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def _discover_capture_devs() -> list:
    devs = []
    for path in sorted(glob.glob("/dev/video*")):
        cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        if cap.isOpened():
            ok, _ = cap.read()
            if ok:
                devs.append(path)
        cap.release()
        if len(devs) >= 2:
            break
    return devs


class DualCameraV4L2Node(Node):
    def __init__(self) -> None:
        super().__init__("dual_camera_v4l2")
        self.declare_parameter("front_device", "auto")
        self.declare_parameter("downward_device", "auto")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 15.0)

        w = int(self.get_parameter("width").value)
        h = int(self.get_parameter("height").value)
        fps = max(1.0, min(30.0, float(self.get_parameter("fps").value)))

        front_req = str(self.get_parameter("front_device").value).strip()
        down_req = str(self.get_parameter("downward_device").value).strip()

        auto_devs = _discover_capture_devs() if ("auto" in (front_req, down_req)) else []
        front_dev = auto_devs[0] if (front_req == "auto" and len(auto_devs) >= 1) else ("" if front_req == "auto" else front_req)
        down_dev = auto_devs[1] if (down_req == "auto" and len(auto_devs) >= 2) else ("" if down_req == "auto" else down_req)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=1)
        self.front_pub = self.create_publisher(Image, "/camera/front/image_raw", qos)
        self.down_pub = self.create_publisher(Image, "/camera/downward/image_raw", qos)

        self.cap_front = self._open_cap(front_dev, w, h, fps)
        self.cap_down = self._open_cap(down_dev, w, h, fps)
        self.get_logger().info(
            f"DualCameraV4L2 ready (front={front_dev or 'none'}, downward={down_dev or 'none'}, {w}x{h}@{fps:.0f}fps)"
        )
        self.create_timer(1.0 / fps, self._tick)

    @staticmethod
    def _open_cap(dev: str, w: int, h: int, fps: float) -> Optional[cv2.VideoCapture]:
        if not dev or not os.path.exists(dev):
            return None
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _publish_cap(self, cap: Optional[cv2.VideoCapture], pub, frame_id: str) -> None:
        if cap is None:
            return
        ok, frame = cap.read()
        if not ok or frame is None:
            return
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = int(msg.width * 3)
        msg.data = frame.tobytes()
        pub.publish(msg)

    def _tick(self) -> None:
        self._publish_cap(self.cap_front, self.front_pub, "front_cam")
        self._publish_cap(self.cap_down, self.down_pub, "downward_cam")

    def destroy_node(self) -> bool:
        for c in (self.cap_front, self.cap_down):
            if c is not None:
                c.release()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DualCameraV4L2Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
