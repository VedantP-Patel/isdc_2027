#!/usr/bin/env python3
"""Adaptive Dual-Camera Publisher (CSI + Filtered USB UVC, Hotplug & Live Reconfig)."""

import json
import os
import sys
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from rpi_camera_backend import (  # noqa: E402
    CameraDescriptor,
    discover_cameras,
    open_camera_stream,
    resolve_camera_selection,
)


class _SlotState:
    def __init__(self, slot_id: int, topic: str, frame_id: str, width: int, height: int, fps: float) -> None:
        self.slot_id = slot_id
        self.topic = topic
        self.frame_id = frame_id
        self.width = width
        self.height = height
        self.fps = fps
        self.desc: Optional[CameraDescriptor] = None
        self.stream: Optional[object] = None
        self.pub = None
        self.last_probe_at = 0.0
        self.last_pub_at = 0.0
        self.fail_count = 0


class DualCameraV4L2Node(Node):
    """Publishes Front and/or Downward ROS 2 Image feeds with runtime res/FPS reconfiguration."""

    def __init__(self) -> None:
        super().__init__("dual_camera_v4l2")
        self.declare_parameter("front_device", "auto")
        self.declare_parameter("downward_device", "auto")
        self.declare_parameter("single_camera_role", "front")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 15.0)

        w = int(self.get_parameter("width").value)
        h = int(self.get_parameter("height").value)
        fps = max(1.0, min(30.0, float(self.get_parameter("fps").value)))

        self.front_req = str(self.get_parameter("front_device").value).strip()
        self.down_req = str(self.get_parameter("downward_device").value).strip()
        self.single_role = str(self.get_parameter("single_camera_role").value).strip().lower()
        if self.single_role not in ("front", "downward"):
            self.single_role = "front"

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=1)
        self.slots: Dict[int, _SlotState] = {
            0: _SlotState(0, "/camera/front/image_raw", "front_cam", w, h, fps),
            1: _SlotState(1, "/camera/downward/image_raw", "downward_cam", w, h, fps),
        }
        for s in self.slots.values():
            s.pub = self.create_publisher(Image, s.topic, qos)

        self.caps_pub = self.create_publisher(String, "/camera/capabilities", 10)
        self.ctrl_sub = self.create_subscription(String, "/camera/control", self._ctrl_cb, 10)

        self._probe_slots(force=True)
        self.create_timer(1.0 / 30.0, self._tick)
        self.create_timer(2.0, self._publish_caps)

    def _close_slot(self, slot: _SlotState) -> None:
        if slot.stream is not None:
            try:
                slot.stream.close()
            except Exception:
                pass
            slot.stream = None
        slot.desc = None
        slot.fail_count = 0

    def _probe_slots(self, force: bool = False) -> None:
        now = time.monotonic()
        need_probe = any(s.stream is None and (force or now - s.last_probe_at >= 3.0) for s in self.slots.values())
        if not need_probe:
            return
        discovered = discover_cameras()
        single_cam = len(discovered) == 1
        for slot in self.slots.values():
            if slot.stream is not None:
                continue
            if not force and (now - slot.last_probe_at) < 3.0:
                continue
            slot.last_probe_at = now
            req = self.front_req if slot.slot_id == 0 else self.down_req
            if single_cam and req.lower() == "auto":
                if (slot.slot_id == 0 and self.single_role != "front") or (slot.slot_id == 1 and self.single_role != "downward"):
                    continue
                auto_idx = 0
            else:
                auto_idx = slot.slot_id
            desc = resolve_camera_selection(req, discovered, auto_idx)
            if desc is None:
                continue
            # Avoid opening same physical device in both slots simultaneously
            other = self.slots[1 - slot.slot_id]
            if other.desc is not None and other.desc.device == desc.device:
                continue
            try:
                stream, aw, ah, afps = open_camera_stream(desc, slot.width, slot.height, slot.fps)
                slot.desc = desc
                slot.stream = stream
                slot.width, slot.height, slot.fps = aw, ah, afps
                slot.fail_count = 0
                self.get_logger().info(
                    f"Camera slot {slot.slot_id} ({slot.topic}) active: {desc.name} [{desc.device}] {aw}x{ah}@{afps:.0f}fps"
                )
            except Exception as exc:
                self.get_logger().warn(f"Failed opening camera {desc.device}: {exc}")

    def _ctrl_cb(self, msg: String) -> None:
        try:
            cfg = json.loads(msg.data)
        except Exception:
            return
        cam_id = int(cfg.get("cam_id", 0))
        slot = self.slots.get(cam_id)
        if slot is None:
            return
        new_w = int(cfg.get("width", slot.width))
        new_h = int(cfg.get("height", slot.height))
        new_fps = max(1.0, min(30.0, float(cfg.get("fps", slot.fps))))
        changed = (new_w, new_h, round(new_fps, 1)) != (slot.width, slot.height, round(slot.fps, 1))
        slot.width, slot.height, slot.fps = new_w, new_h, new_fps
        if changed and slot.desc is not None:
            desc = slot.desc
            self._close_slot(slot)
            try:
                stream, aw, ah, afps = open_camera_stream(desc, new_w, new_h, new_fps)
                slot.desc = desc
                slot.stream = stream
                slot.width, slot.height, slot.fps = aw, ah, afps
                self.get_logger().info(f"Reconfigured slot {cam_id} live -> {aw}x{ah}@{afps:.0f}fps")
            except Exception as exc:
                self.get_logger().error(f"Camera reconfigure failed for slot {cam_id}: {exc}")
        self._publish_caps()

    def _publish_caps(self) -> None:
        for slot in self.slots.values():
            if slot.desc is None:
                continue
            payload = {
                "kind": "cam_caps",
                "cam_id": slot.slot_id,
                "name": slot.desc.name,
                "active": [slot.width, slot.height, round(slot.fps, 1), 55],
                "modes": [m.to_list() for m in slot.desc.modes],
            }
            out = String()
            out.data = json.dumps(payload, separators=(",", ":"))
            self.caps_pub.publish(out)

    def _tick(self) -> None:
        self._probe_slots(force=False)
        now = time.monotonic()
        for slot in self.slots.values():
            if slot.stream is None or slot.pub is None:
                continue
            min_dt = 1.0 / max(1.0, slot.fps)
            if (now - slot.last_pub_at) < min_dt * 0.92:
                continue
            try:
                _jpeg, frame = slot.stream.read_frame(want_bgr=True, timeout_s=0.05)
            except Exception:
                frame = None
            if frame is None:
                slot.fail_count += 1
                if slot.fail_count >= 60:
                    self.get_logger().warn(f"Camera {slot.slot_id} stalled; scheduling hotplug re-probe")
                    self._close_slot(slot)
                continue
            slot.fail_count = 0
            slot.last_pub_at = now
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = slot.frame_id
            msg.height, msg.width = frame.shape[:2]
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = int(msg.width * 3)
            msg.data = frame.tobytes()
            slot.pub.publish(msg)

    def destroy_node(self) -> bool:
        for slot in self.slots.values():
            self._close_slot(slot)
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
