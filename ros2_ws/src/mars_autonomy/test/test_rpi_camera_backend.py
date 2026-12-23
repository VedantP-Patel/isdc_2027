#!/usr/bin/env python3
"""Unit tests for RPi 5 camera discovery, V4L2 format parsing, chunk framing, and peer TTL."""

import os
import sys
import unittest

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(_REPO, "ros2_ws", "src", "mars_autonomy", "scripts"))
sys.path.insert(0, os.path.join(_REPO, "scripts"))

from rpi_camera_backend import (  # noqa: E402
    CameraDescriptor,
    _sysfs_v4l2_ok,
    parse_v4l2_formats_ext,
    resolve_camera_selection,
    select_best_mode,
)
from rpi5_cam_stream import PeerRegistry, build_isdc_chunks  # noqa: E402


class TestRpiCameraStack(unittest.TestCase):
    def test_sysfs_filter_skips_isp_and_metadata(self):
        self.assertTrue(_sysfs_v4l2_ok("video0", "USB Camera: USB camera", "0"))
        self.assertFalse(_sysfs_v4l2_ok("video1", "USB Camera: USB camera", "1"))
        self.assertFalse(_sysfs_v4l2_ok("video19", "rpi-hevc-dec", "0"))
        self.assertFalse(_sysfs_v4l2_ok("video20", "pispbe-input", "0"))
        self.assertFalse(_sysfs_v4l2_ok("video23", "pispbe-output0", "3"))

    def test_parse_v4l2_formats_prefers_mjpg_and_extracts_max_fps(self):
        sample = """
        ioctl: VIDIOC_ENUM_FMT
            Type: Video Capture
            [0]: 'MJPG' (Motion-JPEG, compressed)
                Size: Discrete 1280x720
                    Interval: Discrete 0.033s (30.000 fps)
                    Interval: Discrete 0.067s (15.000 fps)
                Size: Discrete 640x480
                    Interval: Discrete 0.033s (30.000 fps)
            [1]: 'YUYV' (YUYV 4:2:2)
                Size: Discrete 1280x720
                    Interval: Discrete 0.100s (10.000 fps)
        """
        has_mjpg, modes = parse_v4l2_formats_ext(sample)
        self.assertTrue(has_mjpg)
        self.assertEqual([(m.width, m.height, m.max_fps) for m in modes], [(640, 480, 30.0), (1280, 720, 30.0)])

        w, h, fps = select_best_mode(modes, 1280, 720, 15.0)
        self.assertEqual((w, h, fps), (1280, 720, 15.0))
        w2, h2, fps2 = select_best_mode(modes, 999, 700, 60.0)
        self.assertEqual((w2, h2, fps2), (1280, 720, 30.0))

    def test_peer_ttl_and_isdc_chunking(self):
        reg = PeerRegistry(ttl_s=12.0)
        reg.touch("10.32.108.18", now=100.0)
        reg.touch("10.204.84.18", now=80.0)
        self.assertEqual(reg.active(now=105.0), ["10.32.108.18"])

        chunks = build_isdc_chunks(b"A" * 3000, frame_seq=42, chunk_sz=1280)
        self.assertEqual(len(chunks), 3)
        self.assertTrue(all(c[:4] == b"ISDC" for c in chunks))

    def test_resolve_single_camera_selection(self):
        cams = [CameraDescriptor(kind="uvc", device="/dev/video0", name="HZ Cam")]
        self.assertEqual(resolve_camera_selection("auto", cams, 0).device, "/dev/video0")
        self.assertIsNone(resolve_camera_selection("auto", cams, 1))


if __name__ == "__main__":
    unittest.main()
