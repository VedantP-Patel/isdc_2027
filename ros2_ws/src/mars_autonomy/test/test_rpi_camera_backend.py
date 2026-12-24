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
from rpi5_cam_stream import PeerRegistry, _local_ipv4_bcasts, build_isdc_chunks  # noqa: E402
from isdc_lora_kill import (  # noqa: E402
    RpiPixhawkUartBridge,
    aes128_decrypt_block,
    aes128_encrypt_block,
    build_cmd_long,
    decode_kill_frame,
    encode_kill_ack,
    has_valid_mavlink_packet,
    pack_mav2,
)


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

    def test_aes128_kill_frame_and_ack_roundtrip(self):
        import struct
        plain = struct.pack("<IIBBbbB3s", 123, 7, 0x02, 0x00, 0, 0, 0, b"\x00\x00\x00")
        cipher = aes128_encrypt_block(plain)
        self.assertEqual(len(cipher), 16)
        self.assertEqual(aes128_decrypt_block(cipher), plain)
        self.assertEqual(decode_kill_frame(cipher), (123, 7, 0x02, 0x00))

        ack_cipher = encode_kill_ack(123, 7, 0x02, -58, 9.25, 0)
        ack_plain = aes128_decrypt_block(ack_cipher)
        ep, nn, cm, flag, rssi, snr4, rel, _ = struct.unpack("<IIBBbbB3s", ack_plain)
        self.assertEqual((ep, nn, cm, flag, rssi, snr4, rel), (123, 7, 0x02, 0xAA, -58, 37, 0))
        self.assertIsNone(decode_kill_frame(ack_cipher))

    def test_rpi_uart_safe_land_then_disarm_fsm(self):
        tx_log = []
        bridge = RpiPixhawkUartBridge()
        bridge.fd = 999  # mock fd for unit testing without hardware UART
        bridge.fc_armed = True
        bridge.landed_state = 2  # IN_AIR
        bridge.rel_alt_m = 4.5
        bridge.write_bytes = lambda b: tx_log.append(b)

        bridge.trigger_safe_land_kill()
        bridge.step_safe_kill()
        self.assertEqual(bridge.kill_stage, "LAND_SENT")
        self.assertEqual(len(tx_log), 1)
        # Verify MAV_CMD_DO_SET_MODE (176) param2=9 (LAND)
        p1, p2, _, _, _, _, _, cmd_id, _, _, _ = __import__("struct").unpack("<fffffffHBBB", tx_log[-1][10:43])
        self.assertEqual(cmd_id, 176)
        self.assertEqual((p1, p2), (1.0, 9.0))

        # Touchdown via EXTENDED_SYS_STATE landed_state == 1 -> Disarm (400)
        bridge.landed_state = 1
        bridge.step_safe_kill()
        self.assertEqual(bridge.kill_stage, "DISARM_SENT")
        bridge.step_safe_kill()
        self.assertEqual(len(tx_log), 2)
        dp1, dp2, _, _, _, _, _, dcmd, _, _, _ = __import__("struct").unpack("<fffffffHBBB", tx_log[-1][10:43])
        self.assertEqual(dcmd, 400)
        self.assertEqual((dp1, dp2), (0.0, 0.0))

        # Candidate ports never include ttyAMA10
        for p in RpiPixhawkUartBridge.candidate_uart_ports():
            self.assertNotIn("ttyAMA10", p)
        hb_pkt = pack_mav2(0, __import__("struct").pack("<IBBBBB", 0, 2, 3, 0, 4, 3), 1, sys_id=1, comp_id=1)
        self.assertTrue(has_valid_mavlink_packet(hb_pkt))
        self.assertFalse(has_valid_mavlink_packet(bytes.fromhex("e6608000009878000680808678060060869880009866181e9e9efee686800000")))
        _ = build_cmd_long(176, 1.0, 9.0, 0, 1)

    def test_local_ipv4_bcasts_returns_valid_non_loopback_ips(self):
        import socket
        bcasts = _local_ipv4_bcasts()
        self.assertIsInstance(bcasts, list)
        for ip in bcasts:
            socket.inet_aton(ip)
            self.assertNotEqual(ip, "0.0.0.0")
            self.assertNotEqual(ip, "127.255.255.255")


if __name__ == "__main__":
    unittest.main()
