#!/usr/bin/env python3
"""Unit tests for RPi 5 camera discovery, V4L2 format parsing, chunk framing, and peer TTL."""

import os
import sys
import unittest

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_REPO, "rpi_companion"))

from rpi_camera_backend import (  # noqa: E402
    CameraDescriptor,
    _sysfs_v4l2_ok,
    parse_v4l2_formats_ext,
    resolve_camera_selection,
    select_best_mode,
)
from rpi5_cam_stream import PeerRegistry, _local_ipv4_bcasts, build_isdc_chunks  # noqa: E402
from isdc_lora_kill import (  # noqa: E402
    RpiBmeRcCsvLogger,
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
        self.assertFalse(reg.touch("169.254.44.137", now=100.0))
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

        # Test 0x03 ARM_RESET decode
        p_rearm = struct.pack("<IIBBbbB3s", 123, 8, 0x03, 0x00, 0, 0, 0, b"\x00\x00\x00")
        self.assertEqual(decode_kill_frame(aes128_encrypt_block(p_rearm)), (123, 8, 0x03, 0x00))

    def test_rpi_uart_safe_land_then_disarm_fsm(self):
        import tempfile, time as _t
        tx_log = []
        bridge = RpiPixhawkUartBridge()
        bridge.fd = 999  # mock fd for unit testing without hardware UART
        bridge.fc_armed = True
        bridge.landed_state = 2  # IN_AIR
        bridge.rel_alt_m = 4.5
        bridge.gps_sats = 10
        bridge.write_bytes = lambda b: tx_log.append(b)

        bridge.trigger_safe_land_kill()
        bridge.step_safe_kill()
        self.assertEqual(bridge.kill_stage, "HOVER_WAIT")
        self.assertEqual(len(tx_log), 1)
        # Verify MAV_CMD_DO_SET_MODE (176) param2=5 (LOITER w/ 10 sats)
        p1, p2, _, _, _, _, _, cmd_id, _, _, _ = __import__("struct").unpack("<fffffffHBBB", tx_log[-1][10:43])
        self.assertEqual(cmd_id, 176)
        self.assertEqual((p1, p2), (1.0, 5.0))

        # Still < 2.0s -> stays HOVER_WAIT
        bridge.kill_started_at = _t.monotonic() - 1.1
        bridge.step_safe_kill()
        self.assertEqual(bridge.kill_stage, "HOVER_WAIT")

        # >= 2.0s elapsed -> transitions HOVER_WAIT -> LAND_SENT (mode=9)
        bridge.kill_started_at = _t.monotonic() - 2.1
        bridge.step_safe_kill()
        self.assertEqual(bridge.kill_stage, "LAND_SENT")
        lp1, lp2, _, _, _, _, _, lcmd, _, _, _ = __import__("struct").unpack("<fffffffHBBB", tx_log[-1][10:43])
        self.assertEqual(lcmd, 176)
        self.assertEqual((lp1, lp2), (1.0, 9.0))

        # Touchdown via EXTENDED_SYS_STATE landed_state == 1 after 0.4s -> Disarm (400)
        bridge.land_started_at = _t.monotonic() - 0.5
        bridge.landed_state = 1
        bridge.step_safe_kill()
        self.assertEqual(bridge.kill_stage, "DISARM_SENT")
        bridge.step_safe_kill()
        dp1, dp2, _, _, _, _, _, dcmd, _, _, _ = __import__("struct").unpack("<fffffffHBBB", tx_log[-1][10:43])
        self.assertEqual(dcmd, 400)
        self.assertEqual((dp1, dp2), (0.0, 0.0))

        # Test RPi 2 Hz CH7 BME CSV logger toggle
        with tempfile.TemporaryDirectory() as td:
            logger = RpiBmeRcCsvLogger(out_dir=td, rc_channel=7, hz=2.0)
            bridge.bme_temp_c = 26.5
            bridge.bme_press_hpa = 912.3
            bridge.bme_hum_pct = 48.0
            bridge.rc_channels[6] = 1000
            self.assertIsNone(logger.update(bridge))
            self.assertFalse(logger.logging_active)
            bridge.rc_channels[6] = 1900
            evt = logger.update(bridge)
            self.assertEqual(evt, "RPI_BME_LOG_ON_S1")
            self.assertTrue(logger.logging_active)
            logger.close()
            csv_files = [f for f in os.listdir(os.path.join(td, "Telemetry")) if f.endswith(".csv")]
            self.assertEqual(len(csv_files), 1)
            with open(os.path.join(td, "Telemetry", csv_files[0]), encoding="utf-8") as fh:
                txt = fh.read()
            self.assertIn("26.50,912.30,48.0", txt)

        # Candidate ports never include ttyAMA10
        for p in RpiPixhawkUartBridge.candidate_uart_ports():
            self.assertNotIn("ttyAMA10", p)
        hb_pkt = pack_mav2(0, __import__("struct").pack("<IBBBBB", 0, 2, 3, 0, 4, 3), 1, sys_id=1, comp_id=1)
        self.assertTrue(has_valid_mavlink_packet(hb_pkt))
        self.assertFalse(has_valid_mavlink_packet(bytes.fromhex("e6608000009878000680808678060060869880009866181e9e9efee686800000")))
        bridge.rx_buf.extend(b"\x01\x02" + hb_pkt + hb_pkt[:5])
        sliced = bridge._inspect_mav_frames()
        self.assertEqual(sliced, [hb_pkt])
        self.assertEqual(bytes(bridge.rx_buf), hb_pkt[:5])
        _ = build_cmd_long(176, 1.0, 9.0, 0, 1)

    def test_spotter_link_loss_clears_triggered_and_resyncs(self):
        import socket
        import time as _t
        from isdc_lora_kill import RpiKillMonitor
        mon = RpiKillMonitor.__new__(RpiKillMonitor)
        mon._lock = __import__("threading").Lock()
        mon.radio = None
        mon.last_radio_probe_at = _t.monotonic()
        mon.last_radio_check_at = _t.monotonic()
        mon._radio_probing = False
        mon._resync_candidate = None
        mon.gpio_kill = type("G", (), {"poll_triggered": lambda s: False, "set_relay_killed": lambda s, k: None})()
        mon.fc_uart = RpiPixhawkUartBridge(exclude_port="")
        mon.bme_logger = type("L", (), {"update": lambda *a, **kw: None})()
        mon.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        mon.udp_sock.setblocking(False)
        try:
            mon.last_epoch = 200
            mon.last_nonce = 10
            mon.state = "TRIGGERED"
            mon.rssi_dbm = -45
            mon.snr_db = 9.0
            mon.freq_mhz = 433.2
            now = _t.monotonic()
            mon.last_rx_at = now
            mon.fc_uart.trigger_safe_land_kill()
            self.assertEqual(mon.fc_uart.kill_stage, "HOVER_WAIT")
            # Active link rejects lower/stale epoch
            self.assertFalse(mon._is_fresh(1, 5, now))
            # Simulated link loss (>2.5s): must clear TRIGGERED -> UNKNOWN and reset kill FSM
            mon.last_rx_at = now - 3.0
            gs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                killed, _ = mon.poll(gs, [], 14550)
            finally:
                gs.close()
            self.assertFalse(killed)
            self.assertEqual(mon.state, "UNKNOWN")
            self.assertEqual(mon.fc_uart.kill_stage, "IDLE")
            # Rebooted/new Spotter with lower epoch (1, nonce=1..2) re-syncs cleanly
            t_re = _t.monotonic()
            self.assertFalse(mon._is_fresh(1, 1, t_re))
            self.assertTrue(mon._is_fresh(1, 2, t_re))

            # UDP :14555 cannot spoof a KILL or override ARMED/UNKNOWN state (LoRa RF only)
            mon.udp_sock.bind(("127.0.0.1", 0))
            port = mon.udp_sock.getsockname()[1]
            sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sender.settimeout(1.0)
            try:
                sender.sendto(b'{"kill_switch_state":"KILL_TRIGGERED"}', ("127.0.0.1", port))
                killed_udp, _ = mon.poll(gs, [], 14550)
                self.assertFalse(killed_udp)
                self.assertEqual(mon.state, "UNKNOWN")
                reply = sender.recv(1024).decode("utf-8")
                self.assertIn("LORA_RF_ONLY", reply)
            finally:
                sender.close()
        finally:
            mon.udp_sock.close()

    def test_probe_rpi5_lora_prioritizes_ce0_rst24_and_avoids_no_cs(self):
        from unittest import mock
        import isdc_lora_kill as kl

        opened = []

        class FakeSpi:
            def open(self, bus, dev_cs):
                opened.append((bus, dev_cs))

            def xfer2(self, data):
                if data[0] == 0x42:
                    return [0x00, 0x12]
                if data[0] == 0x01:
                    return [0x00, 0x85]
                return [0x00, 0x00]

            def __setattr__(self, k, v):
                if k == "no_cs":
                    raise OSError(22, "Invalid argument")
                super().__setattr__(k, v)

            def close(self):
                pass

        fake_spidev = type("M", (), {"SpiDev": FakeSpi})()
        fake_lgpio = type("L", (), {
            "SET_PULL_DOWN": 0,
            "SET_PULL_NONE": 0,
            "gpiochip_open": staticmethod(lambda idx: 1),
            "gpiochip_close": staticmethod(lambda h: None),
            "gpio_claim_output": staticmethod(lambda h, p, v: None),
            "gpio_claim_input": staticmethod(lambda h, p, fl=0: None),
            "gpio_write": staticmethod(lambda h, p, v: None),
            "gpio_free": staticmethod(lambda h, p: None),
        })()
        with mock.patch.object(kl, "spidev", fake_spidev), mock.patch.object(kl, "lgpio", fake_lgpio), \
                mock.patch.object(kl, "_load_companion_env", return_value={}), \
                mock.patch("os.path.exists", side_effect=lambda p: p == "/dev/spidev0.0"):
            drv = kl.probe_rpi5_lora()
            self.assertIsNotNone(drv)
            self.assertEqual(drv.rst_pin, 24)
            self.assertEqual(opened[0], (0, 0))
            drv.close()

    def test_bitbang_read_reg42_and_diag_cli_guard(self):
        from unittest import mock
        import isdc_lora_kill as kl

        tx_bits = []
        # Shift out 0x12 (0b00010010) on second byte of first read (0x42) and 0x85 on second read (0x01)
        miso_bytes = [0x00, 0x12, 0x00, 0x85]
        bit_cursor = {"i": 0, "cs": 1}

        def fake_write(h, pin, val):
            if pin == 8:
                bit_cursor["cs"] = val
            elif pin == 10 and bit_cursor["cs"] == 0:
                tx_bits.append(val)

        def fake_read(h, pin):
            if pin != 9:
                return 0
            idx = bit_cursor["i"]
            byte_idx = idx // 8
            bit_idx = 7 - (idx % 8)
            bit_cursor["i"] += 1
            return (miso_bytes[byte_idx] >> bit_idx) & 1

        fake_lgpio = type("L", (), {
            "SET_PULL_NONE": 0,
            "gpio_claim_output": staticmethod(lambda h, p, v: None),
            "gpio_claim_input": staticmethod(lambda h, p, fl=0: None),
            "gpio_write": staticmethod(fake_write),
            "gpio_read": staticmethod(fake_read),
            "gpio_free": staticmethod(lambda h, p: None),
        })()
        with mock.patch.object(kl, "lgpio", fake_lgpio):
            v42, op01 = kl._bitbang_read_reg42(1, sclk=11, mosi=10, miso=9, cs=8, rst=24)
            self.assertEqual(v42, 0x12)
            self.assertEqual(op01, 0x85)
        with mock.patch.object(kl, "_companion_pids_running", return_value=[999]):
            self.assertEqual(kl.diag_rpi5_lora_cli(wiring=True), 2)

    def test_usb_esp_kill_rx_reader_parses_states_and_excludes_port(self):
        import socket
        import time as _t
        import isdc_lora_kill as kl

        self.assertIsNone(kl._UsbEspKillRxReader.parse_rx_json('{"kill_switch_state":"ARMED_OK"}'))
        parsed = kl._UsbEspKillRxReader.parse_rx_json(
            '{"role":"ISDC_LORA_RX","rf_chip":"SX1278","freq_mhz":433.20,"lora_rssi":-54,"lora_snr":8.5,"kill_switch_state":"TRIGGERED"}'
        )
        self.assertEqual(parsed["state"], "TRIGGERED")
        self.assertEqual(parsed["rssi"], -54)
        self.assertAlmostEqual(parsed["freq_mhz"], 433.2, places=1)

        mon = kl.RpiKillMonitor.__new__(kl.RpiKillMonitor)
        mon._lock = __import__("threading").Lock()
        mon._t0 = _t.monotonic()
        mon._spi_disabled = True
        mon.radio = None
        mon.last_radio_probe_at = _t.monotonic()
        mon.last_radio_check_at = _t.monotonic()
        mon._radio_probing = False
        mon._resync_candidate = None
        mon.gpio_kill = type("G", (), {"poll_triggered": lambda s: False, "set_relay_killed": lambda s, k: None})()
        fc = RpiPixhawkUartBridge(exclude_port="")
        uart_written = []
        fc.write_bytes = lambda data: uart_written.append(data)
        mon.fc_uart = fc
        mon.bme_logger = type("L", (), {"update": lambda *a, **kw: None})()
        mon.i2c_bme = type("I", (), {"poll": lambda s, now: None})()
        mon.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        mon.udp_sock.setblocking(False)
        mon.last_epoch = 0
        mon.last_nonce = 0
        mon.state = "UNKNOWN"
        mon.rssi_dbm = -120
        mon.snr_db = -20.0
        mon.freq_mhz = 433.2
        mon.last_rx_at = 0.0
        mon._mav_seq = 0
        mon._last_comp_hb_at = 0.0
        mon._last_telem_push_at = 0.0
        mon._last_pushed_state = "UNKNOWN"
        scripted = [[{"state": "TRIGGERED", "rssi": -50, "snr": 9.0, "freq_mhz": 433.2, "rf_chip": "SX1278"}],
                    [{"state": "UNKNOWN", "rssi": -127, "snr": -20.0, "freq_mhz": 433.2, "rf_chip": "SX1278"}]]
        mon.usb_rx = type("U", (), {
            "claimed_port": "/dev/ttyUSB0",
            "rf_label": "SX1278@433.2(USB:ttyUSB0)",
            "poll_updates": lambda s, now=None: scripted.pop(0) if scripted else [],
        })()
        try:
            gs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                killed, _ = mon.poll(gs, [], 14550)
                self.assertTrue(killed)
                self.assertEqual(mon.fc_uart.kill_stage, "HOVER_WAIT")
                self.assertEqual(mon.fc_uart.exclude_port, "/dev/ttyUSB0")
                self.assertTrue(any(b"lora_kill" in p for p in uart_written))
                self.assertTrue(any(b"ISDC KILL SWITCH ON" in p for p in uart_written))
                killed2, _ = mon.poll(gs, [], 14550)
                self.assertFalse(killed2)
                self.assertEqual(mon.state, "UNKNOWN")
                self.assertEqual(mon.fc_uart.kill_stage, "IDLE")
            finally:
                gs.close()
        finally:
            mon.udp_sock.close()

    def test_ch9_hysteresis_gps24_and_auto_video_fallback(self):
        import struct as _st
        import tempfile as _tf
        from unittest import mock
        import isdc_lora_kill as kl
        import rpi5_cam_stream as cam

        # 1. GPS_RAW_INT (#24) unpacks true lat/lon instead of shifting lon into lat
        bridge = RpiPixhawkUartBridge()
        lat_i = int(round(21.16139 * 1e7))
        lon_i = int(round(72.78568 * 1e7))
        gp24_pay = _st.pack("<QiiiHHHHBB", 123456, lat_i, lon_i, 15000, 120, 180, 10, 90, 3, 12)
        pkt24 = kl.pack_mav2(24, gp24_pay, 1, sys_id=1, comp_id=1)
        bridge.rx_buf.extend(pkt24)
        bridge._inspect_mav_frames()
        self.assertAlmostEqual(bridge.lat_deg, 21.16139, places=5)
        self.assertAlmostEqual(bridge.lon_deg, 72.78568, places=5)
        self.assertEqual(bridge.gps_sats, 12)

        # 2. RC_CHANNELS (#65) propagates CH9 (>=1700 BME CSV with hysteresis, <=1300 photo snap)
        chans = [1500] * 18
        chans[8] = 1820
        rc65_pay = _st.pack("<I18HB", 0, *chans, 95)
        bridge.rx_buf.extend(kl.pack_mav2(65, rc65_pay, 2, sys_id=1, comp_id=1))
        bridge._inspect_mav_frames()
        self.assertEqual(bridge.rc_channels[8], 1820)

        with _tf.TemporaryDirectory() as td:
            logger = kl.RpiBmeRcCsvLogger(out_dir=td, rc_channel=9, hz=2.0)
            # 1600 bump around 1500 rest stays off
            bridge.rc_channels[8] = 1600
            self.assertIsNone(logger.update(bridge, now=1.0))
            self.assertFalse(logger.logging_active)
            # >=1700 sustained >=200ms starts logging without needing max 2000
            bridge.rc_channels[8] = 1820
            self.assertIsNone(logger.update(bridge, now=2.0))
            evt = logger.update(bridge, kill_state="ARMED_OK", lora_rssi_dbm=-88, now=2.25)
            self.assertEqual(evt, "RPI_BME_LOG_ON_S1")
            self.assertTrue(logger.logging_active)
            # Check clean 24h IST time, 0.5s-aligned elapsed timing, readable key columns first, & summary file
            with open(logger.csv_path, "r", encoding="utf-8") as cf:
                csv_body = cf.read()
            self.assertIn("ist_time,elapsed_s,flight_mode,armed,agl_m,agl_ft,temp_c,pressure_hpa,humidity_pct", csv_body)
            self.assertIn(",0.0,STABILIZE,DISARMED,", csv_body)
            self.assertIn(",1,1820", csv_body)
            # Hysteresis holds through 1650 and pauses after 1.5s debounce below 1625
            bridge.rc_channels[8] = 1650
            logger.update(bridge, now=2.8)
            self.assertTrue(logger.logging_active)
            bridge.rc_channels[8] = 1500
            self.assertIsNone(logger.update(bridge, now=3.0))
            self.assertTrue(logger.logging_active)
            self.assertEqual(logger.update(bridge, now=4.55), "RPI_BME_LOG_OFF_S1")
            self.assertFalse(logger.logging_active)
            self.assertTrue(os.path.exists(logger.summary_path))
            logger.close()

            # CH9<=1300 photo trigger: 150ms hold fires once until re-armed >=1375
            trig = cam._Ch9PhotoTrigger()
            self.assertFalse(trig.poll(1500, 1.0))
            self.assertFalse(trig.poll(1200, 1.10))
            self.assertTrue(trig.poll(1200, 1.30))
            self.assertFalse(trig.poll(1200, 1.50))
            self.assertFalse(trig.poll(1450, 1.60))
            self.assertFalse(trig.poll(1200, 1.70))
            self.assertTrue(trig.poll(1200, 1.90))

            # Auto video recorder creates valid RIFF MJPEG .avi fallback when ffmpeg is absent
            with mock.patch("shutil.which", return_value=None):
                rec = cam._RpiAutoVideoRecorder(out_dir=td, fps=15.0)
                rec.write_frame(b"\xff\xd8\xff\xe0TESTJPEG\xff\xd9", 640, 480, 15.0, 10.0)
                rec.close()
                self.assertIsNotNone(rec.current_path)
                self.assertIn("Videos", rec.current_path)
                self.assertIn("_IST.avi", rec.current_path)
                with open(rec.current_path, "rb") as rf:
                    raw_avi = rf.read()
                self.assertTrue(raw_avi.startswith(b"RIFF"))
                self.assertIn(b"MJPG", raw_avi)
                self.assertIn(b"idx1", raw_avi)

    def test_rpi_i2c_bme_fallback_reads_bme280_and_aht20(self):
        import struct as _st
        from unittest import mock
        import isdc_lora_kill as kl

        # Fake BME280 (0x60) at 0x76
        cal_88 = _st.pack("<HhhHhhhhhhhh", 27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000)
        e_bytes = _st.pack("<hBbbbb", 350, 0, 20, 0, 30, 30)
        raw_f7 = bytes([0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00, 0x67, 0x20])
        state = {"reg": None, "addr": None}

        def fake_open(p, flags):
            return 99

        def fake_ioctl(fd, req, addr):
            state["addr"] = addr

        def fake_write(fd, data):
            if len(data) == 1:
                state["reg"] = data[0]

        def fake_read(fd, n):
            if state["addr"] != 0x76:
                raise OSError(121, "Remote I/O")
            r = state["reg"]
            if r == 0xD0:
                return bytes([0x60])
            if r == 0x88:
                return cal_88
            if r == 0xA1:
                return bytes([75])
            if r == 0xE1:
                return e_bytes
            if r == 0xF7:
                return raw_f7
            return bytes(n)

        with mock.patch("os.path.exists", return_value=True), \
                mock.patch("os.open", side_effect=fake_open), \
                mock.patch("os.close"), \
                mock.patch("fcntl.ioctl", side_effect=fake_ioctl), \
                mock.patch("os.write", side_effect=fake_write), \
                mock.patch("os.read", side_effect=fake_read):
            fb = kl._RpiI2cBmeFallback(bus=1)
            res = fb.poll(100.0)
            self.assertIsNotNone(res)
            cid, tc, phpa, hpct = res
            self.assertEqual(cid, 0x60)
            self.assertTrue(15.0 < tc < 40.0)
            self.assertTrue(800.0 < phpa < 1100.0)
            self.assertTrue(0.0 <= hpct <= 99.9)

    def test_local_ipv4_bcasts_returns_valid_non_loopback_ips(self):
        import socket
        bcasts = _local_ipv4_bcasts()
        self.assertIsInstance(bcasts, list)
        for ip in bcasts:
            socket.inet_aton(ip)
            self.assertNotEqual(ip, "0.0.0.0")
            self.assertNotEqual(ip, "127.255.255.255")

    def test_rpi_activity_logger_formats_and_connected_feature_gating(self):
        import csv
        import json
        import tempfile
        from rpi_activity_logger import RpiActivityLogger, summarize_mavlink_packet

        cmd_pkt = build_cmd_long(176, 1.0, 9.0, 3, target_sys=1)
        mav_sum = summarize_mavlink_packet(cmd_pkt)
        self.assertTrue(mav_sum["valid"])
        self.assertEqual(mav_sum["cmd_id"], 176)
        self.assertEqual(mav_sum["cmd_name"], "MAV_CMD_DO_SET_MODE")
        self.assertEqual(mav_sum["param2"], 9.0)

        with tempfile.TemporaryDirectory() as td:
            act = RpiActivityLogger(out_dir=td, html_refresh_s=0.1)
            # Disconnected camera must NOT log when gated
            self.assertFalse(act.log_if_connected("camera", "CAMERA", "INTERNAL", "CAMERA", "CAM_OPENED", "should skip"))
            self.assertFalse(act.log_throttled("cam_stats", 1.0, "CAMERA", "TX", "CAMERA", "CAM_STREAM_STATS", "should skip", require_feature="camera"))
            self.assertIsNone(act.jsonl_path)

            # Connected feature logs normally; payload escapes </script> cleanly in HTML
            act.set_feature_connected("lora_spi0", True, "SX1278@433.2")
            act.log(
                "LORA", "RX", "LORA_SPI0", "LORA_RX_FRAME",
                "Received KILL_TRIGGER",
                lora_rf_chip="SX1278@433.2",
                lora_freq_mhz=433.2,
                lora_rssi_dbm=-52,
                lora_snr_db=9.5,
                kill_state="TRIGGERED",
                command="KILL_TRIGGER",
                data={"raw": "</script><test>"},
            )
            act.close()

            self.assertTrue(os.path.exists(act.jsonl_path))
            self.assertTrue(os.path.exists(act.csv_path))
            self.assertTrue(os.path.exists(act.html_path))

            with open(act.jsonl_path, "r", encoding="utf-8") as jf:
                lines = [json.loads(x) for x in jf.read().splitlines() if x.strip()]
            self.assertEqual(len(lines), 1)
            self.assertEqual(lines[0]["event"], "LORA_RX_FRAME")
            self.assertEqual(lines[0]["lora_rssi_dbm"], -52)

            with open(act.csv_path, "r", encoding="utf-8") as cf:
                rows = list(csv.DictReader(cf))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["event"], "LORA_RX_FRAME")
            self.assertEqual(rows[0]["kill_state"], "TRIGGERED")
            self.assertEqual(rows[0]["command"], "KILL_TRIGGER")

            with open(act.html_path, "r", encoding="utf-8") as hf:
                html_txt = hf.read()
            self.assertIn("ISDC 2027 RPi 5 Activity", html_txt)
            self.assertIn("LORA_RX_FRAME", html_txt)
            self.assertNotIn("</script><test>", html_txt)

    def test_lora_and_command_logging_skips_disconnected_usb_cam(self):
        import json
        import socket
        import struct as _st
        import tempfile
        import types
        from unittest import mock
        import isdc_lora_kill as kl
        import rpi5_cam_stream as cam
        from rpi_activity_logger import RpiActivityLogger

        with tempfile.TemporaryDirectory() as td:
            act = RpiActivityLogger(out_dir=td, html_refresh_s=60.0)
            tx_frames = []
            fake_pkt = aes128_encrypt_block(_st.pack("<IIBBbbB3s", 9, 1, 0x02, 0x00, 0, 0, 0, b"\x00\x00\x00"))

            class FakeRadio:
                name = "SX1278@433.2(CE0/RST=GPIO24)"
                freq_mhz = 433.2
                _calls = 0

                def poll_rx(self):
                    self._calls += 1
                    if self._calls == 1:
                        return (fake_pkt, -48, 8.75)
                    return None

                def send_tx(self, data):
                    tx_frames.append(data)

                def ensure_rx_healthy(self):
                    return True

                def close(self):
                    pass

            with mock.patch.object(kl, "probe_rpi5_lora", return_value=FakeRadio()):
                mon = kl.RpiKillMonitor(evidence_dir=td, activity_logger=act)
            mon.fc_uart.fd = 999
            mon.fc_uart.port_label = "/dev/ttyAMA0"
            mon.fc_uart.write_bytes = lambda _b: None
            mon.i2c_bme = type("I", (), {"addr": None, "poll": lambda s, now: None})()

            gs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                killed, _ = mon.poll(gs, [], 14550)
                self.assertTrue(killed)
                self.assertEqual(len(tx_frames), 1)
                mon.fc_uart.kill_started_at -= 2.5
                mon.fc_uart.step_safe_kill()
            finally:
                gs.close()
                mon.stop()

            with open(act.jsonl_path, "r", encoding="utf-8") as jf:
                evs = [json.loads(x) for x in jf.read().splitlines() if x.strip()]
            ev_names = [e["event"] for e in evs]
            self.assertIn("LORA_SPI_LOCKED", ev_names)
            self.assertIn("LORA_RX_FRAME", ev_names)
            self.assertIn("LORA_TX_ACK", ev_names)
            self.assertIn("KILL_FSM_STAGE", ev_names)
            self.assertIn("CMD_KILL_FSM_TX", ev_names)
            # Disconnected camera / I2C sensor must never appear in logs
            self.assertFalse(any(e["category"] == "CAMERA" for e in evs))
            self.assertFalse(any(e["source"] == "I2C_ATMO" for e in evs))

            # Also verify USB LoRa RX, UDP :14555 query/ACK, and GCS->FC MAVLink relay logging
            act3 = RpiActivityLogger(out_dir=td, html_refresh_s=60.0)
            mon3 = kl.RpiKillMonitor.__new__(kl.RpiKillMonitor)
            mon3._lock = __import__("threading").Lock()
            mon3._t0 = 0.0
            mon3._spi_disabled = True
            mon3.radio = None
            mon3.last_radio_probe_at = 0.0
            mon3.last_radio_check_at = 0.0
            mon3._radio_probing = False
            mon3._resync_candidate = None
            mon3.activity_logger = act3
            mon3._last_relay_logged = None
            mon3.gpio_kill = type("G", (), {"in_pin": None, "out_pin": None, "poll_triggered": lambda s: False, "set_relay_killed": lambda s, k: None})()
            mon3.fc_uart = RpiPixhawkUartBridge(exclude_port="")
            mon3.fc_uart.activity_logger = act3
            mon3.fc_uart.fd = 999
            mon3.fc_uart.write_bytes = lambda _b: None
            mon3.bme_logger = type("L", (), {"update": lambda *a, **kw: None})()
            mon3.i2c_bme = type("I", (), {"addr": None, "poll": lambda s, now: None})()
            mon3.last_epoch = 0
            mon3.last_nonce = 0
            mon3.state = "UNKNOWN"
            mon3.rssi_dbm = -120
            mon3.snr_db = -20.0
            mon3.freq_mhz = 433.2
            mon3.last_rx_at = 0.0
            mon3._mav_seq = 0
            mon3._last_comp_hb_at = 0.0
            mon3._last_telem_push_at = 0.0
            mon3._last_pushed_state = "UNKNOWN"
            mon3.usb_rx = type("U", (), {
                "claimed_port": None,
                "rf_label": "SX1278@433.2(USB:ttyUSB0)",
                "freq_mhz": 433.2,
                "poll_updates": lambda s, now=None: (
                    setattr(s, "claimed_port", "/dev/ttyUSB0")
                    or [{"state": "ARMED_OK", "rssi": -55, "snr": 8.0, "freq_mhz": 433.2, "rf_chip": "SX1278", "reg42": "0x12", "raw": {"role": "ISDC_LORA_RX"}, "raw_line": "{\"role\":\"ISDC_LORA_RX\"}"}]
                ),
            })()
            mon3.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            mon3.udp_sock.setblocking(False)
            mon3.udp_sock.bind(("127.0.0.1", 0))
            uport = mon3.udp_sock.getsockname()[1]
            sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            gs3 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sender.sendto(b'{"query":"status"}', ("127.0.0.1", uport))
                mon3.poll(gs3, [], 14550)
            finally:
                sender.close()
                gs3.close()
                mon3.udp_sock.close()
                act3.close()

            with open(act3.jsonl_path, "r", encoding="utf-8") as jf:
                evs3 = [json.loads(x) for x in jf.read().splitlines() if x.strip()]
            ev3_names = [e["event"] for e in evs3]
            self.assertIn("LORA_USB_LOCKED", ev3_names)
            self.assertIn("LORA_USB_RX", ev3_names)
            self.assertIn("UDP_14555_QUERY_RX", ev3_names)
            self.assertIn("UDP_14555_ACK_TX", ev3_names)

            # Also verify StandaloneCamCompanion._open_or_reprobe() emits zero camera logs when no USB/CSI cam exists
            act2 = RpiActivityLogger(out_dir=td, html_refresh_s=60.0)
            comp = cam.StandaloneCamCompanion.__new__(cam.StandaloneCamCompanion)
            comp.device_req = "auto"
            comp.stream = None
            comp.desc = None
            comp.last_probe_at = 0.0
            comp.cam_err_msg = None
            comp.activity_logger = act2
            with mock.patch.object(cam, "discover_cameras", return_value=[]), \
                    mock.patch.object(cam, "disable_usb_autosuspend_runtime"):
                comp._open_or_reprobe(force=True)
            self.assertFalse(act2.is_feature_connected("camera"))
            self.assertIsNone(act2.jsonl_path)
            act2.close()


if __name__ == "__main__":
    unittest.main()
