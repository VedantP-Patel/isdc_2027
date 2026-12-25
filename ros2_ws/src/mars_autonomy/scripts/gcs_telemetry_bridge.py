#!/usr/bin/env python3
"""Unified UDP MAVLink v2 + ISDC Chunked Dual-Cam + Post-Flight Report Exporter Bridge."""

import csv
import fcntl
import glob
import json
import math
import os
import select
import shutil
import socket
import struct
import subprocess
import sys
import termios
import time
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from drone_interfaces.msg import AtmosphereSample, Detections, IsdcMissionStatus, TerrainStatus
from geometry_msgs.msg import Point32, Polygon, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, FluidPressure, Image, NavSatFix, Temperature
from std_msgs.msg import Bool, String, UInt32

def _find_repo_root() -> Optional[str]:
    cur = os.path.dirname(os.path.realpath(__file__))
    for _ in range(7):
        if os.path.isdir(os.path.join(cur, "gcs", "exporter")):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    home_repo = os.path.expanduser("~/isdc_2027")
    if os.path.isdir(os.path.join(home_repo, "gcs", "exporter")):
        return home_repo
    return None


_REPO_ROOT = _find_repo_root()
if _REPO_ROOT:
    sys.path.insert(0, os.path.join(_REPO_ROOT, "gcs", "exporter"))
    sys.path.insert(0, os.path.join(_REPO_ROOT, "scripts"))
try:
    from mission_exporter import export_isdc_presentation_summary  # noqa: E402
except ImportError:
    export_isdc_presentation_summary = None  # type: ignore
try:
    from isdc_lora_kill import RpiKillMonitor  # noqa: E402
except ImportError:
    RpiKillMonitor = None  # type: ignore
    export_isdc_presentation_summary = None

MAV_CRC_EXTRA: Dict[int, int] = {
    0: 50,     # HEARTBEAT
    1: 124,    # SYS_STATUS
    24: 24,    # GPS_RAW_INT
    29: 115,   # SCALED_PRESSURE
    30: 39,    # ATTITUDE
    33: 104,   # GLOBAL_POSITION_INT
    44: 221,   # MISSION_COUNT
    47: 153,   # MISSION_ACK
    51: 196,   # MISSION_REQUEST_INT
    73: 38,    # MISSION_ITEM_INT
    74: 20,    # VFR_HUD
    168: 1,    # WIND
    173: 83,   # RANGEFINDER
    251: 170,  # NAMED_VALUE_FLOAT
    253: 83,   # STATUSTEXT
}


def x25_crc(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def pack_mavlink_v2(msg_id: int, payload: bytes, seq: int, sys_id: int = 1, comp_id: int = 1) -> bytes:
    """Serialize a valid MAVLink v2 datagram matching mavlink-core trailing-zero trimming."""
    trimmed = payload.rstrip(b"\x00")
    if len(trimmed) == 0:
        trimmed = b"\x00"
    hdr = struct.pack(
        "<BBBBBBB",
        0xFD,
        len(trimmed),
        0,
        0,
        seq & 0xFF,
        sys_id,
        comp_id,
    ) + struct.pack("<I", msg_id)[:3]
    crc_extra = MAV_CRC_EXTRA[msg_id]
    crc = x25_crc(hdr[1:] + trimmed + bytes([crc_extra]))
    return hdr + trimmed + struct.pack("<H", crc)


def quat_to_euler(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)
    t2 = max(-1.0, min(1.0, +2.0 * (w * y - z * x)))
    pitch = math.asin(t2)
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    return roll, pitch, yaw


def detect_wsl_windows_host() -> Optional[str]:
    """Detect Windows host IP from /proc/net/route default gateway when running inside WSL2."""
    try:
        with open("/proc/version", "r", encoding="utf-8") as vf:
            if "microsoft" not in vf.read().lower():
                return None
        with open("/proc/net/route", "r", encoding="utf-8") as rf:
            for line in rf.readlines()[1:]:
                cols = line.strip().split()
                if len(cols) >= 3 and cols[1] == "00000000" and cols[2] != "00000000":
                    gw_hex = cols[2]
                    ip_bytes = bytes.fromhex(gw_hex)
                    if len(ip_bytes) == 4:
                        return socket.inet_ntoa(ip_bytes[::-1])
    except OSError:
        return None
    return None


class IsdcGcsBridge(Node):
    def __init__(self) -> None:
        super().__init__("isdc_gcs_bridge")
        self.declare_parameter("gcs_host", "auto")
        self.declare_parameter("gcs_mavlink_port", 14550)
        self.declare_parameter("gcs_cam1_port", 5600)
        self.declare_parameter("gcs_cam2_port", 5601)
        self.declare_parameter("telemetry_hz", 10.0)
        self.declare_parameter("cam_fps", 0.0)
        self.declare_parameter("jpeg_quality", 55)
        self.declare_parameter("home_lat_deg", 12.8231000)
        self.declare_parameter("home_lon_deg", 77.5102000)
        default_ev = os.path.join(_REPO_ROOT, "evidence_out") if _REPO_ROOT else os.path.expanduser("~/isdc_evidence_out")
        self.declare_parameter("evidence_dir", default_ev)
        self.declare_parameter("auto_execute", False)
        self.declare_parameter("lora_rx_port", "auto")
        self.declare_parameter("exclude_serial_port", "")

        raw_host = str(self.get_parameter("gcs_host").value).strip()
        self.auto_discover_gcs = raw_host.lower() in ("auto", "")
        if self.auto_discover_gcs:
            wsl_host = detect_wsl_windows_host()
            self.gcs_targets = ["127.0.0.1"]
            if wsl_host and wsl_host not in self.gcs_targets:
                self.gcs_targets.append(wsl_host)
            self.cam_targets = [wsl_host] if wsl_host else ["127.0.0.1"]
        else:
            hosts = [h.strip() for h in raw_host.split(",") if h.strip()]
            self.gcs_targets = hosts or ["127.0.0.1"]
            self.cam_targets = list(self.gcs_targets)
        self.mav_port = int(self.get_parameter("gcs_mavlink_port").value)
        self.cam1_port = int(self.get_parameter("gcs_cam1_port").value)
        self.cam2_port = int(self.get_parameter("gcs_cam2_port").value)
        self.telemetry_hz = max(1.0, min(30.0, float(self.get_parameter("telemetry_hz").value)))
        self.cam_fps = max(0.0, float(self.get_parameter("cam_fps").value))
        self.jpeg_quality = max(20, min(95, int(self.get_parameter("jpeg_quality").value)))
        self.home_lat = float(self.get_parameter("home_lat_deg").value)
        self.home_lon = float(self.get_parameter("home_lon_deg").value)
        self.evidence_dir = str(self.get_parameter("evidence_dir").value)
        self.auto_execute = bool(self.get_parameter("auto_execute").value)

        self.mav_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.mav_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.mav_sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
        self.mav_sock.setblocking(False)
        try:
            self.mav_sock.bind(("0.0.0.0", self.mav_port))
        except OSError:
            pass
        self.cam_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cam_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.cam_sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
        self.cam_sock.setblocking(False)

        self.cam1_sock = self._bind_cam_sock(self.cam1_port)
        self.cam2_sock = self._bind_cam_sock(self.cam2_port)
        self.cam_hello_sock = self.cam1_sock
        self.peer_ttl_s = 12.0
        self.gcs_peer_last_seen: Dict[str, float] = {}
        self.cached_cam_caps: Dict[int, bytes] = {}
        self.last_caps_tx = 0.0
        self.last_rpi_health_poll = 0.0
        self.last_rpi_undervolt_warn = 0.0
        self.rpi_temp_c: Optional[float] = None
        self.rpi_throttled: Optional[int] = None

        self.t0 = time.monotonic()
        self.mav_seq = 0
        seq_seed = ((int(time.time() * 100.0) & 0xFFFF) * 100) & 0xFFFFFFFF
        self.cam_seqs = {0: seq_seed, 1: seq_seed}
        self.last_cam_tx = {0: 0.0, 1: 0.0}
        self.total_frames = 0
        self.max_alt_ft = 0.0
        self.bookmarks: List[Dict[str, Any]] = []
        self.flight_log: List[Dict[str, Any]] = []
        self.exported_once = False

        # Latest state snapshots
        self.roll_rad = 0.0
        self.pitch_rad = 0.0
        self.yaw_rad = 0.0
        self.speed_mps = 0.0
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_z = 0.0
        self.agl_m = 0.0
        self.lat_deg = self.home_lat
        self.lon_deg = self.home_lon
        self.has_real_gps = False
        self.batt_v = 16.0
        self.batt_a = 4.0
        self.batt_pct = 98
        self.wind_vx = 0.0
        self.wind_vy = 0.0
        self.last_atmo: Optional[AtmosphereSample] = None
        self.last_atmo_science_at = 0.0
        self.fc_baro_temp_c: Optional[float] = None
        self.fc_baro_hpa: Optional[float] = None
        self.rpi_i2c_dev: Optional[Tuple[int, int, int, Dict[str, int]]] = None  # (fd, addr, chip_id, cal)
        self.rpi_i2c_probed = False
        self.rpi_i2c_last_poll = 0.0
        self.declare_parameter("use_rpi_bme280", True)
        self.use_rpi_bme280 = bool(self.get_parameter("use_rpi_bme280").value)
        self.last_status: Optional[IsdcMissionStatus] = None
        self.last_phase = ""
        self.armed = False
        self.cam2_w = 640.0
        self.cam2_h = 480.0
        self.lora_rx_req = str(self.get_parameter("lora_rx_port").value).strip()
        self.exclude_serial_port = str(self.get_parameter("exclude_serial_port").value).strip()
        self.lora_fd: Optional[int] = None
        self.lora_buf = bytearray()
        self.lora_last_scan = 0.0
        self.lora_rx_state: Optional[Tuple[float, float, float, float]] = None  # (rssi, snr, freq, kill_val)
        self.lora_rx_at = 0.0
        self.kill_mon = (
            RpiKillMonitor(exclude_uart_port=self.exclude_serial_port, evidence_dir=self.evidence_dir, rc_log_channel=7)
            if RpiKillMonitor is not None
            else None
        )
        if self.kill_mon is not None:
            self.kill_mon.start_background_loop(self.mav_sock, lambda: list(self.gcs_targets), self.mav_port, hz=50.0)
        self.atmo_csv_fp: Optional[Any] = None
        self.atmo_csv_writer: Optional[Any] = None
        self.last_atmo_csv_at = 0.0

        # Incoming mission handshake state
        self.incoming_mission_count = 0
        self.incoming_waypoints: List[Tuple[float, float, float]] = []

        self.create_subscription(Odometry, "/odom", self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, "/drone/gps_wgs84", self._gps_cb, qos_profile_sensor_data)
        self.create_subscription(TerrainStatus, "/terrain_status", self._terrain_cb, 10)
        self.create_subscription(BatteryState, "/battery", self._batt_cb, qos_profile_sensor_data)
        self.create_subscription(Vector3Stamped, "/sim/wind_vel", self._wind_cb, 10)
        self.create_subscription(AtmosphereSample, "/science/atmosphere", self._atmo_cb, 10)
        self.create_subscription(FluidPressure, "/mavros/imu/static_pressure", self._mavros_press_cb, qos_profile_sensor_data)
        self.create_subscription(Temperature, "/mavros/imu/temperature_baro", self._mavros_temp_cb, qos_profile_sensor_data)
        self.create_subscription(IsdcMissionStatus, "/science/mission_status", self._status_cb, 10)
        self.create_subscription(Detections, "/science/detections", self._dets_cb, 10)
        self.create_subscription(Bool, "/payload/release", self._release_cb, 10)
        self.create_subscription(Bool, "/science/deploy_payload", self._release_cb, 10)
        self.create_subscription(String, "/science/export_report", self._export_cb, 10)
        self.create_subscription(UInt32, "/science/saved_stills_count", self._stills_cnt_cb, 10)

        cam_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=1)
        self.create_subscription(Image, "/camera/front/image_raw", self._front_img_cb, cam_qos)
        self.create_subscription(Image, "/camera/downward/image_raw", self._nadir_img_cb, cam_qos)
        self.create_subscription(String, "/camera/capabilities", self._cam_caps_cb, 10)
        self.cam_ctrl_pub = self.create_publisher(String, "/camera/control", 10)
        self.poly_pub = self.create_publisher(Polygon, "/gcs/uploaded_polygon", 10)

        self.create_timer(1.0 / self.telemetry_hz, self._mav_tx_and_rx_tick)
        self.get_logger().info(
            f"ISDC GCS Bridge streaming MAVLink ({self.telemetry_hz:.0f}Hz) -> {self.gcs_targets}:{self.mav_port}, "
            f"Front :{self.cam1_port}, Nadir :{self.cam2_port}"
        )

    @staticmethod
    def _bind_cam_sock(port: int) -> Optional[socket.socket]:
        if detect_wsl_windows_host() is not None:
            return None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
            s.setblocking(False)
            s.bind(("0.0.0.0", port))
            return s
        except OSError:
            return None

    def _send_mav_comp(self, msg_id: int, payload: bytes, comp_id: int) -> None:
        pkt = pack_mavlink_v2(msg_id, payload, self.mav_seq, sys_id=1, comp_id=comp_id)
        self.mav_seq = (self.mav_seq + 1) & 0xFF
        for host in self.gcs_targets:
            try:
                self.mav_sock.sendto(pkt, (host, self.mav_port))
            except OSError:
                pass

    def _cam_caps_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            cid = int(obj.get("cam_id", 0))
            obj.setdefault("active", [640, 480, 15, self.jpeg_quality])
            if len(obj["active"]) >= 4:
                obj["active"][2] = round(self.cam_fps if self.cam_fps > 0.0 else float(obj["active"][2]), 1)
                obj["active"][3] = int(self.jpeg_quality)
            self.cached_cam_caps[cid] = json.dumps(obj, separators=(",", ":")).encode("utf-8")
        except Exception:
            pass

    def _boot_ms(self) -> int:
        return int((time.monotonic() - self.t0) * 1000.0) & 0xFFFFFFFF

    def _send_mav(self, msg_id: int, payload: bytes) -> None:
        pkt = pack_mavlink_v2(msg_id, payload, self.mav_seq)
        self.mav_seq = (self.mav_seq + 1) & 0xFF
        for host in self.gcs_targets:
            try:
                self.mav_sock.sendto(pkt, (host, self.mav_port))
            except OSError:
                pass

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.odom_x = float(p.x)
        self.odom_y = float(p.y)
        self.odom_z = max(0.0, float(p.z))
        self.roll_rad, self.pitch_rad, self.yaw_rad = quat_to_euler(q.x, q.y, q.z, q.w)
        v = msg.twist.twist.linear
        self.speed_mps = math.hypot(v.x, v.y)
        self.armed = self.odom_z > 0.15 or self.speed_mps > 0.1
        if not self.has_real_gps:
            cos_lat = math.cos(math.radians(self.home_lat))
            self.lat_deg = self.home_lat + math.degrees(self.odom_y / 6378137.0)
            self.lon_deg = self.home_lon + math.degrees(self.odom_x / (6378137.0 * cos_lat))

    def _wind_cb(self, msg: Vector3Stamped) -> None:
        self.wind_vx = float(msg.vector.x)
        self.wind_vy = float(msg.vector.y)

    def _gps_cb(self, msg: NavSatFix) -> None:
        if math.isfinite(msg.latitude) and math.isfinite(msg.longitude) and abs(msg.latitude) > 1.0:
            self.lat_deg = float(msg.latitude)
            self.lon_deg = float(msg.longitude)
            self.has_real_gps = True

    def _terrain_cb(self, msg: TerrainStatus) -> None:
        if math.isfinite(msg.agl_m) and msg.agl_m > 0.05:
            self.agl_m = float(msg.agl_m)
            self.max_alt_ft = max(self.max_alt_ft, self.agl_m * 3.28084)

    def _batt_cb(self, msg: BatteryState) -> None:
        if math.isfinite(msg.voltage) and msg.voltage > 1.0:
            self.batt_v = float(msg.voltage)
        if math.isfinite(msg.current):
            self.batt_a = abs(float(msg.current))
        if math.isfinite(msg.percentage):
            self.batt_pct = max(0, min(100, int(round(msg.percentage * 100.0 if msg.percentage <= 1.0 else msg.percentage))))

    def _atmo_cb(self, msg: AtmosphereSample) -> None:
        self.last_atmo = msg
        self.last_atmo_science_at = time.monotonic()

    def _sync_fc_baro_fallback(self) -> None:
        if self.rpi_i2c_dev is not None or (time.monotonic() - self.last_atmo_science_at) < 5.0:
            return
        if self.fc_baro_hpa is None and self.fc_baro_temp_c is None:
            return
        sample = AtmosphereSample()
        sample.valid = True
        sample.pressure_hpa = float(self.fc_baro_hpa) if self.fc_baro_hpa is not None else 0.0
        sample.temperature_c = float(self.fc_baro_temp_c) if self.fc_baro_temp_c is not None else 0.0
        sample.humidity_pct = 100.0  # Sentinel: FC native baro has no humidity sensor
        sample.source = "MAVROS_FC_BARO"
        self.last_atmo = sample

    @staticmethod
    def _i2c_read_reg(fd: int, reg: int, n: int = 1) -> bytes:
        os.write(fd, bytes([reg]))
        return os.read(fd, n)

    @staticmethod
    def _i2c_write_reg(fd: int, reg: int, val: int) -> None:
        os.write(fd, bytes([reg, val]))

    def _probe_and_poll_rpi_bme280(self) -> None:
        if not self.use_rpi_bme280 or (time.monotonic() - self.last_atmo_science_at) < 5.0:
            return
        now = time.monotonic()
        if not self.rpi_i2c_probed:
            self.rpi_i2c_probed = True
            for bus_path in sorted(glob.glob("/dev/i2c-*")):
                for addr in (0x76, 0x77):
                    fd = None
                    try:
                        fd = os.open(bus_path, os.O_RDWR)
                        fcntl.ioctl(fd, 0x0703, addr)  # I2C_SLAVE
                        cid = self._i2c_read_reg(fd, 0xD0, 1)[0]
                        if cid not in (0x60, 0x58):
                            os.close(fd)
                            continue
                        b1 = self._i2c_read_reg(fd, 0x88, 24)
                        vals = struct.unpack("<HhhHhhhhhhhh", b1)
                        cal: Dict[str, int] = {
                            "T1": vals[0], "T2": vals[1], "T3": vals[2],
                            "P1": vals[3], "P2": vals[4], "P3": vals[5], "P4": vals[6],
                            "P5": vals[7], "P6": vals[8], "P7": vals[9], "P8": vals[10], "P9": vals[11],
                        }
                        if cid == 0x60:
                            cal["H1"] = self._i2c_read_reg(fd, 0xA1, 1)[0]
                            e = self._i2c_read_reg(fd, 0xE1, 7)
                            cal["H2"] = struct.unpack("<h", e[0:2])[0]
                            cal["H3"] = e[2]
                            h4 = (e[3] << 4) | (e[4] & 0x0F)
                            h5 = (e[5] << 4) | ((e[4] >> 4) & 0x0F)
                            cal["H4"] = h4 - 4096 if h4 >= 2048 else h4
                            cal["H5"] = h5 - 4096 if h5 >= 2048 else h5
                            cal["H6"] = struct.unpack("<b", e[6:7])[0]
                            self._i2c_write_reg(fd, 0xF2, 0x01)
                        self._i2c_write_reg(fd, 0xF5, 0xA0)
                        self._i2c_write_reg(fd, 0xF4, 0x27)
                        self.rpi_i2c_dev = (fd, addr, cid, cal)
                        self.get_logger().info(f"RPi I2C detected {'BME280' if cid == 0x60 else 'BMP280'} (0x{cid:02X}) on {bus_path} @ 0x{addr:02X}")
                        return
                    except OSError:
                        if fd is not None:
                            try:
                                os.close(fd)
                            except OSError:
                                pass
        if self.rpi_i2c_dev is None or (now - self.rpi_i2c_last_poll) < 0.5:
            return
        self.rpi_i2c_last_poll = now
        fd, _addr, cid, cal = self.rpi_i2c_dev
        try:
            raw = self._i2c_read_reg(fd, 0xF7, 8 if cid == 0x60 else 6)
            adc_P = (raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4)
            adc_T = (raw[3] << 12) | (raw[4] << 4) | (raw[5] >> 4)
            var1 = (adc_T / 16384.0 - cal["T1"] / 1024.0) * cal["T2"]
            var2 = ((adc_T / 131072.0 - cal["T1"] / 8192.0) ** 2) * cal["T3"]
            t_fine = var1 + var2
            temp_c = t_fine / 5120.0
            pv1 = (t_fine / 2.0) - 64000.0
            pv2 = pv1 * pv1 * cal["P6"] / 32768.0 + pv1 * cal["P5"] * 2.0
            pv2 = (pv2 / 4.0) + (cal["P4"] * 65536.0)
            pv1 = (cal["P3"] * pv1 * pv1 / 524288.0 + cal["P2"] * pv1) / 524288.0
            pv1 = (1.0 + pv1 / 32768.0) * cal["P1"]
            press_hpa = 0.0
            if pv1 != 0.0:
                p = 1048576.0 - adc_P
                p = (p - (pv2 / 4096.0)) * 6250.0 / pv1
                pv1 = cal["P9"] * p * p / 2147483648.0
                pv2 = p * cal["P8"] / 32768.0
                press_hpa = (p + (pv1 + pv2 + cal["P7"]) / 16.0) / 100.0
            hum_pct = 100.0
            if cid == 0x60:
                adc_H = (raw[6] << 8) | raw[7]
                h = t_fine - 76800.0
                h = (adc_H - (cal["H4"] * 64.0 + cal["H5"] / 16384.0 * h)) * (
                    cal["H2"] / 65536.0 * (1.0 + cal["H6"] / 67108864.0 * h * (1.0 + cal["H3"] / 67108864.0 * h))
                )
                h = h * (1.0 - cal["H1"] * h / 524288.0)
                hum_pct = max(0.0, min(99.9, h))
            sample = AtmosphereSample()
            sample.valid = True
            sample.temperature_c = float(temp_c)
            sample.pressure_hpa = float(press_hpa)
            sample.humidity_pct = float(hum_pct)
            sample.source = f"RPI_I2C_{'BME280' if cid == 0x60 else 'BMP280'}"
            self.last_atmo = sample
        except OSError:
            pass

    def _mavros_press_cb(self, msg: FluidPressure) -> None:
        p = float(msg.fluid_pressure)
        # sensor_msgs/FluidPressure is Pascals; accept direct hPa if a custom bridge uses hPa
        hpa = p / 100.0 if p > 2000.0 else p
        if math.isfinite(hpa) and 200.0 <= hpa <= 1200.0:
            self.fc_baro_hpa = hpa
            self._sync_fc_baro_fallback()

    def _mavros_temp_cb(self, msg: Temperature) -> None:
        tc = float(msg.temperature)
        if math.isfinite(tc) and -60.0 <= tc <= 100.0:
            self.fc_baro_temp_c = tc
            self._sync_fc_baro_fallback()

    def _status_cb(self, msg: IsdcMissionStatus) -> None:
        self.last_status = msg
        agl_ft = float(msg.agl_m) * 3.28084
        self.max_alt_ft = max(self.max_alt_ft, agl_ft)
        if msg.phase != self.last_phase:
            txt = f"[ISDC] {msg.phase}: {msg.status_text}"[:50].encode("ascii", errors="ignore")
            self._send_mav(253, struct.pack("<B50s", 6, txt.ljust(50, b"\x00")))
            if msg.phase.startswith("SAMPLE_ZONE_") or msg.phase == "RELEASE_PAYLOAD":
                self._record_bookmark(msg.phase, agl_ft)
        self.last_phase = msg.phase

    def _stills_cnt_cb(self, msg: UInt32) -> None:
        latest = self._latest_still_path()
        if latest and self.bookmarks:
            self.bookmarks[-1]["image_path"] = latest

    def _latest_still_path(self) -> Optional[str]:
        for d in (self.evidence_dir, os.path.join(self.evidence_dir, "stills")):
            if os.path.isdir(d):
                imgs = sorted(f for f in os.listdir(d) if f.endswith(".jpg") or f.endswith(".png"))
                if imgs:
                    return os.path.join(d, imgs[-1])
        return None

    def _release_cb(self, msg: Bool) -> None:
        if msg.data:
            agl_ft = (self.agl_m if self.agl_m > 0.05 else self.odom_z) * 3.28084
            self._record_bookmark("AA_BATTERY_DROP", agl_ft)

    def _record_bookmark(self, label: str, agl_ft: float) -> None:
        latest_still = self._latest_still_path()
        bm: Dict[str, Any] = {
            "label": label,
            "frame_id": self.total_frames,
            "altitude_ft": round(agl_ft, 2),
            "gps_lat": round(self.lat_deg, 7),
            "gps_lon": round(self.lon_deg, 7),
            "image_path": latest_still,
        }
        if self.last_atmo is not None and self.last_atmo.valid:
            if -60.0 <= float(self.last_atmo.temperature_c) <= 100.0:
                bm["esp_temp_c"] = round(float(self.last_atmo.temperature_c), 2)
            if 200.0 <= float(self.last_atmo.pressure_hpa) <= 1200.0:
                bm["esp_pressure_hpa"] = round(float(self.last_atmo.pressure_hpa), 2)
            if 0.0 <= float(self.last_atmo.humidity_pct) <= 100.0:
                bm["esp_humidity_pct"] = round(float(self.last_atmo.humidity_pct), 1)
        self.bookmarks.append(bm)

    def _dets_cb(self, msg: Detections) -> None:
        if not msg.detections:
            return
        boxes = []
        cands = []
        img_w, img_h = self.cam2_w, self.cam2_h
        for d in msg.detections:
            x1 = max(0.0, min(1.0, float(d.x) / img_w))
            y1 = max(0.0, min(1.0, float(d.y) / img_h))
            x2 = max(0.0, min(1.0, float(d.x + d.width) / img_w))
            y2 = max(0.0, min(1.0, float(d.y + d.height) / img_h))
            boxes.append({"label": d.label, "conf": float(d.confidence), "bbox": [x1, y1, x2, y2]})
            cands.append({
                "label": d.label,
                "conf": float(d.confidence),
                "gps_estimate": [round(self.lat_deg, 7), round(self.lon_deg, 7)],
                "operator_status": "AUTO_CONFIRMED",
            })
        payload = json.dumps({
            "silicon": "ISDC_PI4B",
            "seq": self.total_frames,
            "boxes": boxes,
        }).encode("utf-8")
        for host in self.gcs_targets:
            try:
                self.cam_sock.sendto(payload, (host, self.cam2_port))
            except OSError:
                pass
        if len(self.flight_log) < 500:
            self.flight_log.append({
                "frame_id": self.total_frames,
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "altitude_ft": round((self.agl_m or self.odom_z) * 3.28084, 2),
                "candidates": cands,
            })

    def _poll_lora_rx_serial(self) -> None:
        if self.lora_rx_req.lower() in ("none", "off", "false"):
            return
        now = time.monotonic()
        if self.lora_fd is None and (now - self.lora_last_scan) >= 3.0:
            self.lora_last_scan = now
            cands = (
                [self.lora_rx_req]
                if self.lora_rx_req.startswith("/")
                else sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
            )
            for dev in cands:
                if self.exclude_serial_port and os.path.realpath(dev) == os.path.realpath(self.exclude_serial_port):
                    continue
                try:
                    fd = os.open(dev, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
                    attrs = termios.tcgetattr(fd)
                    attrs[0] = attrs[1] = attrs[3] = 0
                    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
                    attrs[4] = attrs[5] = termios.B115200
                    termios.tcsetattr(fd, termios.TCSANOW, attrs)
                    self.lora_fd = fd
                    self.lora_buf.clear()
                    break
                except OSError:
                    pass
        if self.lora_fd is None:
            return
        try:
            r, _, _ = select.select([self.lora_fd], [], [], 0.0)
            if self.lora_fd in r:
                chunk = os.read(self.lora_fd, 512)
                if not chunk:
                    raise OSError("EOF")
                self.lora_buf.extend(chunk)
                if len(self.lora_buf) > 4096:
                    del self.lora_buf[:-1024]
                while b"\n" in self.lora_buf:
                    idx = self.lora_buf.index(b"\n")
                    line = bytes(self.lora_buf[:idx]).decode("utf-8", errors="ignore").strip()
                    del self.lora_buf[:idx + 1]
                    if line.startswith("{") and "kill_switch_state" in line:
                        obj = json.loads(line)
                        st = str(obj.get("kill_switch_state", "UNKNOWN")).upper()
                        k_val = 1.0 if "TRIGGER" in st else (0.5 if "ARMED" in st else 0.0)
                        self.lora_rx_state = (
                            float(obj.get("lora_rssi", -127.0)),
                            float(obj.get("lora_snr", -20.0)),
                            float(obj.get("freq_mhz", 865.2)),
                            k_val,
                        )
                        self.lora_rx_at = now
        except (OSError, ValueError):
            try:
                os.close(self.lora_fd)
            except OSError:
                pass
            self.lora_fd = None

    def _stream_image(self, msg: Image, cam_id: int, port: int) -> None:
        h, w = int(msg.height), int(msg.width)
        if cam_id == 1 and w > 0 and h > 0:
            self.cam2_w, self.cam2_h = float(w), float(h)
        if self.cam_fps > 0.0:
            now_mono = time.monotonic()
            if (now_mono - self.last_cam_tx.get(cam_id, 0.0)) < (1.0 / self.cam_fps):
                return
            self.last_cam_tx[cam_id] = now_mono
        self.total_frames += 1
        if h <= 0 or w <= 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        enc = msg.encoding.lower()
        if enc == "rgb8" and arr.size == h * w * 3:
            bgr = cv2.cvtColor(arr.reshape(h, w, 3), cv2.COLOR_RGB2BGR)
        elif enc == "bgr8" and arr.size == h * w * 3:
            bgr = arr.reshape(h, w, 3)
        else:
            return
        ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if not ok:
            return
        tx_sock = self.cam1_sock if cam_id == 0 else self.cam2_sock
        if tx_sock is None:
            tx_sock = self.cam_sock
        raw = jpg.tobytes()
        seq = self.cam_seqs[cam_id] = (self.cam_seqs[cam_id] + 1) & 0xFFFFFFFF
        chunk_sz = 1280
        total = max(1, (len(raw) + chunk_sz - 1) // chunk_sz)
        for idx in range(total):
            part = raw[idx * chunk_sz:(idx + 1) * chunk_sz]
            pkt = struct.pack("<4sIHH", b"ISDC", seq, idx, total) + part
            for host in self.cam_targets:
                try:
                    tx_sock.sendto(pkt, (host, port))
                except OSError:
                    break
            if total > 20 and (idx % 6) == 5:
                time.sleep(0.0002)

    def _front_img_cb(self, msg: Image) -> None:
        self._stream_image(msg, 0, self.cam1_port)

    def _nadir_img_cb(self, msg: Image) -> None:
        self._stream_image(msg, 1, self.cam2_port)

    def _register_discovered_gcs(self, peer_ip: str) -> None:
        if not self.auto_discover_gcs or peer_ip.startswith("127."):
            return
        now = time.monotonic()
        is_new = peer_ip not in self.gcs_peer_last_seen
        self.gcs_peer_last_seen[peer_ip] = now
        self._sync_active_peers(now)
        if is_new:
            self.get_logger().info(f"Auto-discovered GCS laptop peer -> {peer_ip}")

    def _sync_active_peers(self, now: Optional[float] = None) -> None:
        if not self.auto_discover_gcs:
            return
        t = now if now is not None else time.monotonic()
        stale = [ip for ip, seen in self.gcs_peer_last_seen.items() if (t - seen) > self.peer_ttl_s]
        for ip in stale:
            del self.gcs_peer_last_seen[ip]
        live = [ip for ip, _seen in sorted(self.gcs_peer_last_seen.items(), key=lambda kv: kv[1], reverse=True)]
        if live:
            self.gcs_targets = live
            self.cam_targets = live
        else:
            wsl_host = detect_wsl_windows_host()
            self.gcs_targets = [wsl_host] if wsl_host else ["127.0.0.1"]
            self.cam_targets = list(self.gcs_targets)

    def _handle_cam_ctrl_datagram(self, data: bytes, sender_ip: str, cam_id: int) -> None:
        if data.startswith(b"ISDC_HELLO"):
            self._register_discovered_gcs(sender_ip)
            caps = self.cached_cam_caps.get(cam_id)
            if caps:
                sock = (self.cam1_sock if cam_id == 0 else self.cam2_sock) or self.cam_sock
                port = self.cam1_port if cam_id == 0 else self.cam2_port
                try:
                    sock.sendto(caps, (sender_ip, port))
                except OSError:
                    pass
        elif data.startswith(b"{"):
            try:
                cmd = json.loads(data.decode("utf-8", errors="ignore"))
            except ValueError:
                return
            if cmd.get("cmd") == "SET_CAM_CFG":
                self._register_discovered_gcs(sender_ip)
                if "quality" in cmd:
                    self.jpeg_quality = max(20, min(95, int(cmd["quality"])))
                if "fps" in cmd:
                    self.cam_fps = max(1.0, min(30.0, float(cmd["fps"])))
                fwd = String()
                fwd.data = json.dumps({
                    "cam_id": int(cmd.get("cam_id", cam_id)),
                    "width": int(cmd.get("width", 640)),
                    "height": int(cmd.get("height", 480)),
                    "fps": float(cmd.get("fps", 15.0)),
                })
                self.cam_ctrl_pub.publish(fwd)

    def _poll_gcs_rx(self) -> None:
        for cid, sock in ((0, self.cam1_sock), (1, self.cam2_sock)):
            if sock is None:
                continue
            while True:
                try:
                    data, addr = sock.recvfrom(1024)
                    self._handle_cam_ctrl_datagram(data, addr[0], cid)
                except (BlockingIOError, OSError):
                    break
        while True:
            try:
                data, addr = self.mav_sock.recvfrom(512)
            except BlockingIOError:
                break
            except OSError:
                break
            if data.startswith(b"ISDC_HELLO"):
                self._register_discovered_gcs(addr[0])
                continue
            if len(data) >= 8 and data[0] in (0xFD, 0xFE):
                self._register_discovered_gcs(addr[0])
                if self.kill_mon is not None:
                    self.kill_mon.fc_uart.write_bytes(data)
            if len(data) < 12 or data[0] != 0xFD:
                continue
            plen = data[1]
            msg_id = data[7] | (data[8] << 8) | (data[9] << 16)
            payload = data[10:10 + plen]
            if msg_id == 44 and len(payload) >= 2:  # MISSION_COUNT
                count = struct.unpack("<H", payload[:2])[0]
                self.incoming_mission_count = count
                self.incoming_waypoints = []
                if count > 0:
                    req = struct.pack("<HBB", 0, 255, 190)
                    self.mav_sock.sendto(pack_mavlink_v2(51, req, self.mav_seq), addr)
                    self.mav_seq = (self.mav_seq + 1) & 0xFF
            elif msg_id == 73 and len(payload) >= 28:  # MISSION_ITEM_INT
                p1, p2, p3, p4, x, y, z, seq_i, cmd = struct.unpack("<ffffiifHH", payload[:32])
                self.incoming_waypoints.append((x / 1e7, y / 1e7, z))
                if len(self.incoming_waypoints) < self.incoming_mission_count:
                    nxt = len(self.incoming_waypoints)
                    req = struct.pack("<HBB", nxt, 255, 190)
                    self.mav_sock.sendto(pack_mavlink_v2(51, req, self.mav_seq), addr)
                    self.mav_seq = (self.mav_seq + 1) & 0xFF
                else:
                    ack = struct.pack("<BBB", 255, 190, 0)
                    self.mav_sock.sendto(pack_mavlink_v2(47, ack, self.mav_seq), addr)
                    self.mav_seq = (self.mav_seq + 1) & 0xFF
                    poly_msg = Polygon()
                    cos_lat = math.cos(math.radians(self.home_lat))
                    for lat_w, lon_w, _ in self.incoming_waypoints:
                        pt = Point32()
                        pt.x = float((lon_w - self.home_lon) * 111111.0 * cos_lat)
                        pt.y = float((lat_w - self.home_lat) * 111111.0)
                        pt.z = 0.0
                        poly_msg.points.append(pt)
                    if len(poly_msg.points) >= 3:
                        self.poly_pub.publish(poly_msg)
                    self.get_logger().info(f"Received {len(self.incoming_waypoints)} waypoints from GCS Mission Upload")

    def _poll_and_send_rpi_health(self, t_ms: int) -> None:
        now = time.monotonic()
        if (now - self.last_rpi_health_poll) >= 2.0:
            self.last_rpi_health_poll = now
            try:
                with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as tf:
                    self.rpi_temp_c = float(tf.read().strip()) / 1000.0
            except OSError:
                pass
            vc = shutil.which("vcgencmd")
            if vc:
                try:
                    out = subprocess.check_output([vc, "get_throttled"], stderr=subprocess.DEVNULL, timeout=1.0, text=True)
                    if "0x" in out:
                        self.rpi_throttled = int(out.split("0x", 1)[1].strip(), 16)
                except (subprocess.SubprocessError, OSError, ValueError):
                    pass
            # Companion heartbeat on MAV_COMP_ID_ONBOARD_COMPUTER (191), never colliding with FC comp_id=1
            self._send_mav_comp(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3), comp_id=191)
            if self.rpi_temp_c is not None:
                self._send_mav_comp(251, struct.pack("<If10s", t_ms, self.rpi_temp_c, b"rpi_temp_c"), comp_id=191)
            if self.rpi_throttled is not None:
                self._send_mav_comp(251, struct.pack("<If10s", t_ms, float(self.rpi_throttled), b"rpi_thrott"), comp_id=191)
                if (self.rpi_throttled & 0x1) and (now - self.last_rpi_undervolt_warn) >= 10.0:
                    self.last_rpi_undervolt_warn = now
                    msg_b = f"RPi5 UNDERVOLTAGE 0x{self.rpi_throttled:X}"[:50].encode("ascii", errors="ignore")
                    self._send_mav_comp(253, struct.pack("<B50s", 3, msg_b.ljust(50, b"\x00")), comp_id=191)
        if (now - self.last_caps_tx) >= 2.0 and self.cached_cam_caps:
            self.last_caps_tx = now
            for cid, caps in self.cached_cam_caps.items():
                sock = (self.cam1_sock if cid == 0 else self.cam2_sock) or self.cam_sock
                port = self.cam1_port if cid == 0 else self.cam2_port
                for host in self.cam_targets:
                    try:
                        sock.sendto(caps, (host, port))
                    except OSError:
                        pass

    def _write_atmo_timeseries_2hz(self, agl_m: float) -> None:
        if self.last_atmo is None or not self.last_atmo.valid:
            return
        now = time.monotonic()
        if (now - self.last_atmo_csv_at) < 0.48:
            return
        self.last_atmo_csv_at = now
        if self.atmo_csv_writer is None:
            try:
                os.makedirs(self.evidence_dir, exist_ok=True)
                p = os.path.join(self.evidence_dir, "ISDC_2027_Science_Run_atmo_timeseries.csv")
                self.atmo_csv_fp = open(p, "w", newline="", encoding="utf-8", buffering=1)
                self.atmo_csv_writer = csv.writer(self.atmo_csv_fp)
                self.atmo_csv_writer.writerow([
                    "utc_time", "elapsed_s", "phase", "agl_m", "agl_ft",
                    "gps_lat", "gps_lon", "temp_c", "pressure_hpa", "humidity_pct",
                    "air_density_kg_m3", "dew_point_c", "source",
                ])
            except OSError:
                return
        tc = float(self.last_atmo.temperature_c)
        ph = float(self.last_atmo.pressure_hpa)
        rh = float(self.last_atmo.humidity_pct)
        rho = (ph * 100.0) / (287.05 * max(50.0, tc + 273.15)) if ph > 10.0 else 0.0
        dp = ""
        if 0.5 <= rh <= 99.8:
            g = math.log(rh / 100.0) + (17.625 * tc) / (243.04 + tc)
            dp = f"{(243.04 * g) / (17.625 - g):.2f}"
        phase = self.last_status.phase if self.last_status is not None else (self.last_phase or "IDLE")
        assert self.atmo_csv_writer is not None and self.atmo_csv_fp is not None
        self.atmo_csv_writer.writerow([
            datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z",
            f"{now - self.t0:.2f}",
            phase,
            f"{agl_m:.2f}",
            f"{agl_m * 3.28084:.2f}",
            f"{self.lat_deg:.7f}",
            f"{self.lon_deg:.7f}",
            f"{tc:.2f}" if -60.0 <= tc <= 100.0 else "",
            f"{ph:.2f}" if 200.0 <= ph <= 1200.0 else "",
            f"{rh:.1f}" if 0.0 <= rh <= 100.0 else "",
            f"{rho:.4f}" if rho > 0.0 else "",
            dp,
            str(getattr(self.last_atmo, "source", "")),
        ])
        self.atmo_csv_fp.flush()

    def _mav_tx_and_rx_tick(self) -> None:
        self._sync_active_peers()
        self._poll_gcs_rx()
        self._poll_lora_rx_serial()
        self._probe_and_poll_rpi_bme280()
        extra_atmo = None
        if self.last_atmo is not None and self.last_atmo.valid:
            extra_atmo = (
                float(self.last_atmo.temperature_c),
                float(self.last_atmo.pressure_hpa),
                float(self.last_atmo.humidity_pct),
            )
        if self.kill_mon is not None:
            _killed, kill_alert = self.kill_mon.poll(self.mav_sock, self.gcs_targets, self.mav_port, extra_atmo=extra_atmo)
            if self.kill_mon.radio is not None or self.kill_mon.last_rx_at > 0:
                self.lora_rx_state = self.kill_mon.status_floats()
                self.lora_rx_at = time.monotonic()
            if kill_alert:
                msg_b = kill_alert[:50].encode("ascii", errors="ignore")
                self._send_mav_comp(253, struct.pack("<B50s", 1, msg_b.ljust(50, b"\x00")), comp_id=191)
        t_ms = self._boot_ms()
        self._poll_and_send_rpi_health(t_ms)
        agl = self.agl_m if self.agl_m > 0.05 else self.odom_z
        self._write_atmo_timeseries_2hz(agl)

        # HEARTBEAT (id=0): custom_mode(u32), type(u8=2 QUADROTOR), autopilot(u8=3 ARDUPILOTMEGA), base_mode(u8), status(u8=4), ver(u8=3)
        base_mode = 128 if self.armed else 0
        custom_mode = 4 if self.auto_execute else 0
        self._send_mav(0, struct.pack("<IBBBBB", custom_mode, 2, 3, base_mode, 4, 3))

        # ATTITUDE (id=30)
        self._send_mav(30, struct.pack("<Iffffff", t_ms, self.roll_rad, self.pitch_rad, self.yaw_rad, 0.0, 0.0, 0.0))

        # GLOBAL_POSITION_INT (id=33)
        lat_i = int(round(self.lat_deg * 1e7))
        lon_i = int(round(self.lon_deg * 1e7))
        alt_mm = int(round((900.0 + agl) * 1000.0))
        rel_mm = int(round(agl * 1000.0))
        hdg_cdeg = int(round(math.degrees(self.yaw_rad) % 360.0 * 100.0)) & 0xFFFF
        self._send_mav(33, struct.pack("<IiiiihhhH", t_ms, lat_i, lon_i, alt_mm, rel_mm, 0, 0, 0, hdg_cdeg))

        # GPS_RAW_INT (id=24): sats=12 (sim/real GPS)
        sats = 12 if (self.has_real_gps or self.odom_z >= 0.0) else 0
        self._send_mav(24, struct.pack("<QiiiHHHHBB", t_ms * 1000, lat_i, lon_i, alt_mm, 100, 100, 0, hdg_cdeg, 3, sats))

        # VFR_HUD (id=74)
        self._send_mav(74, struct.pack("<ffffhH", self.speed_mps, self.speed_mps, agl, 0.0, hdg_cdeg // 100, 45))

        # WIND (id=168): ArduPilot direction is meteorological FROM (deg, 0=N/90=E), speed(m/s), speed_z(m/s)
        wind_spd = math.hypot(self.wind_vx, self.wind_vy)
        wind_dir = (270.0 - math.degrees(math.atan2(self.wind_vy, self.wind_vx))) % 360.0 if wind_spd > 0.05 else 0.0
        self._send_mav(168, struct.pack("<fff", wind_dir, wind_spd, 0.0))

        # RANGEFINDER (id=173)
        self._send_mav(173, struct.pack("<ff", agl, 3.3))

        # SYS_STATUS (id=1)
        self._send_mav(
            1,
            struct.pack("<IIIHHhHHHHHHb", 0, 0, 0, 250, int(self.batt_v * 1000), int(self.batt_a * 100), 0, 0, 0, 0, 0, 0, self.batt_pct),
        )

        # BME280 / FC Barometer Atmosphere -> SCALED_PRESSURE (id=29) + NAMED_VALUE_FLOAT (id=251)
        if self.last_atmo is not None and self.last_atmo.valid:
            if 200.0 <= float(self.last_atmo.pressure_hpa) <= 1200.0:
                self._send_mav(
                    29,
                    struct.pack("<Iffh", t_ms, float(self.last_atmo.pressure_hpa), 0.0, int(self.last_atmo.temperature_c * 100.0)),
                )
            atmo_pairs = [
                (b"agl_ft\x00\x00\x00\x00", float(agl * 3.28084)),
            ]
            if -60.0 <= float(self.last_atmo.temperature_c) <= 100.0:
                atmo_pairs.append((b"temp_c\x00\x00\x00\x00", float(self.last_atmo.temperature_c)))
            if 200.0 <= float(self.last_atmo.pressure_hpa) <= 1200.0:
                atmo_pairs.append((b"press_hpa\x00", float(self.last_atmo.pressure_hpa)))
            if 0.0 <= float(self.last_atmo.humidity_pct) <= 100.0:
                atmo_pairs.append((b"hum_pct\x00\x00\x00", float(self.last_atmo.humidity_pct)))
            for key, val in atmo_pairs:
                self._send_mav(251, struct.pack("<If10s", t_ms, val, key))

        # Airborne esp32-kill-rx LoRa telemetry -> NAMED_VALUE_FLOAT (id=251)
        if self.lora_rx_state is not None and (time.monotonic() - self.lora_rx_at) < 5.0:
            lrssi, lsnr, lfreq, lkill = self.lora_rx_state
            for key, val in (
                (b"lora_rssi\x00", lrssi),
                (b"lora_snr\x00\x00", lsnr),
                (b"lora_freq\x00", lfreq),
                (b"lora_kill\x00", lkill),
            ):
                self._send_mav(251, struct.pack("<If10s", t_ms, val, key))

    def _export_cb(self, _msg: String) -> None:
        self.export_evidence()

    def export_evidence(self) -> Optional[Dict[str, str]]:
        if (self.exported_once and not self.bookmarks) or export_isdc_presentation_summary is None:
            return None
        self.exported_once = True
        out = export_isdc_presentation_summary(
            flight_log=self.flight_log,
            bookmarks=self.bookmarks,
            total_frames=self.total_frames,
            max_altitude_ft=self.max_alt_ft,
            output_dir=self.evidence_dir,
            mission_name="ISDC_2027_Science_Run",
        )
        self.get_logger().info(f"Exported 15-min ISDC Science Report -> {out.get('html_path')}")
        return out


def main(args=None) -> None:
    rclpy.init(args=args)
    node = IsdcGcsBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.kill_mon is not None:
            node.kill_mon.stop()
        if node.atmo_csv_fp is not None:
            try:
                node.atmo_csv_fp.close()
            except OSError:
                pass
        if node.bookmarks or node.total_frames > 0:
            node.export_evidence()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
