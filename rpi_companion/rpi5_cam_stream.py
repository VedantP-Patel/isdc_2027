#!/usr/bin/env python3
"""Zero-dependency RPi 5 Companion Camera + Health Streamer (Native Debian Trixie)."""

import argparse
from datetime import datetime, timedelta, timezone
_IST_TZ = timezone(timedelta(hours=5, minutes=30))
import fcntl
import glob
import io
import json
import os
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

_SCRIPTS_DIR = os.path.dirname(os.path.realpath(__file__))
_REPO_ROOT = os.path.abspath(os.path.join(_SCRIPTS_DIR, ".."))
_MARS_SCRIPTS = os.path.join(_REPO_ROOT, "ros2_ws", "src", "mars_autonomy", "scripts")
for _p in (_SCRIPTS_DIR, _MARS_SCRIPTS):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.append(_p)

from rpi_camera_backend import (  # noqa: E402
    CameraDescriptor,
    discover_cameras,
    open_camera_stream,
    resolve_camera_selection,
)
from isdc_lora_kill import (  # noqa: E402
    RpiKillMonitor,
    _default_evidence_dir,
    _env_opt_int,
    _load_companion_env,
    _release_gpio,
    lgpio,
)
from rpi_activity_logger import summarize_mavlink_packet  # noqa: E402

# Minimal MAVLink v2 CRC_EXTRA subset matching gcs_telemetry_bridge.py
_MAV_CRC_EXTRA: Dict[int, int] = {
    0: 50,     # HEARTBEAT
    251: 170,  # NAMED_VALUE_FLOAT
    253: 83,   # STATUSTEXT
}


class _Ch9PhotoTrigger:
    """Human-error-safe CH9<=1300 photo trigger (150ms hold, re-arms when CH9>=1375)."""

    def __init__(self, low_us: int = 1300, rearm_us: int = 1375, hold_s: float = 0.15) -> None:
        self.low_us = low_us
        self.rearm_us = rearm_us
        self.hold_s = hold_s
        self._hold_since: Optional[float] = None
        self._latched = False

    def poll(self, pwm: int, now: float) -> bool:
        if pwm <= 0 or pwm > 2500:
            self._hold_since = None
            return False
        if self._latched:
            if pwm >= self.rearm_us:
                self._latched = False
                self._hold_since = None
            return False
        if pwm <= self.low_us:
            if self._hold_since is None:
                self._hold_since = now
            elif (now - self._hold_since) >= self.hold_s:
                self._latched = True
                return True
        else:
            self._hold_since = None
        return False


class _RpiAutoVideoRecorder:
    """Automatic fragmented H.264 MP4 recorder (~3-5 MB/min) with pure-Python MJPEG AVI fallback."""

    def __init__(
        self,
        out_dir: Optional[str] = None,
        segment_s: float = 600.0,
        min_free_mb: int = 512,
        fps: float = 15.0,
        activity_logger: Optional[object] = None,
    ) -> None:
        self.out_dir = os.path.join(out_dir or _default_evidence_dir(), "Videos")
        self.segment_s = max(30.0, float(segment_s))
        self.min_free_bytes = max(64, int(min_free_mb)) * 1024 * 1024
        self.fps = max(1.0, float(fps))
        self.activity_logger = activity_logger
        self.enabled = _load_companion_env().get("ISDC_AUTO_REC", "1").strip().lower() not in ("0", "false", "no")
        self._proc: Optional[subprocess.Popen] = None
        self._avi_fp: Optional[io.BufferedWriter] = None
        self._avi_idx: List[Tuple[int, int]] = []
        self._avi_movi_bytes = 0
        self._avi_max_sz = 0
        self._width = 640
        self._height = 480
        self._started_at = 0.0
        self._last_space_check = 0.0
        self._disk_low = False
        self.current_path: Optional[str] = None

    def _has_disk_space(self, now: float) -> bool:
        if (now - self._last_space_check) < 10.0:
            return not self._disk_low
        self._last_space_check = now
        try:
            os.makedirs(self.out_dir, exist_ok=True)
            free_b = shutil.disk_usage(self.out_dir).free
            if free_b < self.min_free_bytes:
                if not self._disk_low:
                    print(f"[ISDC-REC] Low disk (<{self.min_free_bytes // (1024 * 1024)}MB free); pausing auto-rec", flush=True)
                self._disk_low = True
                return False
            self._disk_low = False
            return True
        except OSError:
            return False

    def _open_segment(self, width: int, height: int, fps: float, now: float) -> None:
        os.makedirs(self.out_dir, exist_ok=True)
        self._width = int(width)
        self._height = int(height)
        self.fps = max(1.0, float(fps))
        self._started_at = now
        tag = datetime.now(_IST_TZ).strftime("%Y-%m-%d_%H-%M-%S_IST")
        ff = shutil.which("ffmpeg")
        if ff:
            mp4_path = os.path.join(self.out_dir, f"Video_{tag}.mp4")
            cmd = [
                ff, "-y", "-loglevel", "error",
                "-f", "image2pipe", "-vcodec", "mjpeg", "-framerate", f"{self.fps:.1f}", "-i", "-",
                "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-tune", "zerolatency",
                "-g", "30", "-pix_fmt", "yuv420p",
                "-movflags", "+frag_keyframe+empty_moov+default_base_moof",
                mp4_path,
            ]
            try:
                self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.current_path = mp4_path
                print(f"[ISDC-REC] Auto H.264 MP4 started -> {mp4_path}", flush=True)
                if self.activity_logger is not None:
                    self.activity_logger.log(
                        "CAMERA", "INTERNAL", "AUTO_REC", "VIDEO_SEG_START",
                        f"Started H.264 MP4 recording -> {os.path.basename(mp4_path)}",
                        data={"path": mp4_path, "format": "mp4", "width": self._width, "height": self._height, "fps": self.fps},
                        now=now,
                    )
                return
            except OSError:
                self._proc = None

        # Zero-dependency fallback: standard RIFF MJPEG .avi
        avi_path = os.path.join(self.out_dir, f"Video_{tag}.avi")
        fp = open(avi_path, "wb")
        usec = int(round(1_000_000.0 / self.fps))
        fp.write(b"RIFF\x00\x00\x00\x00AVI LIST\xc0\x00\x00\x00hdrlavih\x38\x00\x00\x00"
                 + struct.pack("<IIIIIIIIIIIIII", usec, 0, 0, 0x10, 0, 0, 1, 0, self._width, self._height, 0, 0, 0, 0)
                 + b"LIST\x74\x00\x00\x00strlstrh\x38\x00\x00\x00vidsMJPG"
                 + struct.pack("<IIIIIIIIIIII", 0, 0, 0, 1000, int(round(self.fps * 1000)), 0, 0, 0, 10000, 0, 0, 0)
                 + b"strf\x28\x00\x00\x00"
                 + struct.pack("<IiiHH4sIiiII", 40, self._width, self._height, 1, 24, b"MJPG", self._width * self._height * 3, 0, 0, 0, 0)
                 + b"LIST\x00\x00\x00\x00movi")
        self._avi_fp = fp
        self._avi_idx = []
        self._avi_movi_bytes = 0
        self._avi_max_sz = 0
        self.current_path = avi_path
        print(f"[ISDC-REC] Auto AVI MJPEG started -> {avi_path}", flush=True)
        if self.activity_logger is not None:
            self.activity_logger.log(
                "CAMERA", "INTERNAL", "AUTO_REC", "VIDEO_SEG_START",
                f"Started AVI MJPEG recording -> {os.path.basename(avi_path)}",
                data={"path": avi_path, "format": "avi", "width": self._width, "height": self._height, "fps": self.fps},
                now=now,
            )

    def write_frame(self, jpeg: bytes, width: int, height: int, fps: float, now: float) -> None:
        if not self.enabled or not jpeg:
            return
        if not self._has_disk_space(now):
            self.close()
            return
        if (self._proc is None and self._avi_fp is None) or (now - self._started_at) >= self.segment_s:
            self.close()
            self._open_segment(width, height, fps, now)
        if self._proc is not None:
            try:
                if self._proc.stdin is not None and self._proc.poll() is None:
                    self._proc.stdin.write(jpeg)
                    return
            except (OSError, BrokenPipeError):
                self.close()
                return
        if self._avi_fp is not None:
            try:
                n = len(jpeg)
                pad = n & 1
                ofs = 4 + self._avi_movi_bytes
                self._avi_fp.write(b"00dc" + struct.pack("<I", n) + jpeg + (b"\x00" if pad else b""))
                self._avi_movi_bytes += 8 + n + pad
                self._avi_max_sz = max(self._avi_max_sz, n)
                self._avi_idx.append((ofs, n))
            except OSError:
                self.close()

    def close(self) -> None:
        closed_path = self.current_path if (self._proc is not None or self._avi_fp is not None) else None
        if self._proc is not None:
            try:
                if self._proc.stdin is not None:
                    self._proc.stdin.close()
                self._proc.wait(timeout=4.0)
            except Exception:
                try:
                    self._proc.terminate()
                except Exception:
                    pass
            self._proc = None
        if self._avi_fp is not None:
            try:
                frames = len(self._avi_idx)
                idx1_sz = frames * 16
                self._avi_fp.write(b"idx1" + struct.pack("<I", idx1_sz))
                for ofs, sz in self._avi_idx:
                    self._avi_fp.write(b"00dc" + struct.pack("<III", 0x10, ofs, sz))
                elapsed = max(0.1, time.monotonic() - self._started_at)
                avg_fps = max(1.0, min(120.0, frames / elapsed))
                usec = int(round(1_000_000.0 / avg_fps))
                movi_sz = 4 + self._avi_movi_bytes
                hdr_sz = self._avi_fp.tell() - idx1_sz - 8 - movi_sz - 4
                riff_sz = hdr_sz + 4 + movi_sz + 8 + idx1_sz - 8
                self._avi_fp.flush()
                self._avi_fp.seek(4)
                self._avi_fp.write(struct.pack("<I", riff_sz))
                self._avi_fp.seek(32)
                self._avi_fp.write(struct.pack("<I", usec))
                self._avi_fp.seek(48)
                self._avi_fp.write(struct.pack("<I", frames))
                movi_list_pos = self._avi_fp.seek(0, os.SEEK_SET)
                _ = movi_list_pos
                # Patch strh rate & length cleanly relative to end of header
                self._avi_fp.seek(124)
                self._avi_fp.write(struct.pack("<I", int(round(avg_fps * 1000.0))))
                self._avi_fp.seek(132)
                self._avi_fp.write(struct.pack("<I", frames))
                self._avi_fp.flush()
            except OSError:
                pass
            try:
                self._avi_fp.close()
            except OSError:
                pass
            self._avi_fp = None
            self._avi_idx.clear()
        if closed_path and self.activity_logger is not None:
            self.activity_logger.log(
                "CAMERA", "INTERNAL", "AUTO_REC", "VIDEO_SEG_STOP",
                f"Closed video segment -> {os.path.basename(closed_path)}",
                data={"path": closed_path},
            )
            self.current_path = None


def _local_ipv4_bcasts() -> List[str]:
    """Return directed IPv4 broadcast addresses for all non-loopback UP links."""
    bcasts: List[str] = []
    try:
        ifaces = sorted(os.listdir("/sys/class/net"))
    except OSError:
        return bcasts
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for ifname in ifaces:
            if ifname == "lo":
                continue
            try:
                ifreq = struct.pack("256s", ifname[:15].encode("ascii", errors="ignore"))
                # SIOCGIFBRDADDR = 0x8919 on Linux
                res = fcntl.ioctl(probe.fileno(), 0x8919, ifreq)
                bcast_ip = socket.inet_ntoa(res[20:24])
                if bcast_ip not in ("0.0.0.0", "127.255.255.255") and bcast_ip not in bcasts:
                    bcasts.append(bcast_ip)
            except OSError:
                continue
    finally:
        probe.close()
    return bcasts


def x25_crc(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def pack_mavlink_v2(msg_id: int, payload: bytes, seq: int, sys_id: int = 1, comp_id: int = 191) -> bytes:
    trimmed = payload.rstrip(b"\x00") or b"\x00"
    hdr = struct.pack("<BBBBBBB", 0xFD, len(trimmed), 0, 0, seq & 0xFF, sys_id, comp_id) + struct.pack("<I", msg_id)[:3]
    crc = x25_crc(hdr[1:] + trimmed + bytes([_MAV_CRC_EXTRA[msg_id]]))
    return hdr + trimmed + struct.pack("<H", crc)


class PeerRegistry:
    """Tracks recently active GCS IP addresses with automatic stale-IP expiry on DHCP changes."""

    def __init__(self, ttl_s: float = 12.0, static_targets: Optional[List[str]] = None) -> None:
        self.ttl_s = max(2.0, float(ttl_s))
        self.static_targets = [ip.strip() for ip in (static_targets or []) if ip.strip()]
        self._seen: Dict[str, float] = {}

    def touch(self, ip: str, now: Optional[float] = None) -> bool:
        if not ip or ip.startswith("127.") or ip.startswith("169.254."):
            return False
        t = now if now is not None else time.monotonic()
        is_new = ip not in self._seen
        self._seen[ip] = t
        return is_new

    def active(self, now: Optional[float] = None) -> List[str]:
        t = now if now is not None else time.monotonic()
        expired = [ip for ip, seen in self._seen.items() if (t - seen) > self.ttl_s]
        for ip in expired:
            del self._seen[ip]
        ordered = [ip for ip, _seen in sorted(self._seen.items(), key=lambda kv: kv[1], reverse=True)]
        for sip in self.static_targets:
            if sip not in ordered:
                ordered.append(sip)
        return ordered


def build_isdc_chunks(raw_jpeg: bytes, frame_seq: int, chunk_sz: int = 1280) -> List[bytes]:
    """Slice a compressed JPEG frame into MTU-safe `"ISDC"` datagrams (<4sIHH)."""
    step = max(256, min(1400, int(chunk_sz)))
    total = max(1, (len(raw_jpeg) + step - 1) // step)
    out: List[bytes] = []
    for idx in range(total):
        part = raw_jpeg[idx * step:(idx + 1) * step]
        out.append(struct.pack("<4sIHH", b"ISDC", frame_seq & 0xFFFFFFFF, idx, total) + part)
    return out


def disable_usb_autosuspend_runtime() -> None:
    for path in glob.glob("/sys/bus/usb/devices/*/power/control"):
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write("on")
        except OSError:
            pass


def read_rpi_health() -> Tuple[Optional[float], Optional[int]]:
    temp_c: Optional[float] = None
    thrott: Optional[int] = None
    try:
        with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as tf:
            temp_c = float(tf.read().strip()) / 1000.0
    except OSError:
        pass
    vc = shutil.which("vcgencmd")
    if vc:
        try:
            out = subprocess.check_output([vc, "get_throttled"], stderr=subprocess.DEVNULL, timeout=1.0, text=True)
            if "0x" in out:
                thrott = int(out.split("0x", 1)[1].strip(), 16)
        except (subprocess.SubprocessError, OSError, ValueError):
            pass
    return temp_c, thrott


class StandaloneCamCompanion:
    def __init__(self, args: argparse.Namespace) -> None:
        self.role = args.role.lower()
        self.cam_id = 1 if self.role == "downward" else 0
        self.cam_port = int(args.cam2_port if self.cam_id == 1 else args.cam1_port)
        self.mav_port = int(args.mav_port)
        self.device_req = args.device
        self.width = int(args.width)
        self.height = int(args.height)
        self.fps = max(1.0, min(30.0, float(args.fps)))
        self.quality = max(20, min(95, int(args.quality)))

        static_list = [] if args.gcs_host in ("", "auto") else [h.strip() for h in args.gcs_host.split(",") if h.strip()]
        self.peers = PeerRegistry(ttl_s=12.0, static_targets=static_list)

        self.cam_sock = self._make_udp(self.cam_port)
        self.mav_sock = self._make_udp(self.mav_port)

        self.desc: Optional[CameraDescriptor] = None
        self.stream: Optional[object] = None
        self.last_probe_at = 0.0
        self.last_health_at = 0.0
        self.last_caps_at = 0.0
        self.last_uv_warn_at = 0.0
        self.last_frame_at = 0.0
        self.t0 = time.monotonic()
        self.frame_seq = ((int(time.time() * 100.0) & 0xFFFF) * 100) & 0xFFFFFFFF
        self.mav_seq = 0
        self.running = True
        self.cam_err_msg: Optional[str] = None
        self._cam_pwr_h = None
        self._cam_pwr_pin = _env_opt_int(_load_companion_env(), "CAM_PWR_GPIO")
        self._init_cam_power_gpio()
        self.kill_mon = RpiKillMonitor(rc_log_channel=9)
        self.activity_logger = self.kill_mon.activity_logger
        self.kill_mon.start_background_loop(self.mav_sock, lambda: self.peers.active(), self.mav_port, hz=50.0)
        self.ch9_photo = _Ch9PhotoTrigger()
        self.auto_rec = _RpiAutoVideoRecorder(fps=self.fps, activity_logger=self.activity_logger)
        self._latest_jpeg: Optional[bytes] = None
        self._frames_sent = 0
        self.activity_logger.log(
            "SYSTEM", "INTERNAL", "RPI_COMPANION", "SYSTEM_START",
            f"RPi companion started (role={self.role}, cam_port={self.cam_port}, mav_port={self.mav_port})",
            data={
                "role": self.role,
                "device_req": self.device_req,
                "width": self.width,
                "height": self.height,
                "fps": self.fps,
                "quality": self.quality,
                "cam_port": self.cam_port,
                "mav_port": self.mav_port,
            },
        )
        desktop_dir = os.path.expanduser("~/Desktop")
        ev_dir = _default_evidence_dir()
        if os.path.isdir(desktop_dir):
            link_path = os.path.join(desktop_dir, "ISDC_Evidence")
            if not os.path.exists(link_path):
                try:
                    os.makedirs(ev_dir, exist_ok=True)
                    os.symlink(ev_dir, link_path)
                except OSError:
                    pass
        rf_desc = (
            self.kill_mon.radio.name
            if self.kill_mon.radio is not None
            else (
                self.kill_mon.usb_rx.rf_label
                if getattr(self.kill_mon, "usb_rx", None) and self.kill_mon.usb_rx.claimed_port
                else "none"
            )
        )
        print(
            f"[ISDC-CAM] LoRa RF={rf_desc} "
            f"| Kill UDP :14555 active | Pixhawk UART auto-scan ready",
            flush=True,
        )

    @staticmethod
    def _make_udp(port: int) -> socket.socket:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except OSError:
            pass
        s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 512 * 1024)
        s.setblocking(False)
        try:
            s.bind(("0.0.0.0", port))
        except OSError:
            pass
        return s

    def _init_cam_power_gpio(self) -> None:
        if self._cam_pwr_pin is None or lgpio is None:
            return
        env_map = _load_companion_env()
        active_low = env_map.get("CAM_PWR_ACTIVE_LOW", "0").strip() in ("1", "true", "yes")
        for chip_idx in (0, 4):
            try:
                self._cam_pwr_h = lgpio.gpiochip_open(chip_idx)
                lgpio.gpio_claim_output(self._cam_pwr_h, self._cam_pwr_pin, 0 if active_low else 1)
                time.sleep(0.15)
                print(f"[ISDC-CAM] Enabled camera power GPIO{self._cam_pwr_pin} (active_low={active_low})", flush=True)
                return
            except Exception:
                if self._cam_pwr_h is not None:
                    try:
                        lgpio.gpiochip_close(self._cam_pwr_h)
                    except Exception:
                        pass
                    self._cam_pwr_h = None
                self._cam_pwr_pin = None

    def _release_cam_power_gpio(self) -> None:
        if self._cam_pwr_h is not None and self._cam_pwr_pin is not None:
            _release_gpio(self._cam_pwr_h, self._cam_pwr_pin)
            try:
                lgpio.gpiochip_close(self._cam_pwr_h)
            except Exception:
                pass
            self._cam_pwr_h = None

    def _caps_bytes(self) -> Optional[bytes]:
        if self.desc is None:
            return None
        payload = {
            "kind": "cam_caps",
            "cam_id": self.cam_id,
            "name": self.desc.name,
            "active": [self.width, self.height, round(self.fps, 1), self.quality],
            "modes": [m.to_list() for m in self.desc.modes],
        }
        return json.dumps(payload, separators=(",", ":")).encode("utf-8")

    def _send_caps(self, targets: Optional[List[str]] = None) -> None:
        raw = self._caps_bytes()
        if not raw:
            return
        for host in (targets if targets is not None else self.peers.active()):
            try:
                self.cam_sock.sendto(raw, (host, self.cam_port))
            except OSError:
                pass

    def _send_mav(self, msg_id: int, payload: bytes, comp_id: int = 191) -> None:
        targets = self.peers.active()
        if not targets:
            return
        pkt = pack_mavlink_v2(msg_id, payload, self.mav_seq, sys_id=1, comp_id=comp_id)
        self.mav_seq = (self.mav_seq + 1) & 0xFF
        for host in targets:
            try:
                self.mav_sock.sendto(pkt, (host, self.mav_port))
            except OSError:
                pass

    def _close_camera(self) -> None:
        if self.stream is not None:
            dev_name = self.desc.name if self.desc is not None else "unknown"
            dev_path = self.desc.device if self.desc is not None else "unknown"
            try:
                self.stream.close()
            except Exception:
                pass
            self.stream = None
            self.activity_logger.set_feature_connected("camera", False)
            self.activity_logger.log(
                "CAMERA", "INTERNAL", "CAMERA", "CAM_CLOSED",
                f"Closed camera {dev_name} ({dev_path})",
                data={"name": dev_name, "device": dev_path},
            )

    def _open_or_reprobe(self, force: bool = False) -> None:
        if self.stream is not None:
            return
        now = time.monotonic()
        if not force and (now - self.last_probe_at) < 3.0:
            return
        self.last_probe_at = now
        disable_usb_autosuspend_runtime()
        cams = discover_cameras()
        desc = resolve_camera_selection(self.device_req, cams, 0)
        if desc is None:
            self.desc = None
            self.cam_err_msg = "RPi5: No CSI or USB camera detected"
            self.activity_logger.set_feature_connected("camera", False)
            return
        try:
            stream, aw, ah, afps = open_camera_stream(desc, self.width, self.height, self.fps, quality=self.quality)
            self.desc = desc
            self.stream = stream
            self.width, self.height, self.fps = aw, ah, afps
            self.cam_err_msg = None
            print(f"[ISDC-CAM] Streaming {desc.name} ({desc.device}) at {aw}x{ah} @ {afps:.0f}fps -> UDP :{self.cam_port}", flush=True)
            self.activity_logger.set_feature_connected("camera", True, f"{desc.name} ({desc.device})")
            self.activity_logger.log(
                "CAMERA", "INTERNAL", "CAMERA", "CAM_OPENED",
                f"Camera connected: {desc.name} ({desc.device}) {aw}x{ah}@{afps:.0f}fps",
                data={"kind": desc.kind, "name": desc.name, "device": desc.device, "width": aw, "height": ah, "fps": afps, "quality": self.quality, "cam_port": self.cam_port},
                now=now,
            )
            self._send_caps()
        except Exception as exc:
            self.cam_err_msg = f"RPi5 Cam open err: {exc}"[:48]
            print(f"[ISDC-CAM] {self.cam_err_msg}", file=sys.stderr, flush=True)
            self.activity_logger.set_feature_connected("camera", False)

    def _apply_cfg(self, cfg: dict) -> None:
        req_id = int(cfg.get("cam_id", self.cam_id))
        if req_id != self.cam_id:
            return
        new_w = int(cfg.get("width", self.width))
        new_h = int(cfg.get("height", self.height))
        new_fps = max(1.0, min(30.0, float(cfg.get("fps", self.fps))))
        if "quality" in cfg:
            self.quality = max(20, min(95, int(cfg["quality"])))
        need_reopen = (new_w, new_h, round(new_fps, 1)) != (self.width, self.height, round(self.fps, 1))
        self.width, self.height, self.fps = new_w, new_h, new_fps
        self.activity_logger.log(
            "COMMAND", "RX", "GCS_PEER", "CMD_CAM_CFG",
            f"Applied SET_CAM_CFG {new_w}x{new_h}@{new_fps:.1f}fps q={self.quality}",
            command="SET_CAM_CFG",
            data={"cfg": cfg, "camera_connected": self.stream is not None, "reopened": need_reopen},
        )
        if need_reopen:
            self._close_camera()
            self._open_or_reprobe(force=True)
        self._send_caps()

    def _poll_rx(self) -> None:
        for sock in (self.cam_sock, self.mav_sock):
            while True:
                try:
                    data, addr = sock.recvfrom(2048)
                except (BlockingIOError, OSError):
                    break
                is_new = self.peers.touch(addr[0])
                if is_new:
                    print(f"[ISDC-CAM] Active GCS peer -> {addr[0]}", flush=True)
                    self.activity_logger.set_feature_connected("gcs_peer", True, addr[0])
                    self.activity_logger.log(
                        "GCS", "RX", "GCS_PEER", "GCS_PEER_CONNECTED",
                        f"Active GCS peer discovered: {addr[0]}",
                        data={"ip": addr[0], "port": addr[1]},
                    )
                if data.startswith(b"ISDC_HELLO"):
                    self.activity_logger.log(
                        "GCS", "RX", "GCS_PEER", "GCS_HELLO_RX",
                        f"ISDC_HELLO received from {addr[0]}:{addr[1]}",
                        data={"ip": addr[0], "port": addr[1]},
                    )
                    self._send_caps([addr[0]])
                    if sock is self.mav_sock:
                        self._send_mav(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3), comp_id=191)
                elif len(data) >= 8 and data[0] in (0xFD, 0xFE):
                    if self.kill_mon.fc_uart.fd is not None:
                        mav_info = summarize_mavlink_packet(data)
                        self.kill_mon.fc_uart.write_bytes(data)
                        cmd_lbl = mav_info.get("cmd_name") or mav_info.get("msg_name") or "MAVLINK"
                        if mav_info.get("msg_id") != 0:
                            self.activity_logger.log(
                                "COMMAND", "TX", "GCS_TO_FC", "CMD_GCS_MAV_RELAY",
                                f"Relayed GCS {cmd_lbl} to Pixhawk UART",
                                command=str(cmd_lbl),
                                data={"from_ip": addr[0], "mavlink": mav_info},
                            )
                elif data.startswith(b"{"):
                    try:
                        cmd = json.loads(data.decode("utf-8", errors="ignore"))
                        if cmd.get("cmd") == "SET_CAM_CFG":
                            self._apply_cfg(cmd)
                    except ValueError:
                        pass

    def _tick_health(self) -> None:
        now = time.monotonic()
        if (now - self.last_caps_at) >= 2.0:
            self.last_caps_at = now
            active_peers = self.peers.active(now)
            if active_peers:
                self._send_caps(active_peers)
            else:
                if self.activity_logger.is_feature_connected("gcs_peer"):
                    self.activity_logger.set_feature_connected("gcs_peer", False)
                bcasts = _local_ipv4_bcasts()
                if bcasts:
                    self._send_caps(bcasts)
        if (now - self.last_health_at) < 2.0:
            return
        self.last_health_at = now
        t_ms = int((now - self.t0) * 1000.0) & 0xFFFFFFFF
        temp_c, thrott = read_rpi_health()
        # Heartbeat on MAV_COMP_ID_ONBOARD_COMPUTER (191), never colliding with FC
        self._send_mav(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3), comp_id=191)
        if temp_c is not None:
            self._send_mav(251, struct.pack("<If10s", t_ms, temp_c, b"rpi_temp_c"), comp_id=191)
        if thrott is not None:
            self._send_mav(251, struct.pack("<If10s", t_ms, float(thrott), b"rpi_thrott"), comp_id=191)
            if (thrott & 0x1) and (now - self.last_uv_warn_at) >= 10.0:
                self.last_uv_warn_at = now
                msg_b = f"RPi5 UNDERVOLTAGE 0x{thrott:X}"[:50].encode("ascii", errors="ignore")
                self._send_mav(253, struct.pack("<B50s", 3, msg_b.ljust(50, b"\x00")), comp_id=191)
                self.activity_logger.log(
                    "SYSTEM", "INTERNAL", "RPI_HEALTH", "RPI_UNDERVOLTAGE",
                    f"RPi5 undervoltage detected (throttled=0x{thrott:X})",
                    data={"throttled": f"0x{thrott:X}", "temp_c": round(temp_c, 1) if temp_c is not None else None},
                    now=now,
                )
        if self.cam_err_msg and (now - self.last_uv_warn_at) >= 8.0:
            self.last_uv_warn_at = now
            msg_b = self.cam_err_msg[:50].encode("ascii", errors="ignore")
            self._send_mav(253, struct.pack("<B50s", 4, msg_b.ljust(50, b"\x00")), comp_id=191)
        self.activity_logger.log_throttled(
            "rpi_health", 15.0,
            "SYSTEM", "INTERNAL", "RPI_HEALTH", "RPI_HEALTH_TICK",
            f"RPi health: temp={f'{temp_c:.1f}C' if temp_c is not None else 'N/A'} thrott={f'0x{thrott:X}' if thrott is not None else 'N/A'}",
            data={
                "temp_c": round(temp_c, 1) if temp_c is not None else None,
                "throttled": f"0x{thrott:X}" if thrott is not None else None,
                "peers": self.peers.active(now),
            },
            now=now,
        )
        if self.stream is not None:
            self.activity_logger.log_throttled(
                "cam_stats", 15.0,
                "CAMERA", "TX", "CAMERA", "CAM_STREAM_STATS",
                f"Camera streaming {self.width}x{self.height}@{self.fps:.0f}fps (frames_sent={self._frames_sent})",
                require_feature="camera",
                data={
                    "width": self.width,
                    "height": self.height,
                    "fps": self.fps,
                    "frames_sent": self._frames_sent,
                    "peers": self.peers.active(now),
                },
                now=now,
            )

    def run(self) -> None:
        self._open_or_reprobe(force=True)
        fails = 0
        while self.running:
            self._poll_rx()
            _killed, kill_alert = self.kill_mon.poll(self.mav_sock, self.peers.active(), self.mav_port)
            if kill_alert:
                msg_b = kill_alert[:50].encode("ascii", errors="ignore")
                self._send_mav(253, struct.pack("<B50s", 1, msg_b.ljust(50, b"\x00")), comp_id=191)
            self._tick_health()
            self._open_or_reprobe(force=False)
            if self.stream is None:
                time.sleep(0.1)
                continue

            now = time.monotonic()
            min_dt = 1.0 / max(1.0, self.fps)
            try:
                jpeg, _bgr = self.stream.read_frame(want_bgr=False, timeout_s=0.25)
            except Exception:
                jpeg = None
            if jpeg is None:
                fails += 1
                if fails >= 20:
                    print("[ISDC-CAM] Camera stalled; re-probing device...", file=sys.stderr, flush=True)
                    self._close_camera()
                    fails = 0
                continue
            fails = 0
            self._latest_jpeg = jpeg
            if self.ch9_photo.poll(self.kill_mon.fc_uart.rc_channels[8], now):
                photos_dir = os.path.join(_default_evidence_dir(), "Photos")
                os.makedirs(photos_dir, exist_ok=True)
                tag = datetime.now(_IST_TZ).strftime("%Y-%m-%d_%H-%M-%S_%f")[:-3] + "_IST"
                p_path = os.path.join(photos_dir, f"Photo_{tag}.jpg")
                try:
                    with open(p_path, "wb") as pf:
                        pf.write(jpeg)
                    print(f"[ISDC-CAM] CH9 Photo captured -> {p_path}", flush=True)
                    self.activity_logger.log(
                        "CAMERA", "INTERNAL", "CAMERA", "PHOTO_CAPTURED",
                        f"CH9 photo saved -> {os.path.basename(p_path)}",
                        data={"path": p_path, "bytes": len(jpeg), "rc_ch9_pwm": self.kill_mon.fc_uart.rc_channels[8]},
                        now=now,
                    )
                    self.kill_mon.emit_statustext(6, "ISDC CH9 PHOTO SAVED", self.mav_sock, self.peers.active(now), self.mav_port)
                except OSError:
                    pass
            if self.fps < 28.0 and (now - self.last_frame_at) < min_dt * 0.72:
                continue
            self.last_frame_at = now
            self.auto_rec.write_frame(jpeg, self.width, self.height, self.fps, now)

            targets = self.peers.active(now)
            if not targets:
                continue
            self.frame_seq = (self.frame_seq + 1) & 0xFFFFFFFF
            self._frames_sent += 1
            chunks = build_isdc_chunks(jpeg, self.frame_seq, chunk_sz=1280)
            for idx, pkt in enumerate(chunks):
                for host in targets:
                    try:
                        self.cam_sock.sendto(pkt, (host, self.cam_port))
                    except OSError:
                        pass
                if len(chunks) > 20 and (idx % 6) == 5:
                    time.sleep(0.0002)

        self.activity_logger.log("SYSTEM", "INTERNAL", "RPI_COMPANION", "SYSTEM_STOP", "RPi companion shutting down")
        self.auto_rec.close()
        self._close_camera()
        self.kill_mon.stop()
        self._release_cam_power_gpio()


def main() -> None:
    p = argparse.ArgumentParser(description="ISDC RPi 5 Standalone Companion Camera & Health Streamer")
    p.add_argument("--device", default="auto", help="auto, csi:0, or /dev/video0")
    p.add_argument("--role", default="front", choices=["front", "downward"], help="GCS camera slot")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=float, default=15.0)
    p.add_argument("--quality", type=int, default=55)
    p.add_argument("--gcs-host", default="auto")
    p.add_argument("--cam1-port", type=int, default=5600)
    p.add_argument("--cam2-port", type=int, default=5601)
    p.add_argument("--mav-port", type=int, default=14550)
    args = p.parse_args()

    comp = StandaloneCamCompanion(args)

    def _stop(_sig, _frame) -> None:
        comp.running = False

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    comp.run()


if __name__ == "__main__":
    main()
