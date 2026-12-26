#!/usr/bin/env python3
"""Zero-dependency RPi 5 Companion Camera + Health Streamer (Native Debian Trixie)."""

import argparse
import fcntl
import glob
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

_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
_MARS_SCRIPTS = os.path.join(_REPO_ROOT, "ros2_ws", "src", "mars_autonomy", "scripts")
if _MARS_SCRIPTS not in sys.path:
    sys.path.insert(0, _MARS_SCRIPTS)

from rpi_camera_backend import (  # noqa: E402
    CameraDescriptor,
    discover_cameras,
    open_camera_stream,
    resolve_camera_selection,
)
from isdc_lora_kill import RpiKillMonitor, _env_opt_int, _load_companion_env, _release_gpio, lgpio  # noqa: E402

# Minimal MAVLink v2 CRC_EXTRA subset matching gcs_telemetry_bridge.py
_MAV_CRC_EXTRA: Dict[int, int] = {
    0: 50,     # HEARTBEAT
    251: 170,  # NAMED_VALUE_FLOAT
    253: 83,   # STATUSTEXT
}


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
        self.kill_mon = RpiKillMonitor(rc_log_channel=7)
        self.kill_mon.start_background_loop(self.mav_sock, lambda: self.peers.active(), self.mav_port, hz=50.0)
        print(
            f"[ISDC-CAM] LoRa RF={'none' if self.kill_mon.radio is None else self.kill_mon.radio.name} "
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
            try:
                self.stream.close()
            except Exception:
                pass
            self.stream = None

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
            return
        try:
            stream, aw, ah, afps = open_camera_stream(desc, self.width, self.height, self.fps, quality=self.quality)
            self.desc = desc
            self.stream = stream
            self.width, self.height, self.fps = aw, ah, afps
            self.cam_err_msg = None
            print(f"[ISDC-CAM] Streaming {desc.name} ({desc.device}) at {aw}x{ah} @ {afps:.0f}fps -> UDP :{self.cam_port}", flush=True)
            self._send_caps()
        except Exception as exc:
            self.cam_err_msg = f"RPi5 Cam open err: {exc}"[:48]
            print(f"[ISDC-CAM] {self.cam_err_msg}", file=sys.stderr, flush=True)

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
                if data.startswith(b"ISDC_HELLO"):
                    self._send_caps([addr[0]])
                    if sock is self.mav_sock:
                        self._send_mav(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3), comp_id=191)
                elif len(data) >= 8 and data[0] in (0xFD, 0xFE):
                    self.kill_mon.fc_uart.write_bytes(data)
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
        if self.cam_err_msg and (now - self.last_uv_warn_at) >= 8.0:
            self.last_uv_warn_at = now
            msg_b = self.cam_err_msg[:50].encode("ascii", errors="ignore")
            self._send_mav(253, struct.pack("<B50s", 4, msg_b.ljust(50, b"\x00")), comp_id=191)
        if self.kill_mon.radio is not None or self.kill_mon.last_rx_at > 0:
            lrssi, lsnr, lfreq, lkill = self.kill_mon.status_floats()
            for kname, kval in (
                (b"lora_rssi\x00", lrssi),
                (b"lora_snr\x00\x00", lsnr),
                (b"lora_freq\x00", lfreq),
                (b"lora_kill\x00", lkill),
            ):
                self._send_mav(251, struct.pack("<If10s", t_ms, kval, kname), comp_id=191)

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
            if self.fps < 28.0 and (now - self.last_frame_at) < min_dt * 0.72:
                continue
            self.last_frame_at = now

            targets = self.peers.active(now)
            if not targets:
                continue
            self.frame_seq = (self.frame_seq + 1) & 0xFFFFFFFF
            chunks = build_isdc_chunks(jpeg, self.frame_seq, chunk_sz=1280)
            for idx, pkt in enumerate(chunks):
                for host in targets:
                    try:
                        self.cam_sock.sendto(pkt, (host, self.cam_port))
                    except OSError:
                        pass
                if len(chunks) > 20 and (idx % 6) == 5:
                    time.sleep(0.0002)

        self.kill_mon.stop()
        self._close_camera()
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
