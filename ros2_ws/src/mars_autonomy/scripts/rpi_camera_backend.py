#!/usr/bin/env python3
"""Unified Raspberry Pi 5 camera discovery and capture (CSI + filtered USB UVC MJPG)."""

from dataclasses import dataclass, field
import fcntl
import glob
import mmap
import os
import re
import select
import shutil
import struct
import subprocess
import threading
import time
from typing import Dict, List, Optional, Tuple

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore
except ImportError:
    cv2 = None  # type: ignore
    np = None  # type: ignore

try:
    from picamera2 import Picamera2  # type: ignore
except ImportError:
    Picamera2 = None  # type: ignore

# Virtual/ISP/codec V4L2 node name substrings on Raspberry Pi 5 that are not capture cameras
_SKIP_V4L2_SUBSTRINGS = (
    "pispbe",
    "rp1-cfe",
    "bcm2835",
    "unicam",
    "rpi-hevc",
    "hevc-dec",
    "codec",
    "isp",
)

# Linux LP64 (x86_64 & aarch64) ioctl numbers from <linux/videodev2.h>
_V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
_V4L2_MEMORY_MMAP = 1
_V4L2_PIX_FMT_MJPEG = 0x47504A4D
_VIDIOC_S_FMT = 0xC0D05605
_VIDIOC_REQBUFS = 0xC0145608
_VIDIOC_QUERYBUF = 0xC0585609
_VIDIOC_QBUF = 0xC058560F
_VIDIOC_DQBUF = 0xC0585611
_VIDIOC_STREAMON = 0x40045612
_VIDIOC_STREAMOFF = 0x40045613
_VIDIOC_S_PARM = 0xC0CC5616
_VIDIOC_S_CTRL = 0xC008561C
_V4L2_CID_EXPOSURE_AUTO_PRIORITY = 0x009A0903


@dataclass
class CameraMode:
    """Discrete supported camera capture mode."""

    width: int
    height: int
    max_fps: float

    def to_list(self) -> List[float]:
        return [int(self.width), int(self.height), round(float(self.max_fps), 1)]


@dataclass
class CameraDescriptor:
    """Metadata and advertised capture modes for a detected camera."""

    kind: str  # "uvc" or "csi"
    device: str  # "/dev/video0" or "csi:0"
    name: str
    has_mjpg: bool = False
    modes: List[CameraMode] = field(default_factory=list)


def _sysfs_v4l2_ok(dev_name: str, card_label: str, idx_text: str) -> bool:
    """Return True if sysfs attributes indicate a real capture camera node."""
    low = card_label.strip().lower()
    if any(tok in low for tok in _SKIP_V4L2_SUBSTRINGS):
        return False
    # UVC cameras expose index=0 for video capture and index=1 for metadata
    if idx_text.strip() not in ("", "0"):
        return False
    return dev_name.startswith("video")


def parse_v4l2_formats_ext(raw_text: str) -> Tuple[bool, List[CameraMode]]:
    """Parse `v4l2-ctl --list-formats-ext` output, preferring native MJPG discrete modes."""
    cur_fmt = ""
    cur_size: Optional[Tuple[int, int]] = None
    per_fmt: Dict[str, Dict[Tuple[int, int], float]] = {}

    for line in raw_text.splitlines():
        m_fmt = re.search(r"\[\d+\]:\s*'([^']+)'", line)
        if m_fmt:
            cur_fmt = m_fmt.group(1).upper()
            cur_size = None
            per_fmt.setdefault(cur_fmt, {})
            continue
        m_sz = re.search(r"Size:\s*Discrete\s*(\d+)x(\d+)", line)
        if m_sz and cur_fmt:
            cur_size = (int(m_sz.group(1)), int(m_sz.group(2)))
            per_fmt[cur_fmt].setdefault(cur_size, 15.0)
            continue
        m_fps = re.search(r"\((\d+(?:\.\d+)?)\s*fps\)", line)
        if m_fps and cur_fmt and cur_size is not None:
            fps = float(m_fps.group(1))
            prev = per_fmt[cur_fmt].get(cur_size, 0.0)
            if fps > prev:
                per_fmt[cur_fmt][cur_size] = fps

    has_mjpg = bool(per_fmt.get("MJPG"))
    chosen = per_fmt.get("MJPG") or per_fmt.get("YUYV") or {}
    if not chosen and per_fmt:
        first_key = next(iter(per_fmt))
        chosen = per_fmt[first_key]

    modes = [CameraMode(w, h, fps) for (w, h), fps in sorted(chosen.items(), key=lambda kv: (kv[0][0] * kv[0][1], kv[0][0]))]
    return has_mjpg, modes


def select_best_mode(
    modes: List[CameraMode], req_w: int, req_h: int, req_fps: float
) -> Tuple[int, int, float]:
    """Select exact or nearest supported resolution and clamp requested FPS safely."""
    req_w = max(160, int(req_w))
    req_h = max(120, int(req_h))
    req_fps = max(1.0, min(60.0, float(req_fps)))
    if not modes:
        return req_w, req_h, min(30.0, req_fps)
    for m in modes:
        if m.width == req_w and m.height == req_h:
            return m.width, m.height, min(req_fps, max(1.0, m.max_fps))
    best = min(
        modes,
        key=lambda m: abs(m.width - req_w) * 10 + abs(m.height - req_h) * 10 + abs(m.width * m.height - req_w * req_h) * 0.001,
    )
    return best.width, best.height, min(req_fps, max(1.0, best.max_fps))


def _probe_uvc_cameras() -> List[CameraDescriptor]:
    found: List[CameraDescriptor] = []
    entries = sorted(
        glob.glob("/sys/class/video4linux/video*"),
        key=lambda p: int(re.sub(r"\D+", "", os.path.basename(p)) or 9999),
    )
    v4l2_bin = shutil.which("v4l2-ctl")
    for sys_dir in entries:
        base = os.path.basename(sys_dir)
        dev_path = f"/dev/{base}"
        if not os.path.exists(dev_path):
            continue
        try:
            with open(os.path.join(sys_dir, "name"), "r", encoding="utf-8", errors="ignore") as f:
                card_name = f.read().strip()
        except OSError:
            card_name = ""
        try:
            with open(os.path.join(sys_dir, "index"), "r", encoding="utf-8", errors="ignore") as f:
                idx_text = f.read().strip()
        except OSError:
            idx_text = "0"
        if not _sysfs_v4l2_ok(base, card_name, idx_text):
            continue

        has_mjpg = False
        modes: List[CameraMode] = []
        if v4l2_bin:
            try:
                out = subprocess.check_output(
                    [v4l2_bin, "-d", dev_path, "--list-formats-ext"],
                    stderr=subprocess.STDOUT,
                    timeout=2.0,
                    text=True,
                )
                has_mjpg, modes = parse_v4l2_formats_ext(out)
            except (subprocess.SubprocessError, OSError):
                pass
        if not modes and cv2 is not None:
            cap = cv2.VideoCapture(dev_path, cv2.CAP_V4L2)
            ok = cap.isOpened() and cap.read()[0]
            cap.release()
            if not ok:
                continue
            modes = [CameraMode(640, 480, 30.0), CameraMode(1280, 720, 15.0)]
        elif not modes:
            continue
        clean_name = card_name.split(":")[0].strip() or base
        found.append(CameraDescriptor(kind="uvc", device=dev_path, name=clean_name, has_mjpg=has_mjpg, modes=modes))
    return found


def _probe_csi_cameras() -> List[CameraDescriptor]:
    found: List[CameraDescriptor] = []
    default_modes = [
        CameraMode(640, 480, 30.0),
        CameraMode(1280, 720, 30.0),
        CameraMode(1640, 1232, 30.0),
        CameraMode(1920, 1080, 30.0),
    ]
    if Picamera2 is not None:
        try:
            infos = Picamera2.global_camera_info()
            for idx, info in enumerate(infos):
                model = str(info.get("Model") or f"RPi CSI {idx}")
                found.append(CameraDescriptor(kind="csi", device=f"csi:{idx}", name=model, has_mjpg=True, modes=list(default_modes)))
            if found:
                return found
        except Exception:
            pass
    cmd = shutil.which("rpicam-hello") or shutil.which("libcamera-hello")
    if cmd:
        try:
            out = subprocess.check_output([cmd, "--list-cameras"], stderr=subprocess.STDOUT, timeout=2.5, text=True)
            for line in out.splitlines():
                m = re.match(r"^\s*(\d+)\s*:\s*([^(\[]+)", line)
                if m:
                    idx = int(m.group(1))
                    model = m.group(2).strip()
                    found.append(CameraDescriptor(kind="csi", device=f"csi:{idx}", name=model, has_mjpg=True, modes=list(default_modes)))
        except (subprocess.SubprocessError, OSError):
            pass
    return found


def discover_cameras() -> List[CameraDescriptor]:
    """Discover real CSI and filtered USB UVC cameras connected to the host."""
    return _probe_csi_cameras() + _probe_uvc_cameras()


def resolve_camera_selection(
    req_spec: str, discovered: List[CameraDescriptor], auto_index: int
) -> Optional[CameraDescriptor]:
    """Resolve an explicit camera request ('auto', 'csi:0', '/dev/video0', or index) safely."""
    spec = (req_spec or "").strip()
    if not spec or spec.lower() == "none":
        return None
    if spec.lower() == "auto":
        return discovered[auto_index] if 0 <= auto_index < len(discovered) else None
    for cam in discovered:
        if cam.device == spec or os.path.realpath(cam.device) == os.path.realpath(spec):
            return cam
    if spec.startswith("/dev/video") and os.path.exists(spec):
        return CameraDescriptor(
            kind="uvc",
            device=spec,
            name=os.path.basename(spec),
            has_mjpg=True,
            modes=[CameraMode(640, 480, 30.0), CameraMode(1280, 720, 30.0)],
        )
    return None


class V4l2MmapMjpegStream:
    """Zero-copy V4L2 MMAP MJPEG reader yielding exact complete driver JPEG frames."""

    def __init__(self, dev_path: str, width: int, height: int, fps: float) -> None:
        self.dev_path = dev_path
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self._fd = os.open(dev_path, os.O_RDWR | os.O_NONBLOCK)
        self._buffers: List[mmap.mmap] = []
        self._streaming = False
        try:
            self._configure()
        except Exception:
            self.close()
            raise

    def _configure(self) -> None:
        fmt = bytearray(208)
        struct.pack_into("<I", fmt, 0, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
        # v4l2_pix_format starts at byte 8
        struct.pack_into("<IIII", fmt, 8, self.width, self.height, _V4L2_PIX_FMT_MJPEG, 1)
        fcntl.ioctl(self._fd, _VIDIOC_S_FMT, fmt)
        actual_w, actual_h, actual_pf = struct.unpack_from("<III", fmt, 8)
        if actual_pf != _V4L2_PIX_FMT_MJPEG:
            raise RuntimeError(f"{self.dev_path} rejected MJPG pixel format (got 0x{actual_pf:08x})")
        self.width = int(actual_w)
        self.height = int(actual_h)

        # Disable dynamic low-light framerate halving so indoor UVC streams hold requested FPS
        try:
            ctrl = bytearray(struct.pack("<Ii", _V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0))
            fcntl.ioctl(self._fd, _VIDIOC_S_CTRL, ctrl)
        except OSError:
            pass

        # Request target frame interval (best effort; some cameras lock to 30fps MJPG)
        parm = bytearray(204)
        struct.pack_into("<IIII", parm, 0, _V4L2_BUF_TYPE_VIDEO_CAPTURE, 0, 1, max(1, int(round(self.fps))))
        try:
            fcntl.ioctl(self._fd, _VIDIOC_S_PARM, parm)
        except OSError:
            pass

        req = bytearray(20)
        buf_count = 3
        struct.pack_into("<III", req, 0, buf_count, _V4L2_BUF_TYPE_VIDEO_CAPTURE, _V4L2_MEMORY_MMAP)
        fcntl.ioctl(self._fd, _VIDIOC_REQBUFS, req)
        actual_count = struct.unpack_from("<I", req, 0)[0]
        if actual_count < 1:
            raise RuntimeError("V4L2 driver returned 0 mmap buffers")

        for i in range(actual_count):
            buf = bytearray(88)
            struct.pack_into("<II", buf, 0, i, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
            struct.pack_into("<I", buf, 60, _V4L2_MEMORY_MMAP)
            fcntl.ioctl(self._fd, _VIDIOC_QUERYBUF, buf)
            offset = struct.unpack_from("<I", buf, 64)[0]
            length = struct.unpack_from("<I", buf, 72)[0]
            mm = mmap.mmap(self._fd, length, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=offset)
            self._buffers.append(mm)
            qbuf = bytearray(88)
            struct.pack_into("<II", qbuf, 0, i, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
            struct.pack_into("<I", qbuf, 60, _V4L2_MEMORY_MMAP)
            fcntl.ioctl(self._fd, _VIDIOC_QBUF, qbuf)

        fcntl.ioctl(self._fd, _VIDIOC_STREAMON, struct.pack("<I", _V4L2_BUF_TYPE_VIDEO_CAPTURE))
        self._streaming = True

    def read_frame(self, want_bgr: bool = False, timeout_s: float = 1.0) -> Tuple[Optional[bytes], Optional[object]]:
        r, _, _ = select.select([self._fd], [], [], timeout_s)
        if self._fd not in r:
            return None, None
        dq = bytearray(88)
        struct.pack_into("<II", dq, 0, 0, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
        struct.pack_into("<I", dq, 60, _V4L2_MEMORY_MMAP)
        fcntl.ioctl(self._fd, _VIDIOC_DQBUF, dq)
        idx, _btype, used = struct.unpack_from("<III", dq, 0)
        if idx >= len(self._buffers):
            return None, None
        jpeg = bytes(memoryview(self._buffers[idx])[:used])
        qbuf = bytearray(88)
        struct.pack_into("<II", qbuf, 0, idx, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
        struct.pack_into("<I", qbuf, 60, _V4L2_MEMORY_MMAP)
        fcntl.ioctl(self._fd, _VIDIOC_QBUF, qbuf)

        if len(jpeg) < 16 or jpeg[0] != 0xFF or jpeg[1] != 0xD8:
            return None, None
        bgr = None
        if want_bgr and cv2 is not None and np is not None:
            bgr = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        return jpeg, bgr

    def close(self) -> None:
        if self._streaming:
            try:
                fcntl.ioctl(self._fd, _VIDIOC_STREAMOFF, struct.pack("<I", _V4L2_BUF_TYPE_VIDEO_CAPTURE))
            except OSError:
                pass
            self._streaming = False
        for mm in self._buffers:
            try:
                mm.close()
            except Exception:
                pass
        self._buffers.clear()
        if self._fd >= 0:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = -1


class RpicamMjpegStream:
    """Latest-frame CSI MJPEG reader via `rpicam-vid` subprocess (zero extra Python deps)."""

    def __init__(self, cam_index: int, width: int, height: int, fps: float, quality: int = 65) -> None:
        vid_bin = shutil.which("rpicam-vid") or shutil.which("libcamera-vid")
        if not vid_bin:
            raise RuntimeError("Neither rpicam-vid nor libcamera-vid found for CSI camera")
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._latest: Optional[bytes] = None
        cmd = [
            vid_bin,
            "--camera", str(cam_index),
            "-n",
            "--codec", "mjpeg",
            "--quality", str(max(20, min(95, int(quality)))),
            "--width", str(self.width),
            "--height", str(self.height),
            "--framerate", str(max(1, int(round(self.fps)))),
            "-t", "0",
            "-o", "-",
        ]
        self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def _reader_loop(self) -> None:
        buf = bytearray()
        out = self._proc.stdout
        if out is None:
            return
        while not self._stop.is_set():
            chunk = out.read(32768)
            if not chunk:
                break
            buf.extend(chunk)
            while True:
                soi = buf.find(b"\xff\xd8")
                if soi < 0:
                    del buf[:]
                    break
                if soi > 0:
                    del buf[:soi]
                eoi = buf.find(b"\xff\xd9", 2)
                if eoi < 0:
                    break
                frame = bytes(buf[: eoi + 2])
                del buf[: eoi + 2]
                with self._cond:
                    self._latest = frame
                    self._cond.notify_all()

    def read_frame(self, want_bgr: bool = False, timeout_s: float = 1.0) -> Tuple[Optional[bytes], Optional[object]]:
        with self._cond:
            if self._latest is None:
                self._cond.wait(timeout=timeout_s)
            jpeg = self._latest
            self._latest = None
        if not jpeg:
            return None, None
        bgr = None
        if want_bgr and cv2 is not None and np is not None:
            bgr = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        return jpeg, bgr

    def close(self) -> None:
        self._stop.set()
        try:
            self._proc.terminate()
            self._proc.wait(timeout=1.5)
        except Exception:
            try:
                self._proc.kill()
            except Exception:
                pass


class OpenCvCaptureStream:
    """OpenCV V4L2 fallback capture for non-MJPG UVC webcams."""

    def __init__(self, dev_path: str, width: int, height: int, fps: float) -> None:
        if cv2 is None:
            raise RuntimeError("OpenCV unavailable for non-MJPG fallback")
        self.cap = cv2.VideoCapture(dev_path, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed opening {dev_path} via OpenCV")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
        self.cap.set(cv2.CAP_PROP_FPS, float(fps))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH) or width)
        self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or height)
        self.fps = float(fps)

    def read_frame(self, want_bgr: bool = False, timeout_s: float = 1.0, jpeg_quality: int = 55) -> Tuple[Optional[bytes], Optional[object]]:
        _ = timeout_s
        ok, frame = self.cap.read()
        if not ok or frame is None:
            return None, None
        jpeg = None
        if not want_bgr and cv2 is not None:
            ok_enc, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
            if ok_enc:
                jpeg = buf.tobytes()
        return jpeg, frame

    def close(self) -> None:
        try:
            self.cap.release()
        except Exception:
            pass


def open_camera_stream(
    desc: CameraDescriptor, width: int, height: int, fps: float, quality: int = 55
) -> Tuple[object, int, int, float]:
    """Open the best zero-copy/native stream backend for a discovered camera."""
    sel_w, sel_h, sel_fps = select_best_mode(desc.modes, width, height, fps)
    if desc.kind == "csi":
        idx = int(desc.device.split(":")[1]) if ":" in desc.device else 0
        stream = RpicamMjpegStream(idx, sel_w, sel_h, sel_fps, quality=quality)
        return stream, sel_w, sel_h, sel_fps

    if desc.has_mjpg:
        try:
            stream = V4l2MmapMjpegStream(desc.device, sel_w, sel_h, sel_fps)
            return stream, stream.width, stream.height, sel_fps
        except Exception:
            pass
    stream = OpenCvCaptureStream(desc.device, sel_w, sel_h, sel_fps)
    return stream, stream.width, stream.height, sel_fps
