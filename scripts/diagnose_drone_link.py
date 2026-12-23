#!/usr/bin/env python3
"""Zero-dependency MAVLink / SiK / Pixhawk Serial & Network Link Diagnostic Tool."""

import glob
import os
import select
import socket
import struct
import sys
import termios
import time
from typing import List, Optional, Tuple

BAUDS = [
    (57600, getattr(termios, "B57600", termios.B115200)),
    (115200, termios.B115200),
    (921600, getattr(termios, "B921600", termios.B115200)),
    (460800, getattr(termios, "B460800", termios.B115200)),
    (230400, getattr(termios, "B230400", termios.B115200)),
    (38400, termios.B38400),
    (19200, termios.B19200),
    (9600, termios.B9600),
    (1500000, getattr(termios, "B1500000", termios.B115200)),
]

# Valid MAVLink v1 HEARTBEAT (sys=255, comp=190, GCS) so Pixhawk/SiK wakes up
def build_gcs_heartbeat_v1(seq: int = 0) -> bytes:
    payload = struct.pack("<IBBBBB", 0, 6, 8, 0, 4, 3)  # custom_mode=0, GCS=6, INVALID=8, base=0, ACTIVE=4, v=3
    hdr = bytes([len(payload), seq & 0xFF, 255, 190, 0])
    crc = 0xFFFF
    for b in hdr + payload + b"\x32":  # CRC_EXTRA(HEARTBEAT)=50
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return b"\xfe" + hdr + payload + struct.pack("<H", crc)


def inspect_mavlink_buffer(buf: bytes) -> Tuple[bool, bool, Optional[str]]:
    """Return (saw_heartbeat, saw_radio_status, summary)."""
    saw_hb = False
    saw_radio = False
    i = 0
    while i < len(buf):
        b = buf[i]
        if b == 0xFE and i + 8 <= len(buf):
            plen = buf[i + 1]
            if i + 8 + plen <= len(buf):
                msgid = buf[i + 5]
                if msgid == 0:
                    saw_hb = True
                elif msgid == 109:
                    saw_radio = True
                i += 8 + plen
                continue
        elif b == 0xFD and i + 12 <= len(buf):
            plen = buf[i + 1]
            sig = 13 if (buf[i + 2] & 0x01) else 0
            if i + 12 + plen + sig <= len(buf):
                msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
                if msgid == 0:
                    saw_hb = True
                elif msgid == 109:
                    saw_radio = True
                i += 12 + plen + sig
                continue
        i += 1
    if saw_hb and saw_radio:
        return True, True, "MAVLink HEARTBEAT + SiK RADIO_STATUS"
    if saw_hb:
        return True, False, "MAVLink HEARTBEAT (FC linked!)"
    if saw_radio:
        return False, True, "SiK RADIO_STATUS only (ground radio OK, waiting for air Pixhawk)"
    return False, False, None


def list_linux_serial_ports() -> List[str]:
    out = []
    for pat in ("/dev/serial/by-id/*", "/dev/ttyACM*", "/dev/ttyUSB*", "/dev/serial0", "/dev/ttyAMA*"):
        out.extend(sorted(glob.glob(pat)))
    return out


def probe_serial_port(dev: str) -> Optional[str]:
    hb = build_gcs_heartbeat_v1()
    for baud_val, baud_const in BAUDS:
        fd = None
        try:
            fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = baud_const
            attrs[5] = baud_const
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
            os.write(fd, hb)
            buf = bytearray()
            deadline = time.monotonic() + 0.85
            while time.monotonic() < deadline:
                r, _, _ = select.select([fd], [], [], max(0.02, deadline - time.monotonic()))
                if fd in r:
                    buf.extend(os.read(fd, 512))
                    saw_hb, saw_radio, summary = inspect_mavlink_buffer(bytes(buf))
                    if saw_hb or saw_radio:
                        return f"  [MATCH] {dev} @ {baud_val} -> {summary}"
            if buf:
                if b"kill_switch_state" in buf:
                    return f"  [INFO]  {dev} @ {baud_val} -> ESP32 Kill-Switch JSON dongle (not FC)"
        except PermissionError:
            return f"  [BUSY]  {dev} -> Permission denied (add user to dialout group or close competing app)"
        except OSError as exc:
            return f"  [ERR]   {dev} @ {baud_val} -> {exc}"
        finally:
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
    return f"  [SILENT] {dev} -> 0 MAVLink frames at all bauds (check TX/RX swap, air radio LED, or WSL usbipd)"


def check_network() -> None:
    for port in (14550, 14540, 5600, 5601):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.4)
        try:
            s.bind(("0.0.0.0", port))
            print(f"  [UDP:{port}] Free (listening for MAVLink/video)")
        except OSError as exc:
            print(f"  [UDP:{port}] In use / bound ({exc})")
        finally:
            s.close()


def main() -> int:
    print("=== ISDC 2027 Drone & Pi Link Diagnostic ===")
    ports = list_linux_serial_ports()
    if not ports:
        print("  [WARN] No /dev/ttyUSB*, /dev/ttyACM*, or /dev/serial* visible in Linux.")
        print("         If using Windows + SiK Dongle: run isdc-gcs.exe directly on Windows (Settings -> AUTO),")
        print("         or attach USB into WSL2 via PowerShell Admin: usbipd list && usbipd attach --wsl --busid <ID>")
    else:
        for dev in ports:
            print(probe_serial_port(dev))
    check_network()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
