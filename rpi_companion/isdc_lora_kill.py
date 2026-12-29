#!/usr/bin/env python3
"""Raspberry Pi 5 Airborne LoRa (SX1278/SX1262 SPI0 + UDP :14555) & Pixhawk UART Kill Bridge."""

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
import termios
import threading
import time
from datetime import datetime, timedelta, timezone
from typing import Any, Dict, List, Optional, Tuple

from rpi_activity_logger import (
    RpiActivityLogger,
    kill_cmd_name,
    summarize_mavlink_packet,
)

_IST_TZ = timezone(timedelta(hours=5, minutes=30))

try:
    import spidev  # type: ignore
except ImportError:
    spidev = None  # type: ignore

try:
    import lgpio  # type: ignore
except ImportError:
    lgpio = None  # type: ignore

AES_KEY = bytes([
    0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
    0xAB, 0xF7, 0xCF, 0x4F, 0x3C, 0x4B, 0xE3, 0xF3,
])

# Standard NIST FIPS-197 AES-128 ECB (interoperates with mbedtls on ESP32, zero extra deps)
_SBOX = (
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16,
)
_INV_SBOX = tuple(_SBOX.index(i) for i in range(256))
_RCON = (0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1B, 0x36)


def _xtime(a: int) -> int:
    return ((a << 1) ^ 0x1B) & 0xFF if (a & 0x80) else (a << 1)


def _gmul(a: int, b: int) -> int:
    p = 0
    for _ in range(8):
        if b & 1:
            p ^= a
        a = _xtime(a)
        b >>= 1
    return p


def _aes128_expand(key: bytes) -> List[List[int]]:
    w = [list(key[i:i + 4]) for i in range(0, 16, 4)]
    for i in range(4, 44):
        t = list(w[i - 1])
        if i % 4 == 0:
            t = [_SBOX[t[(j + 1) % 4]] for j in range(4)]
            t[0] ^= _RCON[(i // 4) - 1]
        w.append([w[i - 4][j] ^ t[j] for j in range(4)])
    return w


def aes128_encrypt_block(block16: bytes, key: bytes = AES_KEY) -> bytes:
    w = _aes128_expand(key)
    s = [[block16[r + 4 * c] for c in range(4)] for r in range(4)]
    for c in range(4):
        for r in range(4):
            s[r][c] ^= w[c][r]
    for rnd in range(1, 11):
        s = [[_SBOX[s[r][c]] for c in range(4)] for r in range(4)]
        s = [[s[r][(c + r) % 4] for c in range(4)] for r in range(4)]
        if rnd < 10:
            for c in range(4):
                a0, a1, a2, a3 = s[0][c], s[1][c], s[2][c], s[3][c]
                s[0][c] = _xtime(a0) ^ _xtime(a1) ^ a1 ^ a2 ^ a3
                s[1][c] = a0 ^ _xtime(a1) ^ _xtime(a2) ^ a2 ^ a3
                s[2][c] = a0 ^ a1 ^ _xtime(a2) ^ _xtime(a3) ^ a3
                s[3][c] = _xtime(a0) ^ a0 ^ a1 ^ a2 ^ _xtime(a3)
        for c in range(4):
            for r in range(4):
                s[r][c] ^= w[rnd * 4 + c][r]
    return bytes(s[r][c] for c in range(4) for r in range(4))


def aes128_decrypt_block(block16: bytes, key: bytes = AES_KEY) -> bytes:
    w = _aes128_expand(key)
    s = [[block16[r + 4 * c] for c in range(4)] for r in range(4)]
    for c in range(4):
        for r in range(4):
            s[r][c] ^= w[40 + c][r]
    for rnd in range(9, -1, -1):
        s = [[s[r][(c - r) % 4] for c in range(4)] for r in range(4)]
        s = [[_INV_SBOX[s[r][c]] for c in range(4)] for r in range(4)]
        for c in range(4):
            for r in range(4):
                s[r][c] ^= w[rnd * 4 + c][r]
        if rnd > 0:
            for c in range(4):
                a0, a1, a2, a3 = s[0][c], s[1][c], s[2][c], s[3][c]
                s[0][c] = _gmul(a0, 14) ^ _gmul(a1, 11) ^ _gmul(a2, 13) ^ _gmul(a3, 9)
                s[1][c] = _gmul(a0, 9) ^ _gmul(a1, 14) ^ _gmul(a2, 11) ^ _gmul(a3, 13)
                s[2][c] = _gmul(a0, 13) ^ _gmul(a1, 9) ^ _gmul(a2, 14) ^ _gmul(a3, 11)
                s[3][c] = _gmul(a0, 11) ^ _gmul(a1, 13) ^ _gmul(a2, 9) ^ _gmul(a3, 14)
    return bytes(s[r][c] for c in range(4) for r in range(4))


# KillFrame <IIBBbbB3s (16 bytes matching firmware KillFrame)
_KF_FMT = "<IIBBbbB3s"


def decode_kill_frame(raw16: bytes) -> Optional[Tuple[int, int, int, int]]:
    if len(raw16) != 16:
        return None
    dec = aes128_decrypt_block(raw16)
    epoch, nonce, cmd, ack_flag, _rssi, _snr4, _rel, _res = struct.unpack(_KF_FMT, dec)
    if ack_flag != 0x00 or cmd not in (0x01, 0x02, 0x03) or epoch == 0:
        return None
    return epoch, nonce, cmd, ack_flag


def encode_kill_ack(epoch: int, nonce: int, cmd: int, rssi_dbm: int, snr_db: float, relay_on: int) -> bytes:
    r_c = max(-127, min(0, int(round(rssi_dbm))))
    s_q = max(-127, min(127, int(round(snr_db * 4.0))))
    plain = struct.pack(_KF_FMT, epoch, nonce, cmd, 0xAA, r_c, s_q, 1 if relay_on else 0, b"\x00\x00\x00")
    return aes128_encrypt_block(plain)


class _Sx127xDriver:
    """Minimal SX1276/SX1278 LoRa driver over Linux spidev + lgpio."""

    def __init__(
        self,
        spi,
        chip_h: Optional[int],
        cs_pin: Optional[int],
        rst_pin: Optional[int],
        freq_mhz: float = 433.2,
        dio0_pin: Optional[int] = None,
        hw_cs: int = 0,
    ) -> None:
        self.spi = spi
        self.chip_h = chip_h
        self.cs_pin = cs_pin
        self.rst_pin = rst_pin
        self.dio0_pin = dio0_pin
        self.freq_mhz = freq_mhz
        self._spi_miss_streak = 0
        cs_lbl = f"GPIO{cs_pin}" if cs_pin is not None else f"CE{hw_cs}"
        rst_lbl = f"GPIO{rst_pin}" if rst_pin is not None else "none"
        self.name = f"SX1278@{freq_mhz:.1f}({cs_lbl}/RST={rst_lbl})"
        self._init_radio()

    def close(self) -> None:
        try:
            self.spi.close()
        except Exception:
            pass
        if self.chip_h is not None and lgpio is not None:
            for g in (self.cs_pin, self.rst_pin, self.dio0_pin):
                if g is not None:
                    _release_gpio(self.chip_h, g)
            try:
                lgpio.gpiochip_close(self.chip_h)
            except Exception:
                pass
            self.chip_h = None

    def _xfer(self, data: List[int]) -> List[int]:
        if self.chip_h is not None and self.cs_pin is not None and lgpio is not None:
            lgpio.gpio_write(self.chip_h, self.cs_pin, 0)
            res = self.spi.xfer2(data)
            lgpio.gpio_write(self.chip_h, self.cs_pin, 1)
            return res
        return self.spi.xfer2(data)

    def _rreg(self, reg: int) -> int:
        return self._xfer([reg & 0x7F, 0x00])[1]

    def _wreg(self, reg: int, val: int) -> None:
        self._xfer([reg | 0x80, val & 0xFF])

    def _init_radio(self) -> None:
        if self.chip_h is not None and self.rst_pin is not None and lgpio is not None:
            lgpio.gpio_write(self.chip_h, self.rst_pin, 0)
            time.sleep(0.01)
            lgpio.gpio_write(self.chip_h, self.rst_pin, 1)
            time.sleep(0.015)
        self._wreg(0x01, 0x80)  # Sleep + LoRa
        time.sleep(0.01)
        frf = int(round((self.freq_mhz * 1_000_000.0) / (32_000_000.0 / (1 << 19))))
        self._wreg(0x06, (frf >> 16) & 0xFF)
        self._wreg(0x07, (frf >> 8) & 0xFF)
        self._wreg(0x08, frf & 0xFF)
        self._wreg(0x09, 0x8F)  # PA_BOOST max power
        self._wreg(0x1D, 0x72)  # BW125 CR4/5 explicit
        self._wreg(0x1E, 0x74)  # SF7 CRC on
        self._wreg(0x39, 0x12)  # Sync word 0x12
        self._wreg(0x0E, 0x00)
        self._wreg(0x0F, 0x00)
        self._wreg(0x12, 0xFF)
        self._wreg(0x01, 0x85)

    def poll_rx(self) -> Optional[Tuple[bytes, int, float]]:
        irq = self._rreg(0x12)
        if not (irq & 0x40):
            return None
        crc_err = bool(irq & 0x20)
        self._wreg(0x12, 0xFF)
        if crc_err:
            return None
        n = self._rreg(0x13)
        addr = self._rreg(0x10)
        self._wreg(0x0D, addr)
        buf = bytes(self._rreg(0x00) for _ in range(min(64, n)))
        pkt_snr = struct.unpack("b", bytes([self._rreg(0x19)]))[0] / 4.0
        pkt_rssi = -164 + self._rreg(0x1A) if self.freq_mhz < 700.0 else -157 + self._rreg(0x1A)
        return buf, int(pkt_rssi), float(pkt_snr)

    def send_tx(self, data: bytes) -> None:
        self._wreg(0x01, 0x81)  # Standby
        self._wreg(0x0D, 0x00)
        self._wreg(0x0E, 0x00)
        for b in data:
            self._wreg(0x00, b)
        self._wreg(0x22, len(data))
        self._wreg(0x12, 0xFF)
        self._wreg(0x01, 0x83)  # TX
        t0 = time.monotonic()
        while (time.monotonic() - t0) < 0.2:
            if self._rreg(0x12) & 0x08:
                break
            time.sleep(0.002)
        self._wreg(0x12, 0xFF)
        self._wreg(0x01, 0x85)

    def ensure_rx_healthy(self) -> bool:
        """Verify SX127x still responds over SPI (2-miss tolerance) and stays in RX continuous (0x85)."""
        ver = self._rreg(0x42)
        if ver not in (0x12, 0x11, 0x13, 0x22):
            self._spi_miss_streak += 1
            if self._spi_miss_streak < 2:
                return True
            print(f"[ISDC-CAM] LoRa SPI watchdog failed on {self.name}: reg42=0x{ver:02x}", flush=True)
            return False
        self._spi_miss_streak = 0
        op = self._rreg(0x01)
        if (op & 0x87) != 0x85:
            self._init_radio()
        return True


def _load_companion_env() -> Dict[str, str]:
    vals: Dict[str, str] = {}
    env_path = os.environ.get("ISDC_COMPANION_ENV", "/etc/isdc/companion.env")
    try:
        with open(env_path, "r", encoding="utf-8", errors="ignore") as f:
            for raw in f:
                line = raw.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                k, v = line.split("=", 1)
                vals[k.strip()] = v.strip().strip('"').strip("'")
    except OSError:
        pass
    for k, v in os.environ.items():
        vals[k] = v
    return vals


def _env_opt_int(env_map: Dict[str, str], key: str) -> Optional[int]:
    raw = env_map.get(key, "").strip().lower()
    if not raw or raw in ("none", "auto", "-1"):
        return None
    try:
        return int(raw)
    except ValueError:
        return None


def _release_gpio(chip_h: Optional[int], pin: int) -> None:
    if chip_h is None or lgpio is None:
        return
    try:
        lgpio.gpio_claim_input(chip_h, pin, getattr(lgpio, "SET_PULL_NONE", 0))
    except Exception:
        pass
    try:
        lgpio.gpio_free(chip_h, pin)
    except Exception:
        pass


_last_probe_diag_at = 0.0


def probe_rpi5_lora() -> Optional[Any]:
    """Scan RPi 5 SPI0 hardware CE0/CE1 + configured/common RST pins cleanly without SPI_NO_CS."""
    global _last_probe_diag_at
    if spidev is None:
        return None
    env_map = _load_companion_env()
    if env_map.get("LORA_DISABLE_SPI", "").strip().lower() in ("1", "true", "yes"):
        return None
    try:
        freq_mhz = float(env_map.get("LORA_FREQ_MHZ", "433.2") or "433.2")
    except ValueError:
        freq_mhz = 433.2
    try:
        spi_hz = max(100_000, min(4_000_000, int(env_map.get("LORA_SPI_HZ", "500000") or "500000")))
    except ValueError:
        spi_hz = 500_000

    cfg_bus = _env_opt_int(env_map, "LORA_SPI_BUS")
    cfg_dev_cs = _env_opt_int(env_map, "LORA_SPI_CS")
    cfg_man_cs = _env_opt_int(env_map, "LORA_CS_GPIO")
    cfg_rst = _env_opt_int(env_map, "LORA_RST_GPIO")
    cfg_dio0 = _env_opt_int(env_map, "LORA_DIO0_GPIO")

    chip_h = None
    if lgpio is not None:
        for chip_idx in (0, 4):
            try:
                chip_h = lgpio.gpiochip_open(chip_idx)
                break
            except Exception:
                pass

    candidates: List[Tuple[int, int, Optional[int], Optional[int]]] = []
    if cfg_man_cs is not None or cfg_rst is not None or cfg_bus is not None or cfg_dev_cs is not None:
        candidates.append((cfg_bus if cfg_bus is not None else 0, cfg_dev_cs if cfg_dev_cs is not None else 0, cfg_man_cs, cfg_rst))
    # Confirmed RPi 5 wiring first: CE0 (GPIO 8 / Pin 24) + RST=GPIO 24 (Pin 18), then fallbacks + GPIO5/7 CS
    for rst in (24, 25, 22, 17, 27, None):
        candidates.append((0, 0, None, rst))
    for man_cs in (5, 7):
        for rst in (24, 25, 22, None):
            if rst != man_cs:
                candidates.append((0, 0, man_cs, rst))

    seen = set()
    diag_samples: List[str] = []
    for bus, dev_cs, man_cs, rst in candidates:
        if (bus, dev_cs, man_cs, rst) in seen:
            continue
        seen.add((bus, dev_cs, man_cs, rst))
        if not os.path.exists(f"/dev/spidev{bus}.{dev_cs}"):
            continue
        if man_cs is not None and (chip_h is None or lgpio is None):
            continue
        spi = spidev.SpiDev()
        claimed: List[int] = []
        try:
            spi.open(bus, dev_cs)
            spi.max_speed_hz = spi_hz
            spi.mode = 0
            if chip_h is not None and lgpio is not None:
                if man_cs is not None:
                    lgpio.gpio_claim_output(chip_h, man_cs, 1)
                    claimed.append(man_cs)
                if rst is not None:
                    lgpio.gpio_claim_output(chip_h, rst, 1)
                    claimed.append(rst)
                    lgpio.gpio_write(chip_h, rst, 0)
                    time.sleep(0.01)
                    lgpio.gpio_write(chip_h, rst, 1)
                    time.sleep(0.035)

            vers: List[int] = []
            for _ in range(2):
                if man_cs is not None and chip_h is not None:
                    lgpio.gpio_write(chip_h, man_cs, 0)
                    v = spi.xfer2([0x42, 0x00])[1]
                    lgpio.gpio_write(chip_h, man_cs, 1)
                else:
                    v = spi.xfer2([0x42, 0x00])[1]
                vers.append(v)
            if (man_cs is None and dev_cs == 0 and rst in (24, 25, 22, None)) or (man_cs == 5 and rst in (24, 25)):
                lbl = f"GPIO{man_cs}" if man_cs is not None else "CE0"
                diag_samples.append(f"{lbl}/RST={rst}:0x{vers[0]:02x}/0x{vers[1]:02x}")
            if vers[0] in (0x12, 0x11, 0x13, 0x22) and vers[1] != vers[0]:
                lbl = f"GPIO{man_cs}" if man_cs is not None else "CE0"
                print(
                    f"[ISDC-CAM] WARN: SX1278 reg42 read 0x{vers[0]:02x} once then 0x{vers[1]:02x} "
                    f"on {lbl}/RST={rst} (check NSS/Pin 24 continuity / GND short)",
                    flush=True,
                )
            if vers[0] in (0x12, 0x11, 0x13, 0x22) and vers[0] == vers[1]:
                if cfg_dio0 is not None and chip_h is not None and cfg_dio0 not in claimed:
                    try:
                        lgpio.gpio_claim_input(chip_h, cfg_dio0, getattr(lgpio, "SET_PULL_DOWN", 0))
                    except Exception:
                        pass
                return _Sx127xDriver(
                    spi,
                    chip_h,
                    man_cs,
                    rst,
                    freq_mhz=freq_mhz,
                    dio0_pin=cfg_dio0,
                    hw_cs=dev_cs,
                )
            spi.close()
        except Exception:
            try:
                spi.close()
            except Exception:
                pass
        for g in claimed:
            _release_gpio(chip_h, g)
    now_m = time.monotonic()
    if diag_samples and (now_m - _last_probe_diag_at) >= 20.0:
        _last_probe_diag_at = now_m
        print(f"[ISDC-CAM] LoRa SPI0 probe found no SX1278 ({', '.join(diag_samples)})", flush=True)
    if chip_h is not None and lgpio is not None:
        try:
            lgpio.gpiochip_close(chip_h)
        except Exception:
            pass
    return None


class _DirectGpioKill:
    """Optional physical GPIO kill switch input (`KILL_IN_GPIO`) & relay cut output (`KILL_OUT_GPIO`)."""

    def __init__(self) -> None:
        env_map = _load_companion_env()
        self.in_pin = _env_opt_int(env_map, "KILL_IN_GPIO")
        self.out_pin = _env_opt_int(env_map, "KILL_OUT_GPIO")
        self.in_active_low = env_map.get("KILL_IN_ACTIVE_LOW", "1").strip() not in ("0", "false", "no")
        self.out_active_high = env_map.get("KILL_OUT_ACTIVE_HIGH", "1").strip() not in ("0", "false", "no")
        self.chip_h = None
        self._assert_count = 0
        if lgpio is None or (self.in_pin is None and self.out_pin is None):
            return
        for chip_idx in (0, 4):
            try:
                self.chip_h = lgpio.gpiochip_open(chip_idx)
                break
            except Exception:
                pass
        if self.chip_h is None:
            return
        if self.in_pin is not None:
            pull = getattr(lgpio, "SET_PULL_UP" if self.in_active_low else "SET_PULL_DOWN", 0)
            try:
                lgpio.gpio_claim_input(self.chip_h, self.in_pin, pull)
            except Exception:
                self.in_pin = None
        if self.out_pin is not None:
            init_level = 0 if self.out_active_high else 1
            try:
                lgpio.gpio_claim_output(self.chip_h, self.out_pin, init_level)
            except Exception:
                self.out_pin = None

    def poll_triggered(self) -> bool:
        if self.chip_h is None or self.in_pin is None or lgpio is None:
            return False
        try:
            lvl = int(lgpio.gpio_read(self.chip_h, self.in_pin))
        except Exception:
            return False
        active = (lvl == 0) if self.in_active_low else (lvl == 1)
        if active:
            self._assert_count += 1
        else:
            self._assert_count = 0
        return self._assert_count >= 3

    def set_relay_killed(self, killed: bool) -> None:
        if self.chip_h is None or self.out_pin is None or lgpio is None:
            return
        level = (1 if self.out_active_high else 0) if killed else (0 if self.out_active_high else 1)
        try:
            lgpio.gpio_write(self.chip_h, self.out_pin, level)
        except Exception:
            pass

    def close(self) -> None:
        if self.chip_h is None:
            return
        if self.in_pin is not None:
            _release_gpio(self.chip_h, self.in_pin)
        if self.out_pin is not None:
            _release_gpio(self.chip_h, self.out_pin)
        try:
            lgpio.gpiochip_close(self.chip_h)
        except Exception:
            pass
        self.chip_h = None


# --- Stdlib MAVLink v2 Helpers & Pixhawk /dev/ttyAMA0 Bridge ---
_MAV_CRC_EXTRA: Dict[int, int] = {
    0: 50,     # HEARTBEAT
    1: 124,    # SYS_STATUS
    2: 137,    # SYSTEM_TIME
    11: 89,    # SET_MODE
    24: 24,    # GPS_RAW_INT
    27: 144,   # RAW_IMU
    29: 115,   # SCALED_PRESSURE
    30: 39,    # ATTITUDE
    33: 104,   # GLOBAL_POSITION_INT
    35: 244,   # RC_CHANNELS_RAW
    65: 118,   # RC_CHANNELS
    66: 148,   # REQUEST_DATA_STREAM
    74: 20,    # VFR_HUD
    76: 152,   # COMMAND_LONG
    77: 143,   # COMMAND_ACK
    116: 76,   # SCALED_IMU2
    125: 203,  # POWER_STATUS
    137: 195,  # SCALED_PRESSURE2
    147: 154,  # BATTERY_STATUS
    163: 127,  # AHRS
    165: 21,   # HWSTATUS
    168: 1,    # WIND
    193: 71,   # EKF_STATUS_REPORT
    241: 90,   # VIBRATION
    245: 130,  # EXTENDED_SYS_STATE
    251: 170,  # NAMED_VALUE_FLOAT
    253: 83,   # STATUSTEXT
    12920: 20, # HYGROMETER_SENSOR
}


def has_valid_mavlink_packet(buf: bytes) -> bool:
    """Verify at least one CRC-valid MAVLink v1 or v2 packet so wrong UART bauds never false-lock."""
    n = len(buf)
    i = 0
    while i < n:
        stx = buf[i]
        if stx == 0xFD and (i + 12) <= n:
            plen = buf[i + 1]
            incompat = buf[i + 2]
            flen = 12 + plen + (13 if (incompat & 0x01) else 0)
            if incompat in (0, 1) and (i + flen) <= n:
                msg_id = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
                extra = _MAV_CRC_EXTRA.get(msg_id)
                if extra is not None:
                    calc = mav_x25_crc(buf[i + 1:i + 10 + plen] + bytes([extra]))
                    got = struct.unpack_from("<H", buf, i + 10 + plen)[0]
                    if calc == got:
                        return True
        elif stx == 0xFE and (i + 8) <= n:
            plen = buf[i + 1]
            flen = 8 + plen
            if (i + flen) <= n:
                msg_id = buf[i + 5]
                extra = _MAV_CRC_EXTRA.get(msg_id)
                if extra is not None:
                    calc = mav_x25_crc(buf[i + 1:i + 6 + plen] + bytes([extra]))
                    got = struct.unpack_from("<H", buf, i + 6 + plen)[0]
                    if calc == got:
                        return True
        i += 1
    return False


def mav_x25_crc(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def pack_mav2(msg_id: int, payload: bytes, seq: int, sys_id: int = 1, comp_id: int = 191) -> bytes:
    trimmed = payload.rstrip(b"\x00") or b"\x00"
    hdr = struct.pack("<BBBBBBB", 0xFD, len(trimmed), 0, 0, seq & 0xFF, sys_id, comp_id) + struct.pack("<I", msg_id)[:3]
    crc = mav_x25_crc(hdr[1:] + trimmed + bytes([_MAV_CRC_EXTRA[msg_id]]))
    return hdr + trimmed + struct.pack("<H", crc)


def build_cmd_long(cmd_id: int, p1: float = 0.0, p2: float = 0.0, seq: int = 0, target_sys: int = 1) -> bytes:
    # COMMAND_LONG payload order: param1..7 (f32), command (u16), target_system (u8), target_component (u8), confirmation (u8)
    payload = struct.pack("<fffffffHBBB", p1, p2, 0.0, 0.0, 0.0, 0.0, 0.0, cmd_id, target_sys, 1, 0)
    return pack_mav2(76, payload, seq, sys_id=255, comp_id=191)


class RpiPixhawkUartBridge:
    """Zero-dependency /dev/ttyAMA0 MAVLink relay + onboard Safe-Land-Then-Disarm executor."""

    def __init__(self, exclude_port: str = "") -> None:
        self.exclude_port = exclude_port.strip()
        self.fd: Optional[int] = None
        self.port_label: Optional[str] = None
        self.baud: int = 0
        self.rx_buf = bytearray()
        self.last_scan = 0.0
        self.last_rx_at = 0.0
        self.probe_fd: Optional[int] = None
        self.probe_dev: Optional[str] = None
        self.probe_baud: int = 0
        self.probe_started_at: float = 0.0
        self.probe_buf = bytearray()
        self.probe_queue: List[Tuple[str, int, int]] = []
        self.probe_idx: int = 0
        self.non_fc_until: Dict[str, float] = {}
        self.tx_seq = 0
        self.fc_sys_id = 1
        self.fc_armed = False
        self.fc_custom_mode = 0
        self.landed_state = 0  # MAV_LANDED_STATE_ON_GROUND = 1
        self.rel_alt_m = 0.0
        self.gps_sats = 0
        self.gps_fix_type = 0
        self.time_offset_s: Optional[float] = None
        self.lat_deg = 0.0
        self.lon_deg = 0.0
        self.rc_channels = [1500] * 18
        self.baro1_press_temp: Optional[Tuple[float, float]] = None
        self.baro2_press_temp: Optional[Tuple[float, float]] = None
        self.bme_temp_c: Optional[float] = None
        self.bme_press_hpa: Optional[float] = None
        self.bme_hum_pct: Optional[float] = None
        self.bme_chip_id: Optional[int] = None
        self.kill_stage = "IDLE"  # IDLE | HOVER_WAIT | LAND_SENT | DISARM_SENT
        self.kill_started_at = 0.0
        self.land_started_at = 0.0
        self.hover_mode_id = 2.0
        self.last_stage_tx = 0.0
        self.activity_logger: Optional[Any] = None
        self._prev_armed: Optional[bool] = None
        self._prev_custom_mode: Optional[int] = None

    @staticmethod
    def candidate_uart_ports(exclude_port: str = "") -> List[str]:
        """Prioritize Pi 5 GPIO14/15 (/dev/ttyAMA0) + USB ACM and skip ttyAMA10 debug header."""
        out: List[str] = []
        excl_real = os.path.realpath(exclude_port) if exclude_port else ""
        cands = (["/dev/ttyAMA0"] if os.path.exists("/dev/ttyAMA0") else [])
        for pat in ("/dev/ttyACM*", "/dev/ttyUSB*", "/dev/ttyAMA*"):
            for p in sorted(glob.glob(pat)):
                if os.path.basename(p) == "ttyAMA10":
                    continue
                if p not in cands:
                    cands.append(p)
        for p in cands:
            if excl_real and os.path.realpath(p) == excl_real:
                continue
            out.append(p)
        return out

    def _close_probe(self) -> None:
        if self.probe_fd is not None:
            try:
                os.close(self.probe_fd)
            except OSError:
                pass
            self.probe_fd = None
        self.probe_buf.clear()

    def ensure_connected(self) -> None:
        now = time.monotonic()
        if self.fd is not None:
            if self.last_rx_at > 0 and (now - self.last_rx_at) > 5.0:
                self.close()
            return

        # Poll currently active non-blocking baud probe (zero camera frame stalls)
        if self.probe_fd is not None:
            try:
                while True:
                    r, _, _ = select.select([self.probe_fd], [], [], 0.0)
                    if self.probe_fd not in r:
                        break
                    chunk = os.read(self.probe_fd, 512)
                    if not chunk:
                        break
                    self.probe_buf.extend(chunk)
            except OSError:
                self._close_probe()
                return

            if b"ISDC_LORA_RX" in self.probe_buf or (b'{"role":' in self.probe_buf):
                if self.probe_dev:
                    self.non_fc_until[self.probe_dev] = now + 20.0
                self._close_probe()
                return

            if has_valid_mavlink_packet(bytes(self.probe_buf)):
                self.fd = self.probe_fd
                self.port_label = self.probe_dev
                self.baud = self.probe_baud
                self.rx_buf.extend(self.probe_buf)
                self.probe_fd = None
                self.probe_buf.clear()
                self.last_rx_at = now
                print(f"[ISDC-FC-UART] Pixhawk detected on {self.port_label} @ {self.baud}", flush=True)
                act = getattr(self, "activity_logger", None)
                if act is not None:
                    act.set_feature_connected("pixhawk_uart", True, f"{self.port_label}@{self.baud}")
                    act.log(
                        "PIXHAWK", "INTERNAL", "PIXHAWK_UART", "FC_UART_CONNECTED",
                        f"Pixhawk UART detected on {self.port_label} @ {self.baud}",
                        data={"port": self.port_label, "baud": self.baud},
                    )
                self._inspect_mav_frames()
                return

            if (now - self.probe_started_at) >= 1.25:
                self._close_probe()
            else:
                return

        # Advance or rebuild probe queue across ports and bauds
        if self.probe_idx >= len(self.probe_queue):
            if (now - self.last_scan) < 1.5:
                return
            self.last_scan = now
            baud_map = [
                (115200, termios.B115200),
                (57600, termios.B57600),
                (921600, getattr(termios, "B921600", termios.B115200)),
                (230400, getattr(termios, "B230400", termios.B115200)),
                (460800, getattr(termios, "B460800", termios.B115200)),
            ]
            self.probe_queue = [
                (dev, b_val, b_const)
                for dev in self.candidate_uart_ports(self.exclude_port)
                if self.non_fc_until.get(dev, 0.0) <= now
                for (b_val, b_const) in baud_map
            ]
            self.probe_idx = 0

        while self.probe_idx < len(self.probe_queue):
            dev, b_val, b_const = self.probe_queue[self.probe_idx]
            self.probe_idx += 1
            fd = None
            try:
                fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                attrs = termios.tcgetattr(fd)
                attrs[0] = attrs[1] = attrs[3] = 0
                cbaud_mask = getattr(termios, "CBAUD", 0o10017) | getattr(termios, "CRTSCTS", 0)
                attrs[2] = ((attrs[2] & ~cbaud_mask) | termios.CS8 | termios.CREAD | termios.CLOCAL | b_const) & ~getattr(termios, "HUPCL", 0)
                attrs[4] = attrs[5] = b_const
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
                termios.tcflush(fd, termios.TCIFLUSH)
                # Send GCS HEARTBEAT so unrequested Pixhawk TELEM ports wake up immediately
                hb = pack_mav2(0, struct.pack("<IBBBBB", 0, 6, 8, 0, 0, 3), 0, sys_id=255, comp_id=190)
                try:
                    os.write(fd, hb)
                except OSError:
                    pass
                self.probe_fd = fd
                self.probe_dev = dev
                self.probe_baud = b_val
                self.probe_started_at = now
                self.probe_buf.clear()
                return
            except OSError:
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass

    def write_bytes(self, data: bytes) -> None:
        if self.fd is None or not data:
            return
        try:
            os.write(self.fd, data)
        except OSError:
            self.close()

    def trigger_safe_land_kill(self) -> None:
        if self.kill_stage == "IDLE":
            self.hover_mode_id = 5.0 if self.gps_sats >= 6 else 2.0
            self.kill_stage = "HOVER_WAIT"
            self.kill_started_at = time.monotonic()
            self.land_started_at = 0.0
            self.last_stage_tx = 0.0
            print(f"[ISDC-KILL-FSM] STAGE=HOVER_WAIT (mode={int(self.hover_mode_id)}, gps_sats={self.gps_sats})", flush=True)
            act = getattr(self, "activity_logger", None)
            if act is not None and self.fd is not None:
                act.log(
                    "COMMAND", "INTERNAL", "KILL_FSM", "KILL_FSM_STAGE",
                    f"Kill FSM -> HOVER_WAIT (mode={int(self.hover_mode_id)}, gps_sats={self.gps_sats})",
                    kill_stage=self.kill_stage,
                    data={"hover_mode_id": int(self.hover_mode_id), "gps_sats": self.gps_sats},
                )

    def reset_kill_fsm(self) -> None:
        prev = self.kill_stage
        if prev != "IDLE":
            print(f"[ISDC-KILL-FSM] RESET {prev} -> IDLE", flush=True)
        self.kill_stage = "IDLE"
        self.land_started_at = 0.0
        act = getattr(self, "activity_logger", None)
        if prev != "IDLE" and act is not None and self.fd is not None:
            act.log(
                "COMMAND", "INTERNAL", "KILL_FSM", "KILL_FSM_RESET",
                f"Kill FSM reset {prev} -> IDLE",
                kill_stage=self.kill_stage,
                data={"previous_stage": prev},
            )

    def _send_kill_cmd(self, cmd_id: int, p1: float, p2: float, cmd_label: str) -> None:
        pkt = build_cmd_long(cmd_id, p1, p2, self.tx_seq, self.fc_sys_id)
        self.write_bytes(pkt)
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        act = getattr(self, "activity_logger", None)
        if act is not None:
            act.log(
                "COMMAND", "TX", "KILL_FSM", "CMD_KILL_FSM_TX",
                f"Sent {cmd_label} (cmd={cmd_id}, p1={p1}, p2={p2}) to FC sys={self.fc_sys_id}",
                kill_stage=self.kill_stage,
                command=f"{cmd_label}({p1},{p2})",
                data={
                    "cmd_id": cmd_id,
                    "cmd_name": cmd_label,
                    "param1": p1,
                    "param2": p2,
                    "target_sys": self.fc_sys_id,
                    "port": self.port_label,
                },
            )

    def step_safe_kill(self) -> None:
        if self.fd is None or self.kill_stage == "IDLE":
            return
        now = time.monotonic()
        if self.kill_stage == "HOVER_WAIT":
            if (now - self.kill_started_at) >= 2.0:
                self.kill_stage = "LAND_SENT"
                self.land_started_at = now
                print("[ISDC-KILL-FSM] STAGE=LAND_SENT (mode=9)", flush=True)
                self._send_kill_cmd(176, 1.0, 9.0, "MAV_CMD_DO_SET_MODE")
                self.last_stage_tx = now
            elif (now - self.last_stage_tx) >= 0.4:
                self.last_stage_tx = now
                self._send_kill_cmd(176, 1.0, self.hover_mode_id, "MAV_CMD_DO_SET_MODE")
        elif self.kill_stage == "LAND_SENT":
            land_elapsed = now - (self.land_started_at or self.kill_started_at)
            # Confirm landed state -> transition to Disarm
            if land_elapsed >= 0.35 and (
                self.landed_state == 1
                or (not self.fc_armed and land_elapsed > 0.5)
                or (self.rel_alt_m <= 0.25 and land_elapsed > 1.8)
            ):
                self.kill_stage = "DISARM_SENT"
                self.last_stage_tx = 0.0
                print("[ISDC-KILL-FSM] STAGE=DISARM_SENT (cmd=400)", flush=True)
                act = getattr(self, "activity_logger", None)
                if act is not None:
                    act.log(
                        "COMMAND", "INTERNAL", "KILL_FSM", "KILL_FSM_STAGE",
                        "Kill FSM -> DISARM_SENT (touchdown confirmed)",
                        kill_stage=self.kill_stage,
                        data={"landed_state": self.landed_state, "rel_alt_m": round(self.rel_alt_m, 2)},
                    )
            elif (now - self.last_stage_tx) >= 0.4:
                self.last_stage_tx = now
                self._send_kill_cmd(176, 1.0, 9.0, "MAV_CMD_DO_SET_MODE")
        elif self.kill_stage == "DISARM_SENT":
            if not self.fc_armed:
                return
            if (now - self.last_stage_tx) >= 0.4:
                self.last_stage_tx = now
                self._send_kill_cmd(400, 0.0, 0.0, "MAV_CMD_COMPONENT_ARM_DISARM")

    def poll_forward_to_gcs(self, gcs_sock: socket.socket, targets: List[str], mav_port: int) -> None:
        self.ensure_connected()
        self.step_safe_kill()
        if self.fd is None:
            return
        try:
            r, _, _ = select.select([self.fd], [], [], 0.0)
            if self.fd not in r:
                return
            chunk = os.read(self.fd, 4096)
            if not chunk:
                return
            self.last_rx_at = time.monotonic()
            self.rx_buf.extend(chunk)
            if len(self.rx_buf) > 8192:
                del self.rx_buf[:-2048]
            complete_packets = self._inspect_mav_frames()
            if complete_packets and targets:
                batch = bytearray()
                for pkt in complete_packets:
                    if len(batch) + len(pkt) > 1200 and batch:
                        raw = bytes(batch)
                        for host in targets:
                            try:
                                gcs_sock.sendto(raw, (host, mav_port))
                            except OSError:
                                pass
                        batch.clear()
                    batch.extend(pkt)
                if batch:
                    raw = bytes(batch)
                    for host in targets:
                        try:
                            gcs_sock.sendto(raw, (host, mav_port))
                        except OSError:
                            pass
        except OSError:
            self.close()

    def _inspect_mav_frames(self) -> List[bytes]:
        packets_out: List[bytes] = []
        while len(self.rx_buf) >= 12:
            if self.rx_buf[0] not in (0xFD, 0xFE):
                idx_v2 = self.rx_buf.find(b"\xfd")
                idx_v1 = self.rx_buf.find(b"\xfe")
                cuts = [i for i in (idx_v2, idx_v1) if i >= 0]
                if not cuts:
                    self.rx_buf.clear()
                    return packets_out
                del self.rx_buf[:min(cuts)]
                continue
            if self.rx_buf[0] == 0xFE:
                plen = self.rx_buf[1]
                flen = plen + 8
                if len(self.rx_buf) < flen:
                    return packets_out
                raw_pkt = bytes(self.rx_buf[:flen])
                msg_id = raw_pkt[5]
                payload = raw_pkt[6:6 + plen]
                sys_id = raw_pkt[3]
                del self.rx_buf[:flen]
            else:
                plen = self.rx_buf[1]
                incompat = self.rx_buf[2]
                flen = 12 + plen + (13 if (incompat & 0x01) else 0)
                if len(self.rx_buf) < flen:
                    return packets_out
                raw_pkt = bytes(self.rx_buf[:flen])
                msg_id = raw_pkt[7] | (raw_pkt[8] << 8) | (raw_pkt[9] << 16)
                payload = raw_pkt[10:10 + plen]
                sys_id = raw_pkt[5]
                del self.rx_buf[:flen]
            packets_out.append(raw_pkt)
            self.fc_sys_id = sys_id or 1
            if msg_id == 0:
                p = payload.ljust(9, b"\x00")
                custom_mode, _t, _ap, base_mode = struct.unpack("<IBBB", p[:7])
                self.fc_custom_mode = custom_mode
                self.fc_armed = bool(base_mode & 128)
                act = getattr(self, "activity_logger", None)
                if act is not None and self.fd is not None:
                    prev_arm = getattr(self, "_prev_armed", None)
                    prev_mode = getattr(self, "_prev_custom_mode", None)
                    if prev_arm is None or prev_arm != self.fc_armed or prev_mode != self.fc_custom_mode:
                        self._prev_armed = self.fc_armed
                        self._prev_custom_mode = self.fc_custom_mode
                        mode_name = _COPTER_MODES.get(self.fc_custom_mode, f"MODE_{self.fc_custom_mode}")
                        act.log(
                            "PIXHAWK", "RX", "PIXHAWK_UART", "FC_STATE_CHANGE",
                            f"FC {'ARMED' if self.fc_armed else 'DISARMED'} mode={mode_name} alt={self.rel_alt_m:.2f}m",
                            kill_stage=self.kill_stage,
                            data={
                                "armed": self.fc_armed,
                                "mode": mode_name,
                                "custom_mode": self.fc_custom_mode,
                                "rel_alt_m": round(self.rel_alt_m, 2),
                                "gps_sats": self.gps_sats,
                            },
                        )
            elif msg_id == 2:
                p = payload.ljust(12, b"\x00")
                t_unix_us, = struct.unpack("<Q", p[:8])
                if t_unix_us > 1_600_000_000_000_000:
                    self.time_offset_s = (t_unix_us / 1_000_000.0) - time.time()
                    act = getattr(self, "activity_logger", None)
                    if act is not None:
                        act.set_time_offset(self.time_offset_s)
            elif msg_id == 24:
                p = payload.ljust(30, b"\x00")
                _t, lat_i, lon_i, _alt_i = struct.unpack("<Qiii", p[:20])
                self.gps_fix_type = int(p[28])
                sats = p[29]
                self.gps_sats = int(sats)
                if self.gps_fix_type >= 2 and abs(lat_i) > 1000:
                    self.lat_deg = lat_i / 1e7
                    self.lon_deg = lon_i / 1e7
            elif msg_id == 29:
                p = payload.ljust(14, b"\x00")
                _t, p_abs, _pd, t_cdeg = struct.unpack("<Iffh", p[:14])
                if 200.0 <= p_abs <= 1200.0:
                    tc = t_cdeg * 0.01
                    self.baro1_press_temp = (p_abs, tc)
            elif msg_id == 33:
                p = payload.ljust(28, b"\x00")
                _t, lat_i, lon_i, _alt, rel_mm = struct.unpack("<Iiiii", p[:20])
                self.rel_alt_m = rel_mm / 1000.0
                if self.gps_fix_type >= 2 and abs(lat_i) > 1000:
                    self.lat_deg = lat_i / 1e7
                    self.lon_deg = lon_i / 1e7
            elif msg_id == 35:
                p = payload.ljust(22, b"\x00")
                chans = struct.unpack("<8H", p[4:20])
                self.rc_channels[:8] = list(chans)
            elif msg_id == 65:
                p = payload.ljust(42, b"\x00")
                chans = struct.unpack("<18H", p[4:40])
                self.rc_channels[:] = list(chans)
            elif msg_id == 137:
                p = payload.ljust(14, b"\x00")
                _t, p_abs, _pd, t_cdeg = struct.unpack("<Iffh", p[:14])
                if 200.0 <= p_abs <= 1200.0:
                    tc = t_cdeg * 0.01
                    self.baro2_press_temp = (p_abs, tc)
                    self.bme_press_hpa = p_abs
                    if self.bme_temp_c is None:
                        self.bme_temp_c = tc
            elif msg_id == 245:
                p = payload.ljust(2, b"\x00")
                self.landed_state = p[1]
            elif msg_id == 251:
                p = payload.ljust(18, b"\x00")
                _t, val, raw_name = struct.unpack("<If10s", p[:18])
                key = raw_name.split(b"\x00", 1)[0].decode("ascii", errors="ignore")
                if math.isfinite(val):
                    if key == "bme_chip":
                        self.bme_chip_id = int(round(val))
                    elif key == "temp_c":
                        self.bme_temp_c = float(val)
                    elif key == "press_hpa":
                        self.bme_press_hpa = float(val)
                    elif key == "hum_pct":
                        self.bme_hum_pct = max(0.0, min(100.0, float(val)))
            elif msg_id == 12920:
                p = payload.ljust(5, b"\x00")
                t_cdeg, h_cper, _hid = struct.unpack("<hHB", p[:5])
                if t_cdeg != 32767:
                    self.bme_temp_c = t_cdeg * 0.01
                if h_cper != 65535 and 0 <= h_cper <= 10000:
                    self.bme_hum_pct = h_cper * 0.01
        return packets_out

    def close(self) -> None:
        if self.fd is not None:
            old_port = self.port_label
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
            self.port_label = None
            act = getattr(self, "activity_logger", None)
            if act is not None and act.is_feature_connected("pixhawk_uart"):
                act.set_feature_connected("pixhawk_uart", False)
                act.log(
                    "PIXHAWK", "INTERNAL", "PIXHAWK_UART", "FC_UART_DISCONNECTED",
                    f"Pixhawk UART disconnected ({old_port or 'unknown'})",
                    data={"port": old_port},
                )


def _default_evidence_dir() -> str:
    repo = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
    return os.path.join(repo, "evidence_out")


_COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER",
    6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT", 13: "SPORT", 16: "POSHOLD", 17: "BRAKE",
}


class RpiBmeRcCsvLogger:
    """2 Hz spreadsheet-friendly BMP/BME280 CSV logger (local date/time + 0.00-based elapsed timing)."""

    def __init__(self, out_dir: Optional[str] = None, rc_channel: int = 9, hz: float = 2.0) -> None:
        self.out_dir = out_dir or _default_evidence_dir()
        self.rc_channel = max(1, min(18, int(rc_channel)))
        self.period_s = 1.0 / max(0.5, float(hz))
        self.logging_active = False
        self.session_id = 0
        self.last_row_at = 0.0
        self._hold_since: Optional[float] = None
        self._pause_since: Optional[float] = None
        self.file_t0: Optional[float] = None
        self.session_t0: Optional[float] = None
        self.csv_path: Optional[str] = None
        self.summary_path: Optional[str] = None
        self._fp: Optional[Any] = None
        self._writer: Optional[Any] = None
        self._rows_written = 0
        self._start_ist_str = ""
        self._end_ist_str = ""
        self._max_agl_m = 0.0
        self._temps: List[float] = []
        self._press: List[float] = []
        self._hums: List[float] = []
        self._kill_hits = 0

    @staticmethod
    def _ist_now(bridge: Optional[RpiPixhawkUartBridge] = None) -> datetime:
        off = bridge.time_offset_s if (bridge is not None and bridge.time_offset_s is not None) else 0.0
        return datetime.fromtimestamp(time.time() + off, tz=_IST_TZ)

    def _write_summary(self) -> None:
        if not self.summary_path or self._rows_written == 0:
            return
        dur_s = round((self.last_row_at - (self.file_t0 or self.last_row_at)) * 2.0) / 2.0
        def _stats(vals: List[float], unit: str, prec: int = 2) -> str:
            if not vals:
                return "N/A"
            return f"min={min(vals):.{prec}f}{unit} avg={sum(vals)/len(vals):.{prec}f}{unit} max={max(vals):.{prec}f}{unit}"
        lines = [
            "ISDC 2027 Flight Atmospheric & Telemetry Summary (IST UTC+05:30)",
            f"CSV File      : {os.path.basename(self.csv_path or '')}",
            f"Start (IST)   : {self._start_ist_str}",
            f"End (IST)     : {self._end_ist_str}",
            f"Duration      : {dur_s:.1f} s ({self._rows_written} rows, {self.session_id} session(s))",
            f"Max AGL       : {self._max_agl_m:.2f} m ({self._max_agl_m * 3.28084:.2f} ft)",
            f"Temperature   : {_stats(self._temps, ' C', 2)}",
            f"Pressure      : {_stats(self._press, ' hPa', 2)}",
            f"Humidity      : {_stats(self._hums, ' %', 1)}",
            f"Kill Events   : {self._kill_hits}",
        ]
        try:
            with open(self.summary_path, "w", encoding="utf-8") as sf:
                sf.write("\n".join(lines) + "\n")
        except OSError:
            pass

    def _ensure_open(self, cur_now: float, bridge: Optional[RpiPixhawkUartBridge] = None) -> None:
        if self._fp is not None:
            return
        tel_dir = os.path.join(self.out_dir, "Telemetry")
        os.makedirs(tel_dir, exist_ok=True)
        ist_dt = self._ist_now(bridge)
        tag = ist_dt.strftime("%Y-%m-%d_%H-%M-%S_IST")
        self.csv_path = os.path.join(tel_dir, f"Flight_Log_{tag}.csv")
        self.summary_path = os.path.join(tel_dir, f"Flight_Summary_{tag}.txt")
        self.file_t0 = cur_now
        self._fp = open(self.csv_path, "w", newline="", encoding="utf-8", buffering=1)
        self._writer = csv.writer(self._fp)
        self._writer.writerow([
            "ist_time", "elapsed_s", "flight_mode", "armed", "agl_m", "agl_ft",
            "temp_c", "pressure_hpa", "humidity_pct", "dew_point_c", "air_density_kg_m3",
            "baro1_hpa", "baro1_temp_c", "baro2_hpa", "baro2_temp_c",
            "gps_lat", "gps_lon", "kill_state", "kill_stage", "lora_rssi_dbm",
            "sensor_source", "ist_date", "session_id", "rc_ch_pwm",
        ])

    def _want_logging(self, pwm: int, now: float) -> bool:
        if pwm <= 0 or pwm > 2500:
            self._hold_since = None
            self._pause_since = None
            return self.logging_active
        if self.rc_channel != 9:
            return pwm > 1500
        # CH9 rests at ~1500: >=1700 held 200ms starts; <1625 held 1.5s pauses (avoids RC glitch fragmentation)
        if self.logging_active:
            if pwm >= 1625:
                self._pause_since = None
                return True
            if self._pause_since is None:
                self._pause_since = now
            return (now - self._pause_since) < 1.50
        self._pause_since = None
        if pwm >= 1700:
            if self._hold_since is None:
                self._hold_since = now
            return (now - self._hold_since) >= 0.20
        self._hold_since = None
        return False

    def update(
        self,
        bridge: RpiPixhawkUartBridge,
        extra_atmo: Optional[Tuple[Optional[float], Optional[float], Optional[float]]] = None,
        kill_state: str = "UNKNOWN",
        lora_rssi_dbm: Optional[int] = None,
        now: Optional[float] = None,
        bme_chip_override: Optional[int] = None,
    ) -> Optional[str]:
        idx = self.rc_channel - 1
        pwm = bridge.rc_channels[idx] if 0 <= idx < len(bridge.rc_channels) else 1500
        cur_now = time.monotonic() if now is None else now
        active_now = self._want_logging(pwm, cur_now)
        event: Optional[str] = None
        if active_now and not self.logging_active:
            self.logging_active = True
            self.session_id += 1
            self.session_t0 = cur_now
            self.last_row_at = 0.0
            event = f"RPI_BME_LOG_ON_S{self.session_id}"
        elif not active_now and self.logging_active:
            self.logging_active = False
            if self._fp is not None:
                try:
                    self._fp.flush()
                except OSError:
                    pass
            self._write_summary()
            event = f"RPI_BME_LOG_OFF_S{self.session_id}"

        if not self.logging_active:
            return event

        if (cur_now - self.last_row_at) < (self.period_s - 0.02):
            return event
        self.last_row_at = cur_now

        temp_c = bridge.bme_temp_c
        press_hpa = bridge.bme_press_hpa
        hum_pct = bridge.bme_hum_pct
        if extra_atmo is not None:
            et, ep, eh = extra_atmo
            if temp_c is None and et is not None:
                temp_c = et
            if press_hpa is None and ep is not None:
                press_hpa = ep
            if hum_pct is None and eh is not None:
                hum_pct = eh
        used_baro1_fallback = False
        if press_hpa is None and bridge.baro1_press_temp is not None:
            press_hpa = bridge.baro1_press_temp[0]
            if temp_c is None:
                temp_c = bridge.baro1_press_temp[1]
            used_baro1_fallback = True

        self._ensure_open(cur_now, bridge)
        assert self._writer is not None and self._fp is not None
        ist_dt = self._ist_now(bridge)
        ist_date = ist_dt.strftime("%Y-%m-%d")
        ist_time = ist_dt.strftime("%H:%M:%S")
        log_elapsed_raw = (cur_now - self.file_t0) if self.file_t0 is not None else 0.0
        log_elapsed = round(log_elapsed_raw * 2.0) / 2.0
        b1p, b1t = bridge.baro1_press_temp if bridge.baro1_press_temp else ("", "")
        b2p, b2t = bridge.baro2_press_temp if bridge.baro2_press_temp else ("", "")

        air_density = ""
        if temp_c is not None and press_hpa is not None and press_hpa > 10.0:
            rho = (press_hpa * 100.0) / (287.05 * max(50.0, temp_c + 273.15))
            air_density = f"{rho:.4f}"
        dew_point = ""
        if temp_c is not None and hum_pct is not None and 0.5 <= hum_pct <= 99.8:
            g = math.log(hum_pct / 100.0) + (17.625 * temp_c) / (243.04 + temp_c)
            dew_point = f"{(243.04 * g) / (17.625 - g):.2f}"

        chip_eff = bme_chip_override if bme_chip_override in (0x60, 0x58) else bridge.bme_chip_id
        if bme_chip_override == 0x60:
            sensor_src = "RPI_I2C_BME280_0x60"
        elif bme_chip_override == 0x58:
            sensor_src = "RPI_I2C_BMP280_0x58"
        elif chip_eff == 0x60:
            sensor_src = "BME280_0x60"
        elif chip_eff == 0x58:
            sensor_src = "BMP280_0x58"
        elif bridge.baro2_press_temp is not None:
            sensor_src = "BARO2_EXT"
        elif used_baro1_fallback or bridge.baro1_press_temp is not None:
            sensor_src = "BARO1_FC_FALLBACK"
        else:
            sensor_src = "NONE"

        has_gps = bridge.gps_fix_type >= 2 and abs(bridge.lat_deg) > 0.05
        mode_str = _COPTER_MODES.get(bridge.fc_custom_mode, f"MODE_{bridge.fc_custom_mode}")
        self._writer.writerow([
            ist_time,
            f"{log_elapsed:.1f}",
            mode_str,
            "ARMED" if bridge.fc_armed else "DISARMED",
            f"{bridge.rel_alt_m:.2f}",
            f"{bridge.rel_alt_m * 3.28084:.2f}",
            f"{temp_c:.2f}" if temp_c is not None else "",
            f"{press_hpa:.2f}" if press_hpa is not None else "",
            f"{hum_pct:.1f}" if hum_pct is not None else "",
            dew_point,
            air_density,
            f"{b1p:.2f}" if b1p != "" else "",
            f"{b1t:.2f}" if b1t != "" else "",
            f"{b2p:.2f}" if b2p != "" else "",
            f"{b2t:.2f}" if b2t != "" else "",
            f"{bridge.lat_deg:.7f}" if has_gps else "",
            f"{bridge.lon_deg:.7f}" if has_gps else "",
            kill_state,
            bridge.kill_stage,
            str(lora_rssi_dbm) if lora_rssi_dbm is not None else "",
            sensor_src,
            ist_date,
            self.session_id,
            pwm,
        ])
        self._fp.flush()
        self._rows_written += 1
        ist_full = f"{ist_date} {ist_time} IST"
        if not self._start_ist_str:
            self._start_ist_str = ist_full
        self._end_ist_str = ist_full
        self._max_agl_m = max(self._max_agl_m, bridge.rel_alt_m)
        if temp_c is not None:
            self._temps.append(temp_c)
        if press_hpa is not None:
            self._press.append(press_hpa)
        if hum_pct is not None:
            self._hums.append(hum_pct)
        if kill_state == "TRIGGERED":
            self._kill_hits += 1
        if self._rows_written % 20 == 0:
            self._write_summary()
        return event

    def close(self) -> None:
        self._write_summary()
        if self._fp is not None:
            try:
                self._fp.flush()
                self._fp.close()
            except OSError:
                pass
            self._fp = None
            self._writer = None


class _UsbEspKillRxReader:
    """Non-blocking USB serial listener for the airborne ESP32+SX1278 LoRa RX (`ISDC_LORA_RX`)."""

    def __init__(self, exclude_ports_fn=None) -> None:
        self._exclude_ports_fn = exclude_ports_fn or (lambda: set())
        self.fd: Optional[int] = None
        self.port_label: Optional[str] = None
        self.claimed_port: Optional[str] = None
        self.rf_label: str = "none"
        self.freq_mhz: float = 433.2
        self.rx_buf = bytearray()
        self.probe_started_at = 0.0
        self.last_scan = 0.0
        self.last_msg_at = 0.0
        self.probe_queue: List[str] = []
        self.probe_idx = 0
        self.rejected_until: Dict[str, float] = {}

    @staticmethod
    def parse_rx_json(line: str) -> Optional[Dict[str, Any]]:
        s = line.strip()
        if not s.startswith("{"):
            return None
        try:
            obj = json.loads(s)
        except ValueError:
            return None
        if not isinstance(obj, dict) or obj.get("role") != "ISDC_LORA_RX":
            return None
        st = str(obj.get("kill_switch_state", "UNKNOWN")).upper()
        if st not in ("ARMED_OK", "TRIGGERED", "UNKNOWN", "NO_LORA"):
            st = "UNKNOWN"
        try:
            rssi = int(round(float(obj.get("lora_rssi", -127))))
        except (TypeError, ValueError):
            rssi = -127
        try:
            snr = float(obj.get("lora_snr", -20.0))
        except (TypeError, ValueError):
            snr = -20.0
        try:
            freq = float(obj.get("freq_mhz", 433.2))
        except (TypeError, ValueError):
            freq = 433.2
        return {
            "state": st,
            "rssi": rssi,
            "snr": snr,
            "freq_mhz": freq,
            "rf_chip": str(obj.get("rf_chip", "SX1278")),
            "reg42": str(obj.get("reg42", "")),
            "raw": obj,
        }

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
        self.port_label = None
        self.claimed_port = None
        self.rf_label = "none"
        self.rx_buf.clear()

    def _ensure_open(self, now: float) -> None:
        if self.fd is not None:
            if self.claimed_port is None and (now - self.probe_started_at) >= 3.0:
                if self.port_label:
                    self.rejected_until[self.port_label] = now + 6.0
                self.close()
            elif self.claimed_port is not None and self.last_msg_at > 0.0 and (now - self.last_msg_at) > 3.5:
                self.close()
            return

        if self.probe_idx >= len(self.probe_queue):
            if (now - self.last_scan) < 1.5:
                return
            self.last_scan = now
            excluded = {os.path.realpath(p) for p in self._exclude_ports_fn() if p}
            cands: List[str] = []
            for pat in ("/dev/ttyUSB*", "/dev/ttyACM*"):
                for p in sorted(glob.glob(pat)):
                    if os.path.realpath(p) in excluded:
                        continue
                    if self.rejected_until.get(p, 0.0) > now:
                        continue
                    cands.append(p)
            self.probe_queue = cands
            self.probe_idx = 0

        while self.probe_idx < len(self.probe_queue):
            dev = self.probe_queue[self.probe_idx]
            self.probe_idx += 1
            fd = None
            try:
                fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                attrs = termios.tcgetattr(fd)
                attrs[0] = attrs[1] = attrs[3] = 0
                cbaud_mask = getattr(termios, "CBAUD", 0o10017) | getattr(termios, "CRTSCTS", 0)
                attrs[2] = ((attrs[2] & ~cbaud_mask) | termios.CS8 | termios.CREAD | termios.CLOCAL | termios.B115200) & ~getattr(termios, "HUPCL", 0)
                attrs[4] = attrs[5] = termios.B115200
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
                try:
                    tiocm_bits = getattr(termios, "TIOCM_DTR", 0x002) | getattr(termios, "TIOCM_RTS", 0x004)
                    fcntl.ioctl(fd, getattr(termios, "TIOCMBIC", 0x5417), struct.pack("I", tiocm_bits))
                except OSError:
                    pass
                termios.tcflush(fd, termios.TCIFLUSH)
                self.fd = fd
                self.port_label = dev
                self.claimed_port = None
                self.probe_started_at = now
                self.rx_buf.clear()
                return
            except OSError:
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass

    def poll_updates(self, now: Optional[float] = None) -> List[Dict[str, Any]]:
        ts = time.monotonic() if now is None else now
        self._ensure_open(ts)
        if self.fd is None:
            return []
        try:
            r, _, _ = select.select([self.fd], [], [], 0.0)
            if self.fd not in r:
                return []
            chunk = os.read(self.fd, 2048)
            if not chunk:
                return []
            self.rx_buf.extend(chunk)
            if len(self.rx_buf) > 4096:
                del self.rx_buf[:-1024]
            if self.claimed_port is None and (b"\xfd" in chunk or b"\xfe" in chunk) and b"{" not in self.rx_buf:
                if self.port_label:
                    self.rejected_until[self.port_label] = ts + 15.0
                self.close()
                return []
        except OSError:
            self.close()
            return []

        updates: List[Dict[str, Any]] = []
        while b"\n" in self.rx_buf:
            idx = self.rx_buf.find(b"\n")
            raw_line = bytes(self.rx_buf[:idx]).decode("utf-8", errors="ignore")
            del self.rx_buf[:idx + 1]
            parsed = self.parse_rx_json(raw_line)
            if parsed is not None:
                if self.claimed_port is None and self.port_label:
                    self.claimed_port = self.port_label
                    print(
                        f"[ISDC-CAM] Drone ESP32 LoRa RX locked on {self.claimed_port} "
                        f"({parsed['rf_chip']}@{parsed['freq_mhz']:.1f}MHz)",
                        flush=True,
                    )
                self.rf_label = f"{parsed['rf_chip']}@{parsed['freq_mhz']:.1f}(USB:{os.path.basename(self.port_label or '')})"
                self.freq_mhz = parsed["freq_mhz"]
                self.last_msg_at = ts
                parsed["raw_line"] = raw_line.strip()
                parsed["port"] = self.port_label
                updates.append(parsed)
        return updates


class _RpiI2cBmeFallback:
    """Zero-dep RPi `/dev/i2c-1` BME280 (0x60) / BMP280 (0x58) / AHT20 (0x38) driver."""

    def __init__(self, bus: int = 1) -> None:
        self.bus = bus
        self.addr: Optional[int] = None
        self.chip_id: int = 0
        self.cal: Dict[str, int] = {}
        self.last_probe_at = 0.0
        self.last_read_at = 0.0
        self.latest: Optional[Tuple[int, float, Optional[float], Optional[float]]] = None
        self.announced: bool = False

    @staticmethod
    def _i2c_read(fd: int, reg: int, n: int) -> bytes:
        os.write(fd, bytes([reg]))
        return os.read(fd, n)

    @staticmethod
    def _i2c_write(fd: int, reg: int, val: int) -> None:
        os.write(fd, bytes([reg, val]))

    def _probe(self) -> bool:
        path = f"/dev/i2c-{self.bus}"
        if not os.path.exists(path):
            return False
        for addr in (0x76, 0x77):
            fd = None
            try:
                fd = os.open(path, os.O_RDWR)
                fcntl.ioctl(fd, 0x0703, addr)
                cid = self._i2c_read(fd, 0xD0, 1)[0]
                if cid not in (0x60, 0x58):
                    continue
                b1 = self._i2c_read(fd, 0x88, 24)
                t1, t2, t3, p1, p2, p3, p4, p5, p6, p7, p8, p9 = struct.unpack("<HhhHhhhhhhhh", b1)
                cal: Dict[str, int] = {
                    "T1": t1, "T2": t2, "T3": t3,
                    "P1": p1, "P2": p2, "P3": p3, "P4": p4, "P5": p5, "P6": p6, "P7": p7, "P8": p8, "P9": p9,
                }
                if cid == 0x60:
                    cal["H1"] = self._i2c_read(fd, 0xA1, 1)[0]
                    e = self._i2c_read(fd, 0xE1, 7)
                    cal["H2"] = struct.unpack_from("<h", e, 0)[0]
                    cal["H3"] = e[2]
                    h4 = (e[3] << 4) | (e[4] & 0x0F)
                    h5 = (e[5] << 4) | (e[4] >> 4)
                    cal["H4"] = h4 - 4096 if h4 >= 2048 else h4
                    cal["H5"] = h5 - 4096 if h5 >= 2048 else h5
                    cal["H6"] = struct.unpack_from("<b", e, 6)[0]
                    self._i2c_write(fd, 0xF2, 0x01)
                self._i2c_write(fd, 0xF5, 0xA0)
                self._i2c_write(fd, 0xF4, 0x27)
                self.addr = addr
                self.chip_id = cid
                self.cal = cal
                self.announced = False
                print(f"[ISDC-I2C] RPi I2C1 detected 0x{cid:02X} on {path}@0x{addr:02X}", flush=True)
                return True
            except OSError:
                continue
            finally:
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
        # Optional AHT20 (0x38) fallback if no Bosch BME/BMP280 responded
        fd = None
        try:
            fd = os.open(path, os.O_RDWR)
            fcntl.ioctl(fd, 0x0703, 0x38)
            os.write(fd, b"\x71")
            st = os.read(fd, 1)[0]
            if (st & 0x18) != 0x18:
                os.write(fd, b"\xBE\x08\x00")
                time.sleep(0.01)
            self.addr = 0x38
            self.chip_id = 0x38
            self.cal = {}
            self.announced = False
            print(f"[ISDC-I2C] RPi I2C1 detected AHT20 on {path}@0x38", flush=True)
            return True
        except OSError:
            pass
        finally:
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        return False

    def poll(self, now: float) -> Optional[Tuple[int, float, Optional[float], Optional[float]]]:
        if self.addr is None:
            if (now - self.last_probe_at) < 5.0:
                return None
            self.last_probe_at = now
            if not self._probe():
                return None
        if (now - self.last_read_at) < 0.48:
            return None
        self.last_read_at = now
        fd = None
        try:
            fd = os.open(f"/dev/i2c-{self.bus}", os.O_RDWR)
            fcntl.ioctl(fd, 0x0703, self.addr)
            if self.chip_id == 0x38:
                os.write(fd, b"\xAC\x33\x00")
                time.sleep(0.08)
                raw = os.read(fd, 7)
                if len(raw) < 6 or (raw[0] & 0x80):
                    return None
                raw_h = (raw[1] << 12) | (raw[2] << 4) | (raw[3] >> 4)
                raw_t = ((raw[3] & 0x0F) << 16) | (raw[4] << 8) | raw[5]
                hum_pct = max(0.0, min(99.9, (raw_h / 1048576.0) * 100.0))
                temp_c = (raw_t / 1048576.0) * 200.0 - 50.0
                self.latest = (0x38, temp_c, None, hum_pct)
                return self.latest
            raw = self._i2c_read(fd, 0xF7, 8 if self.chip_id == 0x60 else 6)
        except OSError:
            self.addr = None
            self.chip_id = 0
            self.announced = False
            return None
        finally:
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        adc_p = (raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4)
        adc_t = (raw[3] << 12) | (raw[4] << 4) | (raw[5] >> 4)
        c = self.cal
        v1 = (adc_t / 16384.0 - c["T1"] / 1024.0) * c["T2"]
        dt = adc_t / 131072.0 - c["T1"] / 8192.0
        t_fine = v1 + (dt * dt) * c["T3"]
        temp_c = t_fine / 5120.0
        pv1 = (t_fine / 2.0) - 64000.0
        pv2 = pv1 * pv1 * c["P6"] / 32768.0 + pv1 * c["P5"] * 2.0
        pv2 = (pv2 / 4.0) + (c["P4"] * 65536.0)
        pv1 = (1.0 + (c["P3"] * pv1 * pv1 / 524288.0 + c["P2"] * pv1) / 524288.0 / 32768.0) * c["P1"]
        press_hpa: Optional[float] = None
        if pv1 != 0.0:
            p = ((1048576.0 - adc_p) - (pv2 / 4096.0)) * 6250.0 / pv1
            p = p + (c["P9"] * (p / 32768.0) * (p / 65536.0) + p * c["P8"] / 32768.0 + c["P7"]) / 16.0
            press_hpa = p / 100.0
        hum_pct: Optional[float] = None
        if self.chip_id == 0x60 and len(raw) >= 8:
            adc_h = (raw[6] << 8) | raw[7]
            h = t_fine - 76800.0
            h = (adc_h - (c["H4"] * 64.0 + c["H5"] / 16384.0 * h)) * (
                c["H2"] / 65536.0 * (1.0 + c["H6"] / 67108864.0 * h * (1.0 + c["H3"] / 67108864.0 * h))
            )
            h = max(0.0, min(99.9, h * (1.0 - c["H1"] * h / 524288.0)))
            hum_pct = h
        self.latest = (self.chip_id, temp_c, press_hpa, hum_pct)
        return self.latest


class RpiKillMonitor:
    """Combines RPi 5 LoRa RF + Drone USB ESP32 RX + Pixhawk UART (/dev/ttyAMA0) kill enforcement."""

    def __init__(
        self,
        exclude_uart_port: str = "",
        evidence_dir: Optional[str] = None,
        rc_log_channel: int = 9,
        activity_logger: Optional[Any] = None,
    ) -> None:
        self._lock = threading.Lock()
        self._t0 = time.monotonic()
        self.activity_logger = activity_logger if activity_logger is not None else RpiActivityLogger(out_dir=evidence_dir)
        self._spi_disabled = _load_companion_env().get("LORA_DISABLE_SPI", "").strip().lower() in ("1", "true", "yes")
        self.radio = None if self._spi_disabled else probe_rpi5_lora()
        self.last_radio_probe_at = time.monotonic()
        self.last_radio_check_at = time.monotonic()
        self._radio_probing = False
        self._resync_candidate: Optional[Tuple[int, int]] = None
        self.gpio_kill = _DirectGpioKill()
        self.fc_uart = RpiPixhawkUartBridge(exclude_port=exclude_uart_port)
        self.fc_uart.activity_logger = self.activity_logger
        self.usb_rx = _UsbEspKillRxReader(
            exclude_ports_fn=lambda: {self.fc_uart.port_label or "", self.fc_uart.probe_dev or ""}
        )
        self.bme_logger = RpiBmeRcCsvLogger(out_dir=evidence_dir, rc_channel=rc_log_channel, hz=2.0)
        self.i2c_bme = _RpiI2cBmeFallback()
        self._last_relay_logged: Optional[bool] = None
        if self.radio is not None:
            self.activity_logger.set_feature_connected("lora_spi0", True, self.radio.name)
            self.activity_logger.log(
                "LORA", "INTERNAL", "LORA_SPI0", "LORA_SPI_LOCKED",
                f"SPI0 LoRa initialized: {self.radio.name}",
                lora_rf_chip=self.radio.name,
                lora_freq_mhz=self.radio.freq_mhz,
                data={"radio_name": self.radio.name, "freq_mhz": self.radio.freq_mhz},
            )
        if self.gpio_kill.in_pin is not None or self.gpio_kill.out_pin is not None:
            self.activity_logger.set_feature_connected(
                "gpio_kill", True, f"in={self.gpio_kill.in_pin},out={self.gpio_kill.out_pin}"
            )
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_sock.setblocking(False)
        try:
            self.udp_sock.bind(("0.0.0.0", 14555))
        except OSError:
            pass
        self.last_epoch = 0
        self.last_nonce = 0
        self.state = "UNKNOWN"  # ARMED_OK | TRIGGERED | UNKNOWN
        self.rssi_dbm = -120
        self.snr_db = -20.0
        self.freq_mhz = self.radio.freq_mhz if self.radio is not None else 2412.0
        self.last_rx_at = 0.0
        self.last_warn_at = 0.0
        self._mav_seq = 0
        self._last_comp_hb_at = 0.0
        self._last_telem_push_at = 0.0
        self._last_pushed_state = "UNKNOWN"
        self._bg_stop = threading.Event()
        self._bg_thread: Optional[threading.Thread] = None

    def _broadcast_mav(self, msg_id: int, payload: bytes, gcs_sock: socket.socket, gcs_targets: List[str], mav_port: int) -> None:
        sys_id = self.fc_uart.fc_sys_id or 1
        seq = getattr(self, "_mav_seq", 0)
        pkt = pack_mav2(msg_id, payload, seq, sys_id=sys_id, comp_id=191)
        self._mav_seq = (seq + 1) & 0xFF
        # Route onto Pixhawk UART (/dev/ttyAMA0 -> SiK/USB actual telemetry) + UDP :14550 redundancy
        self.fc_uart.write_bytes(pkt)
        for host in gcs_targets:
            try:
                gcs_sock.sendto(pkt, (host, mav_port))
            except OSError:
                pass

    def emit_statustext(self, severity: int, text: str, gcs_sock: socket.socket, gcs_targets: List[str], mav_port: int) -> None:
        msg_b = text[:50].encode("ascii", errors="ignore").ljust(50, b"\x00")
        self._broadcast_mav(253, struct.pack("<B50s", severity, msg_b), gcs_sock, gcs_targets, mav_port)
        act = getattr(self, "activity_logger", None)
        if act is not None:
            act.log(
                "COMMAND", "TX", "MAV_STATUSTEXT", "MAV_STATUSTEXT_TX",
                f"STATUSTEXT(sev={severity}): {text}",
                kill_state=self.state,
                kill_stage=self.fc_uart.kill_stage,
                command=f"STATUSTEXT:{text}",
                data={"severity": severity, "text": text, "gcs_targets": list(gcs_targets), "uart_connected": self.fc_uart.fd is not None},
            )

    def _push_kill_telemetry(self, now: float, gcs_sock: socket.socket, gcs_targets: List[str], mav_port: int) -> None:
        # Register companion route with ArduPilot MAVLink_routing every 1.0 s
        if (now - getattr(self, "_last_comp_hb_at", 0.0)) >= 1.0:
            self._last_comp_hb_at = now
            self._broadcast_mav(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3), gcs_sock, gcs_targets, mav_port)
        usb_rx = getattr(self, "usb_rx", None)
        link_active = (
            self.radio is not None
            or (usb_rx is not None and getattr(usb_rx, "claimed_port", None) is not None)
            or self.last_rx_at > 0.0
        )
        if not link_active:
            return
        state_changed = self.state != getattr(self, "_last_pushed_state", "UNKNOWN")
        if not state_changed and (now - getattr(self, "_last_telem_push_at", 0.0)) < 0.5:
            return
        self._last_telem_push_at = now
        self._last_pushed_state = self.state
        t_ms = int((now - getattr(self, "_t0", now)) * 1000.0) & 0xFFFFFFFF
        k_val = 1.0 if self.state == "TRIGGERED" else (0.5 if self.state == "ARMED_OK" else 0.0)
        for kname, kval in (
            (b"lora_rssi\x00", float(self.rssi_dbm)),
            (b"lora_snr\x00\x00", float(self.snr_db)),
            (b"lora_freq\x00", float(self.freq_mhz)),
            (b"lora_kill\x00", k_val),
        ):
            self._broadcast_mav(251, struct.pack("<If10s", t_ms, kval, kname), gcs_sock, gcs_targets, mav_port)
        if state_changed:
            if self.state == "TRIGGERED":
                self.emit_statustext(1, f"ISDC KILL SWITCH ON (LoRa {self.freq_mhz:.1f}MHz)", gcs_sock, gcs_targets, mav_port)
            elif self.state == "ARMED_OK":
                self.emit_statustext(6, "ISDC KILL SWITCH ARMED_OK", gcs_sock, gcs_targets, mav_port)
            else:
                self.emit_statustext(4, "ISDC KILL LINK LOST (UNKNOWN)", gcs_sock, gcs_targets, mav_port)

    def start_background_loop(self, gcs_sock: socket.socket, get_targets_fn, mav_port: int, hz: float = 50.0) -> None:
        """Poll LoRa RX + UDP :14555 + UART at 50 Hz so camera reads never delay ACKs."""
        if self._bg_thread is not None:
            return
        period = 1.0 / max(10.0, float(hz))

        def _worker() -> None:
            while not self._bg_stop.is_set():
                try:
                    targets = get_targets_fn()
                    self.poll(gcs_sock, targets, mav_port)
                except Exception:
                    pass
                self._bg_stop.wait(period)

        self._bg_thread = threading.Thread(target=_worker, name="isdc-lora-50hz", daemon=True)
        self._bg_thread.start()

    def stop(self) -> None:
        self._bg_stop.set()
        if self._bg_thread is not None:
            self._bg_thread.join(timeout=1.0)
            self._bg_thread = None
        self.gpio_kill.close()
        if getattr(self, "usb_rx", None) is not None:
            self.usb_rx.close()
        self.bme_logger.close()
        self.fc_uart.close()
        act = getattr(self, "activity_logger", None)
        if act is not None:
            act.close()

    def _is_fresh(self, epoch: int, nonce: int, now: Optional[float] = None) -> bool:
        if epoch > self.last_epoch:
            self._resync_candidate = None
            return True
        if epoch == self.last_epoch and nonce > self.last_nonce:
            self._resync_candidate = None
            return True
        # When link was lost (>2.5s) or reset to UNKNOWN, re-sync automatically to a rebooted/new Spotter
        ts = time.monotonic() if now is None else now
        link_lost = (self.last_rx_at <= 0.0) or ((ts - self.last_rx_at) > 2.5) or (self.state == "UNKNOWN")
        if link_lost and epoch > 0:
            if self._resync_candidate is not None and self._resync_candidate[0] == epoch and nonce > self._resync_candidate[1]:
                self._resync_candidate = None
                return True
            self._resync_candidate = (epoch, nonce)
        return False

    def poll(
        self,
        gcs_sock: socket.socket,
        gcs_targets: List[str],
        mav_port: int,
        extra_atmo: Optional[Tuple[Optional[float], Optional[float], Optional[float]]] = None,
    ) -> Tuple[bool, Optional[str]]:
        with self._lock:
            now = time.monotonic()
            killed_edge = False
            alert: Optional[str] = None
            act = getattr(self, "activity_logger", None)

            usb_rx = getattr(self, "usb_rx", None)
            usb_active = bool(usb_rx is not None and usb_rx.claimed_port is not None)
            spi_disabled = bool(getattr(self, "_spi_disabled", False))

            # Auto re-probe LoRa SPI0 only when USB Drone RX ESP32 is not connected and SPI0 isn't disabled
            if (
                not spi_disabled
                and not usb_active
                and self.radio is None
                and not self._radio_probing
                and (now - self.last_radio_probe_at) >= 4.0
            ):
                self.last_radio_probe_at = now
                self._radio_probing = True

                def _bg_probe() -> None:
                    try:
                        r = probe_rpi5_lora()
                        if r is not None:
                            with self._lock:
                                if self.radio is None and not (getattr(self, "usb_rx", None) and self.usb_rx.claimed_port):
                                    self.radio = r
                                    self.freq_mhz = r.freq_mhz
                                    self.last_radio_check_at = time.monotonic()
                                    print(f"[ISDC-CAM] LoRa RF locked live: {r.name}", flush=True)
                                    if act is not None:
                                        act.set_feature_connected("lora_spi0", True, r.name)
                                        act.log(
                                            "LORA", "INTERNAL", "LORA_SPI0", "LORA_SPI_LOCKED",
                                            f"SPI0 LoRa locked live: {r.name}",
                                            lora_rf_chip=r.name,
                                            lora_freq_mhz=r.freq_mhz,
                                            data={"radio_name": r.name, "freq_mhz": r.freq_mhz},
                                        )
                                else:
                                    try:
                                        r.close()
                                    except Exception:
                                        pass
                    finally:
                        self._radio_probing = False

                threading.Thread(target=_bg_probe, name="isdc-lora-probe", daemon=True).start()
            elif self.radio is not None and (now - self.last_radio_check_at) >= 3.0 and (
                self.last_rx_at <= 0.0 or (now - self.last_rx_at) > 2.5
            ):
                self.last_radio_check_at = now
                if not self.radio.ensure_rx_healthy():
                    lost_name = self.radio.name
                    print("[ISDC-CAM] LoRa SPI watchdog lost chip; scheduling re-probe", flush=True)
                    try:
                        self.radio.close()
                    except Exception:
                        pass
                    self.radio = None
                    if act is not None:
                        act.set_feature_connected("lora_spi0", False)
                        act.log(
                            "LORA", "INTERNAL", "LORA_SPI0", "LORA_SPI_LOST",
                            f"SPI0 LoRa watchdog lost {lost_name}",
                            lora_rf_chip=lost_name,
                            data={"radio_name": lost_name},
                        )

            # 0. Optional Direct Physical GPIO Kill Switch
            direct_gpio_killed = self.gpio_kill.poll_triggered()
            if direct_gpio_killed:
                prev = self.state
                self.state = "TRIGGERED"
                self.last_rx_at = now
                if prev != "TRIGGERED":
                    killed_edge = True
                    alert = f"RPi5 GPIO{self.gpio_kill.in_pin} KILL -> 2s HOVER+LAND+DISARM"
                    if act is not None and act.is_feature_connected("gpio_kill"):
                        act.log(
                            "GPIO", "RX", "GPIO_KILL", "GPIO_KILL_TRIGGERED",
                            f"Physical GPIO{self.gpio_kill.in_pin} kill triggered",
                            kill_state=self.state,
                            kill_stage=self.fc_uart.kill_stage,
                            data={"in_pin": self.gpio_kill.in_pin},
                        )

            # 1. SPI0 LoRa RX
            if self.radio is not None:
                pkt = self.radio.poll_rx()
                if pkt is not None:
                    raw, rssi, snr = pkt
                    self.rssi_dbm = rssi
                    self.snr_db = snr
                    decoded = decode_kill_frame(raw)
                    is_fresh = bool(decoded and self._is_fresh(decoded[0], decoded[1], now))
                    if act is not None:
                        if decoded is not None:
                            d_ep, d_nn, d_cmd, d_ack = decoded
                            d_name = kill_cmd_name(d_cmd)
                            act.log(
                                "LORA", "RX", "LORA_SPI0", "LORA_RX_FRAME",
                                f"SPI0 LoRa RX {d_name} (epoch={d_ep} nonce={d_nn} fresh={is_fresh} RSSI={rssi}dBm SNR={snr:.1f}dB)",
                                lora_rf_chip=self.radio.name,
                                lora_freq_mhz=self.radio.freq_mhz,
                                lora_rssi_dbm=rssi,
                                lora_snr_db=snr,
                                kill_state=self.state,
                                command=d_name,
                                data={
                                    "valid": True,
                                    "fresh": is_fresh,
                                    "epoch": d_ep,
                                    "nonce": d_nn,
                                    "cmd": d_cmd,
                                    "cmd_name": d_name,
                                    "ack_flag": d_ack,
                                    "raw_hex": raw.hex(),
                                    "len": len(raw),
                                },
                                now=now,
                            )
                        else:
                            act.log(
                                "LORA", "RX", "LORA_SPI0", "LORA_RX_RAW",
                                f"SPI0 LoRa RX non-KillFrame/invalid packet ({len(raw)}B, RSSI={rssi}dBm SNR={snr:.1f}dB)",
                                lora_rf_chip=self.radio.name,
                                lora_freq_mhz=self.radio.freq_mhz,
                                lora_rssi_dbm=rssi,
                                lora_snr_db=snr,
                                kill_state=self.state,
                                data={"valid": False, "raw_hex": raw.hex(), "len": len(raw)},
                                now=now,
                            )
                    if decoded and is_fresh:
                        epoch, nonce, cmd, _ = decoded
                        self.last_epoch, self.last_nonce = epoch, nonce
                        self.last_rx_at = now
                        prev = self.state
                        if cmd == 0x02:
                            self.state = "TRIGGERED"
                        elif cmd == 0x03:
                            self.state = "ARMED_OK"
                            self.fc_uart.reset_kill_fsm()
                        elif prev != "TRIGGERED":
                            self.state = "ARMED_OK"
                        relay_on = 0 if self.state == "TRIGGERED" else 1
                        ack = encode_kill_ack(epoch, nonce, cmd, rssi, snr, relay_on)
                        self.radio.send_tx(ack)
                        if act is not None:
                            cmd_lbl = kill_cmd_name(cmd)
                            act.log(
                                "LORA", "TX", "LORA_SPI0", "LORA_TX_ACK",
                                f"SPI0 LoRa TX ACK for {cmd_lbl} (epoch={epoch} nonce={nonce} relay_on={relay_on})",
                                lora_rf_chip=self.radio.name,
                                lora_freq_mhz=self.radio.freq_mhz,
                                lora_rssi_dbm=rssi,
                                lora_snr_db=snr,
                                kill_state=self.state,
                                kill_stage=self.fc_uart.kill_stage,
                                command=f"ACK_{cmd_lbl}",
                                data={
                                    "epoch": epoch,
                                    "nonce": nonce,
                                    "cmd": cmd,
                                    "cmd_name": cmd_lbl,
                                    "ack_flag": 0xAA,
                                    "relay_on": relay_on,
                                    "raw_hex": ack.hex(),
                                },
                                now=now,
                            )
                        if self.state == "TRIGGERED" and prev != "TRIGGERED":
                            killed_edge = True
                            alert = f"RPi5 LoRa KILL -> 2s HOVER+LAND+DISARM (RSSI {rssi}dBm)"

            # 1b. Drone ESP32 LoRa RX via USB serial (/dev/ttyUSB* / /dev/ttyACM*)
            if usb_rx is not None:
                prev_claimed = usb_rx.claimed_port
                usb_msgs = usb_rx.poll_updates(now)
                now_claimed = usb_rx.claimed_port
                if act is not None:
                    if prev_claimed is None and now_claimed is not None:
                        act.set_feature_connected("lora_usb", True, usb_rx.rf_label)
                        act.log(
                            "LORA", "INTERNAL", "LORA_USB_ESP32", "LORA_USB_LOCKED",
                            f"USB ESP32 LoRa RX locked on {now_claimed} ({usb_rx.rf_label})",
                            lora_rf_chip=usb_rx.rf_label,
                            lora_freq_mhz=usb_rx.freq_mhz,
                            data={"port": now_claimed, "rf_label": usb_rx.rf_label},
                            now=now,
                        )
                    elif prev_claimed is not None and now_claimed is None:
                        act.set_feature_connected("lora_usb", False)
                        act.log(
                            "LORA", "INTERNAL", "LORA_USB_ESP32", "LORA_USB_LOST",
                            f"USB ESP32 LoRa RX disconnected ({prev_claimed})",
                            data={"port": prev_claimed},
                            now=now,
                        )
                for umsg in usb_msgs:
                    if usb_rx.claimed_port:
                        self.fc_uart.exclude_port = usb_rx.claimed_port
                    self.freq_mhz = umsg["freq_mhz"]
                    self.rssi_dbm = umsg["rssi"]
                    self.snr_db = umsg["snr"]
                    ust = umsg["state"]
                    prev = self.state
                    if ust == "TRIGGERED":
                        self.last_rx_at = now
                        self.state = "TRIGGERED"
                        if prev != "TRIGGERED":
                            killed_edge = True
                            alert = f"Drone ESP32 LoRa KILL -> 2s HOVER+LAND+DISARM (RSSI {self.rssi_dbm}dBm)"
                    elif ust == "ARMED_OK":
                        self.last_rx_at = now
                        if prev == "TRIGGERED":
                            self.fc_uart.reset_kill_fsm()
                        self.state = "ARMED_OK"
                    else:
                        if prev != "UNKNOWN":
                            self.state = "UNKNOWN"
                            self._resync_candidate = None
                            self.fc_uart.reset_kill_fsm()
                    if act is not None:
                        act.log(
                            "LORA", "RX", "LORA_USB_ESP32", "LORA_USB_RX",
                            f"USB LoRa RX {umsg.get('rf_chip', 'SX1278')} state={ust} RSSI={self.rssi_dbm}dBm SNR={self.snr_db:.1f}dB",
                            lora_rf_chip=str(umsg.get("rf_chip", "SX1278")),
                            lora_freq_mhz=self.freq_mhz,
                            lora_rssi_dbm=self.rssi_dbm,
                            lora_snr_db=self.snr_db,
                            kill_state=ust,
                            kill_stage=self.fc_uart.kill_stage,
                            command=ust,
                            data={
                                "port": umsg.get("port") or usb_rx.claimed_port,
                                "reg42": umsg.get("reg42", ""),
                                "raw": umsg.get("raw"),
                                "raw_line": umsg.get("raw_line"),
                            },
                            now=now,
                        )

            # 2. Hotspot UDP :14555 — READ-ONLY status & diagnostic queries only (LoRa RF solely controls kill state)
            while True:
                try:
                    data, addr = self.udp_sock.recvfrom(1024)
                except (BlockingIOError, OSError):
                    break
                if data.startswith(b"{"):
                    try:
                        rf_lbl = (
                            self.radio.name
                            if self.radio is not None
                            else (usb_rx.rf_label if (usb_rx is not None and usb_rx.claimed_port) else "NO_LORA_SPI")
                        )
                        ack_obj = {
                            "ack": True,
                            "transport": "LORA_RF_ONLY",
                            "rf_chip": rf_lbl,
                            "kill_switch_state": self.state,
                            "fc_uart": self.fc_uart.port_label or "none",
                            "kill_stage": self.fc_uart.kill_stage,
                        }
                        ack_js = json.dumps(ack_obj).encode("utf-8")
                        self.udp_sock.sendto(ack_js, addr)
                        if act is not None:
                            req_txt = data.decode("utf-8", errors="ignore").strip()
                            act.log(
                                "LORA", "RX", "UDP_14555", "UDP_14555_QUERY_RX",
                                f"UDP :14555 query from {addr[0]}:{addr[1]}",
                                lora_rf_chip=rf_lbl,
                                kill_state=self.state,
                                kill_stage=self.fc_uart.kill_stage,
                                data={"peer": f"{addr[0]}:{addr[1]}", "request": req_txt},
                                now=now,
                            )
                            act.log(
                                "LORA", "TX", "UDP_14555", "UDP_14555_ACK_TX",
                                f"UDP :14555 ACK sent to {addr[0]}:{addr[1]} (state={self.state})",
                                lora_rf_chip=rf_lbl,
                                kill_state=self.state,
                                kill_stage=self.fc_uart.kill_stage,
                                command="UDP_STATUS_ACK",
                                data={"peer": f"{addr[0]}:{addr[1]}", "response": ack_obj},
                                now=now,
                            )
                    except OSError:
                        pass

            # Link-loss reset: when Spotter goes silent (>2.5s), forget its last state (ARMED_OK or TRIGGERED)
            # and reset the kill FSM so a lost/restarting Spotter never leaves the drone stuck in KILL.
            if not direct_gpio_killed and self.last_rx_at > 0 and (now - self.last_rx_at) > 2.5:
                if self.state != "UNKNOWN":
                    prev_st = self.state
                    print(f"[ISDC-KILL-FSM] Spotter link lost (>2.5s) -> clearing {prev_st} to UNKNOWN", flush=True)
                    self.state = "UNKNOWN"
                    self._resync_candidate = None
                    self.fc_uart.reset_kill_fsm()
                    if act is not None:
                        act.log(
                            "LORA", "INTERNAL", "LORA_LINK", "LORA_LINK_LOST",
                            f"Spotter link lost (>2.5s); cleared {prev_st} -> UNKNOWN",
                            kill_state=self.state,
                            kill_stage=self.fc_uart.kill_stage,
                            data={"previous_state": prev_st},
                            now=now,
                        )

            relay_killed = self.state == "TRIGGERED"
            self.gpio_kill.set_relay_killed(relay_killed)
            if act is not None and self.gpio_kill.out_pin is not None and getattr(self, "_last_relay_logged", None) != relay_killed:
                self._last_relay_logged = relay_killed
                act.log(
                    "GPIO", "TX", "GPIO_KILL", "GPIO_RELAY_SET",
                    f"GPIO{self.gpio_kill.out_pin} relay set killed={relay_killed}",
                    kill_state=self.state,
                    command=f"RELAY_{'CUT' if relay_killed else 'ARM'}",
                    data={"out_pin": self.gpio_kill.out_pin, "killed": relay_killed},
                    now=now,
                )
            if killed_edge or self.state == "TRIGGERED":
                self.fc_uart.trigger_safe_land_kill()

            # Poll & relay Pixhawk /dev/ttyAMA0 MAVLink <-> GCS
            self.fc_uart.poll_forward_to_gcs(gcs_sock, gcs_targets, mav_port)
            self._push_kill_telemetry(now, gcs_sock, gcs_targets, mav_port)
            i2c_reader = getattr(self, "i2c_bme", None)
            prev_i2c_addr = getattr(i2c_reader, "addr", None) if i2c_reader is not None else None
            i2c_sample = i2c_reader.poll(now) if i2c_reader is not None else None
            i2c_chip_ovr: Optional[int] = None
            if act is not None and prev_i2c_addr is not None and (i2c_reader is None or i2c_reader.addr is None):
                act.set_feature_connected("i2c_atmo", False)
                act.log(
                    "SENSOR", "INTERNAL", "I2C_ATMO", "I2C_SENSOR_LOST",
                    f"I2C atmospheric sensor disconnected (0x{prev_i2c_addr:02X})",
                    now=now,
                )
            if i2c_sample is not None:
                cid, it_c, ip_hpa, ih_pct = i2c_sample
                i2c_chip_ovr = cid
                self.fc_uart.bme_chip_id = cid
                self.fc_uart.bme_temp_c = it_c
                if ip_hpa is not None and 200.0 <= ip_hpa <= 1200.0:
                    self.fc_uart.bme_press_hpa = ip_hpa
                    self.fc_uart.baro2_press_temp = (ip_hpa, it_c)
                if ih_pct is not None:
                    self.fc_uart.bme_hum_pct = ih_pct
                if i2c_reader is not None and not getattr(i2c_reader, "announced", True):
                    i2c_reader.announced = True
                    if act is not None:
                        chip_lbl = {0x60: "BME280", 0x58: "BMP280", 0x38: "AHT20"}.get(cid, f"0x{cid:02X}")
                        act.set_feature_connected("i2c_atmo", True, f"{chip_lbl}@0x{i2c_reader.addr:02X}")
                        act.log(
                            "SENSOR", "INTERNAL", "I2C_ATMO", "I2C_SENSOR_DETECTED",
                            f"Detected {chip_lbl} (0x{cid:02X}) on I2C bus {i2c_reader.bus}@0x{i2c_reader.addr:02X}",
                            data={"chip_id": f"0x{cid:02X}", "addr": f"0x{i2c_reader.addr:02X}", "bus": i2c_reader.bus},
                            now=now,
                        )
                    if cid == 0x60:
                        self.emit_statustext(6, f"RPi I2C: BME280 (0x60) P+T+RH @0x{i2c_reader.addr:02X}", gcs_sock, gcs_targets, mav_port)
                    elif cid == 0x58:
                        self.emit_statustext(4, f"RPi I2C: BMP280 (0x58) P+T only - NO RH hardware", gcs_sock, gcs_targets, mav_port)
                    elif cid == 0x38:
                        self.emit_statustext(6, "RPi I2C: AHT20 (0x38) T+RH active", gcs_sock, gcs_targets, mav_port)
                if act is not None:
                    act.log_throttled(
                        "i2c_sample", 5.0,
                        "SENSOR", "RX", "I2C_ATMO", "I2C_SAMPLE",
                        f"I2C sample T={it_c:.2f}C P={f'{ip_hpa:.2f}hPa' if ip_hpa is not None else 'N/A'} RH={f'{ih_pct:.1f}%' if ih_pct is not None else 'N/A'}",
                        require_feature="i2c_atmo",
                        data={
                            "chip_id": f"0x{cid:02X}",
                            "temp_c": round(it_c, 2),
                            "pressure_hpa": round(ip_hpa, 2) if ip_hpa is not None else None,
                            "humidity_pct": round(ih_pct, 1) if ih_pct is not None else None,
                        },
                        now=now,
                    )
                if extra_atmo is None:
                    extra_atmo = (it_c, ip_hpa, ih_pct)
                t_ms = int((now - getattr(self, "_t0", now)) * 1000.0) & 0xFFFFFFFF
                t_cdeg = max(-32768, min(32767, int(round(it_c * 100.0))))
                if ip_hpa is not None and 200.0 <= ip_hpa <= 1200.0:
                    self._broadcast_mav(137, struct.pack("<Iffh", t_ms, ip_hpa, 0.0, t_cdeg), gcs_sock, gcs_targets, mav_port)
                    self._broadcast_mav(251, struct.pack("<If10s", t_ms, ip_hpa, b"press_hpa\x00"), gcs_sock, gcs_targets, mav_port)
                if ih_pct is not None:
                    h_cper = max(0, min(10000, int(round(ih_pct * 100.0))))
                    self._broadcast_mav(12920, struct.pack("<hHB", t_cdeg, h_cper, 0), gcs_sock, gcs_targets, mav_port)
                    self._broadcast_mav(251, struct.pack("<If10s", t_ms, ih_pct, b"hum_pct\x00\x00\x00"), gcs_sock, gcs_targets, mav_port)
                self._broadcast_mav(251, struct.pack("<If10s", t_ms, float(cid), b"bme_chip\x00\x00"), gcs_sock, gcs_targets, mav_port)
                self._broadcast_mav(251, struct.pack("<If10s", t_ms, it_c, b"temp_c\x00\x00\x00\x00"), gcs_sock, gcs_targets, mav_port)
            elif i2c_reader is not None and getattr(i2c_reader, "latest", None) is not None and (now - getattr(i2c_reader, "last_read_at", 0.0)) < 5.0:
                l_cid, lt_c, lp_hpa, lh_pct = i2c_reader.latest
                i2c_chip_ovr = l_cid
                if extra_atmo is None:
                    extra_atmo = (lt_c, lp_hpa, lh_pct)
            log_evt = self.bme_logger.update(
                self.fc_uart,
                extra_atmo=extra_atmo,
                kill_state=self.state,
                lora_rssi_dbm=self.rssi_dbm if self.last_rx_at > 0 else None,
                now=now,
                bme_chip_override=i2c_chip_ovr,
            )
            if log_evt:
                if act is not None:
                    act.log(
                        "SENSOR", "INTERNAL", "BME_CSV_LOGGER", "BME_CSV_SESSION",
                        f"Atmospheric CSV logger event: {log_evt}",
                        data={"event": log_evt, "csv_path": self.bme_logger.csv_path, "session_id": self.bme_logger.session_id},
                        now=now,
                    )
                if alert is None:
                    alert = log_evt
            return self.state == "TRIGGERED", alert

    def status_floats(self) -> Tuple[float, float, float, float]:
        with self._lock:
            k_val = 1.0 if self.state == "TRIGGERED" else (0.5 if self.state == "ARMED_OK" else 0.0)
            return float(self.rssi_dbm), float(self.snr_db), float(self.freq_mhz), k_val


def _companion_pids_running() -> List[int]:
    """Return PIDs of running rpi5_cam_stream.py companion processes (excluding self/parent shell)."""
    ignore = {os.getpid(), os.getppid()}
    pids: List[int] = []
    for entry in glob.glob("/proc/[0-9]*/cmdline"):
        try:
            pid = int(entry.split("/")[2])
            if pid in ignore:
                continue
            with open(entry, "rb") as fh:
                cmd = fh.read().decode("utf-8", errors="ignore")
            if "rpi5_cam_stream.py" in cmd:
                pids.append(pid)
        except (OSError, ValueError):
            continue
    return pids


def _spidev_dump_rst24(hz: int = 500_000) -> Optional[Dict[str, str]]:
    """Read raw SX127x registers [0x42, 0x01, 0x06, 0x09, 0x10] on spidev0.0 with RST=GPIO24."""
    if spidev is None or not os.path.exists("/dev/spidev0.0"):
        return None
    chip_h = None
    if lgpio is not None:
        for idx in (0, 4):
            try:
                chip_h = lgpio.gpiochip_open(idx)
                break
            except Exception:
                pass
    rst_claimed = False
    spi = spidev.SpiDev()
    try:
        if chip_h is not None and lgpio is not None:
            lgpio.gpio_claim_output(chip_h, 24, 1)
            rst_claimed = True
            lgpio.gpio_write(chip_h, 24, 0)
            time.sleep(0.015)
            lgpio.gpio_write(chip_h, 24, 1)
            time.sleep(0.025)
        spi.open(0, 0)
        spi.max_speed_hz = hz
        spi.mode = 0
        regs = (0x42, 0x01, 0x06, 0x09, 0x10)
        return {f"0x{r:02x}": f"0x{spi.xfer2([r, 0x00])[1]:02x}" for r in regs}
    except Exception:
        return None
    finally:
        try:
            spi.close()
        except Exception:
            pass
        if rst_claimed and chip_h is not None:
            _release_gpio(chip_h, 24)
        if chip_h is not None and lgpio is not None:
            try:
                lgpio.gpiochip_close(chip_h)
            except Exception:
                pass


def _bitbang_read_reg42(
    chip_h: int,
    sclk: int,
    mosi: int,
    miso: int,
    cs: int,
    rst: Optional[int] = 24,
) -> Tuple[int, int]:
    """Read SX127x RegVersion (0x42) and RegOpMode (0x01) at ~50 kHz over lgpio bit-bang."""
    claimed: List[int] = []
    try:
        for pin, init_v in ((cs, 1), (sclk, 0), (mosi, 0)):
            lgpio.gpio_claim_output(chip_h, pin, init_v)
            claimed.append(pin)
        lgpio.gpio_claim_input(chip_h, miso, getattr(lgpio, "SET_PULL_NONE", 0))
        claimed.append(miso)
        if rst is not None:
            lgpio.gpio_claim_output(chip_h, rst, 1)
            claimed.append(rst)
            lgpio.gpio_write(chip_h, rst, 0)
            time.sleep(0.015)
            lgpio.gpio_write(chip_h, rst, 1)
            time.sleep(0.025)

        def _xfer_reg(reg: int) -> int:
            lgpio.gpio_write(chip_h, cs, 0)
            time.sleep(0.00001)
            rx = 0
            for tx_byte in (reg & 0x7F, 0x00):
                rx = 0
                for bit in range(7, -1, -1):
                    lgpio.gpio_write(chip_h, mosi, (tx_byte >> bit) & 1)
                    time.sleep(0.00001)
                    lgpio.gpio_write(chip_h, sclk, 1)
                    rx = (rx << 1) | (int(lgpio.gpio_read(chip_h, miso)) & 1)
                    time.sleep(0.00001)
                    lgpio.gpio_write(chip_h, sclk, 0)
            lgpio.gpio_write(chip_h, cs, 1)
            time.sleep(0.00001)
            return rx

        return _xfer_reg(0x42), _xfer_reg(0x01)
    finally:
        for p in claimed:
            _release_gpio(chip_h, p)


def _restore_spi0_pinctrl() -> None:
    """Restore RPi 5 SPI0 kernel pinmux (GPIO 9/10/11 -> ALT0, GPIO 8 -> CS0 output high)."""
    pc = shutil.which("pinctrl")
    if not pc:
        return
    for cmd in (
        [pc, "set", "9", "a0", "pn"],
        [pc, "set", "10", "a0", "pn"],
        [pc, "set", "11", "a0", "pn"],
        [pc, "set", "8", "op", "dh", "pu"],
    ):
        try:
            subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2.0, check=False)
        except Exception:
            pass


def _spidev_wiring_sweep() -> None:
    """Test spidev0.0 across speeds/modes/burst reads without colliding with kernel SPI0 GPIO claims."""
    if spidev is None or not os.path.exists("/dev/spidev0.0"):
        return
    chip_h = None
    if lgpio is not None:
        for idx in (0, 4):
            try:
                chip_h = lgpio.gpiochip_open(idx)
                break
            except Exception:
                pass
    try:
        for rst in (24, 25, 22, None):
            rst_claimed = False
            spi = spidev.SpiDev()
            try:
                if rst is not None and chip_h is not None and lgpio is not None:
                    lgpio.gpio_claim_output(chip_h, rst, 1)
                    rst_claimed = True
                    lgpio.gpio_write(chip_h, rst, 0)
                    time.sleep(0.015)
                    lgpio.gpio_write(chip_h, rst, 1)
                    time.sleep(0.050)
                spi.open(0, 0)
                for hz in (500_000, 100_000):
                    spi.max_speed_hz = hz
                    spi.mode = 0
                    singles = [spi.xfer2([0x42, 0x00])[1] for _ in range(3)]
                    burst = spi.xfer2([0x42] + [0x00] * 6)[1:]
                    print(
                        f"[LORA-WIRING] RST={rst} @{hz // 1000}kHz singles={[hex(x) for x in singles]} "
                        f"burst42={[hex(x) for x in burst]}",
                        flush=True,
                    )
                    if singles[0] == 0x12 and len(singles) >= 2 and singles[1] == 0x2D:
                        print(
                            "[LORA-WIRING] FOUND: 0x12 -> 0x2d auto-increment! NSS/CS (Pin 24 / GPIO 8) is stuck LOW or open.",
                            flush=True,
                        )
            except Exception as exc:
                print(f"[LORA-WIRING] RST={rst} ERR({exc})", flush=True)
            finally:
                try:
                    spi.close()
                except Exception:
                    pass
                if rst_claimed and chip_h is not None and rst is not None:
                    _release_gpio(chip_h, rst)
    finally:
        if chip_h is not None and lgpio is not None:
            try:
                lgpio.gpiochip_close(chip_h)
            except Exception:
                pass


def diag_rpi5_lora_cli(wiring: bool = False) -> int:
    """Run RPi 5 SPI0 + GPIO pull diagnostic and spidev0.0 wiring sweep cleanly."""
    running_pids = _companion_pids_running()
    if running_pids:
        print(f"[LORA-DIAG] WARN: isdc-companion PID(s) {running_pids} active and sharing spidev0.0/GPIO24", flush=True)
        if wiring:
            print("[LORA-DIAG] Stop companion first (`sudo systemctl stop isdc-companion`) before --diag-wiring.", flush=True)
            return 2

    if lgpio is not None:
        try:
            h = lgpio.gpiochip_open(0)
            states = {}
            for pin in (4, 5, 7, 17, 22, 24, 25, 27):
                try:
                    lgpio.gpio_claim_input(h, pin, getattr(lgpio, "SET_PULL_NONE", 0))
                    states[pin] = lgpio.gpio_read(h, pin)
                    _release_gpio(h, pin)
                except Exception as exc:
                    states[pin] = f"BUSY({exc})"
            lgpio.gpiochip_close(h)
            print("[LORA-DIAG] RPi5 idle levels:", ", ".join(f"GPIO{p}={v}" for p, v in states.items()), flush=True)
        except Exception as exc:
            print(f"[LORA-DIAG] GPIO chip error: {exc}", flush=True)

    for hz in (500_000, 100_000):
        dump = _spidev_dump_rst24(hz=hz)
        if dump is not None:
            print(f"[LORA-DIAG] spidev0.0 RST=24 @ {hz // 1000}kHz: {dump}", flush=True)

    r = probe_rpi5_lora()
    if r is not None:
        print(f"[LORA-DIAG] PASS: locked {r.name} (reg42=0x{r._rreg(0x42):02x}, op01=0x{r._rreg(0x01):02x})", flush=True)
        r.close()
        return 0

    if wiring:
        _spidev_wiring_sweep()

    print("[LORA-DIAG] FAIL: no SX1278 answered 0x12/0x22 on SPI0 (check 3.3V/GND/MOSI/MISO/SCLK/CE0/RST24)", flush=True)
    return 1


if __name__ == "__main__":
    import sys as _sys
    if "--diag-wiring" in _sys.argv:
        raise SystemExit(diag_rpi5_lora_cli(wiring=True))
    if "--diag-lora" in _sys.argv:
        raise SystemExit(diag_rpi5_lora_cli(wiring=False))
