#!/usr/bin/env python3
"""Raspberry Pi 5 Airborne LoRa (SX1278/SX1262 SPI0 + UDP :14555) & Pixhawk UART Kill Bridge."""

import csv
import glob
import json
import math
import os
import select
import socket
import struct
import termios
import threading
import time
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Tuple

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
                    time.sleep(0.02)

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
        self.tx_seq = 0
        self.fc_sys_id = 1
        self.fc_armed = False
        self.fc_custom_mode = 0
        self.landed_state = 0  # MAV_LANDED_STATE_ON_GROUND = 1
        self.rel_alt_m = 0.0
        self.gps_sats = 0
        self.lat_deg = 0.0
        self.lon_deg = 0.0
        self.rc_channels = [1500] * 8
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

            if has_valid_mavlink_packet(bytes(self.probe_buf)):
                self.fd = self.probe_fd
                self.port_label = self.probe_dev
                self.baud = self.probe_baud
                self.rx_buf.extend(self.probe_buf)
                self.probe_fd = None
                self.probe_buf.clear()
                self.last_rx_at = now
                print(f"[ISDC-FC-UART] Pixhawk detected on {self.port_label} @ {self.baud}", flush=True)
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
                attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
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

    def reset_kill_fsm(self) -> None:
        if self.kill_stage != "IDLE":
            print(f"[ISDC-KILL-FSM] RESET {self.kill_stage} -> IDLE", flush=True)
        self.kill_stage = "IDLE"
        self.land_started_at = 0.0

    def step_safe_kill(self) -> None:
        if self.fd is None or self.kill_stage == "IDLE":
            return
        now = time.monotonic()
        if self.kill_stage == "HOVER_WAIT":
            if (now - self.kill_started_at) >= 2.0:
                self.kill_stage = "LAND_SENT"
                self.land_started_at = now
                self.last_stage_tx = 0.0
                print("[ISDC-KILL-FSM] STAGE=LAND_SENT (mode=9)", flush=True)
                self.write_bytes(build_cmd_long(176, 1.0, 9.0, self.tx_seq, self.fc_sys_id))  # LAND(9)
                self.tx_seq = (self.tx_seq + 1) & 0xFF
                self.last_stage_tx = now
            elif (now - self.last_stage_tx) >= 0.4:
                self.last_stage_tx = now
                self.write_bytes(build_cmd_long(176, 1.0, self.hover_mode_id, self.tx_seq, self.fc_sys_id))
                self.tx_seq = (self.tx_seq + 1) & 0xFF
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
            elif (now - self.last_stage_tx) >= 0.4:
                self.last_stage_tx = now
                self.write_bytes(build_cmd_long(176, 1.0, 9.0, self.tx_seq, self.fc_sys_id))  # MAV_CMD_DO_SET_MODE -> LAND(9)
                self.tx_seq = (self.tx_seq + 1) & 0xFF
        elif self.kill_stage == "DISARM_SENT":
            if not self.fc_armed:
                return
            if (now - self.last_stage_tx) >= 0.4:
                self.last_stage_tx = now
                self.write_bytes(build_cmd_long(400, 0.0, 0.0, self.tx_seq, self.fc_sys_id))  # MAV_CMD_COMPONENT_ARM_DISARM -> Disarm
                self.tx_seq = (self.tx_seq + 1) & 0xFF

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
            elif msg_id == 24:
                p = payload.ljust(30, b"\x00")
                _t, _ft, lat_i, lon_i = struct.unpack("<Qiii", p[:20])
                sats = p[29]
                self.gps_sats = int(sats)
                if abs(lat_i) > 1000:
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
                if abs(lat_i) > 1000:
                    self.lat_deg = lat_i / 1e7
                    self.lon_deg = lon_i / 1e7
            elif msg_id == 35:
                p = payload.ljust(22, b"\x00")
                chans = struct.unpack("<8H", p[4:20])
                self.rc_channels = list(chans)
            elif msg_id == 65:
                p = payload.ljust(42, b"\x00")
                chans = struct.unpack("<8H", p[4:20])
                self.rc_channels = list(chans)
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
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
            self.port_label = None


def _default_evidence_dir() -> str:
    repo = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
    return os.path.join(repo, "evidence_out")


class RpiBmeRcCsvLogger:
    """2 Hz RC-toggled (default CH7 > 1500) BME280 CSV logger stored locally on RPi 5."""

    def __init__(self, out_dir: Optional[str] = None, rc_channel: int = 7, hz: float = 2.0) -> None:
        self.out_dir = out_dir or _default_evidence_dir()
        self.rc_channel = max(1, min(8, int(rc_channel)))
        self.period_s = 1.0 / max(0.5, float(hz))
        self.logging_active = False
        self.session_id = 0
        self.last_row_at = 0.0
        self.t0 = time.monotonic()
        self.csv_path: Optional[str] = None
        self._fp: Optional[Any] = None
        self._writer: Optional[Any] = None

    def _ensure_open(self) -> None:
        if self._fp is not None:
            return
        os.makedirs(self.out_dir, exist_ok=True)
        tag = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(self.out_dir, f"rpi_bme_rc_{tag}.csv")
        self._fp = open(self.csv_path, "w", newline="", encoding="utf-8", buffering=1)
        self._writer = csv.writer(self._fp)
        self._writer.writerow([
            "utc_time", "elapsed_s", "session_id", "rc_ch_pwm", "armed",
            "gps_lat", "gps_lon", "agl_m", "agl_ft",
            "bme_temp_c", "bme_pressure_hpa", "bme_humidity_pct",
            "baro1_pressure_hpa", "baro1_temp_c", "baro2_pressure_hpa", "baro2_temp_c", "bme_chip_id",
        ])

    def update(self, bridge: RpiPixhawkUartBridge, extra_atmo: Optional[Tuple[Optional[float], Optional[float], Optional[float]]] = None) -> Optional[str]:
        pwm = bridge.rc_channels[self.rc_channel - 1]
        active_now = pwm > 1500
        event: Optional[str] = None
        if active_now and not self.logging_active:
            self.logging_active = True
            self.session_id += 1
            self.last_row_at = 0.0
            event = f"RPI_BME_LOG_ON_S{self.session_id}"
        elif not active_now and self.logging_active:
            self.logging_active = False
            event = f"RPI_BME_LOG_OFF_S{self.session_id}"

        if not self.logging_active:
            return event

        now = time.monotonic()
        if (now - self.last_row_at) < (self.period_s - 0.02):
            return event
        self.last_row_at = now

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
        if press_hpa is None and bridge.baro1_press_temp is not None:
            press_hpa = bridge.baro1_press_temp[0]
            if temp_c is None:
                temp_c = bridge.baro1_press_temp[1]

        self._ensure_open()
        assert self._writer is not None and self._fp is not None
        b1p, b1t = bridge.baro1_press_temp if bridge.baro1_press_temp else ("", "")
        b2p, b2t = bridge.baro2_press_temp if bridge.baro2_press_temp else ("", "")
        self._writer.writerow([
            datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z",
            f"{now - self.t0:.2f}",
            self.session_id,
            pwm,
            int(bridge.fc_armed),
            f"{bridge.lat_deg:.7f}" if abs(bridge.lat_deg) > 0.05 else "",
            f"{bridge.lon_deg:.7f}" if abs(bridge.lon_deg) > 0.05 else "",
            f"{bridge.rel_alt_m:.2f}",
            f"{bridge.rel_alt_m * 3.28084:.2f}",
            f"{temp_c:.2f}" if temp_c is not None else "",
            f"{press_hpa:.2f}" if press_hpa is not None else "",
            f"{hum_pct:.1f}" if hum_pct is not None else "",
            f"{b1p:.2f}" if b1p != "" else "",
            f"{b1t:.2f}" if b1t != "" else "",
            f"{b2p:.2f}" if b2p != "" else "",
            f"{b2t:.2f}" if b2t != "" else "",
            f"0x{bridge.bme_chip_id:02X}" if bridge.bme_chip_id is not None else "",
        ])
        self._fp.flush()
        return event

    def close(self) -> None:
        if self._fp is not None:
            try:
                self._fp.flush()
                self._fp.close()
            except OSError:
                pass
            self._fp = None
            self._writer = None


class RpiKillMonitor:
    """Combines RPi 5 LoRa RF + Hotspot UDP (:14555) + Pixhawk UART (/dev/ttyAMA0) kill enforcement."""

    def __init__(self, exclude_uart_port: str = "", evidence_dir: Optional[str] = None, rc_log_channel: int = 7) -> None:
        self._lock = threading.Lock()
        self.radio = probe_rpi5_lora()
        self.last_radio_probe_at = time.monotonic()
        self.last_radio_check_at = time.monotonic()
        self._radio_probing = False
        self._resync_candidate: Optional[Tuple[int, int]] = None
        self.gpio_kill = _DirectGpioKill()
        self.fc_uart = RpiPixhawkUartBridge(exclude_port=exclude_uart_port)
        self.bme_logger = RpiBmeRcCsvLogger(out_dir=evidence_dir, rc_channel=rc_log_channel, hz=2.0)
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
        self._bg_stop = threading.Event()
        self._bg_thread: Optional[threading.Thread] = None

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
        self.bme_logger.close()
        self.fc_uart.close()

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

            # Auto re-probe LoRa SPI0 in a background thread every 4s without holding self._lock
            if self.radio is None and not self._radio_probing and (now - self.last_radio_probe_at) >= 4.0:
                self.last_radio_probe_at = now
                self._radio_probing = True

                def _bg_probe() -> None:
                    try:
                        r = probe_rpi5_lora()
                        if r is not None:
                            with self._lock:
                                if self.radio is None:
                                    self.radio = r
                                    self.freq_mhz = r.freq_mhz
                                    self.last_radio_check_at = time.monotonic()
                                    print(f"[ISDC-CAM] LoRa RF locked live: {r.name}", flush=True)
                                else:
                                    try:
                                        r.spi.close()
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
                    print("[ISDC-CAM] LoRa SPI watchdog lost chip; scheduling re-probe", flush=True)
                    try:
                        self.radio.close()
                    except Exception:
                        pass
                    self.radio = None

            # 0. Optional Direct Physical GPIO Kill Switch
            direct_gpio_killed = self.gpio_kill.poll_triggered()
            if direct_gpio_killed:
                prev = self.state
                self.state = "TRIGGERED"
                self.last_rx_at = now
                if prev != "TRIGGERED":
                    killed_edge = True
                    alert = f"RPi5 GPIO{self.gpio_kill.in_pin} KILL -> 2s HOVER+LAND+DISARM"

            # 1. SPI0 LoRa RX
            if self.radio is not None:
                pkt = self.radio.poll_rx()
                if pkt is not None:
                    raw, rssi, snr = pkt
                    self.rssi_dbm = rssi
                    self.snr_db = snr
                    decoded = decode_kill_frame(raw)
                    if decoded and self._is_fresh(decoded[0], decoded[1], now):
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
                        ack = encode_kill_ack(epoch, nonce, cmd, rssi, snr, 0 if self.state == "TRIGGERED" else 1)
                        self.radio.send_tx(ack)
                        if self.state == "TRIGGERED" and prev != "TRIGGERED":
                            killed_edge = True
                            alert = f"RPi5 LoRa KILL -> 2s HOVER+LAND+DISARM (RSSI {rssi}dBm)"

            # 2. Hotspot UDP :14555 — READ-ONLY status & diagnostic queries only (LoRa RF solely controls kill state)
            while True:
                try:
                    data, addr = self.udp_sock.recvfrom(1024)
                except (BlockingIOError, OSError):
                    break
                if data.startswith(b"{"):
                    try:
                        ack_js = json.dumps({
                            "ack": True,
                            "transport": "LORA_RF_ONLY",
                            "rf_chip": self.radio.name if self.radio is not None else "NO_LORA_SPI",
                            "kill_switch_state": self.state,
                            "fc_uart": self.fc_uart.port_label or "none",
                            "kill_stage": self.fc_uart.kill_stage,
                        }).encode("utf-8")
                        self.udp_sock.sendto(ack_js, addr)
                    except OSError:
                        pass

            # Link-loss reset: when Spotter goes silent (>2.5s), forget its last state (ARMED_OK or TRIGGERED)
            # and reset the kill FSM so a lost/restarting Spotter never leaves the drone stuck in KILL.
            if not direct_gpio_killed and self.last_rx_at > 0 and (now - self.last_rx_at) > 2.5:
                if self.state != "UNKNOWN":
                    print(f"[ISDC-KILL-FSM] Spotter link lost (>2.5s) -> clearing {self.state} to UNKNOWN", flush=True)
                    self.state = "UNKNOWN"
                    self._resync_candidate = None
                    self.fc_uart.reset_kill_fsm()

            self.gpio_kill.set_relay_killed(self.state == "TRIGGERED")
            if killed_edge or self.state == "TRIGGERED":
                self.fc_uart.trigger_safe_land_kill()

            # Poll & relay Pixhawk /dev/ttyAMA0 MAVLink <-> GCS
            self.fc_uart.poll_forward_to_gcs(gcs_sock, gcs_targets, mav_port)
            log_evt = self.bme_logger.update(self.fc_uart, extra_atmo=extra_atmo)
            if log_evt and alert is None:
                alert = log_evt
            return self.state == "TRIGGERED", alert

    def status_floats(self) -> Tuple[float, float, float, float]:
        with self._lock:
            k_val = 1.0 if self.state == "TRIGGERED" else (0.5 if self.state == "ARMED_OK" else 0.0)
            return float(self.rssi_dbm), float(self.snr_db), float(self.freq_mhz), k_val


def diag_rpi5_lora_cli() -> int:
    """Run one clean RPi 5 SPI0 + GPIO pull diagnostic and report hardware detection."""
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
            print("[LORA-DIAG] RPi5 idle levels:", ", ".join(f"GPIO{p}={v}" for p, v in states.items()))
        except Exception as exc:
            print(f"[LORA-DIAG] GPIO chip error: {exc}")
    r = probe_rpi5_lora()
    if r is not None:
        print(f"[LORA-DIAG] PASS: locked {r.name} (reg42=0x{r._rreg(0x42):02x}, op01=0x{r._rreg(0x01):02x})")
        r.close()
        return 0
    print("[LORA-DIAG] FAIL: no SX1278 answered 0x12/0x22 on SPI0 (check 3.3V/GND/MOSI/MISO/SCLK/CE0/RST24)")
    return 1


if __name__ == "__main__":
    import sys as _sys
    if "--diag-lora" in _sys.argv:
        raise SystemExit(diag_rpi5_lora_cli())
