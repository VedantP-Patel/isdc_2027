#!/usr/bin/env python3
"""Standalone Kill Switch (2s Hover -> Land -> Disarm) + RC CH7 Toggled 2 Hz BME280 CSV Logger.

Works directly with Pixhawk + optional ESP32 USB/UART on Windows (`COMx`) or Raspberry Pi (`/dev/serial0`),
even without running ROS 2 or the full GCS.
Install deps if standalone: `pip install pymavlink pyserial`
"""

import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime, timezone
from typing import Optional

import serial
from pymavlink import mavutil


def compute_physics(temp_c: Optional[float], press_hpa: Optional[float], hum_pct: Optional[float]):
    rho = ""
    dp = ""
    if temp_c is not None and press_hpa is not None and press_hpa > 10.0:
        rho = f"{(press_hpa * 100.0) / (287.05 * max(50.0, temp_c + 273.15)):.4f}"
    if temp_c is not None and hum_pct is not None and 0.5 <= hum_pct <= 99.8:
        g = math.log(hum_pct / 100.0) + (17.625 * temp_c) / (243.04 + temp_c)
        dp = f"{(243.04 * g) / (17.625 - g):.2f}"
    return rho, dp


def send_set_mode(pix: mavutil.mavfile, custom_mode: int) -> None:
    pix.mav.command_long_send(
        pix.target_system,
        pix.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE,
        0,
        1.0,
        float(custom_mode),
        0.0, 0.0, 0.0, 0.0, 0.0,
    )


def send_disarm(pix: mavutil.mavfile) -> None:
    pix.mav.command_long_send(
        pix.target_system,
        pix.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Standalone 2s-Hover Kill + RC CH7 2 Hz BME280 CSV Logger")
    ap.add_argument("--pix-port", default="/dev/ttyAMA0", help="Pixhawk port (e.g. COM9, /dev/ttyAMA0, /dev/ttyACM0)")
    ap.add_argument("--pix-baud", type=int, default=115200)
    ap.add_argument("--esp-port", default="", help="Optional ESP32 serial port (e.g. COM6 or /dev/ttyUSB0)")
    ap.add_argument("--esp-baud", type=int, default=115200)
    ap.add_argument("--rc-chan", type=int, default=7, help="RC channel (1..8) >1500 to toggle logging (default 7)")
    ap.add_argument("--hz", type=float, default=2.0, help="CSV logging rate in Hz (default 2.0)")
    ap.add_argument("--hover-sec", type=float, default=2.0, help="Hover duration before LAND on kill (default 2.0s)")
    ap.add_argument("--out-dir", default="", help="Output directory (defaults beside script)")
    args = ap.parse_args()

    out_dir = args.out_dir or os.path.dirname(os.path.abspath(__file__))
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, datetime.now().strftime("bme_rc_%Y%m%d_%H%M%S.csv"))

    esp: Optional[serial.Serial] = None
    pix = None
    fp = None
    try:
        if args.esp_port:
            esp = serial.Serial(args.esp_port, args.esp_baud, timeout=0.01)
        pix = mavutil.mavlink_connection(args.pix_port, baud=args.pix_baud)
    except Exception as exc:
        print(f"Serial port error: {exc}", file=sys.stderr)
        print("Close Mission Planner / QGC / competing apps using the port and retry.", file=sys.stderr)
        if esp and esp.is_open:
            esp.close()
        return 1

    print(f"Waiting for Pixhawk heartbeat on {args.pix_port} @ {args.pix_baud}...")
    pix.wait_heartbeat()
    pix.mav.request_data_stream_send(
        pix.target_system,
        pix.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        4,
        1,
    )

    fp = open(csv_path, "w", newline="", encoding="utf-8", buffering=1)
    writer = csv.writer(fp)
    writer.writerow([
        "utc_time", "elapsed_s", "session_id", "rc_ch_pwm", "flight_mode", "armed",
        "gps_lat", "gps_lon", "agl_m", "agl_ft",
        "temp_c", "humidity_pct", "pressure_hpa", "air_density_kg_m3", "dew_point_c",
        "baro1_pressure_hpa", "baro1_temp_c", "baro2_pressure_hpa", "baro2_temp_c", "source",
    ])

    period_s = 1.0 / max(0.5, args.hz)
    t0 = time.monotonic()
    last_log_at = 0.0
    logging_on = False
    session_id = 0
    rc_pwm = 1500

    kill_stage = "IDLE"  # IDLE | HOVER_WAIT | LAND_SENT | DISARM_SENT | LANDED
    kill_t0 = 0.0
    land_t0 = 0.0
    last_cmd_tx = 0.0
    hover_mode = 2
    gps_sats = 0
    landed_state = 0
    rel_alt_m = 0.0
    lat_deg = 0.0
    lon_deg = 0.0

    temp_c: Optional[float] = None
    press_hpa: Optional[float] = None
    hum_pct: Optional[float] = None
    baro1 = None
    baro2 = None
    src_lbl = "MAVLINK"

    print(f"Ready! Logging CH{args.rc_chan} > 1500 at {args.hz:.1f} Hz -> {csv_path}")
    try:
        while True:
            while (msg := pix.recv_match(blocking=False)) is not None:
                mtype = msg.get_type()
                if mtype == "RC_CHANNELS":
                    rc_pwm = int(getattr(msg, f"chan{args.rc_chan}_raw", 1500))
                    want_on = rc_pwm > 1500
                    if want_on and not logging_on:
                        logging_on = True
                        session_id += 1
                        last_log_at = 0.0
                        print(f"[BME] Logging STARTED (Session {session_id}, CH{args.rc_chan}={rc_pwm})")
                    elif not want_on and logging_on:
                        logging_on = False
                        print(f"[BME] Logging STOPPED (Session {session_id}, CH{args.rc_chan}={rc_pwm})")
                elif mtype == "GPS_RAW_INT":
                    gps_sats = int(msg.satellites_visible)
                elif mtype == "GLOBAL_POSITION_INT":
                    rel_alt_m = msg.relative_alt / 1000.0
                    lat_deg = msg.lat / 1e7
                    lon_deg = msg.lon / 1e7
                elif mtype == "EXTENDED_SYS_STATE":
                    landed_state = int(msg.landed_state)
                elif mtype == "SCALED_PRESSURE":
                    baro1 = (float(msg.press_abs), float(msg.temperature) * 0.01)
                    if press_hpa is None:
                        press_hpa = baro1[0]
                    if temp_c is None:
                        temp_c = baro1[1]
                elif mtype in ("SCALED_PRESSURE2", "SCALED_PRESSURE3"):
                    baro2 = (float(msg.press_abs), float(msg.temperature) * 0.01)
                    press_hpa = baro2[0]
                    if temp_c is None:
                        temp_c = baro2[1]
                elif mtype == "HYGROMETER_SENSOR":
                    if msg.temperature != 32767:
                        temp_c = float(msg.temperature) * 0.01
                    if msg.humidity != 65535 and msg.humidity <= 10000:
                        hum_pct = float(msg.humidity) * 0.01
                elif mtype == "NAMED_VALUE_FLOAT":
                    k = str(msg.name).rstrip("\x00")
                    if k == "temp_c":
                        temp_c = float(msg.value)
                    elif k == "press_hpa":
                        press_hpa = float(msg.value)
                    elif k == "hum_pct":
                        hum_pct = max(0.0, min(100.0, float(msg.value)))

            if esp is not None and esp.in_waiting > 0:
                line = esp.readline().decode(errors="ignore").strip()
                if line == "KILL" or '"TRIGGERED"' in line:
                    if kill_stage == "IDLE":
                        hover_mode = 5 if gps_sats >= 6 else 2
                        kill_stage = "HOVER_WAIT"
                        kill_t0 = time.monotonic()
                        last_cmd_tx = 0.0
                        print(f"[KILL] Triggered -> 2s Hover (mode={hover_mode}) -> LAND -> DISARM")
                    esp.write((kill_stage + "\n").encode())
                elif line.startswith("DATA,"):
                    try:
                        vals = [float(v) for v in line.split(",")[1:]]
                        if len(vals) == 3:
                            temp_c, hum_pct, press_hpa = vals
                            src_lbl = "ESP_DATA"
                    except ValueError:
                        pass

            now = time.monotonic()
            armed = bool(pix.motors_armed())
            if kill_stage == "HOVER_WAIT":
                if (now - kill_t0) >= args.hover_sec:
                    kill_stage = "LAND_SENT"
                    land_t0 = now
                    last_cmd_tx = now
                    send_set_mode(pix, 9)
                    print("[KILL] 2s Hover complete -> LAND (9)")
                elif (now - last_cmd_tx) >= 0.4:
                    last_cmd_tx = now
                    send_set_mode(pix, hover_mode)
            elif kill_stage == "LAND_SENT":
                le = now - land_t0
                if le >= 0.35 and (landed_state == 1 or (not armed and le >= 0.6) or (rel_alt_m <= 0.25 and le >= 1.8)):
                    kill_stage = "DISARM_SENT"
                    last_cmd_tx = now
                    send_disarm(pix)
                    print("[KILL] Touchdown confirmed -> DISARM")
                elif (now - last_cmd_tx) >= 0.4:
                    last_cmd_tx = now
                    send_set_mode(pix, 9)
            elif kill_stage == "DISARM_SENT":
                if not armed:
                    kill_stage = "LANDED"
                    print("[KILL] Disarmed cleanly.")
                elif (now - last_cmd_tx) >= 0.4:
                    last_cmd_tx = now
                    send_disarm(pix)

            if logging_on and (now - last_log_at) >= (period_s - 0.01):
                last_log_at = now
                rho, dp = compute_physics(temp_c, press_hpa, hum_pct)
                b1p, b1t = (f"{baro1[0]:.2f}", f"{baro1[1]:.2f}") if baro1 else ("", "")
                b2p, b2t = (f"{baro2[0]:.2f}", f"{baro2[1]:.2f}") if baro2 else ("", "")
                writer.writerow([
                    datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z",
                    f"{now - t0:.2f}",
                    session_id,
                    rc_pwm,
                    str(getattr(pix, "flightmode", "")),
                    int(armed),
                    f"{lat_deg:.7f}" if abs(lat_deg) > 0.05 else "",
                    f"{lon_deg:.7f}" if abs(lon_deg) > 0.05 else "",
                    f"{rel_alt_m:.2f}",
                    f"{rel_alt_m * 3.28084:.2f}",
                    f"{temp_c:.2f}" if temp_c is not None else "",
                    f"{hum_pct:.1f}" if hum_pct is not None else "",
                    f"{press_hpa:.2f}" if press_hpa is not None else "",
                    rho,
                    dp,
                    b1p, b1t, b2p, b2t,
                    src_lbl,
                ])
                fp.flush()

            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\nStopping logger...")
    finally:
        if esp and esp.is_open:
            esp.close()
        if pix:
            pix.close()
        if fp:
            fp.close()
        print(f"Closed cleanly. CSV saved at {csv_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
