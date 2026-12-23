#!/usr/bin/env python3
"""Safe zero-dependency helper to deploy BME280/BMP280 Lua script onto Pixhawk via isdc-gcs or MAVFTP."""

import argparse
import os
import shutil
import subprocess
import sys


def find_gcs_binary() -> str:
    for cand in (
        shutil.which("isdc-gcs"),
        "/mnt/c/D Folder/Projects/isdc_2027_win/target/release/isdc-gcs.exe",
        os.path.expanduser("~/isdc_2027/gcs/target/release/isdc-gcs"),
    ):
        if cand and os.path.isfile(cand):
            return cand
    return ""


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Safely back up FC params, upload bme280_atmo.lua via MAVFTP, and enable SCR_ENABLE=1."
    )
    ap.add_argument("--serial", default="", help="Serial port (e.g. COM19 or /dev/ttyACM0)")
    ap.add_argument("--baud", default="auto", help="Baud rate (auto, 115200, 57600, 921600)")
    ap.add_argument("--udp-port", type=int, default=14550, help="MAVLink UDP port if not using USB")
    ap.add_argument("--reboot", action="store_true", help="Reboot Pixhawk safely after upload and verify live values")
    args = ap.parse_args()

    bin_path = find_gcs_binary()
    if not bin_path:
        print(
            "[ERR] isdc-gcs binary not found. Build with `cargo build --release --bin isdc-gcs` "
            "or deploy inside the GUI (Bench & Logs -> Health & Logs).",
            file=sys.stderr,
        )
        return 1

    cmd = [bin_path, "--bench-mode", "--deploy-bme280"]
    if args.serial:
        cmd.extend(["--serial", args.serial, "--baud", str(args.baud)])
    else:
        cmd.extend(["--udp-port", str(args.udp_port)])
    if args.reboot:
        cmd.append("--reboot")

    print("Running:", " ".join(cmd))
    return subprocess.call(cmd)


if __name__ == "__main__":
    raise SystemExit(main())
