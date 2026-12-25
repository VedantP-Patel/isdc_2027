#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

ROLE="${1:-}"
CHIP="${2:-}"
PORT="${3:-}"

if [ -z "$ROLE" ] || [ -z "$CHIP" ] || [ -z "$PORT" ]; then
    echo "Usage: $0 <esp32-kill-tx|esp32-kill-rx|esp32-rf-scanner> <esp32dev|esp32s3> <serial-port>"
    echo "Example: $0 esp32-kill-tx esp32s3 /dev/ttyACM0"
    exit 1
fi

TARGET_CHIP="esp32"
BOOT_OFFSET="0x1000"
if [ "$CHIP" = "esp32s3" ]; then
    TARGET_CHIP="esp32s3"
    BOOT_OFFSET="0x0"
fi

if ! python3 -m esptool version >/dev/null 2>&1; then
    python3 -m pip install --upgrade esptool
fi

MERGED="$HERE/${ROLE}-${CHIP}-merged.bin"
APP="$HERE/${ROLE}-${CHIP}-firmware.bin"
BOOT="$HERE/${ROLE}-${CHIP}-bootloader.bin"
PART="$HERE/${ROLE}-${CHIP}-partitions.bin"

if [ -f "$MERGED" ]; then
    python3 -m esptool --chip "$TARGET_CHIP" --port "$PORT" --baud 460800 write_flash -z 0x0 "$MERGED"
elif [ -f "$APP" ] && [ -f "$BOOT" ] && [ -f "$PART" ]; then
    python3 -m esptool --chip "$TARGET_CHIP" --port "$PORT" --baud 460800 write_flash -z \
        "$BOOT_OFFSET" "$BOOT" 0x8000 "$PART" 0x10000 "$APP"
elif [ -f "$APP" ]; then
    python3 -m esptool --chip "$TARGET_CHIP" --port "$PORT" --baud 460800 write_flash -z 0x10000 "$APP"
else
    echo "[ERROR] Firmware binary not found for $ROLE ($CHIP) in $HERE"
    exit 1
fi

echo "[OK] Flashed $ROLE ($CHIP) on $PORT"
