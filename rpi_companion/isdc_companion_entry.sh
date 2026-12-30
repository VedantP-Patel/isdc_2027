#!/usr/bin/env bash
# Headless RPi 5 companion entrypoint executed by systemd (isdc-companion.service).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
if [ -f "$SCRIPT_DIR/VERSION" ] || [ ! -d "$REPO_DIR/rpi_companion" ]; then
  REPO_DIR="$SCRIPT_DIR"
fi
export ISDC_REPO_DIR="$REPO_DIR"
ENV_FILE="/etc/isdc/companion.env"
if [ -f "$ENV_FILE" ]; then
  # shellcheck source=/dev/null
  source "$ENV_FILE"
fi

SINGLE_CAMERA_ROLE="${SINGLE_CAMERA_ROLE:-front}"
CAM_W="${CAM_W:-640}"
CAM_H="${CAM_H:-480}"
CAM_FPS="${CAM_FPS:-15}"
JPEG_QUALITY="${JPEG_QUALITY:-55}"
GCS_HOST="${GCS_HOST:-auto}"

# Disable USB autosuspend at runtime for camera stability even before a kernel reboot
for ctrl in /sys/bus/usb/devices/*/power/control; do
  if [ -w "$ctrl" ]; then
    echo "on" > "$ctrl" 2>/dev/null || true
  fi
done

BIN=""
for cand in "$SCRIPT_DIR/build/isdc_companion" "$REPO_DIR/build/rpi_companion/isdc_companion" "$SCRIPT_DIR/isdc_companion"; do
  if [ -x "$cand" ]; then
    BIN="$cand"
    break
  fi
done

if [ -z "$BIN" ] && [ -f "$SCRIPT_DIR/CMakeLists.txt" ] && command -v cmake >/dev/null 2>&1; then
  echo "[ISDC-COMPANION] Building C++ isdc_companion binary..."
  cmake -S "$SCRIPT_DIR" -B "$SCRIPT_DIR/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$SCRIPT_DIR/build" -j"$(nproc)"
  BIN="$SCRIPT_DIR/build/isdc_companion"
fi

if [ -z "$BIN" ] || [ ! -x "$BIN" ]; then
  echo "[ERROR] C++ binary isdc_companion not found and cmake build unavailable." >&2
  exit 1
fi

echo "[ISDC-COMPANION] Starting C++ RPi 5 camera + kill + telemetry streamer ($BIN, role=$SINGLE_CAMERA_ROLE ${CAM_W}x${CAM_H}@${CAM_FPS}fps)"
exec "$BIN" \
  --role "$SINGLE_CAMERA_ROLE" \
  --width "$CAM_W" \
  --height "$CAM_H" \
  --fps "$CAM_FPS" \
  --quality "$JPEG_QUALITY" \
  --gcs-host "$GCS_HOST"
