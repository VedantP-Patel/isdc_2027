#!/usr/bin/env bash
# Headless RPi 5 companion entrypoint executed by systemd (isdc-companion.service).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
if [ -f "$SCRIPT_DIR/VERSION" ] || [ ! -d "$REPO_DIR/.venv" ]; then
  REPO_DIR="$SCRIPT_DIR"
fi
export ISDC_REPO_DIR="$REPO_DIR"
ENV_FILE="/etc/isdc/companion.env"
if [ -f "$ENV_FILE" ]; then
  # shellcheck source=/dev/null
  source "$ENV_FILE"
fi

ISDC_MODE="${ISDC_MODE:-camera_only}"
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

# Prefer bundled companion venv (--system-site-packages) so systemd sees pymavlink/pyserial/spidev
PY_BIN="$(command -v python3)"
for cand in "$REPO_DIR/.venv/bin/python3" "${HOME:-/home/pi}/.isdc_venv/bin/python3"; do
  if [ -x "$cand" ]; then
    PY_BIN="$cand"
    break
  fi
done

echo "[ISDC-COMPANION] Starting RPi 5 camera + kill + telemetry streamer ($PY_BIN, role=$SINGLE_CAMERA_ROLE ${CAM_W}x${CAM_H}@${CAM_FPS}fps)"
exec "$PY_BIN" "$SCRIPT_DIR/rpi5_cam_stream.py" \
  --role "$SINGLE_CAMERA_ROLE" \
  --width "$CAM_W" \
  --height "$CAM_H" \
  --fps "$CAM_FPS" \
  --quality "$JPEG_QUALITY" \
  --gcs-host "$GCS_HOST"
