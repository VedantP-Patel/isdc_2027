#!/usr/bin/env bash
# Headless RPi 5 companion entrypoint executed by systemd (isdc-companion.service).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ISDC_REPO_DIR="$REPO_DIR"
ENV_FILE="/etc/isdc/companion.env"
if [ -f "$ENV_FILE" ]; then
  # shellcheck source=/dev/null
  source "$ENV_FILE"
fi

ISDC_MODE="${ISDC_MODE:-auto}"
SINGLE_CAMERA_ROLE="${SINGLE_CAMERA_ROLE:-front}"
AUTO_EXECUTE="${AUTO_EXECUTE:-false}"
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

# Prefer bundled companion venv (--system-site-packages) so systemd sees pymavlink/pyserial/PyYAML/spidev
PY_BIN="$(command -v python3)"
for cand in "$REPO_DIR/.venv/bin/python3" "${HOME:-/home/pi}/.isdc_venv/bin/python3"; do
  if [ -x "$cand" ]; then
    PY_BIN="$cand"
    break
  fi
done

ROS_SETUP=""
for f in /opt/ros/*/setup.bash; do
  if [ -f "$f" ]; then
    ROS_SETUP="$f"
    break
  fi
done

WS_SETUP="$REPO_DIR/ros2_ws/install/setup.bash"
if [ "$ISDC_MODE" != "standalone_cam" ] && [ -n "$ROS_SETUP" ] && [ -f "$WS_SETUP" ]; then
  set +u
  # shellcheck source=/dev/null
  source "$ROS_SETUP"
  # shellcheck source=/dev/null
  source "$WS_SETUP"
  set -u
  if [ -f "$REPO_DIR/configs/fastdds_pi4b_shm.xml" ]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_DIR/configs/fastdds_pi4b_shm.xml"
  fi
  echo "[ISDC-COMPANION] Starting ROS 2 hardware stack (mode=$ISDC_MODE role=$SINGLE_CAMERA_ROLE auto_execute=$AUTO_EXECUTE)"
  exec ros2 launch mars_autonomy hardware.launch.py \
    "companion_mode:=$ISDC_MODE" \
    "single_camera_role:=$SINGLE_CAMERA_ROLE" \
    "auto_execute:=$AUTO_EXECUTE" \
    "cam_fps:=$CAM_FPS" \
    "jpeg_quality:=$JPEG_QUALITY" \
    "gcs_host:=$GCS_HOST"
fi

echo "[ISDC-COMPANION] Starting RPi 5 camera + kill + telemetry streamer ($PY_BIN, role=$SINGLE_CAMERA_ROLE ${CAM_W}x${CAM_H}@${CAM_FPS}fps)"
exec "$PY_BIN" "$REPO_DIR/scripts/rpi5_cam_stream.py" \
  --role "$SINGLE_CAMERA_ROLE" \
  --width "$CAM_W" \
  --height "$CAM_H" \
  --fps "$CAM_FPS" \
  --quality "$JPEG_QUALITY" \
  --gcs-host "$GCS_HOST"
