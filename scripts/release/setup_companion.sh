#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=== ISDC 2027 Raspberry Pi Companion Setup ==="

if command -v apt-get >/dev/null 2>&1; then
    sudo apt-get update
    sudo apt-get install -y --no-install-recommends \
        python3 python3-pip python3-venv python3-opencv \
        gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav \
        avahi-daemon network-manager
fi

# Create isolated venv (--system-site-packages preserves apt python3-picamera2 / libcamera)
VENV_DIR="$HOME/.isdc_venv"
if [ ! -d "$VENV_DIR" ]; then
    python3 -m venv --system-site-packages "$VENV_DIR"
fi
"$VENV_DIR/bin/pip" install --upgrade pip
if [ -f "$HERE/requirements.txt" ]; then
    "$VENV_DIR/bin/pip" install -r "$HERE/requirements.txt"
else
    "$VENV_DIR/bin/pip" install pymavlink pyserial numpy
fi

if [ -f "$HERE/scripts/install_rpi5_autostart.sh" ]; then
    echo "[INFO] Handing off to install_rpi5_autostart.sh..."
    bash "$HERE/scripts/install_rpi5_autostart.sh"
else
    echo "[WARN] install_rpi5_autostart.sh not found in $HERE/scripts; core companion venv ready at $VENV_DIR"
fi
