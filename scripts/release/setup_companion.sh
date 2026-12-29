#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# When located inside <root>/scripts/release/, move to repo root cleanly
if [ ! -f "$HERE/scripts/install_rpi5_autostart.sh" ] && [ -f "$HERE/../install_rpi5_autostart.sh" ]; then
    HERE="$(cd "$HERE/../.." && pwd)"
fi

USB_GADGET=0
NO_ROS_BUILD=0
for arg in "$@"; do
    case "$arg" in
        --usb-gadget) USB_GADGET=1 ;;
        --no-ros-build) NO_ROS_BUILD=1 ;;
    esac
done

echo "=== ISDC 2027 Raspberry Pi Companion Setup ==="
if [ -f "$HERE/VERSION" ]; then
    echo "[INFO] Bundle version: v$(tr -d ' \t\r\n' < "$HERE/VERSION")"
fi

if command -v apt-get >/dev/null 2>&1; then
    APT_OPTS=(-o Acquire::ForceIPv4=true -o Acquire::http::Timeout=15 -o Acquire::Retries=2)
    DPKG_OPTS=(-o Dpkg::Options::="--force-confdef" -o Dpkg::Options::="--force-confold")
    sudo apt-get "${APT_OPTS[@]}" update || echo "[WARN] apt update failed (offline?); continuing with cached packages/wheels..."
    sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get "${APT_OPTS[@]}" "${DPKG_OPTS[@]}" install -y --no-install-recommends \
        python3 python3-pip python3-venv python3-opencv python3-numpy python3-yaml python3-smbus \
        v4l-utils i2c-tools ffmpeg gnumeric mousepad ristretto mpv xdg-utils \
        gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav \
        avahi-daemon network-manager || true
    # Optional RPi hardware packages (silently skip if distro repo lacks one of them)
    for opt_pkg in python3-spidev python3-lgpio python3-picamera2 rpicam-apps; do
        sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get "${APT_OPTS[@]}" "${DPKG_OPTS[@]}" install -y --no-install-recommends "$opt_pkg" >/dev/null 2>&1 || true
    done
fi

# Create repo-local venv (--system-site-packages inherits apt opencv/numpy/lgpio/picamera2)
VENV_DIR="$HERE/.venv"
if [ ! -x "$VENV_DIR/bin/python3" ]; then
    python3 -m venv --system-site-packages "$VENV_DIR"
fi

REQ_FILE="$HERE/requirements-rpi.txt"
[ -f "$REQ_FILE" ] || REQ_FILE="$HERE/requirements.txt"

if [ -d "$HERE/wheels" ]; then
    echo "[INFO] Installing companion Python packages from offline wheels..."
    "$VENV_DIR/bin/pip" install --no-index --find-links="$HERE/wheels" -r "$REQ_FILE" || \
        "$VENV_DIR/bin/pip" install --find-links="$HERE/wheels" -r "$REQ_FILE" || true
else
    "$VENV_DIR/bin/pip" install --upgrade pip || true
    "$VENV_DIR/bin/pip" install -r "$REQ_FILE" || true
fi

# Build headless ROS 2 packages cleanly if ROS 2 & colcon are installed
if [ "$NO_ROS_BUILD" -eq 0 ] && [ -d "$HERE/ros2_ws/src/mars_autonomy" ] && command -v colcon >/dev/null 2>&1; then
    ROS_SETUP=""
    for f in /opt/ros/*/setup.bash; do
        [ -f "$f" ] && ROS_SETUP="$f" && break
    done
    if [ -n "$ROS_SETUP" ]; then
        echo "[INFO] Building ROS 2 Pi packages ($ROS_SETUP)..."
        set +u
        # shellcheck source=/dev/null
        source "$ROS_SETUP"
        set -u
        (cd "$HERE/ros2_ws" && colcon build --packages-select drone_interfaces mars_autonomy) || \
            echo "[WARN] ROS 2 build skipped/incomplete; standalone_cam mode remains active."
    fi
fi

if [ "$USB_GADGET" -eq 1 ] && [ -f "$HERE/scripts/setup_rpi5_display.sh" ]; then
    echo "[INFO] Enabling plug-and-play USB-C OTG NCM gadget (10.55.0.1)..."
    bash "$HERE/scripts/setup_rpi5_display.sh" --usb-gadget || true
fi

if [ -f "$HERE/scripts/install_rpi5_autostart.sh" ]; then
    echo "[INFO] Installing systemd services via install_rpi5_autostart.sh..."
    bash "$HERE/scripts/install_rpi5_autostart.sh"
else
    echo "[WARN] install_rpi5_autostart.sh not found in $HERE/scripts"
fi

# Register lightweight Debian 13 desktop defaults for CSV, logs, photos, and videos
mkdir -p "$HOME/.config" "$HERE/evidence_out/photos" "$HERE/evidence_out/videos"
if command -v xdg-mime >/dev/null 2>&1; then
    [ -f /usr/share/applications/gnumeric.desktop ] && xdg-mime default gnumeric.desktop text/csv application/csv text/comma-separated-values || true
    [ -f /usr/share/applications/mousepad.desktop ] && xdg-mime default mousepad.desktop text/plain || true
    [ -f /usr/share/applications/ristretto.desktop ] && xdg-mime default ristretto.desktop image/jpeg image/png || true
    [ -f /usr/share/applications/mpv.desktop ] && xdg-mime default mpv.desktop video/mp4 video/x-msvideo || true
fi
if [ -d "$HOME/Desktop" ] && [ ! -e "$HOME/Desktop/ISDC_Evidence" ]; then
    ln -s "$HERE/evidence_out" "$HOME/Desktop/ISDC_Evidence" || true
fi

echo "[OK] Raspberry Pi Companion Setup complete."
