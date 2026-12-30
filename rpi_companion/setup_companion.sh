#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$HERE"
if [ -f "$HERE/install_autostart.sh" ] && { [ -d "$HERE/../.git" ] || [ -d "$HERE/../tools" ]; }; then
    ROOT="$(cd "$HERE/.." && pwd)"
fi

USB_GADGET=0
for arg in "$@"; do
    case "$arg" in
        --usb-gadget) USB_GADGET=1 ;;
    esac
done

echo "=== ISDC 2027 Raspberry Pi C++ Companion Setup ==="
if [ -f "$HERE/VERSION" ]; then
    echo "[INFO] Bundle version: v$(tr -d ' \t\r\n' < "$HERE/VERSION")"
elif [ -f "$ROOT/VERSION" ]; then
    echo "[INFO] Repo version: v$(tr -d ' \t\r\n' < "$ROOT/VERSION")"
fi

if command -v apt-get >/dev/null 2>&1; then
    APT_OPTS=(-o Acquire::ForceIPv4=true -o Acquire::http::Timeout=15 -o Acquire::Retries=2)
    DPKG_OPTS=(-o Dpkg::Options::="--force-confdef" -o Dpkg::Options::="--force-confold")
    sudo apt-get "${APT_OPTS[@]}" update || echo "[WARN] apt update failed (offline?); continuing with installed toolchain..."
    sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get "${APT_OPTS[@]}" "${DPKG_OPTS[@]}" install -y --no-install-recommends \
        build-essential cmake g++ \
        v4l-utils i2c-tools ffmpeg gnumeric mousepad ristretto mpv xdg-utils \
        avahi-daemon network-manager || true
    for opt_pkg in rpicam-apps; do
        sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get "${APT_OPTS[@]}" "${DPKG_OPTS[@]}" install -y --no-install-recommends "$opt_pkg" >/dev/null 2>&1 || true
    done
fi

if [ -f "$HERE/CMakeLists.txt" ]; then
    echo "[INFO] Compiling C++17 RPi companion binary..."
    cmake -S "$HERE" -B "$HERE/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$HERE/build" -j"$(nproc)"
    if command -v ctest >/dev/null 2>&1; then
        ctest --test-dir "$HERE/build" --output-on-failure || true
    fi
fi

DISPLAY_SETUP="$ROOT/tools/rpi_desktop/setup_rpi5_display.sh"
[ -f "$DISPLAY_SETUP" ] || DISPLAY_SETUP="$HERE/setup_rpi5_display.sh"
if [ "$USB_GADGET" -eq 1 ] && [ -f "$DISPLAY_SETUP" ]; then
    echo "[INFO] Enabling plug-and-play USB-C OTG NCM gadget (10.55.0.1)..."
    bash "$DISPLAY_SETUP" --usb-gadget || true
fi

AUTOSTART_SCRIPT="$HERE/install_autostart.sh"
[ -f "$AUTOSTART_SCRIPT" ] || AUTOSTART_SCRIPT="$ROOT/rpi_companion/install_autostart.sh"
if [ -f "$AUTOSTART_SCRIPT" ]; then
    echo "[INFO] Installing systemd services via install_autostart.sh..."
    bash "$AUTOSTART_SCRIPT"
else
    echo "[WARN] install_autostart.sh not found in $HERE"
fi

mkdir -p "$HOME/.config" "$ROOT/evidence_out/Telemetry" "$ROOT/evidence_out/Photos" "$ROOT/evidence_out/Videos" "$ROOT/evidence_out/Logs"
if command -v xdg-mime >/dev/null 2>&1; then
    [ -f /usr/share/applications/gnumeric.desktop ] && xdg-mime default gnumeric.desktop text/csv application/csv text/comma-separated-values || true
    [ -f /usr/share/applications/mousepad.desktop ] && xdg-mime default mousepad.desktop text/plain || true
    [ -f /usr/share/applications/ristretto.desktop ] && xdg-mime default ristretto.desktop image/jpeg image/png || true
    [ -f /usr/share/applications/mpv.desktop ] && xdg-mime default mpv.desktop video/mp4 video/x-msvideo || true
fi
if [ -d "$HOME/Desktop" ] && [ ! -e "$HOME/Desktop/ISDC_Evidence" ]; then
    ln -s "$ROOT/evidence_out" "$HOME/Desktop/ISDC_Evidence" || true
fi

echo "[OK] Raspberry Pi C++ Companion Setup complete."
