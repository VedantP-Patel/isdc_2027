#!/usr/bin/env bash
set -euo pipefail

echo "=== ISDC 2027 Linux GCS Dependency Installer ==="

if command -v apt-get >/dev/null 2>&1; then
    echo "[APT] Installing X11/Wayland/Vulkan/udev runtime libraries..."
    sudo apt-get update
    sudo apt-get install -y --no-install-recommends \
        libvulkan1 mesa-vulkan-drivers libgl1 libgl1-mesa-dri \
        libxkbcommon0 libxkbcommon-x11-0 libwayland-client0 libwayland-egl1 \
        libxcb1 libx11-6 libudev1 ca-certificates curl
elif command -v dnf >/dev/null 2>&1; then
    echo "[DNF] Installing X11/Wayland/Vulkan/udev runtime libraries..."
    sudo dnf install -y vulkan-loader mesa-vulkan-drivers mesa-libGL \
        libxkbcommon libxkbcommon-x11 wayland-client libxcb libX11 systemd-libs ca-certificates curl
elif command -v pacman >/dev/null 2>&1; then
    echo "[PACMAN] Installing X11/Wayland/Vulkan/udev runtime libraries..."
    sudo pacman -S --needed --noconfirm vulkan-icd-loader mesa libxkbcommon \
        libxkbcommon-x11 wayland libxcb libx11 systemd-libs ca-certificates curl
else
    echo "[WARN] Unsupported package manager; ensure Vulkan/OpenGL, X11/Wayland, and libudev are installed."
fi

# Add current user to dialout/uucp for USB-UART telemetry without sudo
if getent group dialout >/dev/null 2>&1; then
    sudo usermod -aG dialout "$USER" || true
    echo "[OK] Added $USER to 'dialout' group (log out/in if COM ports return Permission Denied)."
elif getent group uucp >/dev/null 2>&1; then
    sudo usermod -aG uucp "$USER" || true
    echo "[OK] Added $USER to 'uucp' group (log out/in if COM ports return Permission Denied)."
fi

echo "[OK] Linux GCS runtime prerequisites ready. Launch via ./launch_isdc_gcs.sh"
