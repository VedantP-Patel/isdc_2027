#!/usr/bin/env bash
# One-shot Raspberry Pi 5 Remote Desktop (xrdp + mDNS) setup for Windows mstsc.exe.
# Works on Raspberry Pi OS (Bookworm/Trixie) and Ubuntu 22.04/24.04.

set -euo pipefail

echo "[SSH OK] Connected to $(hostname) ($(hostname -I))."
echo "[1/4] Checking sudo permission for $(whoami)..."
sudo -v

echo "[2/4] Checking RDP & mDNS packages..."
if command -v xrdp >/dev/null 2>&1 && dpkg -s xorgxrdp avahi-daemon dbus-x11 >/dev/null 2>&1; then
  echo "[SKIP] xrdp, xorgxrdp, and avahi-daemon already installed."
else
  APT_OPTS=(-o Acquire::ForceIPv4=true -o Acquire::http::Timeout=15 -o Acquire::Retries=2)
  DPKG_OPTS=(-o Dpkg::Options::="--force-confdef" -o Dpkg::Options::="--force-confold")

  echo "[2/4] Updating apt package index (IPv4)..."
  sudo apt-get "${APT_OPTS[@]}" update

  echo "[3/4] Installing xrdp, xorgxrdp, and avahi-daemon..."
  sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get "${APT_OPTS[@]}" "${DPKG_OPTS[@]}" install -y xrdp xorgxrdp avahi-daemon dbus-x11
fi

# Install lightweight desktop fallback only if no X11 window manager exists yet
if ! command -v startlxde-pi >/dev/null 2>&1 \
  && ! command -v startxfce4 >/dev/null 2>&1 \
  && ! command -v gnome-session >/dev/null 2>&1 \
  && ! command -v mate-session >/dev/null 2>&1 \
  && ! command -v openbox-session >/dev/null 2>&1; then
  echo "[ISDC RPi5] No X11 desktop session found; installing xfce4..."
  APT_OPTS=(-o Acquire::ForceIPv4=true -o Acquire::http::Timeout=15 -o Acquire::Retries=2)
  DPKG_OPTS=(-o Dpkg::Options::="--force-confdef" -o Dpkg::Options::="--force-confold")
  sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get "${APT_OPTS[@]}" "${DPKG_OPTS[@]}" install -y xfce4 xfce4-terminal
fi

echo "[4/4] Configuring ~/.xsession and starting xrdp service..."

if getent group ssl-cert >/dev/null 2>&1; then
  sudo adduser xrdp ssl-cert >/dev/null 2>&1 || true
fi

# Clean ~/.xsession avoids black screens on Wayland-default Pi OS / Ubuntu auto-login
cat > "$HOME/.xsession" <<'EOF'
#!/bin/sh
unset DBUS_SESSION_BUS_ADDRESS
unset SESSION_MANAGER
if command -v startlxde-pi >/dev/null 2>&1; then
  exec startlxde-pi
elif command -v startxfce4 >/dev/null 2>&1; then
  exec startxfce4
elif command -v lxqt-session >/dev/null 2>&1; then
  exec lxqt-session
elif command -v mate-session >/dev/null 2>&1; then
  exec mate-session
elif command -v gnome-session >/dev/null 2>&1; then
  exec gnome-session
elif command -v openbox-session >/dev/null 2>&1; then
  exec openbox-session
else
  exec x-session-manager
fi
EOF
chmod +x "$HOME/.xsession"

sudo systemctl enable avahi-daemon xrdp >/dev/null 2>&1 || true
sudo systemctl restart avahi-daemon xrdp

if command -v ufw >/dev/null 2>&1 && sudo ufw status 2>/dev/null | grep -q "Status: active"; then
  sudo ufw allow 22/tcp >/dev/null 2>&1 || true
  sudo ufw allow 3389/tcp >/dev/null 2>&1 || true
fi

echo "[ISDC RPi5] Ready! Hostname: $(hostname).local | IPs: $(hostname -I)"

if [[ "${1:-}" == "--usb-gadget" ]]; then
  echo "[ISDC RPi5] Enabling USB-C OTG Ethernet Gadget (usb0 = 10.55.0.1/24)..."
  CFG_TXT="/boot/firmware/config.txt"
  [ -f "$CFG_TXT" ] || CFG_TXT="/boot/config.txt"
  if [ -f "$CFG_TXT" ]; then
    if ! awk '/^\[/{sec=$0} /^\s*dtoverlay=dwc2,dr_mode=peripheral/{if(sec=="[all]"||sec=="") ok=1} END{exit(ok?0:1)}' "$CFG_TXT"; then
      grep -q '^\[all\]' "$CFG_TXT" || echo -e "\n[all]" | sudo tee -a "$CFG_TXT" >/dev/null
      echo "dtoverlay=dwc2,dr_mode=peripheral" | sudo tee -a "$CFG_TXT" >/dev/null
    fi
  fi
  CMDLINE="/boot/firmware/cmdline.txt"
  [ -f "$CMDLINE" ] || CMDLINE="/boot/cmdline.txt"
  if [ -f "$CMDLINE" ] && ! grep -q "modules-load=.*g_ether" "$CMDLINE"; then
    sudo sed -i 's/rootwait/rootwait modules-load=dwc2,g_ether/' "$CMDLINE"
  fi
  if ! grep -q "g_ether" /etc/modules 2>/dev/null; then
    echo "g_ether" | sudo tee -a /etc/modules >/dev/null
  fi
  if command -v nmcli >/dev/null 2>&1; then
    sudo nmcli con delete "ISDC-USB-Gadget" >/dev/null 2>&1 || true
    sudo nmcli con add type ethernet ifname usb0 con-name "ISDC-USB-Gadget" ipv4.method manual ipv4.addresses 10.55.0.1/24 >/dev/null 2>&1 || true
  fi
  echo "[ISDC RPi5] USB-C Gadget configured. Reboot Pi once, then plug USB-C cable into laptop (10.55.0.1)."
fi
