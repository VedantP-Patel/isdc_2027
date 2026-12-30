#!/usr/bin/env bash
# ISDC RPi 5 Desktop Display Launcher (C++ wrapper) & Remote xrdp + mDNS Setup (RPi 5).
set -euo pipefail

SCRIPT_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
TOOLS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "$TOOLS_DIR/.." && pwd)"

MODE=""
ENABLE_USB_GADGET=0
EXPLICIT_LAUNCHER_FLAGS=0

for arg in "$@"; do
  case "$arg" in
    --rpi-setup|--setup-only) MODE="rpi_setup" ;;
    --usb-gadget) MODE="rpi_setup"; ENABLE_USB_GADGET=1 ;;
    --user|-u|-User|--host|--host-ip|-HostIp|--rescan|-Rescan|--ssh-only|-SshOnly|--dry-run|-DryRun|-h|--help)
      EXPLICIT_LAUNCHER_FLAGS=1 ;;
  esac
done

is_raspberry_pi_host() {
  local model_file=""
  for model_file in /proc/device-tree/model /sys/firmware/devicetree/base/model; do
    if [[ -r "$model_file" ]] && tr -d '\0' <"$model_file" 2>/dev/null | grep -qi "raspberry pi"; then
      return 0
    fi
  done
  return 1
}

if [[ -z "$MODE" ]]; then
  if [[ "$EXPLICIT_LAUNCHER_FLAGS" -eq 0 ]] && [[ "$0" == "/tmp/setup_rpi5_display.sh" ]] && { [[ -n "${SSH_CONNECTION:-}${SSH_CLIENT:-}" ]] || is_raspberry_pi_host; }; then
    MODE="rpi_setup"
  else
    MODE="launcher"
  fi
fi

run_rpi_setup() {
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

  if [[ "$ENABLE_USB_GADGET" -eq 1 ]]; then
    echo "[ISDC RPi5] Enabling plug-and-play USB-C OTG NCM Ethernet (usb0 = 10.55.0.1/24)..."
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
    if [ -f "$CMDLINE" ]; then
      sudo sed -i 's/ modules-load=dwc2,g_ether//g' "$CMDLINE"
      if ! grep -q "modules-load=.*libcomposite" "$CMDLINE"; then
        sudo sed -i 's/rootwait/rootwait modules-load=dwc2,libcomposite/' "$CMDLINE"
      fi
    fi
    sudo sed -i '/^g_ether$/d' /etc/modules 2>/dev/null || true
    grep -qE '^libcomposite$' /etc/modules 2>/dev/null || echo "libcomposite" | sudo tee -a /etc/modules >/dev/null

    sudo tee /usr/local/sbin/isdc-usb-ncm.sh >/dev/null <<'EOF'
#!/usr/bin/env bash
set -u
systemctl stop rpi-usb-gadget.service >/dev/null 2>&1 || true
modprobe libcomposite >/dev/null 2>&1 || true
mountpoint -q /sys/kernel/config || mount -t configfs none /sys/kernel/config 2>/dev/null || true
G="/sys/kernel/config/usb_gadget/isdc_ncm"
if [ -d "$G" ] && [ -s "$G/UDC" ]; then exit 0; fi
for udc_file in /sys/kernel/config/usb_gadget/*/UDC; do
  [ -w "$udc_file" ] && echo "" > "$udc_file" 2>/dev/null || true
done
for mod in g_ether g_cdc g_serial usb_f_rndis; do modprobe -r "$mod" >/dev/null 2>&1 || true; done
UDC="$(ls /sys/class/udc 2>/dev/null | head -n1 || true)"
[ -n "$UDC" ] || exit 0
mkdir -p "$G"/{strings/0x409,configs/c.1/strings/0x409,functions/ncm.usb0}
echo 0x1d6b > "$G/idVendor"; echo 0x0104 > "$G/idProduct"; echo 0x0100 > "$G/bcdDevice"; echo 0x0200 > "$G/bcdUSB"
echo 0x00 > "$G/bDeviceClass"; echo 0x00 > "$G/bDeviceSubClass"; echo 0x00 > "$G/bDeviceProtocol"
SER="$(tr -d '\0\n' </proc/device-tree/serial-number 2>/dev/null || echo isdc-rpi5)"
echo "$SER" > "$G/strings/0x409/serialnumber"
echo "ISDC Robotics" > "$G/strings/0x409/manufacturer"
echo "ISDC RPi5 USB NCM" > "$G/strings/0x409/product"
echo "ISDC NCM Config" > "$G/configs/c.1/strings/0x409/configuration"
echo 250 > "$G/configs/c.1/MaxPower"
echo 1 > "$G/os_desc/use" 2>/dev/null || true
echo 0xbc > "$G/os_desc/b_vendor_code" 2>/dev/null || true
echo MSFT100 > "$G/os_desc/qw_sign" 2>/dev/null || true
H_BYTE="$(printf '%s' "$SER" | tail -c 4 | od -An -tx1 | awk '{print $1$2}' || echo 'a0b1')"
echo "02:55:00:01:${H_BYTE:0:2}:${H_BYTE:2:2}" > "$G/functions/ncm.usb0/host_addr" 2>/dev/null || true
echo "02:55:00:02:${H_BYTE:0:2}:${H_BYTE:2:2}" > "$G/functions/ncm.usb0/dev_addr" 2>/dev/null || true
mkdir -p "$G/functions/ncm.usb0/os_desc/interface.ncm" 2>/dev/null || true
echo "WINNCM" > "$G/functions/ncm.usb0/os_desc/interface.ncm/compatible_id" 2>/dev/null || true
ln -sfn "$G/functions/ncm.usb0" "$G/configs/c.1/ncm.usb0"
ln -sfn "$G/configs/c.1" "$G/os_desc/c.1" 2>/dev/null || true
echo "$UDC" > "$G/UDC"
EOF
    sudo chmod 0755 /usr/local/sbin/isdc-usb-ncm.sh
    sudo tee /etc/systemd/system/isdc-usb-ncm.service >/dev/null <<'EOF'
[Unit]
Description=ISDC RPi 5 USB-C NCM Ethernet Gadget (Windows/macOS/Linux Plug-and-Play)
Before=NetworkManager.service
After=local-fs.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/sbin/isdc-usb-ncm.sh

[Install]
WantedBy=multi-user.target
EOF
    sudo systemctl daemon-reload >/dev/null 2>&1 || true
    sudo systemctl mask rpi-usb-gadget.service >/dev/null 2>&1 || true
    sudo systemctl enable isdc-usb-ncm.service >/dev/null 2>&1 || true
    if command -v nmcli >/dev/null 2>&1; then
      sudo nmcli con delete "ISDC-USB-Gadget" >/dev/null 2>&1 || true
      sudo nmcli con add type ethernet ifname usb0 con-name "ISDC-USB-Gadget" ipv4.method shared ipv4.addresses "10.55.0.1/24, 169.254.55.1/16" connection.autoconnect yes >/dev/null 2>&1 \
        || sudo nmcli con add type ethernet ifname usb0 con-name "ISDC-USB-Gadget" ipv4.method manual ipv4.addresses "10.55.0.1/24, 169.254.55.1/16" connection.autoconnect yes >/dev/null 2>&1 || true
    fi
    echo "[ISDC RPi5] USB-C NCM Gadget configured. Reboot Pi once, then plug USB-C cable into laptop (10.55.0.1)."
  fi
}

if [[ "$MODE" == "rpi_setup" ]]; then
  run_rpi_setup
  exit 0
fi

BIN=""
for cand in "$REPO_ROOT/build/tools/rpi5_display" "$TOOLS_DIR/build/rpi5_display"; do
  if [[ -x "$cand" ]]; then
    BIN="$cand"
    break
  fi
done

if [[ -z "$BIN" ]] && [[ -f "$TOOLS_DIR/CMakeLists.txt" ]] && command -v cmake >/dev/null 2>&1; then
  cmake -S "$TOOLS_DIR" -B "$TOOLS_DIR/build" -DCMAKE_BUILD_TYPE=Release >/dev/null
  cmake --build "$TOOLS_DIR/build" --target rpi5_display -j"$(nproc)" >/dev/null
  BIN="$TOOLS_DIR/build/rpi5_display"
fi

if [[ -z "$BIN" ]] || [[ ! -x "$BIN" ]]; then
  echo "[ERR] C++ rpi5_display binary not found and cmake build unavailable." >&2
  exit 1
fi

exec "$BIN" --setup-sh "$SCRIPT_PATH" "$@"
