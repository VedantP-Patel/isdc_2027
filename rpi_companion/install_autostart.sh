#!/usr/bin/env bash
# Idempotent RPi 5 headless boot-to-flight auto-start installer (systemd + Wi-Fi/USB hardening).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PI_USER="${SUDO_USER:-$(whoami)}"

echo "[1/5] Installing /etc/isdc/companion.env (preserving existing settings)..."
sudo mkdir -p /etc/isdc
if [ ! -f /etc/isdc/companion.env ]; then
  sudo tee /etc/isdc/companion.env >/dev/null <<'EOF'
# ISDC 2027 RPi 5 Companion Configuration
# ISDC_MODE: standalone_cam | auto | camera_only | flight
ISDC_MODE=standalone_cam
SINGLE_CAMERA_ROLE=front
# Competition safety: keep false on boot so drone never arms/moves autonomously on power-up
AUTO_EXECUTE=false
CAM_W=640
CAM_H=480
CAM_FPS=15
JPEG_QUALITY=55
GCS_HOST=auto
EOF
fi

echo "[2/5] Disabling Wi-Fi power_save, configuring dual WPA2/WPA3 profiles & watchdog..."
sudo mkdir -p /etc/NetworkManager/conf.d /usr/local/sbin
sudo tee /etc/NetworkManager/conf.d/99-isdc-wifi-powersave.conf >/dev/null <<'EOF'
[connection]
wifi.powersave = 2
connection.autoconnect-retries = 0
EOF
sudo tee /usr/local/sbin/isdc-sync-wifi-profiles.sh >/dev/null <<'EOF'
#!/usr/bin/env bash
set -u
command -v iw >/dev/null 2>&1 && iw reg set IN >/dev/null 2>&1 || true
PSK=$(python3 -c '
import re
p = "/boot/firmware/network-config"
try:
    txt = open(p, "r", encoding="utf-8", errors="ignore").read()
except OSError:
    txt = ""
val = ""
try:
    import yaml
    d = yaml.safe_load(txt) or {}
    aps = (((d.get("network") or {}).get("wifis") or {}).get("wlan0") or {}).get("access-points") or {}
    ap = aps.get("aero") or {}
    if isinstance(ap, dict) and ap.get("password"):
        val = str(ap["password"])
except Exception:
    m = re.search(r"\"?aero\"?\s*:\s*\n\s*password\s*:\s*(.+)", txt)
    if m:
        val = m.group(1).strip().strip("\"\x27")
print(val, end="")
' 2>/dev/null || true)
if command -v nmcli >/dev/null 2>&1; then
  if [ -n "$PSK" ]; then
    nmcli con delete isdc-aero-wpa2 isdc-aero-wpa3 >/dev/null 2>&1 || true
    nmcli con add type wifi ifname wlan0 con-name isdc-aero-wpa2 ssid "aero" wifi-sec.key-mgmt wpa-psk wifi-sec.pmf 2 wifi-sec.psk "$PSK" connection.autoconnect yes connection.autoconnect-priority 20 connection.autoconnect-retries 0 >/dev/null 2>&1 || true
    nmcli con add type wifi ifname wlan0 con-name isdc-aero-wpa3 ssid "aero" wifi-sec.key-mgmt sae wifi-sec.pmf 2 wifi-sec.psk "$PSK" connection.autoconnect yes connection.autoconnect-priority 10 connection.autoconnect-retries 0 >/dev/null 2>&1 || true
  fi
  systemctl reload NetworkManager >/dev/null 2>&1 || systemctl restart NetworkManager >/dev/null 2>&1 || true
fi
EOF
sudo chmod 0755 /usr/local/sbin/isdc-sync-wifi-profiles.sh
sudo tee /usr/local/sbin/isdc-wifi-watch.sh >/dev/null <<'EOF'
#!/usr/bin/env bash
set -u
fails=0
while true; do
  st=$(nmcli -t -f DEVICE,STATE dev 2>/dev/null | awk -F: '$1=="wlan0"{print $2; exit}')
  if [ "$st" = "connected" ]; then
    fails=0
  else
    fails=$((fails + 1))
    command -v iw >/dev/null 2>&1 && iw reg set IN >/dev/null 2>&1 || true
    nmcli device wifi rescan ifname wlan0 >/dev/null 2>&1 || true
    nmcli con up isdc-aero-wpa2 >/dev/null 2>&1 || nmcli con up isdc-aero-wpa3 >/dev/null 2>&1 || true
    if [ "$fails" -ge 4 ]; then
      modprobe -r brcmfmac_cyw brcmfmac >/dev/null 2>&1 || true
      sleep 1
      modprobe brcmfmac >/dev/null 2>&1 || true
      fails=0
    fi
  fi
  sleep 15
done
EOF
sudo chmod 0755 /usr/local/sbin/isdc-wifi-watch.sh
sudo tee /etc/systemd/system/isdc-wifi-watch.service >/dev/null <<'EOF'
[Unit]
Description=ISDC RPi 5 Wi-Fi Auto-Reconnect & Dual WPA2/WPA3 Watchdog
After=NetworkManager.service

[Service]
Type=simple
ExecStart=/usr/local/sbin/isdc-wifi-watch.sh
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload >/dev/null 2>&1 || true
sudo systemctl enable --now isdc-wifi-watch.service >/dev/null 2>&1 || true
sudo /usr/local/sbin/isdc-sync-wifi-profiles.sh >/dev/null 2>&1 || true

echo "[3/5] Disabling USB autosuspend & setting Wi-Fi regdom IN in boot cmdline..."
sudo tee /etc/udev/rules.d/99-isdc-usb-power.rules >/dev/null <<'EOF'
ACTION=="add", SUBSYSTEM=="usb", ATTR{power/control}="on"
EOF
sudo udevadm control --reload-rules >/dev/null 2>&1 || true
CMDLINE="/boot/firmware/cmdline.txt"
[ -f "$CMDLINE" ] || CMDLINE="/boot/cmdline.txt"
if [ -f "$CMDLINE" ] && ! grep -q "usbcore.autosuspend=-1" "$CMDLINE"; then
  sudo sed -i 's/$/ usbcore.autosuspend=-1/' "$CMDLINE"
fi
if [ -f "$CMDLINE" ] && ! grep -q "cfg80211.ieee80211_regdom=" "$CMDLINE"; then
  sudo sed -i 's/$/ cfg80211.ieee80211_regdom=IN/' "$CMDLINE"
fi

echo "[4/5] Enabling SPI0 + UART0 (/dev/ttyAMA0), bounding journald, and adding user groups..."
CFG_TXT="/boot/firmware/config.txt"
[ -f "$CFG_TXT" ] || CFG_TXT="/boot/config.txt"
if [ -f "$CFG_TXT" ]; then
  sudo sed -i 's/^#dtparam=spi=on/dtparam=spi=on/' "$CFG_TXT"
  grep -qE '^\s*dtparam=spi=on' "$CFG_TXT" || echo "dtparam=spi=on" | sudo tee -a "$CFG_TXT" >/dev/null
  grep -qE '^\s*dtoverlay=spi0-1cs' "$CFG_TXT" || echo "dtoverlay=spi0-1cs" | sudo tee -a "$CFG_TXT" >/dev/null
  grep -qE '^\s*dtparam=uart0=on' "$CFG_TXT" || echo "dtparam=uart0=on" | sudo tee -a "$CFG_TXT" >/dev/null
fi
sudo usermod -aG spi,gpio,dialout "$PI_USER" >/dev/null 2>&1 || true
sudo mkdir -p /etc/systemd/journald.conf.d
sudo tee /etc/systemd/journald.conf.d/99-isdc-size.conf >/dev/null <<'EOF'
[Journal]
SystemMaxUse=80M
EOF
sudo systemctl restart systemd-journald >/dev/null 2>&1 || true

echo "[5/5] Installing and starting isdc-companion.service..."
chmod +x "$REPO_DIR/isdc_companion_entry.sh" "$REPO_DIR/rpi5_cam_stream.py" 2>/dev/null || chmod +x "$REPO_DIR/rpi_companion/isdc_companion_entry.sh" "$REPO_DIR/rpi_companion/rpi5_cam_stream.py"
ENTRY_SCRIPT="$REPO_DIR/isdc_companion_entry.sh"
[ -f "$REPO_DIR/rpi_companion/isdc_companion_entry.sh" ] && ENTRY_SCRIPT="$REPO_DIR/rpi_companion/isdc_companion_entry.sh"
sudo tee /etc/systemd/system/isdc-companion.service >/dev/null <<EOF
[Unit]
Description=ISDC 2027 Raspberry Pi 5 Companion Stack & Camera Streamer
After=network.target NetworkManager.service avahi-daemon.service
Wants=avahi-daemon.service

[Service]
Type=simple
User=$PI_USER
WorkingDirectory=$REPO_DIR
ExecStart=/usr/bin/env bash $ENTRY_SCRIPT
Restart=always
RestartSec=3
KillSignal=SIGTERM
TimeoutStopSec=5

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable isdc-companion.service >/dev/null
sudo systemctl restart isdc-companion.service
sleep 2
sudo systemctl --no-pager --lines=12 status isdc-companion.service || true
