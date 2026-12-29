#!/usr/bin/env bash
# ISDC RPi 5 Desktop Display Launcher (Linux) & Remote xrdp + mDNS Setup (RPi 5).
#
# When run on a Linux workstation/laptop, this behaves like RPi5_Desktop.bat on Windows:
#   - Checks cached RPi IP (~/.isdc_rpi5_display.json) for instant startup
#   - Auto-discovers RPi 5 across Wi-Fi / Hotspot / Ethernet / USB-C OTG (10.55.0.1)
#   - Bootstraps xrdp + mDNS onto the RPi over SSH if port 3389 is not open yet
#   - Launches a graphical RDP window (xfreerdp3, xfreerdp, wlfreerdp3, remmina, krdc, rdesktop)
#
# When invoked on the Raspberry Pi itself (--rpi-setup, --usb-gadget, or via SSH to /tmp/setup_rpi5_display.sh):
#   - Installs/enables xrdp, xorgxrdp, avahi-daemon, dbus-x11, and configures ~/.xsession
#   - With --usb-gadget, also configures plug-and-play USB-C OTG NCM Ethernet (10.55.0.1/24)

set -euo pipefail

SCRIPT_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
CACHE_PATH="${HOME}/.isdc_rpi5_display.json"
RDP_LOG_PATH="/tmp/isdc_rpi5_rdp.log"

USER_NAME="pi"
USER_EXPLICIT=0
HOST_IP=""
RESCAN=0
SSH_ONLY=0
DRY_RUN=0
MODE=""
ENABLE_USB_GADGET=0
EXPLICIT_LAUNCHER_FLAGS=0

print_usage() {
  cat <<'EOF'
Usage: setup_rpi5_display.sh [options] [host_ip]

Linux Desktop Launcher options (matches RPi5_Desktop.bat / connect_rpi5_display.ps1):
  --user, -u <name>     SSH/RDP username on the Raspberry Pi (default: pi)
  --host, --host-ip <ip> Connect directly to this IP/hostname
  --rescan              Ignore cached IP and scan active networks
  --ssh-only            Open an SSH terminal session instead of RDP desktop
  --dry-run             Discover and print candidate RPi hosts without connecting
  -h, --help            Show this help message

Raspberry Pi local setup options (run on the RPi itself):
  --rpi-setup           Install & enable xrdp + mDNS + ~/.xsession on this RPi
  --usb-gadget          Run RPi setup and configure USB-C OTG NCM gadget (10.55.0.1/24)
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --user|-u|-User)
      [[ $# -ge 2 ]] || { echo "[ERR] Missing value for $1" >&2; exit 2; }
      USER_NAME="$2"
      USER_EXPLICIT=1
      EXPLICIT_LAUNCHER_FLAGS=1
      shift 2
      ;;
    --host|--host-ip|-HostIp)
      [[ $# -ge 2 ]] || { echo "[ERR] Missing value for $1" >&2; exit 2; }
      HOST_IP="$2"
      EXPLICIT_LAUNCHER_FLAGS=1
      shift 2
      ;;
    --rescan|-Rescan)
      RESCAN=1
      EXPLICIT_LAUNCHER_FLAGS=1
      shift
      ;;
    --ssh-only|-SshOnly)
      SSH_ONLY=1
      EXPLICIT_LAUNCHER_FLAGS=1
      shift
      ;;
    --dry-run|-DryRun)
      DRY_RUN=1
      EXPLICIT_LAUNCHER_FLAGS=1
      shift
      ;;
    --rpi-setup|--setup-only)
      MODE="rpi_setup"
      shift
      ;;
    --usb-gadget)
      MODE="rpi_setup"
      ENABLE_USB_GADGET=1
      shift
      ;;
    -h|--help)
      print_usage
      exit 0
      ;;
    -*)
      echo "[ERR] Unknown option: $1" >&2
      print_usage >&2
      exit 2
      ;;
    *)
      if [[ -z "$HOST_IP" ]]; then
        HOST_IP="$1"
        EXPLICIT_LAUNCHER_FLAGS=1
        shift
      else
        echo "[ERR] Unexpected argument: $1" >&2
        print_usage >&2
        exit 2
      fi
      ;;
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

# Preserve compatibility with connect_rpi5_display.ps1 (which uploads this script to /tmp/setup_rpi5_display.sh)
if [[ -z "$MODE" ]]; then
  if [[ "$EXPLICIT_LAUNCHER_FLAGS" -eq 0 ]] && [[ "$0" == "/tmp/setup_rpi5_display.sh" ]] && { [[ -n "${SSH_CONNECTION:-}${SSH_CLIENT:-}" ]] || is_raspberry_pi_host; }; then
    MODE="rpi_setup"
  else
    MODE="launcher"
  fi
fi

# ---------------------------------------------------------------------------
# Mode 1: Remote/Local Raspberry Pi 5 xrdp + mDNS + optional USB NCM Gadget Setup
# ---------------------------------------------------------------------------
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
if [ -d "$G" ] && [ -s "$G/UDC" ]; then
  exit 0
fi
for udc_file in /sys/kernel/config/usb_gadget/*/UDC; do
  [ -w "$udc_file" ] && echo "" > "$udc_file" 2>/dev/null || true
done
for mod in g_ether g_cdc g_serial usb_f_rndis; do
  modprobe -r "$mod" >/dev/null 2>&1 || true
done
UDC="$(ls /sys/class/udc 2>/dev/null | head -n1 || true)"
[ -n "$UDC" ] || exit 0
mkdir -p "$G"/{strings/0x409,configs/c.1/strings/0x409,functions/ncm.usb0}
echo 0x1d6b > "$G/idVendor"
echo 0x0104 > "$G/idProduct"
echo 0x0100 > "$G/bcdDevice"
echo 0x0200 > "$G/bcdUSB"
echo 0x00 > "$G/bDeviceClass"
echo 0x00 > "$G/bDeviceSubClass"
echo 0x00 > "$G/bDeviceProtocol"
SER="$(tr -d '\0\n' </proc/device-tree/serial-number 2>/dev/null || echo isdc-rpi5)"
echo "$SER" > "$G/strings/0x409/serialnumber"
echo "ISDC Robotics" > "$G/strings/0x409/manufacturer"
echo "ISDC RPi5 USB NCM" > "$G/strings/0x409/product"
echo "ISDC NCM Config" > "$G/configs/c.1/strings/0x409/configuration"
echo 250 > "$G/configs/c.1/MaxPower"
# Microsoft OS Descriptors so Windows 11 auto-binds usbncm.inf (UsbNcm Host Device)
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

# ---------------------------------------------------------------------------
# Mode 2: Linux Desktop Launcher (functions like RPi5_Desktop.bat + connect_rpi5_display.ps1)
# ---------------------------------------------------------------------------
py_net_helper() {
  python3 - "$@" <<'PY'
import errno
import ipaddress
import json
import os
import re
import selectors
import shutil
import socket
import subprocess
import sys
import threading
import time

PI_MAC_OUIS = ("B8-27-EB", "DC-A6-32", "E4-5F-01", "2C-CF-67", "D8-3A-DD", "88-A2-9E")
VIRTUAL_IFACE_RE = re.compile(
    r"^(lo|docker\d*|veth.*|br-.*|virbr.*|vmnet.*|vboxnet.*|lxc.*|lxd.*|podman.*|zt.*|tailscale\d*|wg\d*|tun\d*|tap\d*)$"
)


def test_tcp_port(host: str, port: int, timeout_ms: int = 180) -> bool:
    try:
        infos = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_STREAM)
    except OSError:
        return False
    timeout_s = max(0.05, timeout_ms / 1000.0)
    for family, socktype, proto, _, sockaddr in infos:
        s = socket.socket(family, socktype, proto)
        s.settimeout(timeout_s)
        try:
            s.connect(sockaddr)
            return True
        except OSError:
            pass
        finally:
            s.close()
    return False


def get_pi_neighbors():
    pi_macs = {}
    link_locals = []
    seen_ll = set()

    def record(ip: str, mac: str, state: str = ""):
        if not ip or not mac or mac in ("00:00:00:00:00:00", "<incomplete>"):
            return
        if state.upper() in ("FAILED", "INCOMPLETE"):
            return
        norm = mac.replace(":", "-").upper()
        for oui in PI_MAC_OUIS:
            if norm.startswith(oui):
                pi_macs[ip] = norm
                break
        if ip.startswith("169.254.") and ip not in seen_ll:
            seen_ll.add(ip)
            link_locals.append(ip)

    ip_bin = shutil.which("ip")
    if ip_bin:
        try:
            out = subprocess.check_output([ip_bin, "-4", "neigh", "show"], text=True, stderr=subprocess.DEVNULL)
            for line in out.splitlines():
                parts = line.split()
                if not parts:
                    continue
                ip = parts[0]
                state = parts[-1]
                mac = ""
                if "lladdr" in parts:
                    idx = parts.index("lladdr")
                    if idx + 1 < len(parts):
                        mac = parts[idx + 1]
                record(ip, mac, state)
        except Exception:
            pass

    if os.path.exists("/proc/net/arp"):
        try:
            with open("/proc/net/arp", "r", encoding="utf-8", errors="ignore") as f:
                lines = f.read().splitlines()[1:]
            for line in lines:
                cols = line.split()
                if len(cols) >= 4:
                    ip, flags, mac = cols[0], cols[2], cols[3]
                    if flags != "0x0":
                        record(ip, mac, "REACHABLE")
        except Exception:
            pass

    return pi_macs, link_locals


def get_active_subnets():
    subnets = []
    seen_subnets = set()
    iface_desc = []
    local_ips = set()

    ip_bin = shutil.which("ip")
    if ip_bin:
        try:
            out = subprocess.check_output([ip_bin, "-o", "-4", "addr", "show", "up"], text=True, stderr=subprocess.DEVNULL)
            for line in out.splitlines():
                m = re.match(r"^\d+:\s+(\S+)\s+inet\s+(\d+\.\d+\.\d+\.\d+)/(\d+)", line)
                if not m:
                    continue
                ifname, ip_str, prefix_len = m.group(1), m.group(2), m.group(3)
                local_ips.add(ip_str)
                if ip_str.startswith("127.") or VIRTUAL_IFACE_RE.match(ifname):
                    continue
                iface_desc.append(f"{ifname}: {ip_str}/{prefix_len}")
                if ip_str.startswith("169.254."):
                    continue
                octets = ip_str.split(".")
                if len(octets) == 4:
                    prefix = ".".join(octets[:3])
                    if prefix not in seen_subnets:
                        seen_subnets.add(prefix)
                        subnets.append(prefix)
        except Exception:
            pass

    return subnets, iface_desc, local_ips


def resolve_mdns(names, timeout_s=0.4):
    found = []
    lock = threading.Lock()

    def worker(name):
        ip_val = None
        avahi = shutil.which("avahi-resolve")
        if avahi:
            try:
                out = subprocess.check_output([avahi, "-4", "-n", name], text=True, stderr=subprocess.DEVNULL, timeout=timeout_s)
                parts = out.strip().split()
                if len(parts) >= 2:
                    ip_val = parts[-1]
            except Exception:
                pass
        if not ip_val:
            try:
                infos = socket.getaddrinfo(name, None, socket.AF_INET)
                if infos:
                    ip_val = infos[0][4][0]
            except OSError:
                pass
        if ip_val:
            with lock:
                if ip_val not in found:
                    found.append(ip_val)

    threads = [threading.Thread(target=worker, args=(n,), daemon=True) for n in names]
    for t in threads:
        t.start()
    deadline = time.monotonic() + timeout_s
    for t in threads:
        rem = deadline - time.monotonic()
        if rem > 0:
            t.join(timeout=rem)
    return found


def scan_targets(targets, ports=(3389, 22), timeout_s=0.4, batch_size=256):
    open_ports = {}
    pairs = [(ip, port) for ip in targets for port in ports]

    for start in range(0, len(pairs), batch_size):
        chunk = pairs[start : start + batch_size]
        sel = selectors.DefaultSelector()
        pending = {}
        try:
            for ip, port in chunk:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.setblocking(False)
                try:
                    err = sock.connect_ex((ip, port))
                except OSError:
                    sock.close()
                    continue
                if err == 0:
                    open_ports.setdefault(ip, set()).add(port)
                    sock.close()
                elif err in (errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY):
                    try:
                        sel.register(sock, selectors.EVENT_WRITE, (ip, port))
                        pending[sock] = (ip, port)
                    except Exception:
                        sock.close()
                else:
                    sock.close()

            deadline = time.monotonic() + timeout_s
            while pending:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                events = sel.select(timeout=rem)
                if not events:
                    break
                for key, _ in events:
                    sock = key.fileobj
                    ip, port = key.data
                    sel.unregister(sock)
                    pending.pop(sock, None)
                    try:
                        so_err = sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
                        if so_err == 0:
                            open_ports.setdefault(ip, set()).add(port)
                    except OSError:
                        pass
                    finally:
                        sock.close()
        finally:
            for sock in list(pending.keys()):
                try:
                    sel.unregister(sock)
                except Exception:
                    pass
                sock.close()
            sel.close()

    return open_ports


def cmd_scan():
    pi_macs, link_locals = get_pi_neighbors()
    subnets, iface_desc, local_ips = get_active_subnets()

    ips = []
    seen = set()

    def add_ip(ip):
        if ip and ip not in local_ips and ip not in seen:
            seen.add(ip)
            ips.append(ip)

    for usb_ip in ("10.55.0.1", "192.168.7.2"):
        add_ip(usb_ip)
    for ip in pi_macs.keys():
        add_ip(ip)
    for ll in link_locals:
        add_ip(ll)
    for mdns_ip in resolve_mdns(("raspberrypi.local", "rpi5.local"), timeout_s=0.4):
        add_ip(mdns_ip)
    for sub in subnets:
        for i in range(1, 255):
            add_ip(f"{sub}.{i}")

    open_map = scan_targets(ips, ports=(3389, 22), timeout_s=0.4)
    pi_macs_after, _ = get_pi_neighbors()
    pi_macs.update(pi_macs_after)

    candidates = []
    for ip, port_set in open_map.items():
        mac = pi_macs.get(ip, "")
        candidates.append(
            {
                "ip": ip,
                "rdp": 3389 in port_set,
                "ssh": 22 in port_set,
                "is_pi": bool(mac),
                "mac": mac,
            }
        )

    def ip_sort_key(item):
        try:
            addr_key = tuple(int(p) for p in item["ip"].split("."))
        except ValueError:
            addr_key = (999, 999, 999, 999)
        return (not item["is_pi"], not item["rdp"], not item["ssh"], addr_key)

    candidates.sort(key=ip_sort_key)
    print(json.dumps({"ifaces": iface_desc, "candidates": candidates}))


def main():
    cmd = sys.argv[1]
    if cmd == "probe":
        ip, port = sys.argv[2], int(sys.argv[3])
        timeout_ms = int(sys.argv[4]) if len(sys.argv) > 4 else 180
        sys.exit(0 if test_tcp_port(ip, port, timeout_ms) else 1)
    elif cmd == "scan":
        cmd_scan()
    elif cmd == "cache_get":
        path = sys.argv[2]
        if os.path.exists(path):
            try:
                with open(path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                host_ip = data.get("host_ip") or ""
                usr = data.get("user") or ""
                if host_ip:
                    print(f"{host_ip}|{usr}")
            except Exception:
                pass
    elif cmd == "cache_set":
        path, ip, usr = sys.argv[2], sys.argv[3], sys.argv[4]
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"host_ip": ip, "user": usr}, f, indent=2)
            f.write("\n")


if __name__ == "__main__":
    main()
PY
}

save_cache() {
  local ip="$1"
  local usr="$2"
  py_net_helper cache_set "$CACHE_PATH" "$ip" "$usr"
}

test_tcp_port() {
  local ip="$1"
  local port="$2"
  local timeout_ms="${3:-180}"
  py_net_helper probe "$ip" "$port" "$timeout_ms"
}

open_ssh_session() {
  local ip="$1"
  local usr="$2"
  ssh -o StrictHostKeyChecking=accept-new "${usr}@${ip}"
}

get_or_prompt_rdp_password() {
  local ip="$1"
  local usr="$2"
  local saved_pass=""

  if command -v secret-tool >/dev/null 2>&1; then
    saved_pass="$(secret-tool lookup service isdc-rpi5-display host "$ip" user "$usr" 2>/dev/null || true)"
    if [[ -n "$saved_pass" ]]; then
      printf '%s' "$saved_pass"
      return 0
    fi
  fi

  local input_pass=""
  if [[ -t 0 ]]; then
    read -rsp "Enter '$usr' password for ${ip} (hidden; press Enter to use xrdp login screen): " input_pass || true
    echo "" >&2
    if [[ -n "$input_pass" ]] && command -v secret-tool >/dev/null 2>&1; then
      local save_choice=""
      read -rp "Save '$usr' password in Linux Keyring for 1-click auto-login on ${ip}? [Y/n] " save_choice || true
      if [[ -z "$save_choice" || "${save_choice,,}" != "n" ]]; then
        printf '%s' "$input_pass" | secret-tool store --label="ISDC RPi 5 Desktop (${usr}@${ip})" service isdc-rpi5-display host "$ip" user "$usr" >/dev/null 2>&1 || true
      fi
    fi
  fi
  printf '%s' "$input_pass"
}

install_rdp_client_prompt() {
  local ans=""
  echo "[WARN] No Linux RDP client found (checked: xfreerdp3, xfreerdp, wlfreerdp3, remmina, krdc, rdesktop, gnome-connections)."
  if [[ -t 0 ]]; then
    read -rp "Auto-install FreeRDP client now so RPi 5 Desktop can open? [Y/n] " ans || true
    if [[ -z "$ans" || "${ans,,}" != "n" ]]; then
      if command -v apt-get >/dev/null 2>&1; then
        sudo apt-get update && sudo apt-get install -y freerdp3-x11 || sudo apt-get install -y freerdp2-x11 || return 1
        return 0
      elif command -v dnf >/dev/null 2>&1; then
        sudo dnf install -y freerdp || return 1
        return 0
      elif command -v pacman >/dev/null 2>&1; then
        sudo pacman -S --needed --noconfirm freerdp || return 1
        return 0
      elif command -v zypper >/dev/null 2>&1; then
        sudo zypper install -y freerdp || return 1
        return 0
      fi
    fi
  fi
  return 1
}

launch_rdp_window() {
  local ip="$1"
  local usr="$2"

  if [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    echo "[WARN] No graphical display detected (\$DISPLAY / \$WAYLAND_DISPLAY unset); cannot open RDP GUI window."
    if [[ -t 0 ]]; then
      local ssh_fallback=""
      read -rp "Open SSH session to ${usr}@${ip} instead? [Y/n] " ssh_fallback || true
      if [[ -z "$ssh_fallback" || "${ssh_fallback,,}" != "n" ]]; then
        open_ssh_session "$ip" "$usr"
      fi
    fi
    return 1
  fi

  local rdp_client=""
  local candidates=()
  if [[ -n "${DISPLAY:-}" ]]; then
    candidates=(xfreerdp3 sdl-freerdp3 xfreerdp remmina krdc rdesktop wlfreerdp3 wlfreerdp gnome-connections)
  else
    candidates=(sdl-freerdp3 wlfreerdp3 wlfreerdp remmina krdc gnome-connections xfreerdp3 xfreerdp rdesktop)
  fi

  for cand in "${candidates[@]}"; do
    if command -v "$cand" >/dev/null 2>&1; then
      rdp_client="$cand"
      break
    fi
  done

  if [[ -z "$rdp_client" ]]; then
    if install_rdp_client_prompt; then
      for cand in "${candidates[@]}"; do
        if command -v "$cand" >/dev/null 2>&1; then
          rdp_client="$cand"
          break
        fi
      done
    fi
  fi

  if [[ -z "$rdp_client" ]]; then
    echo "[ERR] No RDP client available. Install freerdp (e.g. freerdp3-x11 / freerdp) or use --ssh-only."
    return 1
  fi

  local rdp_pass=""
  case "$rdp_client" in
    xfreerdp3|sdl-freerdp3|wlfreerdp3|xfreerdp|wlfreerdp|rdesktop)
      rdp_pass="$(get_or_prompt_rdp_password "$ip" "$usr")"
      ;;
  esac

  echo "[OK] Opening RPi 5 Desktop (${usr}@${ip}:3389 via ${rdp_client})..."
  : > "$RDP_LOG_PATH"

  local pid=""
  case "$rdp_client" in
    xfreerdp3|sdl-freerdp3|wlfreerdp3)
      local args=(
        "/v:${ip}:3389"
        "/u:${usr}"
        "/size:1366x768"
        "+dynamic-resolution"
        "+clipboard"
        "/cert:ignore"
        "/t:ISDC RPi 5 Desktop (${usr}@${ip})"
      )
      if [[ -n "$rdp_pass" ]]; then
        local arg_stream=""
        arg_stream="$(printf '%s\n' "${args[@]}" "/p:${rdp_pass}")"
        nohup "$rdp_client" /args-from:stdin <<<"$arg_stream" >"$RDP_LOG_PATH" 2>&1 &
        pid=$!
      else
        nohup "$rdp_client" "${args[@]}" </dev/null >"$RDP_LOG_PATH" 2>&1 &
        pid=$!
      fi
      ;;
    xfreerdp|wlfreerdp)
      local args=(
        "/v:${ip}:3389"
        "/u:${usr}"
        "/size:1366x768"
        "/dynamic-resolution"
        "+clipboard"
        "/cert-ignore"
        "/t:ISDC RPi 5 Desktop (${usr}@${ip})"
      )
      if [[ -n "$rdp_pass" ]]; then
        nohup "$rdp_client" "${args[@]}" /from-stdin <<<"$rdp_pass" >"$RDP_LOG_PATH" 2>&1 &
        pid=$!
      else
        nohup "$rdp_client" "${args[@]}" </dev/null >"$RDP_LOG_PATH" 2>&1 &
        pid=$!
      fi
      ;;
    rdesktop)
      if [[ -n "$rdp_pass" ]]; then
        nohup rdesktop -u "$usr" -p - -g 1366x768 -r clipboard:PRIMARYCLIPBOARD -T "ISDC RPi 5 Desktop (${usr}@${ip})" "${ip}:3389" <<<"$rdp_pass" >"$RDP_LOG_PATH" 2>&1 &
        pid=$!
      else
        nohup rdesktop -u "$usr" -g 1366x768 -r clipboard:PRIMARYCLIPBOARD -T "ISDC RPi 5 Desktop (${usr}@${ip})" "${ip}:3389" </dev/null >"$RDP_LOG_PATH" 2>&1 &
        pid=$!
      fi
      ;;
    remmina|krdc)
      nohup "$rdp_client" "rdp://${usr}@${ip}:3389" </dev/null >"$RDP_LOG_PATH" 2>&1 &
      pid=$!
      ;;
    gnome-connections)
      nohup gnome-connections "rdp://${ip}:3389" </dev/null >"$RDP_LOG_PATH" 2>&1 &
      pid=$!
      ;;
  esac

  sleep 1
  if [[ -n "$pid" ]] && ! kill -0 "$pid" 2>/dev/null; then
    set +e
    wait "$pid"
    local rc=$?
    set -e
    if [[ "$rc" -ne 0 ]]; then
      echo "[WARN] ${rdp_client} exited with status ${rc}. Output:"
      tail -n 20 "$RDP_LOG_PATH" || true
      return "$rc"
    fi
  fi
  return 0
}

bootstrap_rdp_via_ssh() {
  local ip="$1"
  local usr="$2"
  echo ""
  echo "[INFO] Port 3389 (RDP) is not open yet on ${ip}, but SSH (port 22) IS open!"
  local ans=""
  read -rp "Auto-install & enable RPi 5 desktop RDP over SSH now as ${usr}@${ip}? [Y/n] " ans || true
  if [[ -n "$ans" && "${ans,,}" == "n" ]]; then
    return 1
  fi
  echo "[SSH] Connecting to ${usr}@${ip} (enter password if prompted; characters stay hidden)..."
  local b64=""
  b64="$(base64 < "$SCRIPT_PATH" | tr -d '\r\n')"
  local remote_cmd="echo ${b64} | base64 -d > /tmp/setup_rpi5_display.sh && bash /tmp/setup_rpi5_display.sh --rpi-setup && rm -f /tmp/setup_rpi5_display.sh"
  set +e
  ssh -t -o ConnectTimeout=8 -o ServerAliveInterval=5 -o StrictHostKeyChecking=accept-new "${usr}@${ip}" "$remote_cmd"
  local ssh_rc=$?
  set -e
  echo "[SSH] Finished with exit code ${ssh_rc}. Checking port 3389..."
  sleep 1
  if test_tcp_port "$ip" 3389 1500; then
    return 0
  fi
  echo "[WARN] Port 3389 (RDP) is still closed on ${ip} after SSH exited (${ssh_rc})."
  return 1
}

run_launcher() {
  if ! command -v python3 >/dev/null 2>&1; then
    echo "[ERR] python3 is required for fast RPi 5 discovery on Linux." >&2
    exit 1
  fi

  echo "=== ISDC RPi 5 Desktop Launcher (User: ${USER_NAME}) ==="

  if [[ "$DRY_RUN" -eq 0 && -n "$HOST_IP" ]]; then
    save_cache "$HOST_IP" "$USER_NAME"
    if [[ "$SSH_ONLY" -eq 1 ]]; then
      open_ssh_session "$HOST_IP" "$USER_NAME"
      exit 0
    fi
    if test_tcp_port "$HOST_IP" 3389 500; then
      launch_rdp_window "$HOST_IP" "$USER_NAME"
      exit 0
    elif test_tcp_port "$HOST_IP" 22 500; then
      if bootstrap_rdp_via_ssh "$HOST_IP" "$USER_NAME"; then
        launch_rdp_window "$HOST_IP" "$USER_NAME"
      else
        echo "[INFO] Opening SSH session instead..."
        open_ssh_session "$HOST_IP" "$USER_NAME"
      fi
      exit 0
    else
      echo "[ERR] Could not reach ${HOST_IP} on RDP (3389) or SSH (22)." >&2
      exit 1
    fi
  fi

  if [[ "$DRY_RUN" -eq 0 && "$RESCAN" -eq 0 && -z "$HOST_IP" && -f "$CACHE_PATH" ]]; then
    local cached_line="" cached_ip="" cached_usr=""
    cached_line="$(py_net_helper cache_get "$CACHE_PATH" || true)"
    if [[ -n "$cached_line" ]]; then
      cached_ip="${cached_line%%|*}"
      cached_usr="${cached_line#*|}"
      if [[ "$USER_EXPLICIT" -eq 1 || -z "$cached_usr" ]]; then
        cached_usr="$USER_NAME"
      fi
      if [[ -n "$cached_ip" ]]; then
        echo "[FAST] Checking last RPi 5 IP (${cached_ip})..."
        if test_tcp_port "$cached_ip" 3389 180; then
          if [[ "$SSH_ONLY" -eq 1 ]]; then
            open_ssh_session "$cached_ip" "$cached_usr"
            exit 0
          fi
          launch_rdp_window "$cached_ip" "$cached_usr"
          exit 0
        fi
      fi
    fi
  fi

  echo "[SCAN] Discovering RPi 5 across active Wi-Fi / Hotspot / Ethernet / USB networks..."
  local scan_json=""
  scan_json="$(py_net_helper scan)"

  local parsed_output=""
  parsed_output="$(SCAN_JSON="$scan_json" DRY_RUN="$DRY_RUN" python3 - <<'PY'
import json
import os
import sys

data = json.loads(os.environ["SCAN_JSON"])
ifaces = data.get("ifaces", [])
cands = data.get("candidates", [])
print("       Active interfaces: " + (" | ".join(ifaces) if ifaces else "(none detected)"))
if os.environ.get("DRY_RUN") == "1":
    print(f"[DRYRUN] Found {len(cands)} host(s) with RDP/SSH:")
    if cands:
        print(f"{'Ip':<16} {'IsPi':<6} {'Mac':<18} {'Rdp':<6} {'Ssh':<6}")
        print(f"{'--':<16} {'----':<6} {'---':<18} {'---':<6} {'---':<6}")
        for c in cands:
            print(f"{c['ip']:<16} {str(c['is_pi']):<6} {(c['mac'] or '-'):<18} {str(c['rdp']):<6} {str(c['ssh']):<6}")
    sys.exit(0)
for idx, c in enumerate(cands):
    print(f"CAND|{idx}|{c['ip']}|{1 if c['is_pi'] else 0}|{c['mac']}|{1 if c['rdp'] else 0}|{1 if c['ssh'] else 0}")
PY
)"

  if [[ "$DRY_RUN" -eq 1 ]]; then
    printf '%s\n' "$parsed_output"
    exit 0
  fi

  local -a cand_ips=() cand_is_pi=() cand_macs=() cand_rdps=() cand_sshs=()
  while IFS= read -r line; do
    if [[ "$line" == CAND\|* ]]; then
      IFS='|' read -r _ _ c_ip c_pi c_mac c_rdp c_ssh <<<"$line"
      cand_ips+=("$c_ip")
      cand_is_pi+=("$c_pi")
      cand_macs+=("$c_mac")
      cand_rdps+=("$c_rdp")
      cand_sshs+=("$c_ssh")
    else
      printf '%s\n' "$line"
    fi
  done <<<"$parsed_output"

  local chosen_idx=-1
  local count="${#cand_ips[@]}"
  if [[ "$count" -eq 1 ]]; then
    chosen_idx=0
  elif [[ "$count" -gt 1 ]]; then
    echo ""
    echo "Multiple hosts found:"
    local i=0
    for ((i = 0; i < count; i++)); do
      local tag="[LAN Host]"
      if [[ "${cand_is_pi[$i]}" -eq 1 ]]; then
        tag="[RPi MAC ${cand_macs[$i]}]"
      fi
      local -a ports=()
      [[ "${cand_rdps[$i]}" -eq 1 ]] && ports+=("RDP:3389")
      [[ "${cand_sshs[$i]}" -eq 1 ]] && ports+=("SSH:22")
      local ports_str=""
      ports_str="$(IFS=', '; echo "${ports[*]}")"
      printf '  [%d] %-16s %-26s (%s)\n' "$((i + 1))" "${cand_ips[$i]}" "$tag" "$ports_str"
    done
    local pick=""
    read -rp "Select number [1]: " pick || true
    if [[ "$pick" =~ ^[0-9]+$ ]]; then
      chosen_idx=$((pick - 1))
    else
      chosen_idx=0
    fi
    if [[ "$chosen_idx" -lt 0 || "$chosen_idx" -ge "$count" ]]; then
      chosen_idx=0
    fi
  fi

  if [[ "$chosen_idx" -lt 0 ]]; then
    echo ""
    echo "[NONE] No RPi 5 (port 3389 or 22) found on current network yet."
    echo "  Tips: Make sure RPi 5 is booted on the same phone hotspot/Wi-Fi, Ethernet, or USB-C OTG, and SSH is enabled."
    local manual=""
    read -rp "Enter RPi IP manually (or press Enter to exit, 'R' to rescan): " manual || true
    manual="${manual#"${manual%%[![:space:]]*}"}"
    manual="${manual%"${manual##*[![:space:]]}"}"
    if [[ "${manual^^}" == "R" ]]; then
      exec "$SCRIPT_PATH" --user "$USER_NAME" --rescan
    elif [[ -n "$manual" ]]; then
      exec "$SCRIPT_PATH" --user "$USER_NAME" --host "$manual"
    fi
    exit 1
  fi

  local target_ip="${cand_ips[$chosen_idx]}"
  local has_rdp="${cand_rdps[$chosen_idx]}"
  local has_ssh="${cand_sshs[$chosen_idx]}"

  save_cache "$target_ip" "$USER_NAME"
  if [[ "$SSH_ONLY" -eq 1 ]]; then
    open_ssh_session "$target_ip" "$USER_NAME"
    exit 0
  fi

  if [[ "$has_rdp" -eq 1 ]]; then
    launch_rdp_window "$target_ip" "$USER_NAME"
  elif [[ "$has_ssh" -eq 1 ]]; then
    if bootstrap_rdp_via_ssh "$target_ip" "$USER_NAME"; then
      launch_rdp_window "$target_ip" "$USER_NAME"
    else
      echo "[INFO] Opening SSH session instead..."
      open_ssh_session "$target_ip" "$USER_NAME"
    fi
  fi
}

if [[ "$MODE" == "rpi_setup" ]]; then
  run_rpi_setup
else
  run_launcher
fi
