#!/usr/bin/env bash
set -euo pipefail

RPI_HOST=""
RPI_USER="pi"
REPO="${ISDC_GITHUB_REPO:-VedantP-Patel/isdc_2027}"
TARBALL=""
EXTRA_ARGS=""

while [ $# -gt 0 ]; do
    case "$1" in
        --host) RPI_HOST="$2"; shift 2 ;;
        --user) RPI_USER="$2"; shift 2 ;;
        --tarball) TARBALL="$2"; shift 2 ;;
        --usb-gadget) EXTRA_ARGS="$EXTRA_ARGS --usb-gadget"; shift ;;
        *) echo "Usage: $0 [--host IP] [--user pi] [--tarball path.tar.gz] [--usb-gadget]"; exit 1 ;;
    esac
done

if [ -z "$RPI_HOST" ]; then
    for cand in raspberrypi.local rpi5.local 10.55.0.1 10.93.15.97; do
        if timeout 1 bash -c "cat </dev/null >/dev/tcp/$cand/22" 2>/dev/null; then
            RPI_HOST="$cand"
            break
        fi
    done
fi
[ -n "$RPI_HOST" ] || { echo "[ERROR] Could not find Raspberry Pi SSH:22. Pass --host <IP>."; exit 1; }

echo "[RPi] Target host: $RPI_USER@$RPI_HOST"

TMP_PKG=""
trap '[ -n "$TMP_PKG" ] && rm -f "$TMP_PKG"' EXIT
if [ -z "$TARBALL" ]; then
    URL="$(curl -fsSL -H 'User-Agent: ISDC-2027-RPi-Deployer' "https://api.github.com/repos/$REPO/releases/latest" | python3 -c '
import json, sys
for a in json.load(sys.stdin).get("assets", []):
    if a["name"].endswith("rpi-companion.tar.gz"):
        print(a["browser_download_url"]); sys.exit(0)
sys.exit(1)
')"
    TMP_PKG="$(mktemp /tmp/isdc_rpi_XXXXXX.tar.gz)"
    echo "[DL] Downloading $URL..."
    curl -fsSL -o "$TMP_PKG" "$URL"
    TARBALL="$TMP_PKG"
fi

echo "[SCP] Uploading $TARBALL -> $RPI_USER@$RPI_HOST..."
scp -o ConnectTimeout=8 "$TARBALL" "$RPI_USER@$RPI_HOST:/tmp/isdc_rpi_deploy.tar.gz"
ssh -t -o ConnectTimeout=10 "$RPI_USER@$RPI_HOST" "set -e; mkdir -p ~/isdc_2027 /tmp/isdc_stage; rm -rf /tmp/isdc_stage/*; tar -xzf /tmp/isdc_rpi_deploy.tar.gz -C /tmp/isdc_stage; SRC=\$(find /tmp/isdc_stage -mindepth 1 -maxdepth 1 -type d | head -n 1); [ -n \"\$SRC\" ] || SRC=/tmp/isdc_stage; tar -C \"\$SRC\" --exclude='evidence_out' --exclude='.venv' --exclude='ros2_ws/build' --exclude='ros2_ws/install' --exclude='ros2_ws/log' -cf - . | tar -C ~/isdc_2027 -xf -; rm -rf /tmp/isdc_stage /tmp/isdc_rpi_deploy.tar.gz; cd ~/isdc_2027 && chmod +x *.sh scripts/*.sh && ./setup_companion.sh${EXTRA_ARGS}"
echo "[OK] Deployed Raspberry Pi Companion cleanly to $RPI_USER@$RPI_HOST."
