#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="${ISDC_GITHUB_REPO:-VedantP-Patel/isdc_2027}"
APPLY=0
if [ "${1:-}" = "--apply" ]; then
    APPLY=1
fi

CUR="0.0.0"
if [ -f "$HERE/VERSION" ]; then
    CUR="$(tr -d ' \t\r\n' < "$HERE/VERSION")"
fi

JSON="$(curl -fsSL -H 'User-Agent: ISDC-2027-GCS-Updater' "https://api.github.com/repos/$REPO/releases/latest")"
LATEST="$(python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"].lstrip("v"))' <<< "$JSON")"

echo "Installed version: v$CUR"
echo "Latest release:    v$LATEST"

IS_NEWER="$(python3 - "$CUR" "$LATEST" <<'PY'
import sys
def parse(v): return tuple(int(x) for x in v.split(".")[:3])
print("1" if parse(sys.argv[2]) > parse(sys.argv[1]) else "0")
PY
)"

if [ "$IS_NEWER" != "1" ]; then
    echo "[OK] Already up to date (v$CUR)."
    exit 0
fi

echo "[UPDATE AVAILABLE] v$CUR -> v$LATEST"
if [ "$APPLY" -ne 1 ]; then
    echo "Re-run with --apply to download and update cleanly (preserves isdc_recordings/ and isdc_map_cache/)."
    exit 0
fi

OS="$(uname -s)"
case "$OS" in
    Linux)  SUFFIX="gcs-linux-x64.tar.gz" ;;
    Darwin) SUFFIX="gcs-macos-arm64.tar.gz" ;;
    *)      echo "[ERROR] Unsupported OS: $OS"; exit 1 ;;
esac

URL="$(python3 - "$SUFFIX" <<< "$JSON" <<'PY'
import json, sys
suf = sys.argv[1]
rel = json.load(sys.stdin)
for a in rel.get("assets", []):
    if a["name"].endswith(suf):
        print(a["browser_download_url"])
        sys.exit(0)
sys.exit(1)
PY
)"

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT
curl -fsSL -o "$TMP_DIR/pkg.tar.gz" "$URL"
tar -xzf "$TMP_DIR/pkg.tar.gz" -C "$TMP_DIR"

SRC_DIR="$(find "$TMP_DIR" -mindepth 1 -maxdepth 1 -type d | head -n 1)"
[ -n "$SRC_DIR" ] || SRC_DIR="$TMP_DIR"

if command -v rsync >/dev/null 2>&1; then
    rsync -a --exclude='isdc_recordings/' --exclude='isdc_map_cache/' --exclude='.env' "$SRC_DIR/" "$HERE/"
else
    tar -C "$SRC_DIR" --exclude='isdc_recordings' --exclude='isdc_map_cache' --exclude='.env' -cf - . | tar -C "$HERE" -xf -
fi
chmod +x "$HERE/isdc-gcs" "$HERE"/*.sh 2>/dev/null || true
echo "[OK] Updated cleanly to v$LATEST (user recordings & map cache preserved)."
