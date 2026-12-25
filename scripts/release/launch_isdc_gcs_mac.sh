#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE"

BIN="$HERE/isdc-gcs"
if [ ! -x "$BIN" ]; then
    chmod +x "$BIN" 2>/dev/null || true
fi

# Clear macOS Gatekeeper quarantine attribute if downloaded from browser
xattr -dr com.apple.quarantine "$HERE" 2>/dev/null || true

exec "$BIN" "$@"
