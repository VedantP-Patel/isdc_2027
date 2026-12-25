#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE"

BIN="$HERE/isdc-gcs"
if [ ! -x "$BIN" ]; then
    chmod +x "$BIN" 2>/dev/null || true
fi
if [ ! -x "$BIN" ]; then
    echo "[ERROR] isdc-gcs binary not found in $HERE"
    exit 1
fi

# Prefer high-performance GPU; automatically fall back to GL if Vulkan driver is unavailable
export WGPU_POWER_PREF="${WGPU_POWER_PREF:-high}"
set +e
"$BIN" "$@"
RC=$?
set -e

if [ "$RC" -ne 0 ] && [ -z "${WGPU_BACKEND:-}" ]; then
    echo "[WARN] GCS exited with $RC — retrying with OpenGL fallback (WGPU_BACKEND=gl)..."
    WGPU_BACKEND=gl "$BIN" "$@"
fi
