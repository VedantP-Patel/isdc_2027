#!/usr/bin/env bash
# Thin Linux wrapper around the C++ deploy_rpi tool (local-only RPi code deployer).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOOLS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$TOOLS_DIR/.." && pwd)"

BIN=""
for cand in "$REPO_ROOT/build/tools/deploy_rpi" "$TOOLS_DIR/build/deploy_rpi"; do
  if [[ -x "$cand" ]]; then
    BIN="$cand"
    break
  fi
done

if [[ -z "$BIN" ]] && [[ -f "$TOOLS_DIR/CMakeLists.txt" ]] && command -v cmake >/dev/null 2>&1; then
  cmake -S "$TOOLS_DIR" -B "$TOOLS_DIR/build" -DCMAKE_BUILD_TYPE=Release >/dev/null
  cmake --build "$TOOLS_DIR/build" --target deploy_rpi -j"$(nproc)" >/dev/null
  BIN="$TOOLS_DIR/build/deploy_rpi"
fi

if [[ -z "$BIN" ]] || [[ ! -x "$BIN" ]]; then
  echo "[ERROR] C++ deploy_rpi binary not found and cmake build unavailable." >&2
  exit 1
fi

exec "$BIN" --repo-root "$REPO_ROOT" "$@"
