#!/usr/bin/env bash
# Push locally implemented RPi companion code (rpi_companion + pixhawk) directly to the RPi 5.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "$SCRIPT_DIR/deploy_to_rpi.sh" --local "$@"
