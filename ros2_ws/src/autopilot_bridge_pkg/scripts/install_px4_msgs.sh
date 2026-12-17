#!/usr/bin/env bash
set -euo pipefail

WS_DIR="${1:-$HOME/autonomous_drone_ws}"
mkdir -p "$WS_DIR/src"

if [ ! -d "$WS_DIR/src/px4_msgs" ]; then
  git clone --depth 1 https://github.com/PX4/px4_msgs.git "$WS_DIR/src/px4_msgs"
else
  echo "px4_msgs already exists in $WS_DIR/src/px4_msgs"
fi

echo "Now rebuild with: cd $WS_DIR && colcon build --packages-up-to autopilot_bridge_pkg"
