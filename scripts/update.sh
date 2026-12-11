#!/usr/bin/env bash
# Pull the newest code and rebuild. Needs internet; the robot runs fine without it.
#   scripts/update.sh          rebuild go2_jetson only (fast)
#   scripts/update.sh --all    rebuild the whole workspace
repo="$(cd "$(dirname "$0")/.." && pwd)"
git -C "$repo" pull --ff-only || { echo "Update failed: no internet, or local changes."; exit 1; }
source "$repo/scripts/env.sh" || exit 1
cd "$ROBOT_WS" || exit 1
if [[ "$1" == "--all" ]]; then
  colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release --packages-skip zed_debug
else
  colcon build --symlink-install --packages-select go2_jetson
fi || exit 1
if systemctl is-active --quiet go2-robot 2>/dev/null; then
  echo "Restarting go2-robot service."
  sudo systemctl restart go2-robot
fi
