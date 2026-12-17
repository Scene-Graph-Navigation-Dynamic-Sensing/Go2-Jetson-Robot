#!/usr/bin/env bash
# Reuse the installed Go2/Jazzy environment; no system installs or robot connection.
set -eo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
if [[ ! -f "$repo/robot.env" ]]; then
  cp "$repo/robot.env.example" "$repo/robot.env"
  chmod 600 "$repo/robot.env"
  python3 - "$repo/robot.env" <<'PY'
import os
import pathlib
import re
import sys
p = pathlib.Path(sys.argv[1])
text = p.read_text()
for key, value in {"GO2_WS": os.path.expanduser("~/ros2_ws"),
                   "DRIVER_VENV": os.path.expanduser("~/go2/ros_venv")}.items():
    text = re.sub(rf"^{key}=.*$", f'{key}="{value}"', text, flags=re.M)
p.write_text(text)
PY
fi
source "$repo/scripts/env.sh" --dashboard-build
[[ "$ROS_DOMAIN_ID" != 100 ]] || { echo "Domain 100 is reserved for simulation" >&2; exit 1; }
dashboard="${DASHBOARD_REPO:-$(dirname "$repo")/Go2-Control-Dashboard}"
[[ -f "$dashboard/server.py" ]] || { echo "Missing dashboard checkout: $dashboard" >&2; exit 1; }
python="${DRIVER_VENV:+$DRIVER_VENV/bin/}python3"
"$python" -c 'import aiohttp, cv2, numpy, rclpy; from go2_interfaces.msg import Go2State, WebRtcReq, IMU'
for package in go2_robot_sdk robot_state_publisher pointcloud_to_laserscan; do
  ros2 pkg prefix "$package" >/dev/null
done
mkdir -p "$ROBOT_WS/src"
target="$ROBOT_WS/src/go2_jetson"
if [[ -e "$target" || -L "$target" ]]; then
  [[ "$(readlink -f "$target")" == "$repo/go2_jetson" ]] || {
    echo "Refusing to replace existing package at $target" >&2; exit 1;
  }
else
  ln -s "$repo/go2_jetson" "$target"
fi
cd "$ROBOT_WS"
colcon build --symlink-install --packages-select go2_jetson
mkdir -p "$HOME/.local/state/go2"
{
  date -u +'%Y-%m-%dT%H:%M:%SZ'
  cat /etc/os-release
  cat /etc/nv_tegra_release 2>/dev/null || true
  echo "ROS_DISTRO=$ROS_DISTRO ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
  echo "GO2_WS=$GO2_WS DRIVER_VENV=$DRIVER_VENV ROBOT_WS=$ROBOT_WS"
  git -C "$GO2_WS/src" rev-parse HEAD
  git -C "$repo" rev-parse HEAD
  git -C "$repo" status --short
  git -C "$dashboard" rev-parse HEAD
  git -C "$dashboard" status --short
  "$python" -m pip freeze
} > "$HOME/.local/state/go2/dashboard-environment.txt"
"$repo/scripts/check_dashboard.sh"
