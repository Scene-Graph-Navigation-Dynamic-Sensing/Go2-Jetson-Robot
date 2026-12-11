#!/usr/bin/env bash
# Report what is installed and reachable. Changes nothing.
repo="$(cd "$(dirname "$0")/.." && pwd)"
ok() { printf '  ok    %s\n' "$*"; }
bad() { printf '  FAIL  %s\n' "$*"; }
echo "System"
if [[ -f /etc/nv_tegra_release ]]; then ok "Jetson: $(head -1 /etc/nv_tegra_release | cut -c1-60)"; else bad "not a Jetson"; fi
. /etc/os-release; [[ "$VERSION_ID" == 22.04 || "$VERSION_ID" == 24.04 ]] && ok "$PRETTY_NAME" || bad "$PRETTY_NAME (needs 22.04 or 24.04)"
df -h "$HOME" | awk 'NR==2 {print "  info  free disk: " $4}'
echo "Software"
ls -d /opt/ros/*/ >/dev/null 2>&1 && ok "ROS 2 $(ls /opt/ros | paste -sd' ')" || bad "ROS 2 missing"
if [[ -f /usr/local/zed/include/sl/Camera.hpp ]]; then
  v=$(grep -E "#define ZED_SDK_(MAJOR|MINOR|PATCH)_VERSION" /usr/local/zed/include/sl/Camera.hpp | awk '{print $3}' | paste -sd.)
  ok "ZED SDK $v"
else bad "ZED SDK missing"; fi
command -v zenoh-bridge-ros2dds >/dev/null && ok "zenoh-bridge-ros2dds" || bad "zenoh-bridge-ros2dds missing"
if source "$repo/scripts/env.sh" 2>/dev/null; then
  for p in go2_robot_sdk zed_wrapper go2_jetson slam_toolbox nav2_bt_navigator nav2_velocity_smoother rosbag2_storage_mcap; do
    ros2 pkg prefix "$p" >/dev/null 2>&1 && ok "package $p" || bad "package $p missing"
  done
  echo "Network"
  ping -c1 -W2 "$ROBOT_IP" >/dev/null && ok "robot $ROBOT_IP answers" || bad "robot $ROBOT_IP does not answer"
  timeout 3 bash -c "</dev/tcp/$ROBOT_IP/9991" 2>/dev/null && ok "robot port 9991 open" || bad "robot port 9991 closed"
  if command -v tailscale >/dev/null; then
    tailscale ping -c 1 "$SERVER" >/dev/null 2>&1 && ok "server $SERVER over Tailscale" || bad "server $SERVER not reachable over Tailscale"
  else bad "tailscale not installed"; fi
else
  bad "robot.env or workspace missing (run ./setup.sh)"
fi
