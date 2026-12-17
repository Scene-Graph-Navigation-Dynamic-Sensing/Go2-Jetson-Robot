#!/usr/bin/env bash
# Offline readiness check: never probes a robot or starts its driver.
set -eo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
source "$repo/scripts/env.sh"
python="${DRIVER_VENV:+$DRIVER_VENV/bin/}python3"
"$python" -c 'import aiohttp, cv2, numpy, rclpy; from go2_interfaces.msg import Go2State, WebRtcReq, IMU; from go2_jetson.control_policy import ControlPolicy; print("OK: Python, ROS, driver messages and control policy")'
"$python" -c 'from go2_robot_sdk.presentation.go2_driver_node import Go2DriverNode; from go2_jetson.dashboard_gate import DashboardGate; print("OK: driver and control gate runtime imports")'
dashboard="${DASHBOARD_REPO:-$(dirname "$repo")/Go2-Control-Dashboard}"
"$python" - "$dashboard/commands.py" <<'CHECK'
import runpy
import sys
assert callable(runpy.run_path(sys.argv[1]).get("request_allowed")), "Update the dashboard command catalog"
print("OK: full shared dashboard command catalog")
CHECK
for package in go2_robot_sdk go2_jetson robot_state_publisher pointcloud_to_laserscan; do
  ros2 pkg prefix "$package"
done
ros2 launch go2_jetson dashboard_driver.launch.py --show-args >/dev/null
echo "OK: dashboard driver launch loads (no nodes started)"
echo "ROS $ROS_DISTRO | domain $ROS_DOMAIN_ID | robot IP supplied on Connect"
echo "Dashboard: http://${DASHBOARD_HOST:-127.0.0.1}:${DASHBOARD_PORT:-8090}"
