#!/usr/bin/env bash
# Start the robot.
#   scripts/start.sh robot              driver, camera and safety gate
#   scripts/start.sh record [name]      offline run: mapping and a rosbag
#   scripts/start.sh online <map>       localization, Nav2 and the server link
if [[ "${1:-}" == dashboard ]]; then
  shift
  exec "$(dirname "$0")/dashboard.sh" "$@"
fi
source "$(dirname "$0")/env.sh" || exit 1
mode="${1:-robot}"
case "$mode" in
  robot)  exec ros2 launch go2_jetson robot.launch.py ;;
  record) exec ros2 launch go2_jetson record.launch.py name:="${2:-run}" ;;
  online)
    [[ -n "$2" ]] || { echo "Usage: $0 online <map name>"; exit 1; }
    exec ros2 launch go2_jetson online.launch.py map:="$2" ;;
  *) echo "Unknown mode '$mode'. Use dashboard, robot, record or online."; exit 1 ;;
esac
