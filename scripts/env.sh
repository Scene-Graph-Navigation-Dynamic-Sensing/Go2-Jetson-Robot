# Source this file: loads ROS 2, the workspaces and robot.env.
_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$_repo/robot.env" ]]; then
  echo "Missing $_repo/robot.env. Run ./setup.sh first." >&2
  return 1
fi
set -a
source "$_repo/robot.env"
set +a
for _d in jazzy humble; do
  [[ -f /opt/ros/$_d/setup.bash ]] && { source /opt/ros/$_d/setup.bash; break; }
done
[[ -n "$GO2_WS" && -f "$GO2_WS/install/setup.bash" ]] && source "$GO2_WS/install/setup.bash"
[[ -n "$ZED_WS" && -f "$ZED_WS/install/setup.bash" ]] && source "$ZED_WS/install/setup.bash"
if [[ -f "$ROBOT_WS/install/setup.bash" ]]; then
  source "$ROBOT_WS/install/setup.bash"
elif [[ "${1:-}" != "--dashboard-build" ]]; then
  echo "Workspace $ROBOT_WS is not built. Run ./setup.sh." >&2
  return 1
fi
if [[ -n "$DRIVER_VENV" ]]; then
  _site=$(ls -d "$DRIVER_VENV"/lib/python3*/site-packages 2>/dev/null | head -1)
  [[ -n "$_site" ]] && export PYTHONPATH="$_site:$PYTHONPATH"
fi
export GO2_JETSON_REPO="$_repo"
unset _repo _site _d
