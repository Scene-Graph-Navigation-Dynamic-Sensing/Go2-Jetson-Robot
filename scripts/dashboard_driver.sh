#!/usr/bin/env bash
# Called by the dashboard. The IP argument is runtime state, never baked into setup.
set -eo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
source "$repo/scripts/env.sh"
[[ $# -ge 1 && $# -le 5 ]] || { echo 'Usage: dashboard_driver.sh <current robot IPv4> [slam true|false] [nav2 true|false] [zed true|false] [run name]' >&2; exit 1; }
export ROBOT_IP
ROBOT_IP=$(python3 -c 'import ipaddress,sys; print(ipaddress.IPv4Address(sys.argv[1]))' "$1")
if [[ -z "${ROBOT_AES_KEY:-}" && -f "$HOME/go2/aes_key" ]]; then
  export ROBOT_AES_KEY
  ROBOT_AES_KEY=$(cat "$HOME/go2/aes_key")
fi
slam="${2:-false}"
nav="${3:-false}"
zed="${4:-false}"
record="${5:-}"
for flag in "$slam" "$nav" "$zed"; do
  [[ "$flag" == true || "$flag" == false ]] || { echo 'Launch flags must be true or false' >&2; exit 1; }
done
[[ -z "$record" || "$record" =~ ^[A-Za-z0-9_-]{1,40}$ ]] || { echo 'Run name must be 1-40 letters, digits, - or _' >&2; exit 1; }
export GO2_DASHBOARD_COMMANDS="${DASHBOARD_REPO:-$(dirname "$repo")/Go2-Control-Dashboard}/commands.py"
[[ -f "$GO2_DASHBOARD_COMMANDS" ]] || { echo "Missing command catalog: $GO2_DASHBOARD_COMMANDS" >&2; exit 1; }
mkdir -p "$HOME/.local/state/go2"
exec flock --nonblock --no-fork "$HOME/.local/state/go2/dashboard-driver.lock" \
  ros2 launch go2_jetson dashboard_driver.launch.py slam:="$slam" nav2:="$nav" zed:="$zed" record:="$record"
