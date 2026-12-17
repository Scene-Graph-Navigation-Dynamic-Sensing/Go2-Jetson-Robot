#!/usr/bin/env bash
# Called by the dashboard. The IP argument is runtime state, never baked into setup.
set -eo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
source "$repo/scripts/env.sh"
usage='Usage: dashboard_driver.sh <current robot IPv4> [slam=true|false] [nav2=true|false] [zed=true|false] [record=<run name>] [map=<saved map>]'
[[ $# -ge 1 && $# -le 6 ]] || { echo "$usage" >&2; exit 1; }
export ROBOT_IP
ROBOT_IP=$(python3 -c 'import ipaddress,sys; print(ipaddress.IPv4Address(sys.argv[1]))' "$1")
if [[ -z "${ROBOT_AES_KEY:-}" && -f "$HOME/go2/aes_key" ]]; then
  export ROBOT_AES_KEY
  ROBOT_AES_KEY=$(cat "$HOME/go2/aes_key")
fi
slam=false nav=false zed=false record="" map=""
legacy=(slam nav zed record)  # older dashboards pass the values in this order, without names
i=0
for arg in "${@:2}"; do
  if [[ "$arg" == *=* ]]; then
    key="${arg%%=*}"; value="${arg#*=}"
  else
    key="${legacy[$i]:-}"; value="$arg"
  fi
  i=$((i + 1))
  case "$key" in
    slam) slam="$value" ;;
    nav|nav2) nav="$value" ;;
    zed) zed="$value" ;;
    record) record="$value" ;;
    map) map="$value" ;;
    *) echo "$usage" >&2; exit 1 ;;
  esac
done
for flag in "$slam" "$nav" "$zed"; do
  [[ "$flag" == true || "$flag" == false ]] || { echo 'Launch flags must be true or false' >&2; exit 1; }
done
for name in "$record" "$map"; do
  [[ -z "$name" || "$name" =~ ^[A-Za-z0-9_-]{1,40}$ ]] || { echo 'Run and map names must be 1-40 letters, digits, - or _' >&2; exit 1; }
done
if [[ -n "$map" ]]; then
  [[ "$slam" == false ]] || { echo 'Build map and Use saved map cannot run together' >&2; exit 1; }
  [[ -f "$MAPS_DIR/$map.posegraph" ]] || { echo "No saved map $MAPS_DIR/$map.posegraph" >&2; exit 1; }
fi
export GO2_DASHBOARD_COMMANDS="${DASHBOARD_REPO:-$(dirname "$repo")/Go2-Control-Dashboard}/commands.py"
[[ -f "$GO2_DASHBOARD_COMMANDS" ]] || { echo "Missing command catalog: $GO2_DASHBOARD_COMMANDS" >&2; exit 1; }
mkdir -p "$HOME/.local/state/go2"
exec flock --nonblock --no-fork "$HOME/.local/state/go2/dashboard-driver.lock" \
  ros2 launch go2_jetson dashboard_driver.launch.py slam:="$slam" nav2:="$nav" zed:="$zed" record:="$record" map:="$map"
