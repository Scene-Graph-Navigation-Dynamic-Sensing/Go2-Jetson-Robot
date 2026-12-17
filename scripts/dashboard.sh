#!/usr/bin/env bash
set -eo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
source "$repo/scripts/env.sh"
export DASHBOARD_REPO="${DASHBOARD_REPO:-$(dirname "$repo")/Go2-Control-Dashboard}"
export DASHBOARD_DRIVER_SCRIPT="$repo/scripts/dashboard_driver.sh"
export DASHBOARD_SAVE_MAP_SCRIPT="$repo/scripts/save_map.sh"
export DASHBOARD_ROBOT_ENV="$repo/robot.env"
export GO2_MANAGED_CONTROL=1
export DASHBOARD_PYTHON="${DRIVER_VENV:+$DRIVER_VENV/bin/}python3"
exec "$DASHBOARD_REPO/run.sh" --host "${DASHBOARD_HOST:-127.0.0.1}" \
  --port "${DASHBOARD_PORT:-8090}" "$@"
