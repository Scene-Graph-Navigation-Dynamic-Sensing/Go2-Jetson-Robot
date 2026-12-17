#!/usr/bin/env bash
# Link the robot to the lab server over Tailscale: zenoh-bridge-ros2dds as a client
# that dials SERVER:ZENOH_PORT. Only the topics in config/zenoh_robot.json5 cross.
#   scripts/zenoh_link.sh
source "$(dirname "$0")/env.sh" || exit 1
bridge="${ZENOH_BRIDGE:-$(command -v zenoh-bridge-ros2dds || echo "$HOME/.local/bin/zenoh-bridge-ros2dds")}"
[[ -x "$bridge" ]] || { echo "zenoh-bridge-ros2dds not found (install it to ~/.local/bin)" >&2; exit 1; }
[[ -n "$SERVER" ]] || { echo "Set SERVER in robot.env (the server's Tailscale IP)" >&2; exit 1; }
config="$(ros2 pkg prefix go2_jetson)/share/go2_jetson/config/zenoh_robot.json5"
exec "$bridge" -c "$config" -e "tcp/$SERVER:${ZENOH_PORT:-7447}" -d "${ROS_DOMAIN_ID:-0}"
