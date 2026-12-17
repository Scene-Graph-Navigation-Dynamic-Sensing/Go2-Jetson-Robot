#!/usr/bin/env bash
# Turn the server planner's /task/goal into Nav2 goals (go2_jetson/task_goals.py).
# Run with zenoh_link.sh and the dashboard connected with Navigation on.
source "$(dirname "$0")/env.sh" || exit 1
exec ros2 run go2_jetson task_goals
