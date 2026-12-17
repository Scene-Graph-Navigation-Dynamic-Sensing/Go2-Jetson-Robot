#!/usr/bin/env bash
# Test planner for the dashboard's command box: understands "go to X Y" (map metres).
# Run it next to the dashboard; connect with Navigation on. See docs/task_topics.md.
source "$(dirname "$0")/env.sh" || exit 1
exec ros2 run go2_jetson task_stub
