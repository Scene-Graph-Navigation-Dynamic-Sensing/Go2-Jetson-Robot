#!/usr/bin/env bash
# Save the SLAM map while `start.sh record` is running.
#   scripts/save_map.sh kitchen
# Writes $MAPS_DIR/kitchen.posegraph/.data (for online localization) and
# kitchen.pgm/.yaml (an image), and copies them into the newest run folder.
source "$(dirname "$0")/env.sh" || exit 1
name="${1:?Usage: $0 <map name>}"
mkdir -p "$MAPS_DIR"
base="$MAPS_DIR/$name"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$base'}" || exit 1
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$base'}}" || exit 1
run=$(ls -td "$RUNS_DIR"/*/ 2>/dev/null | head -1)
if [[ -n "$run" ]]; then
  mkdir -p "$run/map" && cp "$base".* "$run/map/" && echo "Map copied into $run/map"
fi
ls -l "$base".*
