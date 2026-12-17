#!/usr/bin/env bash
# Save the SLAM map while mapping runs (`start.sh record`, or the dashboard with Build map).
#   scripts/save_map.sh kitchen
# Writes $MAPS_DIR/kitchen.posegraph/.data (for online localization) and
# kitchen.pgm/.yaml (an image), and copies them into the newest run folder.
source "$(dirname "$0")/env.sh" || exit 1
name="${1:?Usage: $0 <map name>}"
[[ "$name" =~ ^[A-Za-z0-9_-]{1,40}$ ]] || { echo "Map name must be 1-40 letters, digits, - or _" >&2; exit 1; }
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
