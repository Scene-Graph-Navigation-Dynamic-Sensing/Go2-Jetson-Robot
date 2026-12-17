#!/usr/bin/env bash
# Save the map while mapping runs (the dashboard with Build map, or `start.sh record`).
#   scripts/save_map.sh kitchen
# MAP_SOURCE=zed (default): $MAPS_DIR/kitchen.area (the ZED's area memory, to relocalize)
# and kitchen.pgm/.yaml (the depth grid). MAP_SOURCE=lidar: slam_toolbox's
# kitchen.posegraph/.data and kitchen.pgm/.yaml. Copied into the newest run folder too.
source "$(dirname "$0")/env.sh" || exit 1
name="${1:?Usage: $0 <map name>}"
[[ "$name" =~ ^[A-Za-z0-9_-]{1,40}$ ]] || { echo "Map name must be 1-40 letters, digits, - or _" >&2; exit 1; }
mkdir -p "$MAPS_DIR"
base="$MAPS_DIR/$name"
if [[ "${MAP_SOURCE:-zed}" == zed ]]; then
  out=$(ros2 service call /zed/zed_node/save_area_memory zed_msgs/srv/SaveAreaMemory \
    "{area_file_path: '$base.area'}") || exit 1
  echo "$out" | tail -1
  grep -q "success=True" <<<"$out" || { echo "The ZED did not save its area memory" >&2; exit 1; }
  ros2 run nav2_map_server map_saver_cli -f "$base" --ros-args -p map_subscribe_transient_local:=true \
    || exit 1
else
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$base'}" || exit 1
  ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$base'}}" || exit 1
fi
run=$(ls -td "$RUNS_DIR"/*/ 2>/dev/null | head -1)
if [[ -n "$run" ]]; then
  mkdir -p "$run/map" && cp "$base".* "$run/map/" && echo "Map copied into $run/map"
fi
ls -l "$base".*
