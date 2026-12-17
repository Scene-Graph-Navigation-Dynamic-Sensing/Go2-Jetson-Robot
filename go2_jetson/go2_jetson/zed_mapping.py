"""Map and position from the ZED SDK (MAP_SOURCE=zed, the default).

Build map: the ZED's positional tracking (GEN_3, IMU, Go2 leg odometry as its
motion prior) with area memory for loop closure, zed_localization for
map -> odom and depth_grid for /map. Use saved map: the same, starting from
$MAPS_DIR/<name>.area (the ZED relocalizes in it) and <name>.yaml (the grid).
save_map.sh writes both. MAP_SOURCE=lidar keeps the old slam_toolbox path.
"""

import os
import tempfile

import yaml
from launch_ros.actions import Node

from go2_jetson.sensors import DEFAULT_MOUNT, mount_values, zed_camera

DEFAULT_BASE_HEIGHT = 0.30    # m, base_link above the floor with the Go2 standing


def map_source():
    source = os.environ.get("MAP_SOURCE", "zed").strip().lower() or "zed"
    if source not in ("zed", "lidar"):
        raise RuntimeError(f"MAP_SOURCE must be zed or lidar, not {source!r}")
    return source


def initial_camera_pose(mount, base_height):
    """zed_camera_link in the ZED map frame at start: base_link at the origin, on the floor plane.
    The robot starts level, so the mount's offset only gains the base height."""
    x, y, z, roll, pitch, yaw = (float(v) for v in mount)
    return [x, y, z + base_height, roll, pitch, yaw]


def tracking_params(base_file, area_file, mount, base_height):
    """zed_override.yaml plus positional tracking, written to a temporary file."""
    with open(base_file) as f:
        params = yaml.safe_load(f)
    ros = params.setdefault("/**", {}).setdefault("ros__parameters", {})
    ros["pos_tracking"] = {
        "pos_tracking_enabled": True,
        "pos_tracking_mode": "GEN_3",
        "imu_fusion": True,
        "area_memory": True,
        "area_file_path": area_file,
        "save_area_memory_on_closing": False,
        "set_gravity_as_origin": True,
        "initial_base_pose": initial_camera_pose(mount, base_height),
        "motion_prior": {"enabled": os.environ.get("ZED_MOTION_PRIOR", "true") == "true",
                         "topic": "/odom", "measured_axes": "['TX','TY','RZ']"},
    }
    out = tempfile.NamedTemporaryFile("w", prefix="zed_tracking_", suffix=".yaml", delete=False)
    with out:
        yaml.safe_dump(params, out)
    return out.name


def zed_mapping(go2_jetson_share, zed_wrapper_share, maps_dir, saved_map=""):
    """ZED with tracking, zed_localization and depth_grid. saved_map: a name in maps_dir, or ""."""
    if saved_map:
        base = os.path.join(maps_dir, saved_map)
        for ext in (".area", ".yaml"):
            if not os.path.exists(base + ext):
                raise RuntimeError(f"No saved map {base}{ext}. Save a map while mapping first.")
        area, initial = base + ".area", base + ".yaml"
    else:
        # a path that does not exist: the ZED starts a new area memory; save_map.sh names the file
        area, initial = os.path.join(tempfile.mkdtemp(prefix="zed_area_"), "new.area"), ""
    mount = mount_values(os.environ.get("ZED_MOUNT", DEFAULT_MOUNT))
    base_height = float(os.environ.get("BASE_HEIGHT", DEFAULT_BASE_HEIGHT))
    override = tracking_params(os.path.join(go2_jetson_share, "config", "zed_override.yaml"),
                               area, mount, base_height)
    return [
        zed_camera(go2_jetson_share, zed_wrapper_share, override=override),
        Node(package="go2_jetson", executable="zed_localization", output="screen",
             parameters=[{"saved_map": bool(saved_map)}]),
        Node(package="go2_jetson", executable="depth_grid", output="screen",
             parameters=[{"initial_map": initial}]),
    ]
