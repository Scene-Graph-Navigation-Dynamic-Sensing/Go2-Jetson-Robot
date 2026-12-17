"""ZED camera, its mount TF and the run recorder, shared by the robot and dashboard launches."""

import os
import re
import time

from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

RUN_NAME = re.compile(r"[A-Za-z0-9_-]{1,40}")
DEFAULT_MOUNT = "0.25 0.0 0.12 0.0 0.0 0.0"


def zed_camera(go2_jetson_share, zed_wrapper_share, condition=None, override=None):
    """zed-ros2-wrapper with our 640x360, 10 Hz settings (or `override`, a params file).

    The Go2 driver owns odom -> base_link, so the ZED publishes no odom or map TF;
    with tracking on, zed_localization turns its pose into map -> odom.
    The wrapper still publishes its own URDF: zed_camera_link -> the optical frames.
    """
    extra = {"condition": condition} if condition is not None else {}
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(zed_wrapper_share, "launch", "zed_camera.launch.py")),
        launch_arguments={
            # Our unit reports itself as a ZED 2 (USB id 2b03:f780). Set ZED_MODEL in robot.env.
            "camera_model": os.environ.get("ZED_MODEL", "zed2"), "camera_name": "zed",
            "publish_tf": "false", "publish_map_tf": "false",
            "ros_params_override_path": override or os.path.join(go2_jetson_share, "config", "zed_override.yaml"),
        }.items(), **extra)


def mount_values(text):
    """ZED_MOUNT "x y z roll pitch yaw" (m, rad) -> six strings, or ValueError."""
    values = text.split()
    if len(values) != 6:
        raise ValueError(f"ZED_MOUNT needs 6 numbers, got {text!r}")
    for v in values:
        float(v)
    return values


def zed_mount_tf(condition=None):
    """Static base_link -> zed_camera_link from ZED_MOUNT in robot.env. Measure the real mount."""
    extra = {"condition": condition} if condition is not None else {}
    m = mount_values(os.environ.get("ZED_MOUNT", DEFAULT_MOUNT))
    return Node(
        package="tf2_ros", executable="static_transform_publisher", name="zed_mount_tf",
        arguments=["--x", m[0], "--y", m[1], "--z", m[2],
                   "--roll", m[3], "--pitch", m[4], "--yaw", m[5],
                   "--frame-id", "base_link", "--child-frame-id", "zed_camera_link"],
        **extra)


def record_topics(go2_jetson_share):
    with open(os.path.join(go2_jetson_share, "config", "record_topics.txt")) as f:
        return [t.strip() for t in f if t.strip() and not t.strip().startswith("#")]


def run_folder(name, runs_dir=None, stamp=None):
    """$RUNS_DIR/<date>_<time>_<name>. The name must be a short plain word."""
    if not RUN_NAME.fullmatch(name):
        raise ValueError(f"Run name must be 1-40 letters, digits, - or _: {name!r}")
    runs = os.path.expanduser(runs_dir or os.environ.get("RUNS_DIR", "~/go2_runs"))
    return os.path.join(runs, f"{stamp or time.strftime('%Y%m%d_%H%M%S')}_{name}")


def bag_command(out, topics):
    return ["ros2", "bag", "record", "-o", out, "-s", "mcap",
            "--storage-preset-profile", "zstd_fast", *topics]


def bag_recorder(go2_jetson_share, name):
    """ros2 bag record of record_topics.txt into a new run folder."""
    out = run_folder(name)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    print(f"Recording to {out}", flush=True)
    return ExecuteProcess(cmd=bag_command(out, record_topics(go2_jetson_share)), output="screen")
