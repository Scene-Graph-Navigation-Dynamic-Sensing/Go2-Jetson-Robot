"""Offline run: robot with SLAM mapping, and a rosbag of everything the server needs.

ros2 launch go2_jetson record.launch.py name:=kitchen
Drive with the remote. The bag goes to $RUNS_DIR/<date>_<name>/ (default ~/go2_runs).
Save the map with scripts/save_map.sh before stopping.
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def topics(share):
    with open(os.path.join(share, "config", "record_topics.txt")) as f:
        return [t.strip() for t in f if t.strip() and not t.startswith("#")]


def bag(context):
    share = get_package_share_directory("go2_jetson")
    name = LaunchConfiguration("name").perform(context)
    runs = os.path.expanduser(os.environ.get("RUNS_DIR", "~/go2_runs"))
    os.makedirs(runs, exist_ok=True)
    out = os.path.join(runs, f"{time.strftime('%Y%m%d_%H%M%S')}_{name}")
    print(f"Recording to {out}", flush=True)
    return [ExecuteProcess(
        cmd=["ros2", "bag", "record", "-o", out, "-s", "mcap",
             "--storage-preset-profile", "zstd_fast", *topics(share)],
        output="screen")]


def generate_launch_description():
    share = get_package_share_directory("go2_jetson")
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "robot.launch.py")),
        launch_arguments={"slam": "mapping", "mode": "record"}.items())
    return LaunchDescription([
        DeclareLaunchArgument("name", default_value="run", description="short run name"),
        robot, OpaqueFunction(function=bag),
    ])
