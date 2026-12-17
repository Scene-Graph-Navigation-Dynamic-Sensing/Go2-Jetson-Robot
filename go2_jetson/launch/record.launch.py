"""Offline run: robot with SLAM mapping, and a rosbag of everything the server needs.

ros2 launch go2_jetson record.launch.py name:=kitchen
Drive with the remote. The bag goes to $RUNS_DIR/<date>_<name>/ (default ~/go2_runs).
Save the map with scripts/save_map.sh before stopping.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from go2_jetson.sensors import bag_recorder


def bag(context):
    name = LaunchConfiguration("name").perform(context)
    return [bag_recorder(get_package_share_directory("go2_jetson"), name)]


def generate_launch_description():
    share = get_package_share_directory("go2_jetson")
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "robot.launch.py")),
        launch_arguments={"slam": "mapping", "mode": "record"}.items())
    return LaunchDescription([
        DeclareLaunchArgument("name", default_value="run", description="short run name"),
        robot, OpaqueFunction(function=bag),
    ])
