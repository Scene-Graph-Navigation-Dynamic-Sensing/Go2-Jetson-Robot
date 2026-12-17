"""Robot driver, ZED camera, camera mount TF and the safety gate.

ros2 launch go2_jetson robot.launch.py [slam:=mapping] [zed:=false]
ROBOT_IP and the mount offsets come from robot.env (scripts/start.sh loads it).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from go2_jetson.sensors import zed_camera, zed_mount_tf


def env(name, default):
    return os.environ.get(name, default)


def generate_launch_description():
    share = get_package_share_directory("go2_jetson")
    slam = LaunchConfiguration("slam")
    zed = LaunchConfiguration("zed")
    enclosure = env("ENCLOSURE_ATTACHED", "true").lower() in ("1", "true", "yes")

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("go2_robot_sdk"), "launch", "robot.launch.py")),
        launch_arguments={
            "rviz2": "false", "nav2": "false", "foxglove": "true",
            "slam": PythonExpression(["'true' if '", slam, "' == 'mapping' else 'false'"]),
        }.items())

    camera = zed_camera(share, get_package_share_directory("zed_wrapper"), IfCondition(zed))
    camera_tf = zed_mount_tf(IfCondition(zed))

    gate = Node(
        package="go2_jetson", executable="gate", name="go2_jetson_gate", output="screen",
        parameters=[{
            "enclosure_attached": enclosure,
            "watch_link": LaunchConfiguration("watch_link"),
            "mode": LaunchConfiguration("mode"),
        }])

    return LaunchDescription([
        DeclareLaunchArgument("slam", default_value="off", description="off or mapping"),
        DeclareLaunchArgument("zed", default_value="true"),
        DeclareLaunchArgument("watch_link", default_value="false"),
        DeclareLaunchArgument("mode", default_value="robot"),
        driver, camera, camera_tf, gate,
    ])
