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

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("zed_wrapper"), "launch", "zed_camera.launch.py")),
        condition=IfCondition(zed),
        launch_arguments={
            # Our unit reports itself as a ZED 2 (USB id 2b03:f780). Set ZED_MODEL in robot.env.
            "camera_model": env("ZED_MODEL", "zed2"), "camera_name": "zed",
            # The Go2 driver owns odom -> base_link; the ZED must not publish TF too.
            "publish_tf": "false", "publish_map_tf": "false",
            "ros_params_override_path": os.path.join(share, "config", "zed_override.yaml"),
        }.items())

    # Where the camera sits on the robot. Measure it and set ZED_MOUNT in robot.env:
    # "x y z roll pitch yaw" in metres and radians, from base_link to zed_camera_link.
    mount = env("ZED_MOUNT", "0.25 0.0 0.12 0.0 0.0 0.0").split()
    camera_tf = Node(
        package="tf2_ros", executable="static_transform_publisher", name="zed_mount_tf",
        condition=IfCondition(zed),
        arguments=["--x", mount[0], "--y", mount[1], "--z", mount[2],
                   "--roll", mount[3], "--pitch", mount[4], "--yaw", mount[5],
                   "--frame-id", "base_link", "--child-frame-id", "zed_camera_link"])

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
