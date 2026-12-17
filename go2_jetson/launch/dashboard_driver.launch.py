"""Go2 camera/lidar + dashboard gate, with optional SLAM/Nav2, ZED camera and run recording.

zed:=true starts the ZED with its mount TF. record:=<name> writes a bag of
record_topics.txt to $RUNS_DIR/<date>_<time>_<name> (an empty name records nothing).
map:=<name> localizes on $MAPS_DIR/<name>.posegraph (saved with Save map) instead of mapping.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from go2_jetson.dashboard_navigation import navigation_nodes
from go2_jetson.sensors import bag_recorder, zed_camera, zed_mount_tf
from go2_jetson.slam import localization as slam_localization
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def recorder(context):
    name = LaunchConfiguration("record").perform(context).strip()
    return [bag_recorder(get_package_share_directory("go2_jetson"), name)] if name else []


def localization(context):
    name = LaunchConfiguration("map").perform(context).strip()
    if not name:
        return []
    maps = os.path.expanduser(os.environ.get("MAPS_DIR", "~/go2_maps"))
    return [slam_localization(os.path.join(maps, name))]


def camera(context):
    if LaunchConfiguration("zed").perform(context) != "true":
        return []
    # Looked up only when asked for, so the dashboard still starts without the ZED wrapper.
    return [zed_camera(get_package_share_directory("go2_jetson"), get_package_share_directory("zed_wrapper")),
            zed_mount_tf()]


def generate_launch_description():
    share = Path(get_package_share_directory("go2_robot_sdk"))
    gate = Node(package="go2_jetson", executable="dashboard_gate", output="screen")
    driver = Node(
        package="go2_robot_sdk", executable="go2_driver_node", name="go2_driver_node",
        output="screen", parameters=[{"robot_ip": os.environ["ROBOT_IP"],
                                     "conn_type": "webrtc", "enable_video": True,
                                     "decode_lidar": True, "publish_raw_voxel": False}],
        remappings=[("cmd_vel_out", "/go2/control/cmd_vel"),
                    ("webrtc_req", "/go2/control/webrtc_req"),
                    ("joy", "/go2/disabled/joy")])
    # Start the exit handlers first; losing the gate must also terminate the driver.
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=process, on_exit=[EmitEvent(event=Shutdown(reason=reason))]))
        for process, reason in ((gate, "Dashboard gate exited"), (driver, "Go2 driver exited"))]
    return LaunchDescription([
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("nav2", default_value="false"),
        DeclareLaunchArgument("zed", default_value="false"),
        DeclareLaunchArgument("record", default_value="", description="run name; empty records nothing"),
        DeclareLaunchArgument("map", default_value="", description="saved map to localize on; empty = none"),
        *handlers, gate, driver,
        OpaqueFunction(function=camera),
        OpaqueFunction(function=localization),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(
            get_package_share_directory("slam_toolbox")) / "launch" / "online_async_launch.py")),
            condition=IfCondition(LaunchConfiguration("slam")),
            launch_arguments={"slam_params_file": str(share / "config" / "mapper_params_online_async.yaml"),
                              "use_sim_time": "false"}.items()),
        *navigation_nodes(get_package_share_directory("go2_jetson"),
                          condition=IfCondition(LaunchConfiguration("nav2"))),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="go2_robot_state_publisher", output="screen",
             parameters=[{"robot_description": (share / "urdf" / "go2.urdf").read_text(),
                          "use_sim_time": False}]),
        Node(package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
             name="go2_pointcloud_to_laserscan", output="screen",
             remappings=[("cloud_in", "/point_cloud2"), ("scan", "/scan")],
             parameters=[{"target_frame": "base_link", "max_height": 0.5}]),
        OpaqueFunction(function=recorder),
    ])
