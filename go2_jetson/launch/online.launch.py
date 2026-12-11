"""Online run: robot, localization on a saved map, Nav2, and the link to the server.

ros2 launch go2_jetson online.launch.py map:=kitchen
The map comes from scripts/save_map.sh ($MAPS_DIR/<map>, default ~/go2_maps).
The server sends Nav2 goals in the map frame and heartbeats; if heartbeats stop,
the gate cancels the goals and stops the robot.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def localization_and_link(context):
    share = get_package_share_directory("go2_jetson")
    name = LaunchConfiguration("map").perform(context)
    maps = os.path.expanduser(os.environ.get("MAPS_DIR", "~/go2_maps"))
    posegraph = os.path.join(maps, name)
    if not os.path.exists(posegraph + ".posegraph"):
        raise RuntimeError(f"No saved map {posegraph}.posegraph. Record a run and run "
                           f"scripts/save_map.sh {name} first.")
    server = os.environ.get("SERVER", "")
    if not server:
        raise RuntimeError("SERVER is not set in robot.env.")
    return [
        Node(package="slam_toolbox", executable="localization_slam_toolbox_node",
             name="slam_toolbox", output="screen",
             parameters=[os.path.join(share, "config", "slam_localization.yaml"),
                         {"map_file_name": posegraph, "use_sim_time": False}]),
        ExecuteProcess(
            cmd=["zenoh-bridge-ros2dds", "-c", os.path.join(share, "config", "zenoh_robot.json5"),
                 "-e", f"tcp/{server}:{os.environ.get('ZENOH_PORT', '7447')}"],
            output="screen"),
    ]


def nav2(share):
    """The Nav2 servers this robot needs, started directly.

    nav2_bringup's navigation_launch.py differs between distros (Jazzy adds route,
    collision monitor and docking servers that need their own settings), so the
    nodes are listed here. Velocity goes controller -> cmd_vel_nav -> velocity
    smoother (speed caps) -> cmd_vel -> twist_mux -> driver.
    """
    distro = os.environ.get("ROS_DISTRO", "humble")
    params = os.path.join(share, "config",
                          "nav2_params.yaml" if distro == "humble" else "nav2_params_jazzy.yaml")
    to_smoother = [("cmd_vel", "cmd_vel_nav")]
    servers = [
        ("nav2_controller", "controller_server", to_smoother),
        ("nav2_planner", "planner_server", []),
        ("nav2_behaviors", "behavior_server", to_smoother),
        ("nav2_bt_navigator", "bt_navigator", []),
        ("nav2_velocity_smoother", "velocity_smoother",
         [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")]),
    ]
    nodes = [Node(package=pkg, executable=name, name=name, output="screen",
                  parameters=[params, {"use_sim_time": False}], remappings=remap)
             for pkg, name, remap in servers]
    nodes.append(Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", output="screen",
        parameters=[{"use_sim_time": False, "autostart": True,
                     "node_names": [name for _, name, _ in servers]}]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory("go2_jetson")
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "robot.launch.py")),
        launch_arguments={"slam": "off", "watch_link": "true", "mode": "online"}.items())
    return LaunchDescription([
        DeclareLaunchArgument("map", description="name given to save_map.sh"),
        robot, *nav2(share), OpaqueFunction(function=localization_and_link),
    ])
