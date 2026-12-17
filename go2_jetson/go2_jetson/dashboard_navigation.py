"""Optional Nav2 servers for the dashboard, all velocities routed through its gate."""
import os

from launch_ros.actions import Node


def nav2_params_file(map_source, distro):
    """ZED map: nav2_zed.yaml (ZED point cloud + lidar, NavFn over unknown space for exploring).
    Lidar map: the slam_toolbox-era files."""
    if map_source.strip().lower() != "lidar" and distro == "jazzy":
        return "nav2_zed.yaml"
    return "nav2_params_jazzy.yaml" if distro == "jazzy" else "nav2_params.yaml"


def navigation_nodes(share, condition=None):
    params = os.path.join(share, "config", nav2_params_file(os.environ.get("MAP_SOURCE", "zed"),
                                                            os.environ.get("ROS_DISTRO", "")))
    servers = [
        ("nav2_controller", "controller_server", [("cmd_vel", "/go2/navigation/raw")]),
        ("nav2_planner", "planner_server", []),
        ("nav2_smoother", "smoother_server", []),
        ("nav2_behaviors", "behavior_server", [("cmd_vel", "/go2/navigation/raw")]),
        ("nav2_bt_navigator", "bt_navigator", []),
        ("nav2_velocity_smoother", "velocity_smoother",
         [("cmd_vel", "/go2/navigation/raw"), ("cmd_vel_smoothed", "/go2/input/navigation")]),
    ]
    extra = {"condition": condition} if condition is not None else {}
    nodes = [Node(package=pkg, executable=name, name=name, output="screen",
                  parameters=[params, {"use_sim_time": False, "enable_stamped_cmd_vel": False}],
                  remappings=remap, **extra) for pkg, name, remap in servers]
    nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                      name="dashboard_navigation_lifecycle", output="screen",
                      parameters=[{"use_sim_time": False, "autostart": True,
                                   "node_names": [name for _, name, _ in servers]}], **extra))
    # Frontier exploration: idle until "start" on /go2_jetson/explore (dashboard Explore button).
    nodes.append(Node(package="go2_jetson", executable="explorer", name="explorer", output="screen",
                      parameters=[{"use_sim_time": False}], **extra))
    return nodes
