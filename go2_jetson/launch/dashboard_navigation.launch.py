"""Nav2 components only; also used for isolated configuration verification."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from go2_jetson.dashboard_navigation import navigation_nodes


def generate_launch_description():
    return LaunchDescription(navigation_nodes(get_package_share_directory("go2_jetson")))
