"""slam_toolbox localization on a saved map, shared by the dashboard and online launches."""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def localization_params(base_file, posegraph):
    """Our slam_localization.yaml with map_file_name set, written to a temporary file."""
    with open(base_file) as f:
        params = yaml.safe_load(f)
    params["slam_toolbox"]["ros__parameters"]["map_file_name"] = posegraph
    out = tempfile.NamedTemporaryFile("w", prefix="slam_localization_", suffix=".yaml", delete=False)
    with out:
        yaml.safe_dump(params, out)
    return out.name


def localization(posegraph):
    """slam_toolbox's own localization launch. On Jazzy it is a lifecycle node, which that
    launch configures and activates; a plain Node would never start localizing."""
    if not os.path.exists(posegraph + ".posegraph"):
        raise RuntimeError(f"No saved map {posegraph}.posegraph. Save a map while mapping first.")
    params = localization_params(os.path.join(get_package_share_directory("go2_jetson"), "config",
                                              "slam_localization.yaml"), posegraph)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("slam_toolbox"), "launch", "localization_launch.py")),
        launch_arguments={"slam_params_file": params, "use_sim_time": "false",
                          "autostart": "true"}.items())
