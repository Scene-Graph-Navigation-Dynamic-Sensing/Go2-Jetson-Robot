import xml.etree.ElementTree as ET

from go2_jetson.robot_model import go2_video, robot_description

URDF = """<robot name="go2">
  <link name="base_link"/>
  <link name="odom"/>
  <joint name="odom_joint" type="fixed"><parent link="odom"/><child link="base_link"/></joint>
  <link name="map"/>
  <joint name="map_joint" type="fixed"><parent link="map"/><child link="odom"/></joint>
  <link name="Head_upper"/>
  <joint name="head" type="fixed"><parent link="base_link"/><child link="Head_upper"/></joint>
</robot>"""


def test_world_frames_removed_body_kept():
    root = ET.fromstring(robot_description(URDF))
    assert {l.get("name") for l in root.findall("link")} == {"base_link", "Head_upper"}
    assert [j.get("name") for j in root.findall("joint")] == ["head"]


def test_real_sdk_urdf_if_present():
    import os
    path = os.path.expanduser("~/ros2_ws/src/go2_robot_sdk/urdf/go2.urdf")
    if not os.path.exists(path):
        return
    root = ET.fromstring(robot_description(open(path).read()))
    names = {l.get("name") for l in root.findall("link")}
    assert "base_link" in names and "map" not in names and "odom" not in names
    children = {j.find("child").get("link") for j in root.findall("joint")}
    assert "base_link" not in children   # base_link is the root now


def test_go2_video_follows_zed_unless_set():
    assert go2_video("true", None) is False
    assert go2_video("false", "") is True
    assert go2_video("true", "on") is True
    assert go2_video("false", "off") is False
    assert go2_video("true", "auto") is False


def test_nav2_params_follow_map_source():
    from go2_jetson.dashboard_navigation import nav2_params_file
    assert nav2_params_file("zed", "jazzy") == "nav2_zed.yaml"
    assert nav2_params_file("", "jazzy") == "nav2_zed.yaml"
    assert nav2_params_file("lidar", "jazzy") == "nav2_params_jazzy.yaml"
    assert nav2_params_file("zed", "humble") == "nav2_params.yaml"
