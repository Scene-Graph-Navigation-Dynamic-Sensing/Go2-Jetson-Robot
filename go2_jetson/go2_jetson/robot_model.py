"""The Go2 robot model for robot_state_publisher, without the SDK's map and odom frames.

The Go2 SDK's go2.urdf has fixed joints map->odom and odom->base_link. robot_state_publisher
publishes fixed joints on /tf_static, so every listener also gets "the robot never moved"
next to the real, moving odom->base_link from the driver and map->odom from localisation.
Bags then hold both, and tools that prefer static transforms see no motion at all.
"""
import xml.etree.ElementTree as ET

WORLD_FRAMES = ("map", "odom")


def robot_description(urdf_text: str) -> str:
    """The URDF with every joint and link that touches map or odom removed."""
    root = ET.fromstring(urdf_text)
    for joint in root.findall("joint"):
        parent, child = joint.find("parent"), joint.find("child")
        frames = {e.get("link") for e in (parent, child) if e is not None}
        if frames & set(WORLD_FRAMES):
            root.remove(joint)
    for link in root.findall("link"):
        if link.get("name") in WORLD_FRAMES:
            root.remove(link)
    return ET.tostring(root, encoding="unicode")


def go2_video(zed: str, setting: str | None) -> bool:
    """Whether the Go2 driver should decode the Go2's own camera video.

    The driver decodes video, lidar and odometry in one asyncio loop. Video decoding there
    delays odometry, which then arrives in bursts about 1 s apart (seen in run_2). When the
    ZED is on, its images replace the Go2 camera, so the video is off unless GO2_VIDEO says.
    setting is GO2_VIDEO: "on", "off", or empty/"auto".
    """
    setting = (setting or "auto").strip().lower()
    if setting in ("on", "true", "1"):
        return True
    if setting in ("off", "false", "0"):
        return False
    return zed.strip().lower() != "true"
