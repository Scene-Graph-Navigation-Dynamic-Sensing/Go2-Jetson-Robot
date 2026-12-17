"""map -> odom from the ZED SDK's own tracking (replaces slam_toolbox when MAP_SOURCE=zed).

The ZED wrapper's base frame is always zed_camera_link and the Go2 driver owns
odom -> base_link, so the wrapper publishes no TF here (publish_tf false). This
node takes the ZED pose (zed_camera_link in the ZED map frame, with loop
closures from its area memory), moves it to base_link through the mount TF, and
publishes the planar correction map -> odom, as slam_toolbox does. Leg odometry
stays the smooth, fast odom -> base_link.

Nothing is published while the ZED reports it is lost or, on a saved map, until
it has relocalized: the TF then goes stale and Nav2 stops rather than drive on a
wrong position. /go2_jetson/localization reports the state for the dashboard.

    ros2 run go2_jetson zed_localization --ros-args -p saved_map:=true
"""

import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

# zed_msgs/PosTrackStatus
ODOM_OK = 0
MEM_LOOP_CLOSED, MEM_INITIALIZING, MEM_KNOWN_MAP, MEM_LOST, MEM_NO_MEMORY = 1, 4, 5, 7, 8
STALE_S = 1.0          # stop publishing map -> odom this long after the last good pose


def quat_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform_matrix(translation, rotation):
    """4x4 from (x, y, z) and quaternion (x, y, z, w)."""
    m = np.eye(4)
    m[:3, :3] = quat_matrix(*rotation)
    m[:3, 3] = translation
    return m


def planar(m):
    """(x, y, z, yaw) of a 4x4 pose; yaw of its x axis in the ground plane."""
    return float(m[0, 3]), float(m[1, 3]), float(m[2, 3]), math.atan2(m[1, 0], m[0, 0])


def correction(map_base, odom_base):
    """map -> odom (x, y, z, yaw) such that map_base = correction * odom_base, in the plane."""
    mx, my, mz, myaw = map_base
    ox, oy, oz, oyaw = odom_base
    yaw = math.atan2(math.sin(myaw - oyaw), math.cos(myaw - oyaw))
    c, s = math.cos(yaw), math.sin(yaw)
    return mx - (c * ox - s * oy), my - (s * ox + c * oy), mz - oz, yaw


def usable(status, saved_map, relocalized):
    """(publish?, relocalized now, state word) for a PosTrackStatus."""
    mem = status.spatial_memory_status
    if mem in (MEM_KNOWN_MAP, MEM_LOOP_CLOSED):
        relocalized = True
    if status.odometry_status != ODOM_OK:
        return False, relocalized, "lost: too few features (blank wall, dark, covered lens?)"
    if mem in (MEM_LOST, MEM_NO_MEMORY):
        return False, relocalized, "lost"
    if saved_map and not relocalized:
        return False, relocalized, "searching the saved map: walk slowly where the map was made"
    return True, relocalized, "tracking"


class ZedLocalization(Node):
    def __init__(self):
        super().__init__("zed_localization")
        self.saved_map = bool(self.declare_parameter("saved_map", False).value)
        self.camera_frame = self.declare_parameter("camera_frame", "zed_camera_link").value
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self)
        self.state_pub = self.create_publisher(String, "/go2_jetson/localization", 10)
        self.ok, self.relocalized, self.state = False, False, "waiting for the ZED"
        self.confidence, self.prior = 0, 0
        self.corr, self.corr_at = None, None
        self.base_cam = None
        self.create_subscription(PoseStamped, "/zed/zed_node/pose", self.on_pose, 10)
        try:
            from zed_msgs.msg import PosTrackStatus
            self.create_subscription(PosTrackStatus, "/zed/zed_node/pose/status", self.on_status, 10)
        except ImportError:  # wrapper not built: report it rather than publish blind
            self.state = "zed_msgs missing: build the ZED wrapper"
        self.create_timer(0.05, self.publish_tf)
        self.create_timer(1.0, self.publish_state)

    def on_status(self, msg):
        self.ok, self.relocalized, self.state = usable(msg, self.saved_map, self.relocalized)
        self.confidence, self.prior = int(msg.pose_confidence), int(msg.motion_prior_status)

    def lookup(self, parent, child):
        t = self.tf.lookup_transform(parent, child, Time())
        r, p = t.transform.rotation, t.transform.translation
        return transform_matrix((p.x, p.y, p.z), (r.x, r.y, r.z, r.w))

    def on_pose(self, msg):
        if not self.ok:
            return
        try:
            if self.base_cam is None:   # the mount is static
                self.base_cam = self.lookup("base_link", self.camera_frame)
            odom_base = self.lookup("odom", "base_link")
        except Exception as e:  # noqa: BLE001 -- the Go2 driver or the mount TF is not up yet
            self.state = f"waiting for TF: {e.__class__.__name__}"
            return
        p, q = msg.pose.position, msg.pose.orientation
        map_cam = transform_matrix((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        map_base = map_cam @ np.linalg.inv(self.base_cam)
        self.corr = correction(planar(map_base), planar(odom_base))
        self.corr_at = self.get_clock().now()

    def publish_tf(self):
        if self.corr is None or (self.get_clock().now() - self.corr_at).nanoseconds > STALE_S * 1e9:
            return
        x, y, z, yaw = self.corr
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.broadcaster.sendTransform(t)

    def publish_state(self):
        fresh = self.corr_at is not None and (self.get_clock().now() - self.corr_at).nanoseconds < STALE_S * 1e9
        self.state_pub.publish(String(data=json.dumps({
            "source": "zed", "state": self.state if not (self.ok and not fresh) else "no pose from the ZED",
            "ok": bool(self.ok and fresh), "confidence": self.confidence,
            "motion_prior": ["off", "ok", "missing", "out of sync", "rejected", "deferred"][self.prior]
            if 0 <= self.prior <= 5 else str(self.prior)})))


def main():
    rclpy.init()
    node = ZedLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
