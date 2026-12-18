"""Drops the Go2 lidar's hits on the robot itself before Nav2 sees them.

explore_11 (2026-12-18): from minute 3 on, most /scan messages had points inside the
robot's footprint, mostly over the rear half (x -0.45..-0.25 m in base_link) and at the
front-right leg. Nav2's local costmap marked them as obstacles under the robot, so the
path follower stopped with "collision ahead" and every recovery (spin, back-up) refused
to start. The robot was in open space.

/scan (base_link frame, from pointcloud_to_laserscan) -> /scan_filtered: a range inside
the body box (footprint plus margin) becomes +inf, so the costmap still clears through it.
"""
from __future__ import annotations

import math

import numpy as np

# base_link box of the body: Nav2's footprint [0.36..-0.40] x [-0.20..0.20] plus 5 cm
BODY = (-0.45, 0.41, -0.25, 0.25)


def drop_body(ranges, angle_min: float, angle_increment: float, box=BODY) -> np.ndarray:
    """ranges with every point inside box (x0, x1, y0, y1) set to +inf."""
    r = np.asarray(ranges, dtype=np.float32).copy()
    a = angle_min + np.arange(len(r)) * angle_increment
    with np.errstate(invalid="ignore"):
        x, y = r * np.cos(a), r * np.sin(a)
        inside = np.isfinite(r) & (x > box[0]) & (x < box[1]) & (y > box[2]) & (y < box[3])
    r[inside] = math.inf
    return r


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class ScanBodyFilter(Node):
        def __init__(self):
            super().__init__("scan_body_filter")
            p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
            self.box = (float(p("x_min", BODY[0])), float(p("x_max", BODY[1])),
                        float(p("y_min", BODY[2])), float(p("y_max", BODY[3])))
            self.pub = self.create_publisher(LaserScan, "/scan_filtered", qos_profile_sensor_data)
            self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
            self.dropped = 0

        def on_scan(self, msg):
            if msg.header.frame_id not in ("base_link", ""):
                self.get_logger().warning(f"scan in {msg.header.frame_id}, not base_link: passed as is",
                                          throttle_duration_sec=30.0)
            else:
                r = drop_body(msg.ranges, msg.angle_min, msg.angle_increment, self.box)
                self.dropped += int(np.isinf(r).sum() - np.isinf(np.asarray(msg.ranges)).sum())
                msg.ranges = r.tolist()
            self.pub.publish(msg)

    rclpy.init()
    node = ScanBodyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
