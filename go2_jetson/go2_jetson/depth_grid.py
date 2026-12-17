"""2-D occupancy map from ZED depth, published as /map (replaces slam_toolbox's map).

Each depth frame (at most `rate` Hz, every `stride`-th pixel) is placed in the
map frame through TF, so it needs map -> zed optical from zed_localization.
Map z = 0 is the floor (the ZED's initial pose is set from ZED_MOUNT and
BASE_HEIGHT). Points near the floor carve free space along their ray; points
between obstacle_min and obstacle_max above it carve free space up to them and
mark their cell occupied. Cells keep a log-odds value, so a person who walks
through is forgotten again. Unknown cells stay -1.

Nav2's static layers, the dashboard's Map tab and task_goals all read /map.
initial_map loads a map saved with save_map.sh (nav2 map_server .yaml/.pgm).

    ros2 run go2_jetson depth_grid --ros-args -p initial_map:=$HOME/go2_maps/lab1.yaml
"""

import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

HIT, MISS, LO_MIN, LO_MAX = 0.85, -0.4, -2.0, 3.5
OCCUPIED, FREE = 0.6, -0.6           # log-odds thresholds for the published grid
GROW_M = 4.0                         # grid grows in steps of this many metres


class Grid:
    """Log-odds grid that grows to fit. Row 0 is the lowest y (OccupancyGrid order)."""

    def __init__(self, res):
        self.res = res
        self.lo = np.zeros((0, 0), np.float32)
        self.origin = (0.0, 0.0)

    def fit(self, xs, ys):
        if xs.size == 0:
            return
        x0, y0 = self.origin
        h, w = self.lo.shape
        lo_x, hi_x = float(xs.min()), float(xs.max())
        lo_y, hi_y = float(ys.min()), float(ys.max())
        if h and x0 <= lo_x and y0 <= lo_y and hi_x < x0 + w * self.res and hi_y < y0 + h * self.res:
            return
        if h:
            lo_x, lo_y = min(lo_x, x0), min(lo_y, y0)
            hi_x, hi_y = max(hi_x, x0 + w * self.res), max(hi_y, y0 + h * self.res)
        g = GROW_M
        nx0, ny0 = math.floor(lo_x / g) * g, math.floor(lo_y / g) * g
        nw = int(round((math.ceil(hi_x / g) * g - nx0) / self.res)) + 1
        nh = int(round((math.ceil(hi_y / g) * g - ny0) / self.res)) + 1
        new = np.zeros((nh, nw), np.float32)
        if h:
            c, r = int(round((x0 - nx0) / self.res)), int(round((y0 - ny0) / self.res))
            new[r:r + h, c:c + w] = self.lo
        self.lo, self.origin = new, (nx0, ny0)

    def cells(self, xs, ys):
        c = np.floor((xs - self.origin[0]) / self.res).astype(np.int64)
        r = np.floor((ys - self.origin[1]) / self.res).astype(np.int64)
        ok = (r >= 0) & (r < self.lo.shape[0]) & (c >= 0) & (c < self.lo.shape[1])
        return np.unique(r[ok] * self.lo.shape[1] + c[ok])

    def update(self, free_xy, hit_xy, keep_xy=None):
        """keep_xy: extra points the grid must cover (around the robot), not marked."""
        extra = np.zeros((0, 2)) if keep_xy is None else np.asarray(keep_xy, float).reshape(-1, 2)
        xs = np.concatenate([free_xy[:, 0], hit_xy[:, 0], extra[:, 0]])
        ys = np.concatenate([free_xy[:, 1], hit_xy[:, 1], extra[:, 1]])
        self.fit(xs, ys)
        flat = self.lo.reshape(-1)
        hits = self.cells(hit_xy[:, 0], hit_xy[:, 1])
        free = np.setdiff1d(self.cells(free_xy[:, 0], free_xy[:, 1]), hits, assume_unique=True)
        flat[free] = np.maximum(flat[free] + MISS, LO_MIN)
        flat[hits] = np.minimum(flat[hits] + HIT, LO_MAX)

    def occupancy(self, min_neighbours=1):
        """int8 values: 100 occupied, 0 free, -1 unknown.

        An occupied cell with fewer than min_neighbours occupied cells around it (8-neighbourhood)
        is a speck of depth noise: it is published as unknown, so Nav2 and the explorer do not
        treat it as a wall. Real obstacles cover several cells at 5 cm.
        """
        out = np.full(self.lo.shape, -1, np.int8)
        occ = self.lo > OCCUPIED
        if min_neighbours > 0 and occ.any():
            padded = np.pad(occ, 1).astype(np.int8)
            h, w = occ.shape
            around = sum(padded[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
                         for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx)
            occ &= around >= min_neighbours
        out[self.lo < FREE] = 0
        out[occ] = 100
        return out

    def load(self, free, occupied, res, origin):
        """Start from a saved map: bool grids, row 0 lowest y."""
        self.res, self.origin = res, (float(origin[0]), float(origin[1]))
        self.lo = np.zeros(free.shape, np.float32)
        self.lo[free] = -1.5
        self.lo[occupied] = 2.0


def ray_samples(origin, ends, res, stop_before_end):
    """Points every res/2 m along origin->end in the plane (N x 2), with the end unless
    stop_before_end. Grid.update never frees a cell that is hit in the same frame."""
    d = ends - origin[None, :]
    length = np.hypot(d[:, 0], d[:, 1])
    n = np.ceil(length / (res / 2)).astype(np.int64)
    if n.size == 0 or n.max() <= 0:
        return np.zeros((0, 2))
    k = np.arange(int(n.max()) + 1)
    t = k[None, :] / np.maximum(n, 1)[:, None]
    keep = (k[None, :] < n[:, None]) if stop_before_end else (k[None, :] <= n[:, None])
    pts = origin[None, None, :] + t[..., None] * d[:, None, :]
    return pts[keep]


def robot_disc(xy, radius, res):
    """Points on a res grid covering a disc around xy."""
    r = np.arange(-radius, radius + res / 2, res / 2)
    X, Y = np.meshgrid(r, r)
    m = X ** 2 + Y ** 2 <= radius ** 2
    return np.c_[X[m] + xy[0], Y[m] + xy[1]]


def depth_points(depth, K, stride, max_range):
    """Camera-frame points (N x 3, optical frame) of every stride-th valid pixel."""
    d = depth[::stride, ::stride].astype(np.float32)
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(d) & (d > 0.05) & (d < max_range)
    d, u, v = d[ok], u[ok], v[ok]
    fx, fy, cx, cy = K
    return np.stack([(u - cx) / fx * d, (v - cy) / fy * d, d], axis=1)


def classify(points_map, floor_tol, obstacle_min, obstacle_max):
    """(floor points, obstacle points) of map-frame points, by height above the floor (z = 0)."""
    z = points_map[:, 2]
    floor = np.abs(z) < floor_tol
    obstacle = (z > obstacle_min) & (z < obstacle_max)
    return points_map[floor], points_map[obstacle]


def read_map_yaml(path):
    """nav2 map_server yaml + pgm -> (free, occupied bool grids row 0 = lowest y, res, origin)."""
    import yaml
    with open(path) as f:
        meta = yaml.safe_load(f)
    image = meta["image"] if os.path.isabs(meta["image"]) else os.path.join(os.path.dirname(path), meta["image"])
    raw = open(image, "rb").read()
    parts = raw.split(b"\n", 3)
    if parts[0].strip() != b"P5":
        raise ValueError(f"{image}: only binary PGM maps are supported")
    w, h = (int(v) for v in parts[1].split())
    img = np.frombuffer(parts[3][: w * h], np.uint8).reshape(h, w)[::-1].astype(np.float32)
    occ = (255 - img) / 255.0 if not meta.get("negate", 0) else img / 255.0
    return (occ < float(meta.get("free_thresh", 0.25)), occ > float(meta.get("occupied_thresh", 0.65)),
            float(meta["resolution"]), meta["origin"][:2])


class DepthGrid(Node):
    def __init__(self):
        super().__init__("depth_grid")
        p = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        self.grid = Grid(float(p("resolution", 0.05)))
        self.rate = float(p("rate", 2.0))
        self.stride = int(p("stride", 6))
        self.max_range = float(p("max_range", 4.0))
        self.floor_tol = float(p("floor_tol", 0.08))
        # 0.15 m like Nav2's costmaps (nav2_zed.yaml): the floor, rugs and cables stay free.
        self.obstacle_min = float(p("obstacle_min", 0.15))
        self.min_neighbours = int(p("min_neighbours", 1))
        self.robot_radius = float(p("robot_radius", 0.35))
        self.margin = float(p("margin", 1.5))
        self.obstacle_max = float(p("obstacle_max", 1.0))
        initial = str(p("initial_map", ""))
        if initial:
            self.grid.load(*read_map_yaml(initial))
            self.get_logger().info(f"started from {initial}")
        self.K, self.last = None, None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(OccupancyGrid, "map", latched)
        self.create_subscription(CameraInfo, "/zed/zed_node/depth/camera_info", self.on_info, 1)
        self.create_subscription(Image, "/zed/zed_node/depth/depth_registered", self.on_depth, 1)
        self.create_timer(1.0, self.publish)

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg):
        now = self.get_clock().now()
        if self.K is None or msg.encoding != "32FC1" or (
                self.last is not None and (now - self.last).nanoseconds < 1e9 / self.rate):
            return
        try:   # the pose at the frame's time; no map -> odom (not localized) means no update
            t = self.tf.lookup_transform("map", msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except Exception:  # noqa: BLE001
            return
        self.last = now
        depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        pts = depth_points(depth, self.K, self.stride, self.max_range)
        if pts.size == 0:
            return
        q, o = t.transform.rotation, t.transform.translation
        from go2_jetson.zed_localization import quat_matrix
        pts = pts @ quat_matrix(q.x, q.y, q.z, q.w).T + np.array([o.x, o.y, o.z])
        floor, obstacle = classify(pts, self.floor_tol, self.obstacle_min, self.obstacle_max)
        cam = np.array([o.x, o.y])
        free = np.concatenate([ray_samples(cam, floor[:, :2], self.grid.res, False),
                               ray_samples(cam, obstacle[:, :2], self.grid.res, True),
                               # the robot stands on floor the camera cannot see (under and
                               # behind it): mark it free, so Nav2 and the explorer can start
                               robot_disc(cam, self.robot_radius, self.grid.res)])
        # keep the grid at least `margin` around the robot: Nav2's global costmap takes its
        # bounds from this map and refuses to plan when the robot is outside it
        m = self.margin
        self.grid.update(free, obstacle[:, :2], keep_xy=[cam - m, cam + m])

    def publish(self):
        if self.grid.lo.size == 0:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.grid.res
        msg.info.height, msg.info.width = self.grid.lo.shape
        msg.info.origin.position.x, msg.info.origin.position.y = self.grid.origin
        msg.info.origin.orientation.w = 1.0
        msg.data = self.grid.occupancy(self.min_neighbours).reshape(-1).tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = DepthGrid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
