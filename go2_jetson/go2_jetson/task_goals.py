"""Drive to the server planner's targets: /task/goal -> a Nav2 goal.

The scene graph planner on the server (main repository, scripts/robot_planner.py)
sends the target object's position in the map frame on /task/goal. This node
picks where to stand: a free cell about stop_distance from the target in the
robot's own /map, with room to turn, nearest the robot, facing the target. It
sends that to Nav2 and reports walking / done / failed on /task/status. A cancel
on /task/cancel (from the dashboard, on this machine) stops the Nav2 goal even
when the server link is down. Motion still goes through the dashboard gate.

    ros2 run go2_jetson task_goals
"""

import json
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

FREE_MAX = 25          # OccupancyGrid value up to which a cell counts as free (-1 = unknown is not)
MAX_RANGE = 100.0      # m; a target further from the map origin is a frame mistake


def parse_goal(data):
    """/task/goal JSON -> dict with finite x, y, stop_distance; None when unusable."""
    try:
        goal = json.loads(data)
    except ValueError:
        return None
    if not isinstance(goal, dict):
        return None
    try:
        x, y = float(goal["x"]), float(goal["y"])
        stop = float(goal.get("stop_distance", 1.0))
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (x, y, stop)) or max(abs(x), abs(y)) > MAX_RANGE:
        return None
    goal.update(x=x, y=y, stop_distance=min(max(stop, 0.3), 3.0))
    return goal


def clearance_map(free, res):
    """Metres from each cell to the nearest cell that is not free."""
    from scipy.ndimage import distance_transform_edt
    return distance_transform_edt(free) * res


def stand_pose(free, res, origin, target, robot, stop, clearance=0.4):
    """(x, y, yaw) facing target, on a ring about `stop` m from it, on a free cell
    with `clearance` m to the nearest non-free one, nearest `robot`. free: bool
    grid, row 0 at origin y. None when no such cell exists."""
    clear = clearance_map(free, res)
    rings = [stop, stop + 0.25, stop - 0.25, stop + 0.5, stop + 0.75]
    for need in (clearance, clearance * 0.75):
        best = None
        for r in rings:
            if r < 0.3:
                continue
            for a in np.linspace(-math.pi, math.pi, 72, endpoint=False):
                x, y = target[0] + r * math.cos(a), target[1] + r * math.sin(a)
                c, w = int((x - origin[0]) / res), int((y - origin[1]) / res)
                if not (0 <= w < free.shape[0] and 0 <= c < free.shape[1]) or clear[w, c] < need:
                    continue
                d = math.hypot(x - robot[0], y - robot[1]) if robot is not None else r
                if best is None or d < best[0]:
                    best = (d, x, y)
            if best is not None:
                break
        if best is not None:
            _, x, y = best
            return x, y, math.atan2(target[1] - y, target[0] - x)
    return None


def straight_pose(target, robot, stop):
    """Without a map: the point `stop` m short of the target on the line from the robot."""
    dx, dy = target[0] - robot[0], target[1] - robot[1]
    d = math.hypot(dx, dy)
    if d <= stop:
        return robot[0], robot[1], math.atan2(dy, dx) if d > 1e-6 else 0.0
    k = (d - stop) / d
    return robot[0] + k * dx, robot[1] + k * dy, math.atan2(dy, dx)


class TaskGoals(Node):
    def __init__(self):
        super().__init__("task_goals")
        self.status_pub = self.create_publisher(String, "/task/status", 10)
        self.create_subscription(String, "/task/goal", self.on_goal, 10)
        self.create_subscription(String, "/task/cancel", self.on_cancel, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.map = None
        self.task_id, self.planner, self.goal_handle = None, "", None

    def report(self, task_id, state, text):
        self.status_pub.publish(String(data=json.dumps(
            {"id": task_id, "state": state, "text": text, "planner": self.planner})))

    def on_map(self, msg):
        info = msg.info
        grid = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.map = ((grid >= 0) & (grid <= FREE_MAX), info.resolution,
                    (info.origin.position.x, info.origin.position.y))

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.2))
        except Exception:  # noqa: BLE001 -- no localization yet
            return None
        return t.transform.translation.x, t.transform.translation.y

    def on_goal(self, msg):
        goal = parse_goal(msg.data)
        if goal is None:
            self.get_logger().warning(f"unusable /task/goal: {msg.data[:200]}")
            return
        task_id, self.planner = goal.get("id"), str(goal.get("planner", ""))[:40]
        name = f"{goal.get('node', 'the target')} ({goal.get('label', '?')})"
        if not self.nav.server_is_ready():
            self.report(task_id, "failed", "Nav2 is not running. Connect with Navigation on.")
            return
        robot = self.robot_xy()
        target = (goal["x"], goal["y"])
        pose = None
        if self.map is not None:
            free, res, origin = self.map
            pose = stand_pose(free, res, origin, target, robot, goal["stop_distance"])
            if pose is None:
                self.report(task_id, "failed", f"No free place near {name} in the robot's map.")
                return
        elif robot is not None:
            pose = straight_pose(target, robot, goal["stop_distance"])
        else:
            self.report(task_id, "failed", "No map and no robot position: connect with a map mode on.")
            return
        self.cancel_current()
        self.task_id = task_id
        stamped = PoseStamped()
        stamped.header.frame_id = "map"
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.pose.position.x, stamped.pose.position.y = pose[0], pose[1]
        stamped.pose.orientation.z, stamped.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self.report(task_id, "walking",
                    f"Going to {name}: standing at {pose[0]:.2f}, {pose[1]:.2f} m. Press Resume if paused.")
        future = self.nav.send_goal_async(NavigateToPose.Goal(pose=stamped))
        future.add_done_callback(lambda f, i=task_id, n=name: self.on_accepted(f, i, n))

    def on_accepted(self, future, task_id, name):
        handle = future.result()
        if not handle.accepted:
            self.report(task_id, "failed", "Nav2 refused the goal.")
            return
        if self.task_id != task_id:     # a newer goal came while this one was being sent
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, i=task_id, n=name: self.on_result(f, i, n))

    def on_result(self, future, task_id, name):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.report(task_id, "done", f"Arrived at {name}.")
        elif status == GoalStatus.STATUS_CANCELED:
            if self.task_id == task_id:
                self.report(task_id, "canceled", "Stopped on request.")
        else:
            self.report(task_id, "failed", f"Nav2 could not reach {name} (status {status}).")
        if self.task_id == task_id:
            self.goal_handle = None

    def cancel_current(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def on_cancel(self, msg):
        try:
            task_id = json.loads(msg.data).get("id")
        except (ValueError, AttributeError):
            task_id = None
        if self.goal_handle is not None and (task_id is None or task_id == self.task_id):
            self.cancel_current()


def main():
    rclpy.init()
    node = TaskGoals()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
