"""Test planner: speaks the dashboard's command topics without a scene graph.

It lets the command box, the topics and Nav2 be tested on the robot before the
server planner exists. It understands one command, "go to X Y" (map metres),
and answers anything else with a failed status. Topics: docs/task_topics.md.

    ros2 run go2_jetson task_stub
"""

import json
import math
import re

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

GO_TO = re.compile(r"go to\s+(-?\d+(?:\.\d+)?)\s*[, ]\s*(-?\d+(?:\.\d+)?)", re.IGNORECASE)
NAME = "test planner on the Jetson"


def parse_command(data):
    """/task/command payload -> (id, text). Plain text is accepted too."""
    try:
        msg = json.loads(data)
    except ValueError:
        msg = None
    if isinstance(msg, dict):
        return msg.get("id"), " ".join(str(msg.get("text", "")).split())
    return None, " ".join(str(data).split())


def parse_go_to(text):
    m = GO_TO.search(text)
    if not m:
        return None
    x, y = float(m.group(1)), float(m.group(2))
    return (x, y) if math.isfinite(x) and math.isfinite(y) and abs(x) < 500 and abs(y) < 500 else None


class TaskStub(Node):
    def __init__(self):
        super().__init__("task_stub")
        self.status_pub = self.create_publisher(String, "/task/status", 10)
        self.create_subscription(String, "/task/command", self.on_command, 10)
        self.create_subscription(String, "/task/cancel", self.on_cancel, 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.task_id, self.goal_handle = None, None
        self.create_timer(1.0, lambda: self.report(None, "idle", ""))

    def report(self, task_id, state, text):
        self.status_pub.publish(String(data=json.dumps(
            {"id": task_id, "state": state, "text": text, "planner": NAME})))

    def on_command(self, msg):
        task_id, text = parse_command(msg.data)
        self.report(task_id, "planning", f'Read "{text}"')
        target = parse_go_to(text)
        if target is None:
            self.report(task_id, "failed", 'The test planner only understands "go to X Y" (map metres).')
            return
        if not self.nav.server_is_ready():
            self.report(task_id, "failed", "Nav2 is not running. Connect with Navigation on.")
            return
        self.cancel_current()
        self.task_id = task_id
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = target
        pose.pose.orientation.w = 1.0
        self.report(task_id, "walking", f"Going to {target[0]:.2f}, {target[1]:.2f} m")
        future = self.nav.send_goal_async(NavigateToPose.Goal(pose=pose))
        future.add_done_callback(lambda f, i=task_id: self.on_accepted(f, i))

    def on_accepted(self, future, task_id):
        handle = future.result()
        if not handle.accepted:
            self.report(task_id, "failed", "Nav2 refused the goal.")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, i=task_id: self.on_result(f, i))

    def on_result(self, future, task_id):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.report(task_id, "done", "Arrived.")
        elif status == GoalStatus.STATUS_CANCELED:
            self.report(task_id, "canceled", "Stopped on request.")
        else:
            self.report(task_id, "failed", f"Nav2 gave up (status {status}).")
        if self.task_id == task_id:
            self.goal_handle = None

    def cancel_current(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def on_cancel(self, msg):
        task_id, _ = parse_command(msg.data)
        if self.goal_handle is not None and (task_id is None or task_id == self.task_id):
            self.cancel_current()
        else:
            self.report(task_id, "canceled", "Nothing was running.")


def main():
    rclpy.init()
    node = TaskStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
