#!/usr/bin/env python3
"""Run on the server while the robot is online. Sends /server/heartbeat at 2 Hz.

If this stops, or the link drops, the robot cancels its goals and stops.
Optional test goal: heartbeat.py --goal X Y YAW sends one Nav2 goal in the map frame.
"""

import argparse
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from std_msgs.msg import Empty, String


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--goal", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    args = p.parse_args()
    rclpy.init()
    node = rclpy.create_node("server_heartbeat")
    beat = node.create_publisher(Empty, "/server/heartbeat", 10)
    node.create_timer(0.5, lambda: beat.publish(Empty()))
    node.create_subscription(String, "/go2_jetson/status",
                             lambda m: node.get_logger().info(f"robot: {m.data}", throttle_duration_sec=5.0), 10)
    if args.goal:
        x, y, yaw = args.goal
        client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        node.get_logger().info("Waiting for the robot's Nav2...")
        client.wait_for_server()
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        client.send_goal_async(goal).add_done_callback(
            lambda f: node.get_logger().info(f"goal accepted: {f.result().accepted}"))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
