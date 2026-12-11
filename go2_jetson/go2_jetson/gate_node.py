"""Safety gate between the server and the robot.

- /server/action (std_msgs/String): named actions, checked by safety.py, then sent
  to the driver on webrtc_req.
- /server/heartbeat (std_msgs/Empty): with watch_link on, if heartbeats stop for
  heartbeat_timeout seconds, all Nav2 goals are cancelled and the robot is stopped.
- /go2_jetson/status (std_msgs/String, JSON, 1 Hz): link state and last refusal.
"""

import json
import time

import rclpy
from action_msgs.srv import CancelGoal
from go2_interfaces.msg import WebRtcReq
from rclpy.node import Node
from std_msgs.msg import Empty, String

from . import safety


class Gate(Node):
    def __init__(self):
        super().__init__("go2_jetson_gate")
        self.enclosure = self.declare_parameter("enclosure_attached", True).value
        self.timeout = self.declare_parameter("heartbeat_timeout", 3.0).value
        self.watch_link = self.declare_parameter("watch_link", False).value
        self.mode = self.declare_parameter("mode", "robot").value

        self.req = self.create_publisher(WebRtcReq, "webrtc_req", 10)
        self.status = self.create_publisher(String, "/go2_jetson/status", 10)
        self.create_subscription(String, "/server/action", self.on_action, 10)
        self.create_subscription(Empty, "/server/heartbeat", self.on_heartbeat, 10)
        self.cancel = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")

        self.last_beat = None
        self.link = "waiting"
        self.last_refusal = ""
        self.stop_left = 0
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.report)
        self.get_logger().info(
            f"Gate ready: mode={self.mode}, enclosure_attached={self.enclosure}, "
            f"watch_link={self.watch_link}")

    def send(self, api):
        m = WebRtcReq()
        m.topic, m.api_id, m.parameter = safety.SPORT, int(api), ""
        self.req.publish(m)

    def stop(self):
        # The driver ignores zero velocity, so stopping needs StopMove. It is repeated
        # for a few ticks so it lands after any last velocity command.
        self.stop_left = 4
        self.send(safety.STOP_MOVE)

    def on_action(self, msg):
        try:
            name = safety.parse(msg.data)
            api, then = safety.check(name, self.enclosure)
        except safety.Refused as e:
            self.last_refusal = str(e)
            self.get_logger().warning(f"Refused server action: {e}")
            return
        if name == "stop":
            self.stop()
        else:
            self.send(api)
            if then is not None:
                timer = None

                def follow_up():
                    self.send(then)
                    self.destroy_timer(timer)
                timer = self.create_timer(1.5, follow_up)
        self.get_logger().info(f"Server action sent: {name}")

    def on_heartbeat(self, _):
        self.last_beat = time.monotonic()
        if self.link != "ok":
            self.get_logger().info("Server link up.")
        self.link = "ok"

    def tick(self):
        if self.stop_left:
            self.stop_left -= 1
            self.send(safety.STOP_MOVE)
        if not self.watch_link or self.link != "ok":
            return
        if time.monotonic() - self.last_beat > self.timeout:
            self.link = "lost"
            self.get_logger().error(
                f"No server heartbeat for {self.timeout} s. Cancelling navigation and stopping.")
            self.cancel_all_goals()
            self.stop()

    def cancel_all_goals(self):
        # An empty goal id with stamp 0 cancels every goal of the action server.
        if self.cancel.service_is_ready():
            self.cancel.call_async(CancelGoal.Request())
        else:
            self.get_logger().warning("Nav2 is not running, so there are no goals to cancel.")

    def report(self):
        self.status.publish(String(data=json.dumps({
            "mode": self.mode, "link": self.link if self.watch_link else "not watched",
            "enclosure_attached": self.enclosure, "last_refusal": self.last_refusal})))


def main():
    rclpy.init()
    node = Gate()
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
