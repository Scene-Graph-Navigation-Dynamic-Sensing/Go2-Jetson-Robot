"""Sole command publisher for the dashboard-only hardware launch."""
import importlib.util
import json
import os
import time
from pathlib import Path

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from go2_interfaces.msg import Go2State, WebRtcReq
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .control_policy import ControlPolicy, SPORT, STOP


class DashboardGate(Node):
    def __init__(self):
        super().__init__("go2_dashboard_gate")
        path = Path(os.environ.get("GO2_DASHBOARD_COMMANDS", "~/Go2-Control-Dashboard/commands.py")).expanduser()
        spec = importlib.util.spec_from_file_location("dashboard_commands", path)
        catalog = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(catalog)
        self.catalog = catalog
        self.policy = ControlPolicy(request_policy=catalog.request_allowed)
        self.refusal_id = 0
        self.last_refusal = ""
        self.custom_route = None
        self.navigation_after = 0.0
        self.cancellations = []
        self.cancel_clients = [self.create_client(CancelGoal, f"/{name}/_action/cancel_goal")
                               for name in ("navigate_to_pose", "navigate_through_poses")]
        self.stop_ticks = 0
        self.velocity = self.create_publisher(Twist, "/go2/control/cmd_vel", 1)
        self.requests = self.create_publisher(WebRtcReq, "/go2/control/webrtc_req", 10)
        self.status = self.create_publisher(String, "/go2/control/status", 1)
        self.create_subscription(Twist, "/go2/input/manual", self.on_drive, 1)
        self.create_subscription(Twist, "/go2/input/navigation", self.on_navigation, 1)
        self.create_subscription(WebRtcReq, "/go2/input/request", self.on_request, 10)
        self.create_subscription(Go2State, "/go2_states", lambda _: self.policy.observe(), 1)
        self.create_service(SetBool, "/go2/control/set_enabled", self.on_enable)
        self.create_service(SetBool, "/go2/control/set_unlocked", self.on_unlock)
        self.create_timer(0.1, self.tick)

    def send_stop(self):
        self.requests.publish(WebRtcReq(topic=SPORT, api_id=STOP, parameter=""))
        self.requests.publish(WebRtcReq(topic=self.catalog.AVOID, api_id=1003,
                                       parameter='{"x":0,"y":0,"yaw":0,"mode":0}'))

    def brake(self):
        self.stop_ticks = 4
        self.send_stop()

    def refuse(self, reason):
        self.refusal_id += 1
        self.last_refusal = reason
        self.get_logger().warning(reason)

    def cancel_navigation(self):
        self.navigation_after = time.monotonic() + 0.5
        self.cancellations = [client.call_async(CancelGoal.Request())
                              for client in self.cancel_clients if client.service_is_ready()]

    def on_navigation(self, msg):
        if time.monotonic() < self.navigation_after or time.monotonic() - self.policy.manual_at < 0.5:
            return
        self.on_drive(msg, source="navigation")

    def on_drive(self, msg, source="manual"):
        if source == "manual" and self.policy.source == "navigation":
            self.cancel_navigation()
        self.custom_route = None
        if any((msg.linear.z, msg.angular.x, msg.angular.y)):
            self.policy.stop("Unsupported velocity axes")
            self.brake()
            return
        try:
            self.policy.drive(msg.linear.x, msg.linear.y, msg.angular.z, source=source)
        except ValueError:
            self.brake()
        if not any(self.policy.velocity):
            self.brake()

    def on_request(self, msg):
        if not self.policy.request_allowed(msg.topic, msg.api_id, msg.parameter):
            self.refuse(f"Refused request {msg.topic} / {msg.api_id}; check Stop, enclosure, unlock, and active movement")
            return
        if (msg.topic == SPORT and msg.api_id == 1008) or (msg.topic == self.catalog.AVOID and msg.api_id == 1003):
            payload = json.loads(msg.parameter) if msg.parameter else {}
            if not isinstance(payload, dict):
                self.refuse("Movement parameters must be an object")
                return
            yaw_key = "yaw" if msg.topic == self.catalog.AVOID else "z"
            self.cancel_navigation()
            try:
                self.policy.drive(payload.get("x", 0), payload.get("y", 0), payload.get(yaw_key, 0), source="custom")
            except ValueError as exc:
                self.refuse(str(exc))
                self.brake()
                return
            self.custom_route = msg.topic
            if not any(self.policy.velocity):
                self.brake()
            return
        if msg.topic == SPORT and msg.api_id == STOP:
            self.cancel_navigation()
            self.policy.halt()
            self.custom_route = None
            self.stop_ticks = 4
        elif msg.topic == SPORT:
            self.stop_ticks = 0
        self.requests.publish(msg)

    def on_enable(self, request, response):
        try:
            if request.data:
                if any(not future.done() for future in self.cancellations):
                    raise ValueError("Navigation cancellation pending; retry Resume")
                self.policy.resume()
                self.navigation_after = time.monotonic() + 0.5
            else:
                self.policy.stop()
                self.cancel_navigation()
                self.brake()
            response.success = True
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
        response.message = response.message or self.policy.reason
        return response

    def on_unlock(self, request, response):
        if request.data and (self.catalog.ENCLOSURE_ATTACHED or not self.policy.enabled or not self.policy.live()):
            response.success = False
            response.message = "Check enclosure, Resume, and telemetry before unlocking"
        else:
            self.policy.unlocked_until = time.monotonic() + 60 if request.data else 0.0
            response.success = True
        return response

    def tick(self):
        was_enabled = self.policy.enabled
        velocity = self.policy.tick()
        if was_enabled and not self.policy.enabled:
            self.cancel_navigation()
            self.custom_route = None
            self.brake()
        # Explicit StopMove is necessary: this SDK drops all-zero Twist messages.
        if any(velocity):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = velocity
            if self.custom_route is None:
                self.velocity.publish(msg)
            else:
                yaw_key = "yaw" if self.custom_route == self.catalog.AVOID else "z"
                payload = {"x": velocity[0], "y": velocity[1], yaw_key: velocity[2]}
                if self.custom_route == self.catalog.AVOID:
                    payload["mode"] = 0
                self.requests.publish(WebRtcReq(topic=self.custom_route,
                    api_id=1003 if self.custom_route == self.catalog.AVOID else 1008,
                    parameter=json.dumps(payload)))
        elif self.stop_ticks:
            self.stop_ticks -= 1
            self.send_stop()
        self.status.publish(String(data=json.dumps({
            "enabled": self.policy.enabled, "reason": self.policy.reason,
            "live": self.policy.live(), "max_linear": self.policy.max_linear,
            "max_turn": self.policy.max_turn, "refusal_id": self.refusal_id,
            "last_refusal": self.last_refusal})))


def main():
    rclpy.init()
    node = DashboardGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.policy.stop("Gate shutting down")
        node.send_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
