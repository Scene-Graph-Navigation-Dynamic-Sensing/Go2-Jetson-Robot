"""Dashboard command policy, independent of ROS so failure paths can be tested."""
import math
import time

SPORT = "rt/api/sport/request"
VUI = "rt/api/vui/request"
STOP = 1003


class ControlPolicy:
    def __init__(self, clock=time.monotonic, max_linear=0.2, max_turn=0.5,
                 command_timeout=0.4, telemetry_timeout=1.0, request_policy=None):
        self.request_policy = request_policy
        self.unlocked_until = 0.0
        self.source = None
        self.manual_at = -float("inf")
        self.clock = clock
        self.max_linear, self.max_turn = max_linear, max_turn
        self.command_timeout, self.telemetry_timeout = command_timeout, telemetry_timeout
        self.enabled = False
        self.reason = "Press Resume after the robot connects"
        self.telemetry_at = None
        self.command_at = None
        self.velocity = (0.0, 0.0, 0.0)

    def observe(self):
        self.telemetry_at = self.clock()

    def live(self):
        return self.telemetry_at is not None and self.clock() - self.telemetry_at < self.telemetry_timeout

    def stop(self, reason="Operator stopped"):
        self.enabled = False
        self.unlocked_until = 0.0
        self.reason = reason
        self.halt()

    def halt(self):
        self.velocity = (0.0, 0.0, 0.0)
        self.command_at = None
        self.source = None

    def resume(self):
        if not self.live():
            raise ValueError("Robot telemetry is missing or stale")
        self.halt()
        self.enabled, self.reason = True, "Ready"

    def drive(self, x, y, yaw, source="manual"):
        if source == "navigation" and self.clock() - self.manual_at < 0.5:
            return self.velocity
        values = (x, y, yaw)
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
            self.stop("Invalid velocity")
            raise ValueError(self.reason)
        if source != "navigation":
            self.manual_at = self.clock()
        if not any(values):
            self.halt()
            return self.velocity
        if not self.enabled:
            raise ValueError("Resume required")
        if not self.live():
            # no data from the robot: do not move now, but stay enabled (no Resume needed)
            self.halt()
            raise ValueError("Robot telemetry is missing or stale")
        scale = min(1.0, self.max_linear / math.hypot(x, y)) if x or y else 1.0
        self.velocity = (x * scale, y * scale, max(-self.max_turn, min(self.max_turn, yaw)))
        self.command_at = self.clock()
        self.source = source
        return self.velocity

    def tick(self):
        # Gaps only halt (zero velocity). They no longer disable the gate, so motion
        # continues with the next command without a Resume. Stop and bad input still latch.
        if self.enabled and not self.live():
            self.halt()
        elif self.command_at is not None and self.clock() - self.command_at >= self.command_timeout:
            self.halt()
        return self.velocity if self.enabled else (0.0, 0.0, 0.0)

    def request_allowed(self, topic, api, parameter):
        import json
        try:
            payload = json.loads(parameter) if parameter else None
        except (TypeError, ValueError):
            return False
        if topic == SPORT and api == STOP:
            return payload is None or payload == {}
        if not self.live() or self.request_policy is None:
            return False
        movement = (topic == SPORT and api == 1008) or (topic == "rt/api/obstacles_avoid/request" and api == 1003)
        if any(self.velocity) and topic != VUI and not movement:
            return False
        return self.request_policy(topic, api, payload, enabled=self.enabled,
                                   unlocked=self.clock() < self.unlocked_until)
