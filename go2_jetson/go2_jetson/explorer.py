"""Frontier exploration on the real Go2: the robot maps a room by itself.

Each round it reads the depth grid's /map (built from the ZED, depth_grid.py), picks the
next viewpoint with the sim's planner (frontier.py, the main repo's
navigation/exploration.py) and sends it to Nav2. It plans again after every goal
(receding horizon), so new depth decides the next step.

  start:  the robot first turns in place (three 120 degree turns) to see around itself
  round:  plan_next() -> NavigateToPose(viewpoint) -> wait -> plan again
  failed: a viewpoint Nav2 cannot reach is skipped from then on
  closer: once no frontier is left (or the last three frontier viewpoints added almost
          nothing), it walks to the walls and furniture the camera has not yet seen from
          close by (the sim's "quality" phase), for a better scene graph
  bound:  only the area within `radius_m` of the start counts, so a door or a gap in a
          wall does not send it through the whole building
  done:   nothing left to see, the time limit is reached, or too many goals in a row
          failed; then it walks back to where it started

Control: std_msgs/String on /go2_jetson/explore, "start" or "stop".
Status:  std_msgs/String JSON on /go2_jetson/exploration (latched), for the dashboard and
         for elgin (which builds the scene graph once the state is "done").
Nav2's velocities pass the dashboard gate: press Resume before starting.
"""
from __future__ import annotations

import json
import math
import time

import numpy as np

from go2_jetson.frontier import (OCCUPIED, ExplorationGrid, ExploreParams, coverage, plan_next,
                                 visible_cells)

OCCUPIED_MIN = 65          # OccupancyGrid value from which a cell counts as occupied
SURE = 4.0                 # log-odds given to known cells when the grid is rebuilt from /map


def grid_from_map(data, width: int, height: int, resolution: float, origin_xy) -> ExplorationGrid:
    """ExplorationGrid from OccupancyGrid data (-1 unknown, 0..100). Row 0 is the lowest y in
    both, so the cells line up directly."""
    occ = np.asarray(data, dtype=np.int16).reshape(height, width)
    lo = np.zeros((height, width), np.float32)
    lo[(occ >= 0) & (occ < OCCUPIED_MIN)] = -SURE
    lo[occ >= OCCUPIED_MIN] = SURE
    return ExplorationGrid(origin=(float(origin_xy[0]), float(origin_xy[1])), resolution=float(resolution),
                           logodds=lo, close_seen=np.zeros((height, width), bool))


def robot_params(**overrides) -> ExploreParams:
    """The sim's planner settings for the real Go2: a wider body margin than in the sim (the
    depth map is coarser and the body sways), only the frontier phase (no "seen close" data
    from /map), and the gate's speeds for the tour order."""
    p = ExploreParams(hard_radius=0.3, soft_radius=0.5, min_gain=150, fov_deg=100.0, max_range=3.5,
                      speed=0.2, turn_rate=0.5, quality=True, quality_min_gain=15, close_range=1.5)
    for k, v in overrides.items():
        setattr(p, k, v)
    return p


class Exploration:
    """The exploration state machine, without ROS: the node feeds it maps, poses and goal
    results, and sends the goals it returns. Goals are (x, y, yaw, kind) with kind one of
    "look", "view" or "home"."""

    def __init__(self, params: ExploreParams | None = None, max_minutes: float = 15.0,
                 max_failures: int = 4, return_home: bool = True, clock=time.monotonic,
                 settle_s: float = 2.5, revisit_m: float = 0.6, revisit_deg: float = 60.0,
                 radius_m: float = 6.0, stall_m2: float = 0.5, stall_views: int = 3):
        self.params = params or robot_params()
        self.max_s, self.max_failures, self.return_home = max_minutes * 60.0, max_failures, return_home
        self.clock = clock
        self.state, self.message = "idle", "Press Explore to start."
        self.home = None
        self.started = None
        self.looks = []            # turns still to do at the start
        self.goal = None           # the goal Nav2 is working on
        self.done_goals = self.failed_goals = self.failures_in_row = 0
        self.frontiers = 0
        self.known_m2 = 0.0
        self.final_look_done = False
        # after each goal, wait for the depth map to take in the new view (it needs a few
        # frames at 2 Hz before unknown turns free); else the same frontier comes back
        self.settle_s, self.hold_until = settle_s, 0.0
        # views already taken: a new viewpoint near one of these, facing the same way, would
        # show nothing new (the frontier there is one the camera cannot fill), so skip it
        self.revisit_m, self.revisit_rad = revisit_m, math.radians(revisit_deg)
        self.viewed = []
        # surfaces seen from within close_range, as absolute cells (the map grows, so its
        # origin moves): the "quality" phase walks to the ones not seen close yet
        self.close_cells = set()
        self.radius_m = radius_m
        # frontier viewpoints that added less than stall_m2 each, stall_views in a row: the
        # frontiers left are ones the camera cannot fill (glass, far floor, sensor noise)
        self.stall_m2, self.stall_views = stall_m2, stall_views
        self.low_gain_in_row, self.frontier_done = 0, False
        self.known_at_send, self.goal_phase = None, None
        self.phase = "frontier"

    # -- what the camera saw ----------------------------------------------------------

    def observe(self, grid: ExplorationGrid | None, pose) -> None:
        """Marks the surfaces in view within close_range as seen close (call about 1 Hz)."""
        if grid is None or pose is None or self.state != "exploring":
            return
        st = grid.state()
        c = grid.to_cell((pose[0], pose[1]))[0]
        if not grid.inside(c)[0]:
            return
        flat = visible_cells(st, (c[0] + 0.5, c[1] + 0.5), pose[2], grid.resolution,
                             fov=math.radians(self.params.fov_deg), max_range=self.params.close_range, peek=0.0)
        flat = flat[st.reshape(-1)[flat] == OCCUPIED]
        iy, ix = np.divmod(flat, st.shape[1])
        ox, oy = (int(round(o / grid.resolution)) for o in grid.origin)
        self.close_cells.update(zip((ix + ox).tolist(), (iy + oy).tolist()))

    def _prepared(self, grid: ExplorationGrid, pose=None) -> ExplorationGrid:
        """The grid for the planner: cells beyond radius_m of the start become walls already
        seen close (no frontier, no target there), close-seen surfaces are filled in, and
        the floor under the robot is free (the planner starts nowhere otherwise: under the
        body the camera sees nothing, and an unknown start cell means "no plan")."""
        h, w = grid.logodds.shape
        res = grid.resolution
        ox, oy = (int(round(o / res)) for o in grid.origin)
        lo = grid.logodds.copy()
        close = np.zeros((h, w), bool)
        if self.close_cells:
            cells = np.array(list(self.close_cells))
            ix, iy = cells[:, 0] - ox, cells[:, 1] - oy
            ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
            close[iy[ok], ix[ok]] = True
        if self.home is not None and self.radius_m > 0:
            ys, xs = np.mgrid[0:h, 0:w]
            far = np.hypot(grid.origin[0] + (xs + 0.5) * res - self.home[0],
                           grid.origin[1] + (ys + 0.5) * res - self.home[1]) > self.radius_m
            lo[far] = SURE
            close |= far
        if pose is not None:
            ys, xs = np.mgrid[0:h, 0:w]
            under = np.hypot(grid.origin[0] + (xs + 0.5) * res - pose[0],
                             grid.origin[1] + (ys + 0.5) * res - pose[1]) <= self.params.soft_radius
            lo[under] = -SURE
        return ExplorationGrid(origin=grid.origin, resolution=res, logodds=lo, close_seen=close)

    # -- commands -------------------------------------------------------------------

    def start(self, pose):
        """pose = (x, y, yaw) in map, or None when there is no position yet."""
        if pose is None:
            self.state, self.message = "failed", "No robot position in the map: connect with Build map."
            return
        self.home = tuple(pose)
        self.started = self.clock()
        self.params.skip_xy = []
        self.viewed, self.hold_until = [], 0.0
        self.close_cells = set()
        self.low_gain_in_row, self.frontier_done = 0, False
        self.known_at_send, self.goal_phase, self.phase = None, None, "frontier"
        self.done_goals = self.failed_goals = self.failures_in_row = 0
        self.final_look_done = False
        self.looks = [_wrap(pose[2] + k * 2 * math.pi / 3) for k in (1, 2, 3)]
        self.goal = None
        self.state, self.message = "exploring", "Looking around the start."

    def stop(self):
        self.goal, self.looks = None, []
        if self.state in ("exploring", "returning"):
            self.state, self.message = "stopped", "Stopped on request."

    # -- the loop ---------------------------------------------------------------------

    def next_goal(self, grid: ExplorationGrid | None, pose):
        """Called when no goal is active. Returns the next goal, or None (then see state)."""
        if self.state not in ("exploring",) or self.goal is not None:
            return None
        if grid is not None:
            self.known_m2 = coverage(grid)["known_m2"]
        if pose is None:
            self.message = "Waiting for the robot position."
            return None
        if self.clock() - self.started > self.max_s:
            return self._finish(f"Time limit of {self.max_s / 60:.0f} min reached.")
        if self.failures_in_row >= self.max_failures:
            return self._finish(f"{self.failures_in_row} goals in a row could not be reached.")
        if self.looks:
            self.goal = (pose[0], pose[1], self.looks.pop(0), "look")
            return self.goal
        if grid is None:
            self.message = "Waiting for the map."
            return None
        if self.clock() < self.hold_until:
            return None
        if self.goal_phase == "frontier" and self.known_at_send is not None:
            if self.known_m2 - self.known_at_send < self.stall_m2:
                self.low_gain_in_row += 1
            else:
                self.low_gain_in_row = 0
            if self.low_gain_in_row >= self.stall_views:
                self.frontier_done = True
        self.goal_phase = None
        params = self.params
        if self.frontier_done:   # no frontier phase: only closer looks are left
            params = ExploreParams(**{**self.params.__dict__, "min_gain": 10 ** 9})
        grid = self._prepared(grid, pose)
        plan = None
        for _ in range(6):
            plan = plan_next(grid, (pose[0], pose[1], pose[2]), params)
            if plan is None or not self._seen_before(plan.goal.xy, plan.goal.yaw):
                break
            self.params.skip_xy.append(tuple(plan.goal.xy))
            plan = None
        if plan is None:
            if not self.final_look_done:
                # one more look around before calling it done: the map may have grown behind
                self.final_look_done = True
                self.looks = [_wrap(pose[2] + k * 2 * math.pi / 3) for k in (1, 2)]
                self.goal = (pose[0], pose[1], self.looks.pop(0), "look")
                self.message = "No frontier left; a last look around."
                return self.goal
            return self._finish("Room explored and every surface seen close.")
        self.frontiers = plan.n_clusters if plan.phase == "frontier" else 0
        self.phase, self.goal_phase, self.known_at_send = plan.phase, plan.phase, self.known_m2
        # the last look around happens once per run: repeating it after every new viewpoint
        # turned the robot in circles on the spot (frontiers the camera never fills)
        vp = plan.goal
        self.goal = (vp.xy[0], vp.xy[1], vp.yaw, "view")
        if plan.phase == "frontier":
            self.message = (f"Walking to viewpoint {self.done_goals + 1} at {vp.xy[0]:.2f}, {vp.xy[1]:.2f} "
                            f"({plan.n_clusters} unexplored areas left).")
        else:
            self.message = (f"Room mapped; closer look {self.done_goals + 1} at {vp.xy[0]:.2f}, {vp.xy[1]:.2f} "
                            f"({plan.n_clusters} surfaces not yet seen close).")
        return self.goal

    def _seen_before(self, xy, yaw) -> bool:
        for vx, vy, vyaw in self.viewed:
            if (math.hypot(xy[0] - vx, xy[1] - vy) < self.revisit_m
                    and abs(_wrap(yaw - vyaw)) < self.revisit_rad):
                return True
        return False

    def goal_finished(self, succeeded: bool):
        goal, self.goal = self.goal, None
        if goal is None:
            return
        self.hold_until = self.clock() + self.settle_s
        if succeeded and goal[3] == "view":
            self.viewed.append((goal[0], goal[1], goal[2]))
        kind = goal[3]
        if kind == "home":
            self.state = "done"
            self.message += " Back at the start." if succeeded else " Could not walk back to the start."
            return
        if succeeded:
            self.failures_in_row = 0
            if kind == "view":
                self.done_goals += 1
        else:
            self.failures_in_row += 1
            if kind == "view":
                self.failed_goals += 1
                self.params.skip_xy.append((goal[0], goal[1]))

    def _finish(self, why: str):
        self.message, self.looks = why, []
        if self.return_home and self.home is not None:
            self.state = "returning"
            self.goal = (self.home[0], self.home[1], self.home[2], "home")
            return self.goal
        self.state = "done"
        return None

    def returning_goal(self):
        """The home goal right after _finish switched to returning (already in self.goal)."""
        return self.goal if self.state == "returning" else None

    def status(self) -> dict:
        elapsed = 0.0 if self.started is None else self.clock() - self.started
        return {"state": self.state, "message": self.message, "viewpoints": self.done_goals,
                "failed": self.failed_goals, "frontiers": self.frontiers,
                "known_m2": round(self.known_m2, 1), "elapsed_s": round(elapsed), "phase": self.phase,
                "goal": None if self.goal is None else [round(self.goal[0], 2), round(self.goal[1], 2),
                                                        round(self.goal[2], 2), self.goal[3]]}


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# ------------------------------------------------------------------------- ROS node --

def main():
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

    class Explorer(Node):
        def __init__(self):
            super().__init__("explorer")
            p = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
            self.goal_timeout = float(p("goal_timeout_s", 90.0))
            self.ex = Exploration(robot_params(hard_radius=float(p("hard_radius", 0.3)),
                                               soft_radius=float(p("soft_radius", 0.5)),
                                               min_gain=int(p("min_gain", 150)),
                                               # "seen well" for objects: depth and detection
                                               # degrade fast beyond this (ZED 2 at 640x360)
                                               close_range=float(p("close_range", 1.5)),
                                               quality=bool(p("closer_looks", True))),
                                  radius_m=float(p("radius_m", 6.0)),
                                  max_minutes=float(p("max_minutes", 15.0)),
                                  max_failures=int(p("max_failures", 4)),
                                  return_home=bool(p("return_home", True)))
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.status_pub = self.create_publisher(String, "/go2_jetson/exploration", latched)
            self.create_subscription(String, "/go2_jetson/explore", self.on_command, 10)
            self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.map_msg, self.goal_handle, self.goal_sent_at, self.busy = None, None, 0.0, False
            self.create_timer(1.0, self.step)
            self.publish()

        def publish(self):
            self.status_pub.publish(String(data=json.dumps(self.ex.status())))

        def on_map(self, msg):
            self.map_msg = msg

        def grid(self):
            m = self.map_msg
            if m is None:
                return None
            return grid_from_map(m.data, m.info.width, m.info.height, m.info.resolution,
                                 (m.info.origin.position.x, m.info.origin.position.y))

        def pose(self):
            try:
                t = self.tf.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.2))
            except Exception:  # noqa: BLE001 -- no localization yet
                return None
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw

        def on_command(self, msg):
            cmd = msg.data.strip().lower()
            if cmd == "start":
                if not self.nav.server_is_ready():
                    self.ex.state, self.ex.message = "failed", "Nav2 is not running: connect with Navigation on."
                else:
                    self.cancel()
                    self.ex.start(self.pose())
                    self.get_logger().info(self.ex.message)
            elif cmd == "stop":
                self.cancel()
                self.ex.stop()
                self.get_logger().info("exploration stopped")
            self.publish()

        def cancel(self):
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.goal_handle, self.busy = None, False

        def step(self):
            if self.busy and self.goal_handle is not None and time.monotonic() - self.goal_sent_at > self.goal_timeout:
                self.get_logger().warning("goal took too long; skipping it")
                self.cancel()
                self.ex.goal_finished(False)
            grid, pose = (self.grid(), self.pose()) if self.ex.state == "exploring" else (None, None)
            self.ex.observe(grid, pose)
            if not self.busy:
                goal = self.ex.next_goal(grid, pose) if self.ex.state == "exploring" else None
                if goal is None:
                    goal = self.ex.returning_goal() if self.ex.goal is not None else None
                if goal is not None:
                    self.send(goal)
            self.publish()

        def send(self, goal):
            x, y, yaw, kind = goal
            stamped = PoseStamped()
            stamped.header.frame_id = "map"
            stamped.header.stamp = self.get_clock().now().to_msg()
            stamped.pose.position.x, stamped.pose.position.y = float(x), float(y)
            stamped.pose.orientation.z, stamped.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.busy, self.goal_sent_at = True, time.monotonic()
            self.get_logger().info(f"{kind} goal {x:.2f}, {y:.2f}, yaw {math.degrees(yaw):.0f}")
            self.nav.send_goal_async(NavigateToPose.Goal(pose=stamped)).add_done_callback(self.on_accepted)

        def on_accepted(self, future):
            handle = future.result()
            if not self.busy:               # stopped while the goal was being sent
                handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.busy = False
                self.ex.goal_finished(False)
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_result(f, h))

        def on_result(self, future, handle):
            if handle is not self.goal_handle:   # an old goal (canceled or timed out)
                return
            self.goal_handle, self.busy = None, False
            ok = future.result().status == GoalStatus.STATUS_SUCCEEDED
            self.ex.goal_finished(ok)
            self.publish()

    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
