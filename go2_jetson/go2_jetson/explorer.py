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
  done:   nothing left to see, 85% of the walls and furniture seen close, the time limit
          is reached, or too many goals in a row failed; then it walks back to the start

From the sim (Notes: "Real Go2 exploration vs sim - gaps"): before a goal, a robot closer
than 0.25 m to an obstacle first steps straight out (Nav2 cannot plan from there; the Go2
walks sideways, so no turn is needed); a goal with less than 0.25 m progress in 40 s is
canceled; a viewpoint counts only when the robot ends within 0.5 m of it; frontier and
closer-look goals have their own time limits. Each round is logged as a JSON line.

Control: std_msgs/String on /go2_jetson/explore, "start" or "stop".
Status:  std_msgs/String JSON on /go2_jetson/exploration (latched), for the dashboard and
         for elgin (which builds the scene graph once the state is "done").
Nav2's velocities pass the dashboard gate: press Resume before starting.
"""
from __future__ import annotations

import json
import math
import os
import time

import numpy as np
from scipy import ndimage

from go2_jetson.frontier import (FREE as FREE_STATE, OCCUPIED, ExplorationGrid, ExploreParams, coverage, plan_next,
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
                 radius_m: float = 6.0, stall_m2: float = 0.5, stall_views: int = 3,
                 close_stop: float = 0.85, escape_below_m: float = 0.25, escape_to_m: float = 0.32,
                 reach_m: float = 0.5):
        self.params = params or robot_params()
        self.max_s, self.max_failures, self.return_home = max_minutes * 60.0, max_failures, return_home
        self.clock = clock
        self.state, self.message = "idle", "Press Explore to start."
        self.home = None
        self.started = self.ended = None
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
        self.close_stop = close_stop          # share of surfaces seen close that ends it
        self.seen_close = 0.0
        self.escape_below, self.escape_to = escape_below_m, escape_to_m
        self.reach_m = reach_m
        self.escapes_in_row = 0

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

    def escape_target(self, grid: ExplorationGrid, pose):
        """Nearest point with escape_to clearance when the robot stands closer than
        escape_below to an obstacle in the map (sim_explore.py escape()); else None."""
        st = grid.state()
        free = st != OCCUPIED
        res = grid.resolution
        c = grid.to_cell((pose[0], pose[1]))[0]
        if not grid.inside(c)[0]:
            return None
        clear = ndimage.distance_transform_edt(free) * res
        if clear[c[1], c[0]] >= self.escape_below:
            return None
        ok = (clear >= self.escape_to) & (st == FREE_STATE)
        ys, xs = np.nonzero(ok)
        if len(xs) == 0:
            return None
        d = np.hypot(xs - c[0], ys - c[1])
        k = int(np.argmin(d))
        if d[k] * res > 1.0:          # nothing near: leave it to Nav2
            return None
        x, y = grid.to_xy([(xs[k], ys[k])])[0]
        return float(x), float(y)

    def _seen_close_share(self, prepared: ExplorationGrid, original: ExplorationGrid) -> float:
        """Share of the occupied cells next to free floor (within the area) seen close."""
        st = original.state()
        surf = (st == OCCUPIED) & ndimage.binary_dilation(st == FREE_STATE, structure=np.ones((3, 3), bool))
        if self.home is not None and self.radius_m > 0:
            h, w = st.shape
            ys, xs = np.mgrid[0:h, 0:w]
            surf &= np.hypot(original.origin[0] + (xs + 0.5) * original.resolution - self.home[0],
                             original.origin[1] + (ys + 0.5) * original.resolution - self.home[1]) <= self.radius_m
        n = int(surf.sum())
        return float((surf & prepared.close_seen).sum() / n) if n else 0.0

    def timeout_s(self, goal) -> float:
        """Frontier goals may be far; closer looks that take long are tight spots (sim: 240/90)."""
        if goal is None:
            return 90.0
        if goal[3] == "view":
            return 180.0 if self.goal_phase == "frontier" else 90.0
        return {"look": 45.0, "escape": 10.0, "home": 240.0}.get(goal[3], 90.0)

    # -- commands -------------------------------------------------------------------

    def start(self, pose):
        """pose = (x, y, yaw) in map, or None when there is no position yet."""
        if pose is None:
            self.state, self.message = "failed", "No robot position in the map: connect with Build map."
            return
        self.home = tuple(pose)
        self.started, self.ended = self.clock(), None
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
        # step out before turning too: the body corners sweep about 0.41 m in a turn
        target = self.escape_target(grid, pose) if grid is not None and self.escapes_in_row < 2 else None
        if target is not None:
            self.escapes_in_row += 1
            self.goal = (target[0], target[1], pose[2], "escape")
            self.message = "Too close to an obstacle: stepping out first."
            return self.goal
        if self.looks:
            self.escapes_in_row = 0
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
        original = grid
        grid = self._prepared(grid, pose)
        self.seen_close = self._seen_close_share(grid, original)
        if self.frontier_done and self.seen_close >= self.close_stop:
            return self._finish(f"Room explored; {self.seen_close:.0%} of the surfaces seen close.")
        plan = None
        revisits = 0
        for _ in range(6):
            plan = plan_next(grid, (pose[0], pose[1], pose[2]), params)
            if plan is None or not self._seen_before(plan.goal.xy, plan.goal.yaw):
                break
            self.params.skip_xy.append(tuple(plan.goal.xy))
            plan, revisits = None, revisits + 1
        if plan is None and revisits == 6:
            # six viewpoints in a row were already visited: skip them and plan again next round
            # (ending here stopped explore_9 with 83% of the surfaces not yet seen close)
            return None
        if plan is None:
            if not self.final_look_done:
                # one more look around before calling it done: the map may have grown behind
                self.final_look_done = True
                self.looks = [_wrap(pose[2] + k * 2 * math.pi / 3) for k in (1, 2)]
                self.goal = (pose[0], pose[1], self.looks.pop(0), "look")
                self.message = "No frontier left; a last look around."
                return self.goal
            return self._finish(f"Room explored: no viewpoint left that shows something new "
                                f"({self.seen_close:.0%} of the surfaces seen close).")
        self.escapes_in_row = 0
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

    def goal_finished(self, succeeded: bool, pose=None):
        goal, self.goal = self.goal, None
        if goal is None:
            return
        if goal[3] == "escape":       # not a viewpoint: neither a success nor a failure
            return
        if succeeded and goal[3] == "view" and pose is not None and \
                math.hypot(pose[0] - goal[0], pose[1] - goal[1]) > self.reach_m:
            succeeded = False         # Nav2 said done, but the robot is not there (sim reach check)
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
        if self.state in ("done", "failed", "stopped") and self.ended is None and self.started is not None:
            self.ended = self.clock()          # the dashboard timer stops when the run ends
        end = self.ended if self.ended is not None else self.clock()
        elapsed = 0.0 if self.started is None else end - self.started
        return {"state": self.state, "message": self.message, "viewpoints": self.done_goals,
                "failed": self.failed_goals, "frontiers": self.frontiers,
                "known_m2": round(self.known_m2, 1), "elapsed_s": round(elapsed), "phase": self.phase,
                "seen_close": round(self.seen_close, 2),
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
            self.stuck_s, self.stuck_m = float(p("stuck_s", 40.0)), float(p("stuck_m", 0.25))
            self.escape_speed = float(p("escape_speed", 0.2))   # the Go2 ignores much less
            log_dir = os.path.expanduser(str(p("log_dir", "~/go2_runs/explore_logs")))
            self.log_dir = log_dir
            self.log_file = None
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
            from geometry_msgs.msg import Twist
            self._Twist = Twist
            # stepping out drives straight, like a Nav2 velocity (through the dashboard gate)
            self.drive_pub = self.create_publisher(Twist, "/go2/input/navigation", 1)
            self.escape = None            # (x, y, until) while stepping out
            self.progress = None          # (time, x, y, yaw) of the last progress
            self.create_timer(0.1, self.drive_escape)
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
                    self.open_log()
            elif cmd == "stop":
                self.cancel()
                self.ex.stop()
                self.get_logger().info("exploration stopped")
            self.publish()

        def cancel(self):
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            if self.escape is not None:
                self.drive_pub.publish(self._Twist())
            self.goal_handle, self.busy, self.escape = None, False, None

        # -- logging: one JSON line per round, for the report and for checking runs --
        def open_log(self):
            try:
                os.makedirs(self.log_dir, exist_ok=True)
                name = time.strftime("%Y%m%d_%H%M%S") + ".jsonl"
                self.log_file = open(os.path.join(self.log_dir, name), "a")
            except OSError as e:
                self.get_logger().warning(f"no exploration log: {e}")
                self.log_file = None

        def log_round(self, event, pose, **extra):
            if self.log_file is None:
                return
            row = {"t": round(time.time(), 2), "event": event,
                   "pose": None if pose is None else [round(v, 3) for v in pose], **self.ex.status(), **extra}
            self.log_file.write(json.dumps(row) + "\n")
            self.log_file.flush()

        # -- stepping out of a tight spot (no Nav2: it cannot plan from there) --
        def drive_escape(self):
            if self.escape is None:
                return
            x, y, until = self.escape
            pose = self.pose()
            done = pose is None or time.monotonic() > until or math.hypot(x - pose[0], y - pose[1]) < 0.05
            if done:
                self.drive_pub.publish(self._Twist())
                self.escape, self.busy = None, False
                self.ex.goal_finished(pose is not None and math.hypot(x - pose[0], y - pose[1]) < 0.1, pose)
                self.log_round("escaped", pose)
                return
            dx, dy = x - pose[0], y - pose[1]
            c, s_ = math.cos(pose[2]), math.sin(pose[2])
            bx, by = c * dx + s_ * dy, -s_ * dx + c * dy        # in the robot's frame
            n = math.hypot(bx, by)
            t = self._Twist()
            t.linear.x, t.linear.y = self.escape_speed * bx / n, self.escape_speed * by / n
            self.drive_pub.publish(t)

        def stuck(self, pose) -> bool:
            """No 0.25 m (or 30 degree) progress in 40 s on the current goal (sim f4e0503)."""
            now = time.monotonic()
            if pose is None:
                return False
            if self.progress is None:
                self.progress = (now, *pose)
                return False
            t0, x0, y0, a0 = self.progress
            if math.hypot(pose[0] - x0, pose[1] - y0) >= self.stuck_m or abs(_wrap(pose[2] - a0)) > 0.5:
                self.progress = (now, *pose)
                return False
            return now - t0 > self.stuck_s

        def step(self):
            grid, pose = (self.grid(), self.pose()) if self.ex.state in ("exploring", "returning") else (None, None)
            if self.busy and self.goal_handle is not None:
                why = None
                if time.monotonic() - self.goal_sent_at > self.ex.timeout_s(self.ex.goal):
                    why = "goal took too long"
                elif self.stuck(pose):
                    why = "no progress for 40 s"
                if why:
                    self.get_logger().warning(f"{why}; skipping it")
                    self.log_round("skipped", pose, why=why)
                    self.cancel()
                    self.ex.goal_finished(False, pose)
            if self.ex.state != "exploring":
                grid = None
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
            self.progress = None
            self.log_round("goal", self.pose(), goal_phase=self.ex.goal_phase)
            if kind == "escape":
                self.busy, self.goal_sent_at = True, time.monotonic()
                self.escape = (x, y, time.monotonic() + self.ex.timeout_s(goal))
                self.get_logger().info(f"stepping out to {x:.2f}, {y:.2f}")
                return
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
            pose = self.pose()
            self.ex.goal_finished(ok, pose)
            self.log_round("reached" if ok else "failed", pose)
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
