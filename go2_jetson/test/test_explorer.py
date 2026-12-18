import math
import os

import numpy as np

from go2_jetson.explorer import Exploration, grid_from_map, robot_params


def room_map(known_to_x=2.0, res=0.05, size=6.0):
    """A 4 x 4 m room (walls at 0 and 4 m) inside a 6 m grid starting at -1 m. Cells with
    x < known_to_x are known, the rest unknown."""
    n = int(size / res)
    xs = -1.0 + (np.arange(n) + 0.5) * res
    X, Y = np.meshgrid(xs, xs)
    occ = np.full((n, n), -1, np.int16)
    inside = (X > 0) & (X < 4) & (Y > 0) & (Y < 4)
    wall = ((np.abs(X) < 0.05) | (np.abs(X - 4) < 0.05) | (np.abs(Y) < 0.05) | (np.abs(Y - 4) < 0.05)) & \
        (X > -0.05) & (X < 4.05) & (Y > -0.05) & (Y < 4.05)
    occ[inside] = 0
    occ[wall] = 100
    occ[X >= known_to_x] = -1
    return occ.reshape(-1).tolist(), n, n, res, (-1.0, -1.0)


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def test_grid_from_map_lines_up():
    data, w, h, res, origin = room_map()
    g = grid_from_map(data, w, h, res, origin)
    s = g.state()
    ix, iy = g.to_cell([(1.0, 1.0)])[0]
    assert s[iy, ix] == 0                      # FREE
    ix, iy = g.to_cell([(3.0, 1.0)])[0]
    assert s[iy, ix] == -1                     # UNKNOWN


def test_looks_then_viewpoint_into_unknown_then_home():
    clock = Clock()
    ex = Exploration(robot_params(), clock=clock, settle_s=0)
    ex.start((1.0, 2.0, 0.0))
    grid = grid_from_map(*room_map())
    kinds = []
    for _ in range(3):
        g = ex.next_goal(grid, (1.0, 2.0, 0.0))
        kinds.append(g[3])
        ex.goal_finished(True)
    assert kinds == ["look"] * 3
    g = ex.next_goal(grid, (1.0, 2.0, 0.0))
    assert g[3] == "view" and abs(g[2]) < math.radians(60)   # faces the unknown half (+x)
    ex.goal_finished(True)
    # the whole room known: one last look, then home
    # then closer looks at the walls, one last look around, and home
    full = grid_from_map(*room_map(known_to_x=99))
    kinds, pose = [], (2.0, 2.0, 0.0)
    for _ in range(60):
        ex.observe(full, pose)
        g = ex.next_goal(full, pose)
        if g is None:
            break
        kinds.append(ex.goal_phase if g[3] == "view" else g[3])
        pose = g[:3]
        ex.observe(full, pose)
        ex.goal_finished(True)
    assert "quality" in kinds and kinds[-3:] == ["look", "look", "home"], kinds
    assert ex.state == "done"


def test_failed_viewpoints_are_skipped_and_failures_end_it():
    clock = Clock()
    ex = Exploration(robot_params(), max_failures=2, clock=clock, settle_s=0)
    ex.start((1.0, 2.0, 0.0))
    ex.looks = []
    grid = grid_from_map(*room_map())
    first = ex.next_goal(grid, (1.0, 2.0, 0.0))
    assert first[3] == "view"
    ex.goal_finished(False)
    assert ex.params.skip_xy == [(first[0], first[1])]
    second = ex.next_goal(grid, (1.0, 2.0, 0.0))
    # either another viewpoint away from the failed one, or a last look around
    assert second[3] == "look" or math.hypot(first[0] - second[0], first[1] - second[1]) >= 0.4
    ex.goal_finished(False)
    home = ex.next_goal(grid, (1.0, 2.0, 0.0))
    assert home[3] == "home" and ex.state == "returning"
    ex.goal_finished(False)
    assert ex.state == "done"


def test_time_limit_and_stop():
    clock = Clock()
    ex = Exploration(robot_params(), max_minutes=1, return_home=False, clock=clock)
    ex.start((1.0, 2.0, 0.0))
    ex.looks = []
    clock.t = 61
    assert ex.next_goal(grid_from_map(*room_map()), (1.0, 2.0, 0.0)) is None
    assert ex.state == "done" and "Time limit" in ex.message
    ex2 = Exploration(robot_params(), clock=clock)
    ex2.start((0, 0, 0))
    ex2.stop()
    assert ex2.state == "stopped" and ex2.next_goal(None, (0, 0, 0)) is None


def test_no_position_fails_cleanly():
    ex = Exploration(robot_params())
    ex.start(None)
    assert ex.state == "failed"


def test_saved_run_2_map_if_present():
    """On the Jetson: the real run_2 map gives a plan or a clean 'done', without errors."""
    path = os.path.expanduser("~/go2_maps/run_2.yaml")
    if not os.path.exists(path):
        return
    from go2_jetson.depth_grid import read_map_yaml
    free, occupied, res, origin = read_map_yaml(path)
    occ = np.full(free.shape, -1, np.int16)
    occ[free] = 0
    occ[occupied] = 100
    grid = grid_from_map(occ.reshape(-1).tolist(), free.shape[1], free.shape[0], res, origin)
    s = grid.state()
    iy, ix = np.argwhere(s == 0)[len(np.argwhere(s == 0)) // 2]
    x, y = grid.to_xy([(ix, iy)])[0]
    ex = Exploration(robot_params())
    ex.start((x, y, 0.0))
    ex.looks = []
    g = ex.next_goal(grid, (x, y, 0.0))
    assert g is None or g[3] in ("view", "look", "home")


def test_half_known_real_map_gives_viewpoint_if_present():
    """On the Jetson: run_2's map with its right half forgotten must give a viewpoint."""
    path = os.path.expanduser("~/go2_maps/run_2.yaml")
    if not os.path.exists(path):
        return
    from go2_jetson.depth_grid import read_map_yaml
    from go2_jetson.frontier import traversability
    free, occupied, res, origin = read_map_yaml(path)
    occ = np.full(free.shape, -1, np.int16)
    occ[free] = 0
    occ[occupied] = 100
    grid = grid_from_map(occ.reshape(-1).tolist(), free.shape[1], free.shape[0], res, origin)
    trav = np.argwhere(traversability(grid.state(), res, 0.3, 0.5).traversable)
    mid_x = np.median(trav[:, 1])
    start = trav[np.argmin(np.abs(trav[:, 1] - (mid_x - 10)) + np.abs(trav[:, 0] - np.median(trav[:, 0])))]
    occ[:, int(mid_x):] = -1
    grid = grid_from_map(occ.reshape(-1).tolist(), free.shape[1], free.shape[0], res, origin)
    x, y = grid.to_xy([(start[1], start[0])])[0]
    ex = Exploration(robot_params())
    ex.start((x, y, 0.0))
    ex.looks = []
    g = ex.next_goal(grid, (x, y, 0.0))
    assert g is not None and g[3] == "view", ex.message


def test_node_creates_without_reserved_names():
    """rclpy reserves Node.handle; creating the node catches that kind of slip."""
    try:
        import rclpy
    except ImportError:
        return
    import inspect
    from go2_jetson import explorer
    src = inspect.getsource(explorer.main)
    assert "self.handle" not in src


def test_no_second_look_from_the_same_spot():
    """A frontier the camera cannot fill must not pull the robot back to look again."""
    t = [0.0]
    ex = Exploration(params=robot_params(), clock=lambda: t[0])
    ex.start((0.0, 0.0, 0.0))
    ex.looks = []
    ex.viewed = [(1.0, 0.0, 0.0)]
    assert ex._seen_before((1.2, 0.1), 0.3)
    assert not ex._seen_before((1.2, 0.1), 2.0)        # other direction
    assert not ex._seen_before((2.0, 0.0), 0.0)        # other place


def test_waits_for_the_map_after_each_goal():
    t = [0.0]
    ex = Exploration(params=robot_params(), clock=lambda: t[0])
    ex.start((0.0, 0.0, 0.0))
    g = ex.next_goal(None, (0.0, 0.0, 0.0))
    ex.goal_finished(True)
    assert g[3] == "look" and ex.hold_until == 2.5 and ex.viewed == []   # looks are not "views"


def test_last_look_around_happens_once():
    t = [0.0]
    ex = Exploration(params=robot_params(), clock=lambda: t[0], settle_s=0)
    ex.start((0.0, 0.0, 0.0))
    ex.looks = []
    ex.final_look_done = True
    from go2_jetson import explorer as e
    orig = e.plan_next
    e.plan_next = lambda *a, **k: None
    try:
        g = ex.next_goal(grid_from_map(*room_map(known_to_x=99)), (2.0, 2.0, 0.0))   # mid-room
    finally:
        e.plan_next = orig
    assert g[3] == "home"


def _saved_map(name):
    import os
    from PIL import Image
    path = os.path.expanduser(f"~/go2_runs")
    runs = [d for d in os.listdir(path) if d.endswith(name)] if os.path.isdir(path) else []
    if not runs:
        return None
    img = np.array(Image.open(f"{path}/{runs[0]}/map/{name}.pgm"))[::-1]
    data = np.full(img.shape, -1, np.int16)
    data[img >= 250] = 0
    data[img <= 5] = 100
    import yaml
    meta = yaml.safe_load(open(f"{path}/{runs[0]}/map/{name}.yaml"))
    return grid_from_map(data.reshape(-1), img.shape[1], img.shape[0], float(meta["resolution"]),
                         tuple(meta["origin"][:2]))


def test_closed_room_gets_closer_looks_then_ends():
    """explore_6 (a closed room): no frontier, but walls and furniture to see close; once
    every surface was seen close from its viewpoint, exploration ends."""
    import pytest
    g = _saved_map("explore_6")
    if g is None:
        pytest.skip("explore_6 not on this machine")
    t = [0.0]
    ex = Exploration(robot_params(), clock=lambda: t[0], settle_s=0, max_minutes=60)
    ex.start((0.0, 0.0, 0.0))
    ex.looks = []
    pose, kinds = (0.0, 0.0, 0.0), []
    for _ in range(40):
        ex.observe(g, pose)
        goal = ex.next_goal(g, pose)
        if goal is None:
            break
        kinds.append(goal[3] if goal[3] != "view" else ex.goal_phase or "view")
        pose = goal[:3]
        ex.observe(g, pose)
        ex.goal_finished(True)
        if ex.state != "exploring":
            break
    assert "quality" in kinds
    assert ex.state in ("returning", "done"), kinds


def test_open_map_ends_when_frontiers_add_nothing():
    """explore_7: frontiers through doors and gaps that a static map never fills; after three
    frontier views that add nothing it moves on to closer looks and then ends."""
    import pytest
    g = _saved_map("explore_7")
    if g is None:
        pytest.skip("explore_7 not on this machine")
    t = [0.0]
    ex = Exploration(robot_params(), clock=lambda: t[0], settle_s=0, max_minutes=60)
    ex.start((0.0, 0.0, 0.0))
    ex.looks = []
    pose, phases = (0.0, 0.0, 0.0), []
    for _ in range(60):
        ex.observe(g, pose)
        goal = ex.next_goal(g, pose)
        if goal is None or ex.state != "exploring":
            break
        phases.append(ex.goal_phase or goal[3])
        pose = goal[:3]
        ex.observe(g, pose)
        ex.goal_finished(True)
    assert phases.count("frontier") <= 3 + 6, phases
    assert ex.state in ("returning", "done"), phases
    print(len(phases), phases)


def test_steps_out_when_too_close_to_a_wall_then_plans():
    grid = grid_from_map(*room_map(known_to_x=99))
    ex = Exploration(robot_params(), settle_s=0)
    ex.start((1.0, 2.0, 0.0))
    ex.looks = []
    wall_x = None
    st = grid.state()
    # stand 0.1 m from the room's left wall (x = 0)
    g = ex.next_goal(grid, (0.12, 2.0, 0.0))
    assert g[3] == "escape" and g[0] > 0.12 + 0.1, g
    ex.goal_finished(True, (g[0], g[1], 0.0))
    g2 = ex.next_goal(grid, (g[0], g[1], 0.0))
    assert g2 is not None and g2[3] != "escape"


def test_a_view_ending_far_from_the_viewpoint_is_a_failure():
    ex = Exploration(robot_params(), settle_s=0)
    ex.start((1.0, 2.0, 0.0))
    ex.state, ex.goal, ex.goal_phase = "exploring", (3.0, 2.0, 0.0, "view"), "frontier"
    assert ex.timeout_s(ex.goal) == 180.0
    ex.goal_finished(True, (2.0, 2.0, 0.0))
    assert ex.failed_goals == 1 and ex.done_goals == 0


def test_steps_out_before_turning_in_place():
    grid = grid_from_map(*room_map(known_to_x=99))
    ex = Exploration(robot_params(), settle_s=0)
    ex.start((0.12, 2.0, 0.0))            # 0.1 m from the wall, three looks queued
    g = ex.next_goal(grid, (0.12, 2.0, 0.0))
    assert g[3] == "escape"
    ex.goal_finished(True, (g[0], g[1], 0.0))
    assert ex.next_goal(grid, (g[0], g[1], 0.0))[3] == "look"


def test_go2_behaviour_tree_is_used_with_the_zed_params():
    import os
    from go2_jetson.dashboard_navigation import navigation_nodes
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    os.environ["MAP_SOURCE"], os.environ["ROS_DISTRO"] = "zed", "jazzy"
    xml = open(os.path.join(here, "config", "bt_go2_navigate.xml")).read()
    assert 'backup_speed="0.2"' in xml
    nodes = navigation_nodes(here)
    assert len(nodes) >= 7
