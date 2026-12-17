import json
import math

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("scipy")

from go2_jetson.task_goals import parse_goal, stand_pose, straight_pose  # noqa: E402


def room(w=60, h=60, res=0.1):
    """6 x 6 m free room with a 1-cell wall all round, origin at (0, 0)."""
    free = np.ones((h, w), bool)
    free[0, :] = free[-1, :] = free[:, 0] = free[:, -1] = False
    return free, res, (0.0, 0.0)


def test_parse_goal_checks_numbers():
    g = parse_goal(json.dumps({"id": 3, "x": 1, "y": "2.5", "stop_distance": 9}))
    assert (g["x"], g["y"], g["stop_distance"]) == (1.0, 2.5, 3.0)
    assert parse_goal(json.dumps({"x": "nan", "y": 0})) is None
    assert parse_goal(json.dumps({"x": 1e6, "y": 0})) is None
    assert parse_goal(json.dumps({"y": 0})) is None
    assert parse_goal("not json") is None
    assert parse_goal("[1, 2]") is None


def test_stand_pose_faces_target_at_stop_distance_nearest_robot():
    free, res, origin = room()
    target, robot = (3.0, 3.0), (1.0, 3.0)
    x, y, yaw = stand_pose(free, res, origin, target, robot, 1.0)
    assert math.hypot(x - 3.0, y - 3.0) == pytest.approx(1.0, abs=0.01)
    assert x < 3.0 and abs(y - 3.0) < 0.2                      # the side the robot is on
    assert yaw == pytest.approx(math.atan2(3.0 - y, 3.0 - x))


def test_stand_pose_keeps_clear_of_walls():
    free, res, origin = room()
    free[:, 20:] = False                                       # only x < 2 m is free
    x, y, _ = stand_pose(free, res, origin, (2.5, 3.0), (0.5, 3.0), 1.0)
    assert x <= 2.0 - 0.3 + 1e-6                               # room to turn from the blocked half


def test_stand_pose_none_when_nothing_free():
    free = np.zeros((40, 40), bool)
    assert stand_pose(free, 0.1, (0.0, 0.0), (2.0, 2.0), None, 1.0) is None


def test_straight_pose_stops_short():
    x, y, yaw = straight_pose((4.0, 0.0), (0.0, 0.0), 1.0)
    assert (x, y) == pytest.approx((3.0, 0.0)) and yaw == pytest.approx(0.0)
    assert straight_pose((0.5, 0.0), (0.0, 0.0), 1.0)[:2] == (0.0, 0.0)
