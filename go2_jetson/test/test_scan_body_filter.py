import math

import numpy as np

from go2_jetson.scan_body_filter import drop_body


def test_hits_on_the_body_are_dropped_the_room_stays():
    # one beam behind the robot at 0.35 m (its rear), one ahead at 1.5 m (a wall)
    angles = np.array([math.pi, 0.0])
    ranges = [0.35, 1.5]
    a0, inc = -math.pi, math.pi
    out = drop_body(ranges, a0, inc)
    assert math.isinf(out[0]) and out[1] == 1.5


def test_existing_inf_and_nan_stay():
    out = drop_body([math.inf, float("nan"), 0.3], 0.0, 0.1)
    assert math.isinf(out[0]) and math.isnan(out[1]) and math.isinf(out[2])
