import math
import os
import types
import unittest

import numpy as np
import yaml

from go2_jetson.depth_grid import Grid, classify, depth_points, ray_samples, read_map_yaml
from go2_jetson.zed_localization import (MEM_INITIALIZING, MEM_KNOWN_MAP, MEM_LOST, correction, planar,
                                         transform_matrix, usable)
from go2_jetson.zed_mapping import initial_camera_pose, map_source, tracking_params

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config", "zed_override.yaml")


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


class CorrectionTests(unittest.TestCase):
    def test_map_odom_maps_odom_pose_onto_map_pose(self):
        map_base, odom_base = (2.0, 1.0, 0.3, 0.5), (0.4, -0.2, 0.35, -0.3)
        x, y, z, yaw = correction(map_base, odom_base)
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy, oz, oyaw = odom_base
        self.assertAlmostEqual(x + c * ox - s * oy, 2.0)
        self.assertAlmostEqual(y + s * ox + c * oy, 1.0)
        self.assertAlmostEqual(z + oz, 0.3)
        self.assertAlmostEqual(yaw + oyaw, 0.5)

    def test_camera_pose_to_base_through_the_mount(self):
        base_cam = transform_matrix((0.25, 0.0, 0.12), yaw_quat(0.0))
        map_cam = transform_matrix((1.25, 2.0, 0.42), yaw_quat(math.pi / 2))
        x, y, z, yaw = planar(map_cam @ np.linalg.inv(base_cam))
        # the camera sits 0.25 m ahead of base_link, and the robot faces +y
        self.assertAlmostEqual(x, 1.25)
        self.assertAlmostEqual(y, 1.75)
        self.assertAlmostEqual(z, 0.30)
        self.assertAlmostEqual(yaw, math.pi / 2)


def status(odom=0, mem=6):
    return types.SimpleNamespace(odometry_status=odom, spatial_memory_status=mem)


class UsableTests(unittest.TestCase):
    def test_mapping_publishes_while_tracking(self):
        self.assertTrue(usable(status(), False, False)[0])
        self.assertFalse(usable(status(odom=2), False, False)[0])
        self.assertFalse(usable(status(mem=MEM_LOST), False, False)[0])

    def test_saved_map_waits_for_relocalization_then_keeps_it(self):
        ok, reloc, _ = usable(status(mem=MEM_INITIALIZING), True, False)
        self.assertFalse(ok)
        ok, reloc, _ = usable(status(mem=MEM_KNOWN_MAP), True, reloc)
        self.assertTrue(ok and reloc)
        self.assertTrue(usable(status(mem=6), True, reloc)[0])     # map update outside the old area


class GridTests(unittest.TestCase):
    def test_free_ray_and_hit(self):
        g = Grid(0.1)
        hit = np.array([[1.05, 0.05]])
        free = ray_samples(np.array([0.05, 0.05]), hit, 0.1, True)
        for _ in range(3):
            g.update(free, hit)
        occ = g.occupancy(0)
        r = int((0.05 - g.origin[1]) / 0.1)
        c0, c_hit = int((0.05 - g.origin[0]) / 0.1), int((1.05 - g.origin[0]) / 0.1)
        self.assertTrue((occ[r, c0:c_hit] == 0).all())
        self.assertEqual(occ[r, c_hit], 100)
        self.assertEqual(occ[r + 5, c0], -1)

    def test_grid_grows_and_keeps_cells(self):
        g = Grid(0.1)
        g.update(np.zeros((0, 2)), np.array([[0.05, 0.05]] * 1))
        g.update(np.zeros((0, 2)), np.array([[0.05, 0.05]]))
        g.update(np.zeros((0, 2)), np.array([[-9.0, 7.0]]))
        occ, (x0, y0) = g.occupancy(0), g.origin
        self.assertEqual(occ[int((0.05 - y0) / 0.1), int((0.05 - x0) / 0.1)], 100)

    def test_lone_specks_are_unknown_walls_stay(self):
        g = Grid(0.1)
        speck = np.array([[0.05, 0.05]])
        wall = np.array([[2.05, y + 0.05] for y in np.arange(0, 0.5, 0.1)])
        for _ in range(3):
            g.update(np.zeros((0, 2)), np.vstack([speck, wall]))
        occ = g.occupancy()
        cell = lambda x, y: occ[int((y - g.origin[1]) / 0.1), int((x - g.origin[0]) / 0.1)]  # noqa: E731
        self.assertEqual(cell(0.05, 0.05), -1)
        self.assertTrue(all(cell(2.05, y) == 100 for y in (0.05, 0.25, 0.45)))
        self.assertEqual(g.occupancy(0)[int((0.05 - g.origin[1]) / 0.1), int((0.05 - g.origin[0]) / 0.1)], 100)

    def test_grid_covers_the_robot_and_its_disc_is_free(self):
        from go2_jetson.depth_grid import robot_disc
        g = Grid(0.05)
        cam = np.array([-0.002, -0.02])
        hits = np.array([[2.0, y] for y in np.arange(-0.5, 0.5, 0.05)])
        g.update(robot_disc(cam, 0.35, 0.05), hits, keep_xy=[cam - 1.5, cam + 1.5])
        x0, y0 = g.origin
        self.assertTrue(x0 <= cam[0] - 1.5 and y0 <= cam[1] - 1.5)
        occ = g.occupancy(0)
        r, c = int((cam[1] - y0) / 0.05), int((cam[0] - x0) / 0.05)
        self.assertEqual(occ[r, c], -1)              # one update: not yet sure
        for _ in range(2):
            g.update(robot_disc(cam, 0.35, 0.05), hits, keep_xy=[cam - 1.5, cam + 1.5])
        self.assertEqual(g.occupancy(0)[r, c], 0)

    def test_depth_points_and_height_bands(self):
        depth = np.full((4, 4), 2.0, np.float32)
        depth[0, 0] = np.nan
        pts = depth_points(depth, (2.0, 2.0, 2.0, 2.0), 1, 4.0)
        self.assertEqual(len(pts), 15)
        self.assertTrue(np.allclose(pts[:, 2], 2.0))
        floor, obstacle = classify(np.array([[1, 0, 0.02], [1, 0, 0.5], [1, 0, 1.8]]), 0.08, 0.12, 1.0)
        self.assertEqual((len(floor), len(obstacle)), (1, 1))

    def test_saved_map_round_trip(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            img = np.full((2, 3), 254, np.uint8)
            img[0, 0] = 0                                   # top-left occupied = highest row
            with open(os.path.join(d, "m.pgm"), "wb") as f:
                f.write(b"P5\n3 2\n255\n" + img.tobytes())
            with open(os.path.join(d, "m.yaml"), "w") as f:
                yaml.safe_dump({"image": "m.pgm", "resolution": 0.05, "origin": [-1.0, 2.0, 0.0],
                                "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}, f)
            free, occupied, res, origin = read_map_yaml(os.path.join(d, "m.yaml"))
        self.assertEqual((res, list(origin)), (0.05, [-1.0, 2.0]))
        self.assertTrue(occupied[1, 0] and not occupied[0, 0])
        self.assertEqual(int(free.sum()), 5)
        g = Grid(0.1)
        g.load(free, occupied, res, origin)
        self.assertEqual(g.occupancy(0)[1, 0], 100)


class TrackingParamsTests(unittest.TestCase):
    def test_initial_pose_puts_the_floor_at_zero(self):
        self.assertEqual(initial_camera_pose(["0.25", "0", "0.12", "0", "0.1", "0"], 0.3),
                         [0.25, 0.0, 0.42, 0.0, 0.1, 0.0])

    def test_params_keep_the_camera_settings(self):
        out = tracking_params(CONFIG, "/maps/lab1.area", ["0.25", "0", "0.12", "0", "0", "0"], 0.3)
        try:
            with open(out) as f:
                ros = yaml.safe_load(f)["/**"]["ros__parameters"]
        finally:
            os.unlink(out)
        self.assertEqual(ros["depth"]["depth_mode"], "NEURAL")
        pt = ros["pos_tracking"]
        self.assertEqual((pt["pos_tracking_mode"], pt["area_file_path"]), ("GEN_3", "/maps/lab1.area"))
        self.assertTrue(pt["area_memory"] and pt["motion_prior"]["enabled"])

    def test_map_source(self):
        old = os.environ.get("MAP_SOURCE")
        try:
            os.environ.pop("MAP_SOURCE", None)
            self.assertEqual(map_source(), "zed")
            os.environ["MAP_SOURCE"] = "lidar"
            self.assertEqual(map_source(), "lidar")
            os.environ["MAP_SOURCE"] = "sonar"
            with self.assertRaises(RuntimeError):
                map_source()
        finally:
            os.environ.pop("MAP_SOURCE", None)
            if old is not None:
                os.environ["MAP_SOURCE"] = old


if __name__ == "__main__":
    unittest.main()
