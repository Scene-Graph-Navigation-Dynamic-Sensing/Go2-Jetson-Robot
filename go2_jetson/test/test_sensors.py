import os
import tempfile
import unittest
from unittest.mock import patch

from go2_jetson.sensors import bag_command, mount_values, record_topics, run_folder


class RunFolderTests(unittest.TestCase):
    def test_folder_is_dated_and_named(self):
        self.assertEqual(run_folder("lab1", runs_dir="/runs", stamp="20261217_160000"),
                         "/runs/20261217_160000_lab1")

    def test_runs_dir_comes_from_the_environment(self):
        with patch.dict(os.environ, {"RUNS_DIR": "/data/runs"}):
            self.assertTrue(run_folder("a-b_1").startswith("/data/runs/"))

    def test_unsafe_names_are_refused(self):
        for bad in ("", "../x", "a b", "a/b", "x" * 41, "$(id)"):
            with self.assertRaises(ValueError, msg=bad):
                run_folder(bad, runs_dir="/runs")


class MountTests(unittest.TestCase):
    def test_six_numbers(self):
        self.assertEqual(mount_values("0.25 0 0.12 0 0.1 0"), ["0.25", "0", "0.12", "0", "0.1", "0"])

    def test_wrong_count_or_text_is_refused(self):
        for bad in ("0 0 0", "0 0 0 0 0 0 0", "0 0 0 0 0 up"):
            with self.assertRaises(ValueError, msg=bad):
                mount_values(bad)


class RecordTopicTests(unittest.TestCase):
    def test_comments_and_blank_lines_are_skipped(self):
        with tempfile.TemporaryDirectory() as share:
            os.makedirs(os.path.join(share, "config"))
            with open(os.path.join(share, "config", "record_topics.txt"), "w") as f:
                f.write("# header\n/tf\n\n  # indented comment\n/odom\n")
            self.assertEqual(record_topics(share), ["/tf", "/odom"])

    def test_bag_is_mcap_with_the_topics(self):
        cmd = bag_command("/runs/x", ["/tf", "/odom"])
        self.assertEqual(cmd[:6], ["ros2", "bag", "record", "-o", "/runs/x", "-s"])
        self.assertEqual(cmd[6], "mcap")
        self.assertEqual(cmd[-2:], ["/tf", "/odom"])

    def test_shipped_topics_include_the_camera(self):
        share = os.path.join(os.path.dirname(__file__), "..")
        topics = record_topics(share)
        for t in ("/tf", "/tf_static", "/zed/zed_node/rgb/color/rect/image/compressed",
                  "/zed/zed_node/rgb/color/rect/camera_info", "/zed/zed_node/depth/depth_registered"):
            self.assertIn(t, topics)


if __name__ == "__main__":
    unittest.main()
