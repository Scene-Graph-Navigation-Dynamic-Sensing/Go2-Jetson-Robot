import os
import tempfile
import unittest

import yaml

from go2_jetson.slam import localization_params

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config", "slam_localization.yaml")


class LocalizationParamsTests(unittest.TestCase):
    def test_map_file_is_set_and_the_rest_kept(self):
        out = localization_params(CONFIG, "/maps/lab1")
        try:
            with open(out) as f:
                params = yaml.safe_load(f)["slam_toolbox"]["ros__parameters"]
        finally:
            os.unlink(out)
        self.assertEqual(params["map_file_name"], "/maps/lab1")
        self.assertEqual(params["mode"], "localization")
        self.assertEqual(params["base_frame"], "base_link")

    def test_shipped_config_is_localization_mode(self):
        with open(CONFIG) as f:
            self.assertEqual(yaml.safe_load(f)["slam_toolbox"]["ros__parameters"]["mode"], "localization")


class DriverScriptTests(unittest.TestCase):
    """Argument checks of scripts/dashboard_driver.sh, stopped before anything launches."""

    def run_script(self, *args, source="zed", files=("lab1.area", "lab1.yaml", "lab2.posegraph")):
        import subprocess
        script = os.path.join(os.path.dirname(__file__), "..", "..", "scripts", "dashboard_driver.sh")
        # A fake env.sh would be needed to run past `source`; check the parser by extracting it.
        text = open(script).read()
        parser = text[text.index("slam=false nav=false"):text.index("export GO2_DASHBOARD_COMMANDS")]
        with tempfile.TemporaryDirectory() as maps:
            for name in files:
                open(os.path.join(maps, name), "w").close()
            code = f'set -eo pipefail\nMAPS_DIR={maps}\nMAP_SOURCE={source}\nusage=usage\n' \
                   f'set -- {" ".join(args)}\n{parser}\n' \
                   'echo "$slam $nav $zed [$record] [$map]"'
            return subprocess.run(["bash", "-c", code], capture_output=True, text=True)

    def test_named_arguments(self):
        r = self.run_script("1.2.3.4", "slam=false", "nav2=true", "zed=true", "record=run1", "map=lab1")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), "false true true [run1] [lab1]")

    def test_legacy_positional_arguments(self):
        r = self.run_script("1.2.3.4", "true", "false", "true", "run1")
        self.assertEqual(r.stdout.strip(), "true false true [run1] []")

    def test_refusals(self):
        for args in (("1.2.3.4", "slam=true", "map=lab1"), ("1.2.3.4", "map=missing"),
                     ("1.2.3.4", "map=lab2"), ("1.2.3.4", "record=../x"), ("1.2.3.4", "zed=yes"),
                     ("1.2.3.4", "speed=9")):
            self.assertNotEqual(self.run_script(*args).returncode, 0, args)
        self.assertNotEqual(self.run_script("1.2.3.4", "map=lab1", files=("lab1.area",)).returncode, 0)
        self.assertNotEqual(self.run_script("1.2.3.4", "map=lab1", source="lidar").returncode, 0)
        self.assertNotEqual(self.run_script("1.2.3.4", source="sonar").returncode, 0)

    def test_zed_maps_start_the_zed(self):
        self.assertEqual(self.run_script("1.2.3.4", "slam=true").stdout.strip(), "true false true [] []")
        self.assertEqual(self.run_script("1.2.3.4", "map=lab1").stdout.strip(), "false false true [] [lab1]")
        self.assertEqual(self.run_script("1.2.3.4").stdout.strip(), "false false false [] []")

    def test_lidar_maps_use_the_posegraph(self):
        r = self.run_script("1.2.3.4", "map=lab2", source="lidar")
        self.assertEqual(r.stdout.strip(), "false false false [] [lab2]", r.stderr)


if __name__ == "__main__":
    unittest.main()
