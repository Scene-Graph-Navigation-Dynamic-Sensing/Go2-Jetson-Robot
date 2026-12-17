import json
import unittest

from go2_jetson.task_stub import parse_command, parse_go_to


class TaskStubParsingTests(unittest.TestCase):
    def test_json_and_plain_commands(self):
        self.assertEqual(parse_command(json.dumps({"id": 3, "text": "  go to  1 2 "})), (3, "go to 1 2"))
        self.assertEqual(parse_command("find the vase"), (None, "find the vase"))
        self.assertEqual(parse_command("[1, 2]"), (None, "[1, 2]"))

    def test_go_to(self):
        self.assertEqual(parse_go_to("Go to 1.5, -2"), (1.5, -2.0))
        self.assertEqual(parse_go_to("please go to -0.5 3.25 now"), (-0.5, 3.25))
        for text in ("find the vase", "go to the table", "go to 1", "go to 1e9 2", "go to 9999 1"):
            self.assertIsNone(parse_go_to(text), text)


if __name__ == "__main__":
    unittest.main()
