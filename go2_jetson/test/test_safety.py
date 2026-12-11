import unittest

from go2_jetson import safety


class SafetyTest(unittest.TestCase):
    def test_plain_and_json_names(self):
        self.assertEqual(safety.parse("stop"), "stop")
        self.assertEqual(safety.parse('{"action": "lie_down"}'), "lie_down")

    def test_bad_messages_refused(self):
        for text in ("", "{bad json", '{"x": 1}', "[1]", '{"action": 5}'):
            with self.assertRaises(safety.Refused):
                safety.check(safety.parse(text), True)

    def test_unknown_and_acrobatic_refused(self):
        for name in ("back_flip", "front_flip", "handstand", "dance1", "damp", "move"):
            with self.assertRaises(safety.Refused):
                safety.check(name, False)

    def test_enclosure_blocks_tilting_moves(self):
        for name in ("sit", "hello"):
            with self.assertRaises(safety.Refused):
                safety.check(name, True)
            self.assertIsNotNone(safety.check(name, False))

    def test_stand_up_then_balance(self):
        self.assertEqual(safety.check("stand_up", True), (1004, safety.BALANCE_STAND))
        self.assertEqual(safety.check("stop", True), (safety.STOP_MOVE, None))


if __name__ == "__main__":
    unittest.main()
