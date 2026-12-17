import math
import unittest

from go2_jetson.control_policy import ControlPolicy, SPORT, VUI


class ControlPolicyTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.gate = ControlPolicy(clock=lambda: self.now)

    def ready(self):
        self.gate.observe()
        self.gate.resume()

    def test_requires_telemetry_and_explicit_resume(self):
        with self.assertRaises(ValueError):
            self.gate.resume()
        self.gate.observe()
        with self.assertRaises(ValueError):
            self.gate.drive(0.1, 0, 0)
        self.ready()
        self.assertEqual(self.gate.drive(0.1, 0, 0), (0.1, 0, 0))
        self.now += 0.41
        self.gate.observe()
        self.assertEqual(self.gate.tick(), (0, 0, 0))      # commands expired: halted
        self.assertTrue(self.gate.enabled)                 # but no Resume needed
        self.assertEqual(self.gate.drive(0.1, 0, 0), (0.1, 0, 0))
        self.gate.stop()
        with self.assertRaises(ValueError):                # the Stop button still latches
            self.gate.drive(0.1, 0, 0)
        self.gate.resume()
        self.assertEqual(self.gate.tick(), (0, 0, 0))

    def test_planar_speed_and_turn_caps(self):
        self.ready()
        x, y, yaw = self.gate.drive(4, 4, 8)
        self.assertAlmostEqual(math.hypot(x, y), 0.2)
        self.assertEqual(yaw, 0.5)
        self.assertEqual(self.gate.drive(0, 0, 0), (0, 0, 0))

    def test_invalid_commands_latch_stop(self):
        for value in (float('nan'), float('inf'), '0.1', True):
            with self.subTest(value=value):
                self.ready()
                with self.assertRaises(ValueError):
                    self.gate.drive(value, 0, 0)
                self.assertFalse(self.gate.enabled)

    def test_telemetry_gap_halts_without_latching(self):
        self.ready()
        self.gate.drive(0.1, 0, 0)
        self.now += 1.1
        self.assertEqual(self.gate.tick(), (0, 0, 0))
        with self.assertRaises(ValueError):                # no motion while the robot is silent
            self.gate.drive(0.1, 0, 0)
        self.assertTrue(self.gate.enabled)
        self.gate.observe()
        self.assertEqual(self.gate.drive(0.1, 0, 0), (0.1, 0, 0))

    def test_requests_delegate_to_shared_catalog_and_fail_closed(self):
        from unittest.mock import Mock
        self.assertTrue(self.gate.request_allowed(SPORT, 1003, ''))
        self.ready()
        self.assertFalse(self.gate.request_allowed(SPORT, 1004, ''))
        rule = Mock(return_value=True)
        self.gate.request_policy = rule
        self.assertTrue(self.gate.request_allowed(SPORT, 1004, ''))
        rule.assert_called_with(SPORT, 1004, None, enabled=True, unlocked=False)
        self.assertFalse(self.gate.request_allowed(SPORT, 1004, '{bad json'))
        self.gate.drive(0.1, 0, 0)
        self.assertFalse(self.gate.request_allowed(SPORT, 1005, ''))
        self.assertTrue(self.gate.request_allowed(VUI, 1005, '{"brightness":2}'))

    def test_manual_input_takes_priority_over_navigation(self):
        self.ready()
        self.gate.drive(0.1, 0, 0, source='navigation')
        self.gate.drive(0, 0.1, 0, source='manual')
        self.gate.drive(0.2, 0, 0, source='navigation')
        self.assertEqual(self.gate.velocity, (0, 0.1, 0))
        self.gate.drive(0, 0, 0)
        self.gate.drive(0.2, 0, 0, source='navigation')
        self.assertEqual(self.gate.velocity, (0, 0, 0))

    def test_stop_revokes_unlock(self):
        self.ready()
        self.gate.unlocked_until = self.now + 60
        self.gate.stop()
        self.assertEqual(self.gate.unlocked_until, 0)


if __name__ == '__main__':
    unittest.main()
