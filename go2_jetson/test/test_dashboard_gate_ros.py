"""Wire-level gate check. Run only in an isolated ROS domain, without a driver."""
import os
import time
import unittest

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import Twist
    from go2_interfaces.msg import Go2State, WebRtcReq
    from std_srvs.srv import SetBool
    from action_msgs.srv import CancelGoal
    from go2_jetson.dashboard_gate import DashboardGate
except ImportError:
    raise unittest.SkipTest('ROS environment required')


@unittest.skipUnless(os.environ.get('GO2_GATE_TEST_ISOLATED') == '1',
                     'Set GO2_GATE_TEST_ISOLATED=1 in an isolated ROS domain')
class GateWireTest(unittest.TestCase):
    def test_watchdog_blocks_further_motion_until_resume(self):
        rclpy.init()
        gate = DashboardGate()
        peer = rclpy.create_node('dashboard_gate_test_peer')
        executor = SingleThreadedExecutor()
        executor.add_node(gate)
        executor.add_node(peer)
        moves, requests = [], []
        peer.create_subscription(Twist, '/go2/control/cmd_vel', moves.append, 10)
        peer.create_subscription(WebRtcReq, '/go2/control/webrtc_req', requests.append, 10)
        telemetry = peer.create_publisher(Go2State, '/go2_states', 1)
        timer = peer.create_timer(0.05, lambda: telemetry.publish(Go2State()))
        drive = peer.create_publisher(Twist, '/go2/input/manual', 1)
        enable = peer.create_client(SetBool, '/go2/control/set_enabled')
        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)
        try:
            spin(1.5)
            self.assertTrue(gate.policy.live())
            future = enable.call_async(SetBool.Request(data=True))
            spin(0.2)
            self.assertTrue(future.result().success)
            msg = Twist()
            msg.linear.x = 3.0
            msg.linear.y = 3.0
            drive.publish(msg)
            spin(0.25)
            self.assertTrue(moves)
            self.assertLessEqual((moves[-1].linear.x ** 2 + moves[-1].linear.y ** 2) ** 0.5, 0.200001)
            spin(0.5)
            self.assertFalse(gate.policy.enabled)
            self.assertTrue(any(r.api_id == 1003 for r in requests))
            count = len(moves)
            drive.publish(msg)
            spin(0.25)
            self.assertEqual(len(moves), count)
            future = enable.call_async(SetBool.Request(data=True))
            spin(0.2)
            self.assertTrue(future.result().success)
            spin(0.15)
            self.assertEqual(len(moves), count)
            # Telemetry loss also latches, even while idle.
            peer.destroy_timer(timer)
            spin(1.2)
            self.assertFalse(gate.policy.enabled)
            # The full catalog reaches the driver-facing topic, with enclosure guards.
            timer = peer.create_timer(0.05, lambda: telemetry.publish(Go2State()))
            spin(0.15)
            future = enable.call_async(SetBool.Request(data=True))
            spin(0.15)
            self.assertTrue(future.result().success)
            gate.on_request(WebRtcReq(topic=gate.catalog.SPORT, api_id=1009, parameter=""))
            gate.on_request(WebRtcReq(topic=gate.catalog.SPORT, api_id=1007,
                                     parameter='{"x":0,"y":0.1,"z":0}'))
            gate.on_request(WebRtcReq(topic=gate.catalog.SPORT, api_id=2043, parameter=""))
            spin(0.1)
            self.assertTrue(any(r.api_id == 1009 for r in requests))
            self.assertTrue(any(r.api_id == 1007 for r in requests))
            self.assertFalse(any(r.api_id == 2043 for r in requests))
            # Custom obstacle-avoidance movement is bounded and expires too.
            gate.on_request(WebRtcReq(topic=gate.catalog.AVOID, api_id=1003,
                                     parameter='{"x":9,"y":9,"yaw":9,"mode":0}'))
            spin(0.2)
            import json
            custom = [json.loads(r.parameter) for r in requests
                      if r.topic == gate.catalog.AVOID and r.api_id == 1003
                      and json.loads(r.parameter).get("x", 0) > 0]
            self.assertTrue(custom)
            self.assertLessEqual((custom[-1]["x"] ** 2 + custom[-1]["y"] ** 2) ** 0.5, 0.200001)
            self.assertEqual(custom[-1]["yaw"], 0.5)
            spin(0.4)
            self.assertFalse(gate.policy.enabled)
            cancellations = []
            def on_cancel(request, response):
                cancellations.append(request)
                return response
            peer.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', on_cancel)
            spin(0.5)
            future = enable.call_async(SetBool.Request(data=False))
            spin(0.25)
            self.assertTrue(future.result().success)
            self.assertTrue(cancellations)
        finally:
            executor.shutdown()
            peer.destroy_node()
            gate.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
