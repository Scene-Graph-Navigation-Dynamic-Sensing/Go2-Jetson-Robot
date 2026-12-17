#!/usr/bin/env python3
"""Configure optional Nav2 with synthetic map/TF/scan; never sends a goal.

Run with the ROS and hardware overlays sourced, ROS_DOMAIN_ID=43,
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, GO2_GATE_TEST_ISOLATED=1.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time


def main():
    if (os.environ.get('GO2_GATE_TEST_ISOLATED') != '1'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.environ.get('ROS_DOMAIN_ID') in (None, '', '0', '42', '100')):
        raise SystemExit('Use an isolated local ROS domain and GO2_GATE_TEST_ISOLATED=1')
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import LaserScan
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

    rclpy.init()
    node = rclpy.create_node('dashboard_nav_configuration_check')
    maps = node.create_publisher(OccupancyGrid, '/map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    scans = node.create_publisher(LaserScan, '/scan', 10)
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child in [('map', 'odom'), ('odom', 'base_link')]:
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = parent, child
        transform.transform.rotation.w = 1.0
        transforms.append(transform)
    broadcaster.sendTransform(transforms)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution = 0.1
    grid.info.width = grid.info.height = 100
    grid.info.origin.position.x = grid.info.origin.position.y = -5.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * 10000
    def publish():
        grid.header.stamp = node.get_clock().now().to_msg()
        maps.publish(grid)
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = 'base_link', grid.header.stamp
        scan.angle_min, scan.angle_max = -math.pi, math.pi
        scan.angle_increment = math.tau / 360
        scan.range_min, scan.range_max = 0.1, 8.0
        scan.ranges = [4.0] * 361
        scans.publish(scan)
    node.create_timer(0.1, publish)
    names = ['controller_server', 'planner_server', 'smoother_server',
             'behavior_server', 'bt_navigator', 'velocity_smoother']
    clients = {name: node.create_client(GetState, f'/{name}/get_state') for name in names}
    log = tempfile.NamedTemporaryFile(prefix='go2-nav-config-', suffix='.log', delete=False)
    process = subprocess.Popen(['ros2', 'launch', 'go2_jetson', 'dashboard_navigation.launch.py'],
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    states, pending = {}, {}
    try:
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline and process.poll() is None:
            for name, client in clients.items():
                future = pending.get(name)
                if future is not None and future.done():
                    states[name] = future.result().current_state.id
                    pending.pop(name)
                if name not in pending and client.service_is_ready():
                    pending[name] = client.call_async(GetState.Request())
            if all(states.get(name) == 3 for name in names):
                print('OK: all six Nav2 servers ACTIVE with synthetic map, TF and scan; no goals sent')
                return
            rclpy.spin_once(node, timeout_sec=0.05)
        raise RuntimeError(f'Nav2 states: {states}; inspect {log.name}')
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
        log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
