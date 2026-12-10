#!/usr/bin/env python3
"""Start gate for real-robot launches: block until the Burger's data is actually flowing.

Exits 0 once, for `stable_sec` seconds in a row:
  * /scan messages arrive (LiDAR driver up and USB connected),
  * TF odom -> base_footprint is available (turtlebot3_node / odometry up),
  * TF base_footprint -> base_scan is available (robot_state_publisher up).

Starting Cartographer/Nav2 before this (e.g. while the Pi bringup is still restarting after a
LiDAR re-plug or a reboot) left Cartographer without a map frame and Nav2 aborted bringup.
"""

import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class WaitForRobot(Node):
    def __init__(self) -> None:
        super().__init__('wait_for_robot')
        self.stable_sec = float(self.declare_parameter('stable_sec', 3.0).value)
        self.timeout_sec = float(self.declare_parameter('timeout_sec', 0.0).value)  # 0 = forever
        self.last_scan = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

    def _scan_cb(self, _msg) -> None:
        self.last_scan = time.monotonic()

    def status(self):
        scan_ok = (time.monotonic() - self.last_scan) < 1.0
        odom_ok = self.tf_buffer.can_transform('odom', 'base_footprint', Time(),
                                               timeout=Duration(seconds=0.0))
        laser_ok = self.tf_buffer.can_transform('base_footprint', 'base_scan', Time(),
                                                timeout=Duration(seconds=0.0))
        return scan_ok, odom_ok, laser_ok


def main() -> int:
    rclpy.init()
    node = WaitForRobot()
    start = time.monotonic()
    ok_since = None
    last_print = 0.0
    code = 1
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            scan_ok, odom_ok, laser_ok = node.status()
            now = time.monotonic()
            if scan_ok and odom_ok and laser_ok:
                ok_since = ok_since or now
                if now - ok_since >= node.stable_sec:
                    node.get_logger().info('Robot data OK (/scan, odom TF, laser TF) -> starting stack')
                    code = 0
                    break
            else:
                ok_since = None
            if now - last_print > 3.0:
                last_print = now
                missing = [n for n, ok in (('/scan', scan_ok), ('odom->base_footprint TF', odom_ok),
                                           ('base_footprint->base_scan TF', laser_ok)) if not ok]
                if missing:
                    node.get_logger().warn('Waiting for robot: missing ' + ', '.join(missing)
                                           + '  (Pi bringup running? LiDAR plugged in?)')
            if node.timeout_sec > 0 and now - start > node.timeout_sec:
                node.get_logger().error('Robot data never became available - giving up')
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
