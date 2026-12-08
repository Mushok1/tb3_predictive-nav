#!/usr/bin/env python3
"""Quick pre-flight check from laptop to live TurtleBot3 Burger over Wi-Fi.

Verifies:
  1. /scan is live (prints rate, frame_id, valid range count, min range)
  2. /odom is live
  3. Pi vs Laptop clock skew (< 0.15 s required for clean TF2/Nav2!)
  4. /battery_state voltage (warns if < 11.1 V)
"""

import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan


class LiveRobotCheck(Node):
    def __init__(self) -> None:
        super().__init__('live_robot_check')
        self.scans = []
        self.odom_count = 0
        self.battery_v = None
        self.clock_offsets = []

        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(BatteryState, '/battery_state', self._bat_cb, 10)

    def _scan_cb(self, msg: LaserScan) -> None:
        now = time.time()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0:
            self.clock_offsets.append(now - stamp)
        self.scans.append(msg)

    def _odom_cb(self, _msg: Odometry) -> None:
        self.odom_count += 1

    def _bat_cb(self, msg: BatteryState) -> None:
        self.battery_v = msg.voltage


def main() -> None:
    rclpy.init()
    node = LiveRobotCheck()
    t0 = time.monotonic()
    print('Listening for live TurtleBot3 Burger topics for 3.0 s (ROS_DOMAIN_ID=30)...')
    try:
        while rclpy.ok() and (time.monotonic() - t0) < 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        elapsed = max(time.monotonic() - t0, 1e-3)
        scans = list(node.scans)
        odom_n = node.odom_count
        bat_v = node.battery_v
        offsets = list(node.clock_offsets)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print('\n=== Live Real-Robot Pre-Flight Check ===')
    if scans:
        last = scans[-1]
        valid = [r for r in last.ranges if math.isfinite(r) and last.range_min <= r <= last.range_max]
        min_r = min(valid) if valid else -1.0
        print(f'[OK]   /scan: {len(scans)/elapsed:.1f} Hz | frame={last.header.frame_id} | '
              f'valid_pts={len(valid)}/{len(last.ranges)} | min_range={min_r:.3f} m')
    else:
        print('[FAIL] /scan: NO messages! Check Pi bringup, Wi-Fi, and ROS_DOMAIN_ID=30.')

    if odom_n > 0:
        print(f'[OK]   /odom: {odom_n/elapsed:.1f} Hz')
    else:
        print('[FAIL] /odom: NO messages!')

    if offsets:
        skew = sum(offsets) / len(offsets)
        status = '[OK]  ' if abs(skew) < 0.15 else '[WARN]'
        print(f'{status} Clock skew (laptop - Pi): {skew:+.3f} s  (target: |skew| < 0.15 s)')
        if abs(skew) >= 0.15:
            print('       -> Fix: run `sudo timedatectl set-ntp true` on both Pi and laptop!')

    if bat_v is not None:
        status = '[OK]  ' if bat_v >= 11.1 else '[WARN]'
        print(f'{status} Battery: {bat_v:.2f} V  (charge if < 11.1 V)')
    else:
        print('[INFO] /battery_state: not received (check OpenCR power switch)')


if __name__ == '__main__':
    main()
