#!/usr/bin/env python3
"""Week 6 Gate Verifier: prove ghost predicted points vanish from local_costmap in < 1.0 s.

Publishes a synthetic predicted point in front of the robot into /predicted_obstacles/points,
waits for it to appear in /local_costmap/costmap, then STOPS publishing and measures
the exact elapsed time until that cell returns to free space (< 10).
"""

import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from tb3_predictive_nav.obstacle_predictor import make_pointcloud2


class GhostExpiryTester(Node):
    def __init__(self) -> None:
        super().__init__('test_ghost_expiry')
        self.cloud_pub = self.create_publisher(PointCloud2, '/predicted_obstacles/points', 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._costmap_cb, 10)

        self.robot_xy = None
        self.costmap = None

    def _odom_cb(self, msg: Odometry) -> None:
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _costmap_cb(self, msg: OccupancyGrid) -> None:
        self.costmap = msg

    def cell_cost_at(self, wx: float, wy: float) -> int:
        cm = self.costmap
        if cm is None:
            return -1
        col = int(math.floor((wx - cm.info.origin.position.x) / cm.info.resolution))
        row = int(math.floor((wy - cm.info.origin.position.y) / cm.info.resolution))
        if col < 0 or col >= cm.info.width or row < 0 or row >= cm.info.height:
            return -1
        return int(cm.data[row * cm.info.width + col])


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GhostExpiryTester()

    try:
        # Wait for /odom and /local_costmap/costmap
        deadline = time.monotonic() + 15.0
        while rclpy.ok() and (node.robot_xy is None or node.costmap is None) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        if node.robot_xy is None or node.costmap is None:
            print('FAIL: /odom or /local_costmap/costmap not available.')
            return

        # Pick a free test cell ~0.55 m from the robot (outside robot_clear_radius=0.15 m)
        rx, ry = node.robot_xy
        test_pt = None
        for angle_deg in range(0, 360, 15):
            a = math.radians(angle_deg)
            tx = rx + 0.55 * math.cos(a)
            ty = ry + 0.55 * math.sin(a)
            if node.cell_cost_at(tx, ty) == 0:
                test_pt = (tx, ty)
                break

        if test_pt is None:
            print('FAIL: Could not find a free test cell 0.55 m from the robot.')
            return

        tx, ty = test_pt
        node.get_logger().info(f'Injecting synthetic predicted point at odom ({tx:.2f}, {ty:.2f})...')

        # 1. Publish synthetic predicted point until it appears in local_costmap
        appeared = False
        t_start = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t_start) < 3.0:
            stamp = node.get_clock().now().to_msg()
            node.cloud_pub.publish(make_pointcloud2('odom', stamp, [(tx, ty, 0.08, 240.0)]))
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.cell_cost_at(tx, ty) >= 50:
                appeared = True
                break

        if not appeared:
            print('FAIL: Predicted point never appeared in /local_costmap/costmap. Check PredictedObstaclesLayer!')
            return

        peak_cost = node.cell_cost_at(tx, ty)
        node.get_logger().info(f'Marked cleanly (cost={peak_cost}). Stopping publisher to test automatic expiry...')

        # 2. Stop publishing completely (do NOT even publish an empty cloud — test raw layer expiry!)
        t_stop = time.monotonic()
        vanish_sec = None
        while rclpy.ok() and (time.monotonic() - t_stop) < 3.0:
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.cell_cost_at(tx, ty) == 0:
                vanish_sec = time.monotonic() - t_stop
                break

        print('\n' + '=' * 60)
        if vanish_sec is not None:
            print(f'Injected peak cost: {peak_cost} -> vanished to 0 in {vanish_sec:.3f} s')
            print(f'Week 6 Ghost-Expiry Gate (< 1.0 s): {"PASSED" if vanish_sec < 1.0 else "FAILED"}')
        else:
            print(f'FAIL: Cell still has cost={node.cell_cost_at(tx, ty)} after 3.0 s!')
        print('=' * 60)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
