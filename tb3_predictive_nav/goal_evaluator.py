#!/usr/bin/env python3
"""Sequential Nav2 goal evaluator for Weeks 2-7 (with sim auto-reset & collision abort).

Sends NavigateToPose goals from a YAML list, tracks elapsed time, odom path length,
and minimum LiDAR clearance, immediately stops on any collision (min_clearance < collision_dist),
resets the simulated robot upright after a collision/failure so trials stay independent,
and writes a per-trial CSV summary.
"""

import argparse
import csv
import math
import os
import time
from datetime import datetime
from pathlib import Path

import yaml
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tb3_predictive_nav.paths import pkg_src_dir


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


def yaw_to_quaternion(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class GoalEvaluator(Node):
    def __init__(self, collision_dist: float, stop_on_collision: bool = True):
        super().__init__('goal_evaluator')
        self.collision_dist = collision_dist
        self.stop_on_collision = stop_on_collision
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self._clear_local_cli = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'
        )
        self._set_state_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        self._tracking = False
        self._prev_xy = None
        self._path_length = 0.0
        self._min_clearance = float('inf')
        self._latest_scan_min = float('inf')
        self._collision = False
        self._amcl_xy = None

        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped) -> None:
        self._amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _odom_cb(self, msg: Odometry) -> None:
        if not self._tracking:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self._prev_xy is not None:
            dx = x - self._prev_xy[0]
            dy = y - self._prev_xy[1]
            step = math.hypot(dx, dy)
            if step < 0.5:  # ignore odom reset jumps
                self._path_length += step
        self._prev_xy = (x, y)

    def _scan_cb(self, msg: LaserScan) -> None:
        r_min = max(msg.range_min, 0.05)
        r_max = msg.range_max if msg.range_max > 0.0 else 10.0
        scan_min = float('inf')
        for r in msg.ranges:
            if math.isfinite(r) and r_min <= r <= r_max and r < scan_min:
                scan_min = r
        self._latest_scan_min = scan_min
        if not self._tracking:
            return
        if scan_min < self._min_clearance:
            self._min_clearance = scan_min
        if scan_min < self.collision_dist:
            self._collision = True

    def _reset_metrics(self) -> None:
        self._prev_xy = None
        self._path_length = 0.0
        self._min_clearance = float('inf')
        self._collision = False

    def _stop_robot(self) -> None:
        self._cmd_vel_pub.publish(Twist())

    def spin_wait(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_for_clock(self, timeout_wall_sec: float = 10.0) -> None:
        """Wait for /clock to become non-zero when use_sim_time is true."""
        deadline = time.monotonic() + timeout_wall_sec
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0:
            if time.monotonic() > deadline:
                break
            rclpy.spin_once(self, timeout_sec=0.05)

    def reset_sim_robot(self, x: float, y: float, yaw: float = 0.0) -> None:
        """Reset TurtleBot3 Burger upright in Gazebo, sync AMCL /initialpose, and clear local costmap."""
        self._stop_robot()
        if not self._set_state_cli.wait_for_service(timeout_sec=2.0):
            return

        req = SetEntityState.Request()
        st = EntityState()
        st.name = os.environ.get('TURTLEBOT3_MODEL', 'burger')
        st.pose.position.x = float(x)
        st.pose.position.y = float(y)
        st.pose.position.z = 0.01
        qx, qy, qz, qw = yaw_to_quaternion(float(yaw))
        st.pose.orientation.x = qx
        st.pose.orientation.y = qy
        st.pose.orientation.z = qz
        st.pose.orientation.w = qw
        st.reference_frame = 'world'
        req.state = st
        fut = self._set_state_cli.call_async(req)
        deadline = time.monotonic() + 2.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        res = fut.result()
        if res is None or not res.success:
            self.get_logger().warn(f'set_entity_state({st.name}) failed or timed out!')

        self._stop_robot()
        self.spin_wait(0.3)

        # Publish /initialpose with zero stamp (latest TF) so AMCL never drops it for TF extrapolation,
        # and wait until /amcl_pose confirms localization at the reset pose.
        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = 'map'
        # Leave stamp at (0, 0) intentionally so AMCL uses latest odom TF!
        init_msg.pose.pose.position.x = float(x)
        init_msg.pose.pose.position.y = float(y)
        init_msg.pose.pose.orientation.x = qx
        init_msg.pose.pose.orientation.y = qy
        init_msg.pose.pose.orientation.z = qz
        init_msg.pose.pose.orientation.w = qw
        init_msg.pose.covariance[0] = 0.02
        init_msg.pose.covariance[7] = 0.02
        init_msg.pose.covariance[35] = 0.02

        self._amcl_xy = None
        for _ in range(10):
            self._init_pose_pub.publish(init_msg)
            self.spin_wait(0.25)
            if self._amcl_xy is not None:
                err = math.hypot(self._amcl_xy[0] - x, self._amcl_xy[1] - y)
                if err < 0.25:
                    break

        if self._clear_local_cli.wait_for_service(timeout_sec=1.0):
            clr_fut = self._clear_local_cli.call_async(ClearEntireCostmap.Request())
            deadline = time.monotonic() + 1.5
            while rclpy.ok() and not clr_fut.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

        self._stop_robot()
        self.spin_wait(0.8)
        # Wait until no moving cylinder is right on top of the spawn corner before next trial
        clear_deadline = time.monotonic() + 8.0
        while rclpy.ok() and self._latest_scan_min < 0.35 and time.monotonic() < clear_deadline:
            self._stop_robot()
            rclpy.spin_once(self, timeout_sec=0.05)

    def run_goal(self, x: float, y: float, yaw: float, timeout_sec: float) -> dict:
        if not self._client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError('Nav2 navigate_to_pose action server not available.')
        self.wait_for_clock()

        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quaternion(float(yaw))
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal_msg.pose = pose

        self._reset_metrics()
        self._tracking = True
        start_time = self.get_clock().now()
        wall_start = time.monotonic()

        send_future = self._client.send_goal_async(goal_msg)
        while rclpy.ok() and not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self._tracking = False
            return {
                'nav2_status': 'REJECTED',
                'collision': self._collision,
                'success': False,
                'elapsed_sec': 0.0,
                'path_length_m': 0.0,
                'min_clearance_m': self._min_clearance,
            }

        result_future = goal_handle.get_result_async()
        timed_out = False
        aborted_collision = False
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.stop_on_collision and self._collision:
                aborted_collision = True
                cancel_future = goal_handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 2.0
                while rclpy.ok() and not cancel_future.done() and time.monotonic() < cancel_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                self._stop_robot()
                break

            elapsed_sim = (self.get_clock().now() - start_time).nanoseconds * 1e-9
            elapsed_wall = time.monotonic() - wall_start
            if elapsed_sim > timeout_sec or elapsed_wall > max(timeout_sec * 3.0, 90.0):
                timed_out = True
                cancel_future = goal_handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 2.0
                while rclpy.ok() and not cancel_future.done() and time.monotonic() < cancel_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                self._stop_robot()
                break

        self._tracking = False
        elapsed_sec = (self.get_clock().now() - start_time).nanoseconds * 1e-9
        if elapsed_sec <= 0.0:
            elapsed_sec = time.monotonic() - wall_start

        if aborted_collision:
            status_str = 'COLLISION'
        elif timed_out:
            status_str = 'TIMEOUT'
        else:
            res = result_future.result()
            status_code = res.status if res is not None else GoalStatus.STATUS_UNKNOWN
            status_str = STATUS_NAMES.get(status_code, f'CODE_{status_code}')

        success = (status_str == 'SUCCEEDED') and (not self._collision)
        return {
            'nav2_status': status_str,
            'collision': self._collision,
            'success': success,
            'elapsed_sec': round(elapsed_sec, 2),
            'path_length_m': round(self._path_length, 3),
            'min_clearance_m': round(self._min_clearance, 3) if math.isfinite(self._min_clearance) else -1.0,
        }


def default_goals_path() -> str:
    try:
        pkg = get_package_share_directory('tb3_predictive_nav')
        return os.path.join(pkg, 'config', 'week2_sim_goals.yaml')
    except Exception:
        return str(Path(__file__).resolve().parent.parent / 'config' / 'week2_sim_goals.yaml')


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Run sequential Nav2 goals and log metrics to CSV.')
    parser.add_argument('--goals', default=default_goals_path(), help='Path to YAML goals file')
    parser.add_argument('--out', default='', help='Output CSV path (default: results/eval_<timestamp>.csv)')
    parser.add_argument('--collision-dist', type=float, default=0.125,
                        help='LiDAR range (m) below which a collision is recorded (default: 0.125)')
    parser.add_argument('--timeout', type=float, default=60.0,
                        help='Per-goal timeout in seconds (default: 60.0)')
    parser.add_argument('--num-trials', type=int, default=0,
                        help='Total trials to run (0 = run goals list once; >0 cycles list to N trials)')
    parser.add_argument('--interactive', action='store_true',
                        help='Wait for Enter before each goal (recommended on real robot)')
    parser.add_argument('--no-sim-reset', action='store_true',
                        help='Disable automatic Gazebo robot reset after collision/failure')
    parsed, ros_args = parser.parse_known_args()

    with open(parsed.goals, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    base_goals = data['goals']
    if parsed.num_trials > 0:
        goals = [base_goals[i % len(base_goals)] for i in range(parsed.num_trials)]
    else:
        goals = base_goals

    if parsed.out:
        out_path = Path(parsed.out)
    else:
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        out_path = pkg_src_dir() / 'results' / f'eval_{ts}.csv'
    out_path.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init(args=ros_args)
    node = GoalEvaluator(collision_dist=parsed.collision_dist, stop_on_collision=True)
    use_sim_time = bool(node.get_parameter('use_sim_time').value)
    do_sim_reset = use_sim_time and (not parsed.no_sim_reset)

    rows = []
    try:
        node.get_logger().info(
            f'Starting {len(goals)} goals from {parsed.goals} '
            f'(collision_dist={parsed.collision_dist} m, sim_reset={do_sim_reset})'
        )
        for idx, g in enumerate(goals, start=1):
            if parsed.interactive:
                input(f'[Goal {idx}/{len(goals)}] Target ({g["x"]:.2f}, {g["y"]:.2f}). Press Enter to start...')
            res = node.run_goal(g['x'], g['y'], g.get('yaw', 0.0), parsed.timeout)
            row = {
                'goal_idx': idx,
                'target_x': g['x'],
                'target_y': g['y'],
                'target_yaw': g.get('yaw', 0.0),
                **res,
            }
            rows.append(row)
            verdict = 'PASS' if row['success'] else 'FAIL'
            node.get_logger().info(
                f'Goal {idx:2d}/{len(goals)} [{verdict}] status={row["nav2_status"]} '
                f'coll={row["collision"]} t={row["elapsed_sec"]:.1f}s '
                f'len={row["path_length_m"]:.2f}m min_clr={row["min_clearance_m"]:.3f}m'
            )

            # Keep trials independent in simulation: if collision/failure occurred, reset Burger upright
            if do_sim_reset and (not row['success']) and idx < len(goals):
                next_g = goals[idx]
                if math.hypot(next_g['x'] - (-1.10), next_g['y'] - (-1.10)) > 0.8:
                    rx, ry, ryaw = -1.10, -1.10, 0.0
                else:
                    rx, ry, ryaw = 1.10, 1.10, 3.14
                node.get_logger().info(f'Resetting robot upright to ({rx:.2f}, {ry:.2f}) before Goal {idx + 1}...')
                node.reset_sim_robot(rx, ry, ryaw)
            else:
                node.spin_wait(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if rows:
        fieldnames = list(rows[0].keys())
        with out_path.open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)

        passed = sum(1 for r in rows if r['success'])
        collisions = sum(1 for r in rows if r['collision'])
        rate = 100.0 * passed / len(rows)
        print('\n' + '=' * 60)
        print(f'Summary: {passed}/{len(rows)} succeeded ({rate:.1f}%) | collisions: {collisions}')
        print(f'Gate (>= 80% no collision): {"PASSED" if (passed / len(rows)) >= 0.8 and len(rows) >= 10 else "NOT YET"}')
        print(f'CSV saved: {out_path}')
        print('=' * 60)


if __name__ == '__main__':
    main()
