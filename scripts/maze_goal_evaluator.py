#!/usr/bin/env python3
"""Static 10x10 maze evaluator with speed, anti-hesitation, smoothness, and clearance metrics.

Runs a YAML list of maze legs via Nav2 NavigateToPose, measuring:
  - success / collision (min LiDAR range < collision_dist) / timeout
  - elapsed sim time, odom path length, shortest_path_m, effective speed (shortest_path_m / elapsed)
  - hesitation_ratio: fraction of active odom ticks with forward speed < 0.05 m/s
  - reverse_ratio: fraction of active odom ticks with linear speed < -0.02 m/s
  - angular_jitter: mean |delta wz| across /cmd_vel updates (corridor oscillation indicator)
  - min_clearance_m: minimum LiDAR distance observed during the leg

Resets the robot upright to the exact verified start pose of any leg after a collision/failure
(or before leg 1 if its start differs from default spawn (-1.10, -1.10)).
"""

import argparse
import csv
import math
import os
import time
from pathlib import Path
from typing import Optional, Tuple

import yaml
import rclpy
from action_msgs.msg import GoalStatus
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


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def leg_timeout_sec(shortest_path_m: float, base_timeout: float) -> float:
    """Compute realistic sim-time budget for a leg from its shortest corridor path."""
    if shortest_path_m > 0.0:
        return max(base_timeout, shortest_path_m / 0.065 + 25.0)
    return max(base_timeout, 120.0)


class MazeGoalEvaluator(Node):
    def __init__(self, collision_dist: float = 0.125, stop_on_collision: bool = True):
        super().__init__('maze_goal_evaluator')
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
        self._prev_xy: Optional[Tuple[float, float]] = None
        self._path_length = 0.0
        self._min_clearance = float('inf')
        self._collision = False
        self._amcl_xy: Optional[Tuple[float, float]] = None
        self._amcl_yaw: Optional[float] = None
        self._odom_samples = 0
        self._hesitation_samples = 0
        self._reverse_samples = 0
        self._prev_w_cmd: Optional[float] = None
        self._dw_sum = 0.0
        self._dw_count = 0

        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 20)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped) -> None:
        self._amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self._amcl_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _cmd_cb(self, msg: Twist) -> None:
        if not self._tracking:
            return
        w = float(msg.angular.z)
        if self._prev_w_cmd is not None:
            self._dw_sum += abs(w - self._prev_w_cmd)
            self._dw_count += 1
        self._prev_w_cmd = w

    def _odom_cb(self, msg: Odometry) -> None:
        if not self._tracking:
            return
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        vx = float(msg.twist.twist.linear.x)
        if self._prev_xy is not None:
            step = math.hypot(x - self._prev_xy[0], y - self._prev_xy[1])
            if step < 0.5:
                self._path_length += step
        self._prev_xy = (x, y)

        self._odom_samples += 1
        if vx < 0.05:
            self._hesitation_samples += 1
        if vx < -0.02:
            self._reverse_samples += 1

    def _scan_cb(self, msg: LaserScan) -> None:
        r_min = max(msg.range_min, 0.05)
        r_max = msg.range_max if msg.range_max > 0.0 else 10.0
        scan_min = float('inf')
        for r in msg.ranges:
            if math.isfinite(r) and r_min <= r <= r_max and r < scan_min:
                scan_min = r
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
        self._odom_samples = 0
        self._hesitation_samples = 0
        self._reverse_samples = 0
        self._prev_w_cmd = None
        self._dw_sum = 0.0
        self._dw_count = 0

    def _stop_robot(self) -> None:
        self._cmd_vel_pub.publish(Twist())

    def spin_wait(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_for_clock(self, timeout_wall_sec: float = 15.0) -> None:
        deadline = time.monotonic() + timeout_wall_sec
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0:
            if time.monotonic() > deadline:
                break
            rclpy.spin_once(self, timeout_sec=0.05)

    def reset_sim_robot(self, x: float, y: float, yaw: float = 0.0) -> None:
        """Reset TurtleBot3 Burger upright in Gazebo, sync AMCL /initialpose, and clear local costmap."""
        self._stop_robot()
        if not self._set_state_cli.wait_for_service(timeout_sec=4.0):
            self.get_logger().warn('/gazebo/set_entity_state not available')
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
        deadline = time.monotonic() + 3.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        res = fut.result() if fut.done() else None
        if res is None or not res.success:
            self.get_logger().warn(f'set_entity_state({st.name}) failed or timed out')

        self._stop_robot()
        self.spin_wait(0.4)

        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = 'map'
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
        for _ in range(12):
            self._init_pose_pub.publish(init_msg)
            self.spin_wait(0.25)
            if self._amcl_xy is not None:
                if math.hypot(self._amcl_xy[0] - x, self._amcl_xy[1] - y) < 0.25:
                    break

        if self._clear_local_cli.wait_for_service(timeout_sec=1.5):
            clr_fut = self._clear_local_cli.call_async(ClearEntireCostmap.Request())
            deadline = time.monotonic() + 2.0
            while rclpy.ok() and not clr_fut.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

        self._stop_robot()
        self.spin_wait(0.6)

    def run_goal(self, x: float, y: float, yaw: float, timeout_sec: float, shortest_path_m: float) -> dict:
        if not self._client.wait_for_server(timeout_sec=20.0):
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
        send_deadline = time.monotonic() + 15.0
        while rclpy.ok() and not send_future.done() and time.monotonic() < send_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

        goal_handle = send_future.result() if send_future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            self._tracking = False
            return {
                'nav2_status': 'REJECTED',
                'collision': self._collision,
                'success': False,
                'elapsed_sec': 0.0,
                'shortest_path_m': round(shortest_path_m, 3),
                'path_length_m': 0.0,
                'path_efficiency': 0.0,
                'mean_speed_mps': 0.0,
                'effective_speed_mps': 0.0,
                'hesitation_ratio': 1.0,
                'reverse_ratio': 0.0,
                'angular_jitter': 0.0,
                'min_clearance_m': -1.0,
                'final_dist_m': -1.0,
                'final_yaw_err': -1.0,
            }

        result_future = goal_handle.get_result_async()
        timed_out = False
        aborted_collision = False
        wall_cap = max(timeout_sec * 3.5, 120.0)
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.stop_on_collision and self._collision:
                aborted_collision = True
                cancel_future = goal_handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 2.5
                while rclpy.ok() and not cancel_future.done() and time.monotonic() < cancel_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                self._stop_robot()
                break

            elapsed_sim = (self.get_clock().now() - start_time).nanoseconds * 1e-9
            elapsed_wall = time.monotonic() - wall_start
            if elapsed_sim > timeout_sec or elapsed_wall > wall_cap:
                timed_out = True
                cancel_future = goal_handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 2.5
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
        mean_speed = self._path_length / elapsed_sec if elapsed_sec > 0.1 else 0.0
        eff_speed = shortest_path_m / elapsed_sec if (shortest_path_m > 0.0 and elapsed_sec > 0.1) else mean_speed
        path_eff = min(1.0, shortest_path_m / self._path_length) if (shortest_path_m > 0.0 and self._path_length > 0.1) else 0.0
        hesitation = self._hesitation_samples / self._odom_samples if self._odom_samples > 0 else 1.0
        reverse = self._reverse_samples / self._odom_samples if self._odom_samples > 0 else 0.0
        jitter = self._dw_sum / self._dw_count if self._dw_count > 0 else 0.0
        final_dist = (
            math.hypot(self._amcl_xy[0] - x, self._amcl_xy[1] - y)
            if self._amcl_xy is not None else -1.0
        )
        final_yaw_err = (
            abs(math.atan2(math.sin(yaw - self._amcl_yaw), math.cos(yaw - self._amcl_yaw)))
            if self._amcl_yaw is not None else -1.0
        )

        return {
            'nav2_status': status_str,
            'collision': self._collision,
            'success': success,
            'elapsed_sec': round(elapsed_sec, 2),
            'shortest_path_m': round(shortest_path_m, 3),
            'path_length_m': round(self._path_length, 3),
            'path_efficiency': round(path_eff, 3),
            'mean_speed_mps': round(mean_speed, 4),
            'effective_speed_mps': round(eff_speed, 4),
            'hesitation_ratio': round(hesitation, 4),
            'reverse_ratio': round(reverse, 4),
            'angular_jitter': round(jitter, 4),
            'min_clearance_m': round(self._min_clearance, 3) if math.isfinite(self._min_clearance) else -1.0,
            'final_dist_m': round(final_dist, 3),
            'final_yaw_err': round(final_yaw_err, 3),
        }


def main(args=None) -> None:
    pkg_dir = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description='Evaluate static 10x10 maze navigation metrics.')
    parser.add_argument('--goals', default=str(pkg_dir / 'config' / 'goals_maze_10x10_tune.yaml'))
    parser.add_argument('--out', required=True, help='Output CSV file path')
    parser.add_argument('--collision-dist', type=float, default=0.125,
                        help='LiDAR range (m) below which a collision is recorded (default: 0.125)')
    parser.add_argument('--base-timeout', type=float, default=45.0,
                        help='Minimum per-leg sim-time timeout in seconds (scaled up by shortest_path_m)')
    parser.add_argument('--max-collisions', type=int, default=0,
                        help='Abort trial early once this many collisions occur (0 = disabled)')
    parsed, ros_args = parser.parse_known_args()

    goals = yaml.safe_load(Path(parsed.goals).read_text(encoding='utf-8'))['goals']
    out_path = Path(parsed.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init(args=ros_args)
    node = MazeGoalEvaluator(collision_dist=parsed.collision_dist, stop_on_collision=True)

    rows = []
    collisions_so_far = 0
    try:
        # If leg 1 starts away from default Gazebo spawn (-1.10, -1.10), teleport cleanly first
        g0 = goals[0]
        sx0 = float(g0.get('start_x', -1.10))
        sy0 = float(g0.get('start_y', -1.10))
        syaw0 = float(g0.get('start_yaw', 0.0))
        if math.hypot(sx0 - (-1.10), sy0 - (-1.10)) > 0.25:
            node.get_logger().info(f'Resetting robot to course start ({sx0:.2f}, {sy0:.2f}, yaw={syaw0:.2f})')
            node.reset_sim_robot(sx0, sy0, syaw0)

        for idx, g in enumerate(goals, start=1):
            sp = float(g.get('shortest_path_m', 0.0))
            timeout_s = leg_timeout_sec(sp, parsed.base_timeout)
            res = node.run_goal(g['x'], g['y'], g.get('yaw', 0.0), timeout_s, sp)
            row = {
                'goal_idx': idx,
                'target_x': g['x'],
                'target_y': g['y'],
                'target_yaw': g.get('yaw', 0.0),
                **res,
            }
            rows.append(row)
            if row['collision']:
                collisions_so_far += 1

            verdict = 'PASS' if row['success'] else 'FAIL'
            node.get_logger().info(
                f'Leg {idx:2d}/{len(goals)} [{verdict}] {row["nav2_status"]} '
                f't={row["elapsed_sec"]:.1f}s eff_v={row["effective_speed_mps"]:.3f}m/s '
                f'hes={row["hesitation_ratio"]:.2f} rev={row["reverse_ratio"]:.2f} '
                f'clr={row["min_clearance_m"]:.3f}m err=({row["final_dist_m"]:.2f}m,{row["final_yaw_err"]:.2f}rad)'
            )

            if parsed.max_collisions > 0 and collisions_so_far >= parsed.max_collisions and idx < len(goals):
                node.get_logger().warn(
                    f'Early abort after {collisions_so_far} collisions; marking remaining legs skipped.'
                )
                for rem_idx, rem_g in enumerate(goals[idx:], start=idx + 1):
                    rows.append({
                        'goal_idx': rem_idx,
                        'target_x': rem_g['x'],
                        'target_y': rem_g['y'],
                        'target_yaw': rem_g.get('yaw', 0.0),
                        'nav2_status': 'EARLY_ABORT',
                        'collision': False,
                        'success': False,
                        'elapsed_sec': 0.0,
                        'shortest_path_m': round(float(rem_g.get('shortest_path_m', 0.0)), 3),
                        'path_length_m': 0.0,
                        'path_efficiency': 0.0,
                        'mean_speed_mps': 0.0,
                        'effective_speed_mps': 0.0,
                        'hesitation_ratio': 1.0,
                        'reverse_ratio': 0.0,
                        'angular_jitter': 0.0,
                        'min_clearance_m': -1.0,
                        'final_dist_m': -1.0,
                        'final_yaw_err': -1.0,
                    })
                break

            if (not row['success']) and idx < len(goals):
                next_g = goals[idx]
                rx = float(next_g.get('start_x', -1.10))
                ry = float(next_g.get('start_y', -1.10))
                ryaw = float(next_g.get('start_yaw', 0.0))
                node.get_logger().info(f'Resetting robot to next leg start ({rx:.2f}, {ry:.2f})...')
                node.reset_sim_robot(rx, ry, ryaw)
            else:
                node.spin_wait(0.3)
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


if __name__ == '__main__':
    main()
