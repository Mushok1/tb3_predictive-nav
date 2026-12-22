#!/usr/bin/env python3
"""Ground-truth evaluator for 35-40 cm tight-corridor speed & 90-deg turn-entry tuning.

Uses Gazebo /gazebo/model_states exact robot pose against the exact wall boxes from
generate_tight_corridor_world.py so wall scrapes/collisions are detected down to 1 mm
(even inside the LDS-02 12 cm blind zone!).

Measures per leg:
  - success, collision (true physical body-to-wall clearance < body_clearance_min_m, default 5 mm)
  - elapsed_sec, shortest_path_m, path_length_m, effective_speed_mps
  - corridor_speed_mps: mean forward speed while near/inside tight corridors (center-to-wall < 0.30 m)
  - hesitation_ratio (vx < 0.06 m/s), reverse_ratio (vx < -0.02 m/s), angular_jitter
  - min_body_clearance_m: true closest distance from Burger wheels/chassis corners to any wall
"""

import argparse
import csv
import math
import os
import sys
import time
from pathlib import Path
from typing import List, Optional, Tuple

import yaml
import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
from generate_tight_corridor_world import ALL_WALLS  # noqa: E402


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}

# Exact physical TurtleBot3 Burger outer perimeter points in base_link frame (from URDF):
#   chassis box: x in [-0.102, +0.038], y in [-0.070, +0.070]
#   outer wheel faces: x in [-0.033, +0.033], y = +-0.089
BURGER_PERIMETER_PTS: List[Tuple[float, float]] = [
    ( 0.038,  0.070), ( 0.038, -0.070), ( 0.038,  0.000),  # front edge
    (-0.102,  0.070), (-0.102, -0.070), (-0.102,  0.000),  # rear corners & back
    ( 0.030,  0.089), ( 0.000,  0.089), (-0.030,  0.089),  # left outer tire
    ( 0.030, -0.089), ( 0.000, -0.089), (-0.030, -0.089),  # right outer tire
]


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def point_to_walls_dist(px: float, py: float) -> float:
    best = float('inf')
    for _, cx, cy, sx, sy, _ in ALL_WALLS:
        dx = max(abs(px - cx) - sx / 2.0, 0.0)
        dy = max(abs(py - cy) - sy / 2.0, 0.0)
        d = math.hypot(dx, dy)
        if d < best:
            best = d
    return best


def burger_body_clearance(rx: float, ry: float, ryaw: float) -> Tuple[float, float]:
    """Return (min_body_edge_to_wall_m, robot_center_to_wall_m)."""
    c, s = math.cos(ryaw), math.sin(ryaw)
    center_d = point_to_walls_dist(rx, ry)
    min_body = center_d
    for lx, ly in BURGER_PERIMETER_PTS:
        wx = rx + lx * c - ly * s
        wy = ry + lx * s + ly * c
        d = point_to_walls_dist(wx, wy)
        if d < min_body:
            min_body = d
    return min_body, center_d


def leg_timeout_sec(shortest_path_m: float, base_timeout: float) -> float:
    if shortest_path_m > 0.0:
        return max(base_timeout, shortest_path_m / 0.055 + 20.0)
    return max(base_timeout, 75.0)


class TightCorridorEvaluator(Node):
    def __init__(self, min_body_clearance_m: float = 0.005, stop_on_collision: bool = True):
        super().__init__('tight_corridor_evaluator')
        self.min_body_clearance_m = min_body_clearance_m
        self.stop_on_collision = stop_on_collision
        self.model_name = os.environ.get('TURTLEBOT3_MODEL', 'burger')

        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self._clear_local_cli = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'
        )
        self._set_state_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        self._tracking = False
        self._gt_pose: Optional[Tuple[float, float, float]] = None
        self._gt_center_wall_d = 10.0
        self._amcl_xy: Optional[Tuple[float, float]] = None
        self._amcl_yaw: Optional[float] = None
        self._prev_xy: Optional[Tuple[float, float]] = None
        self._path_length = 0.0
        self._min_body_clr = float('inf')
        self._collision = False

        self._odom_samples = 0
        self._hesitation_samples = 0
        self._reverse_samples = 0
        self._corridor_vx_sum = 0.0
        self._corridor_samples = 0
        self._prev_w_cmd: Optional[float] = None
        self._dw_sum = 0.0
        self._dw_count = 0

        self.create_subscription(ModelStates, '/gazebo/model_states', self._model_cb, 20)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 20)

    def _model_cb(self, msg: ModelStates) -> None:
        try:
            idx = msg.name.index(self.model_name)
        except ValueError:
            return
        p = msg.pose[idx].position
        yaw = quat_to_yaw(msg.pose[idx].orientation)
        self._gt_pose = (float(p.x), float(p.y), yaw)
        body_clr, center_d = burger_body_clearance(p.x, p.y, yaw)
        self._gt_center_wall_d = center_d
        if not self._tracking:
            return
        if body_clr < self._min_body_clr:
            self._min_body_clr = body_clr
        if body_clr < self.min_body_clearance_m:
            self._collision = True

    def _amcl_cb(self, msg: PoseWithCovarianceStamped) -> None:
        self._amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self._amcl_yaw = quat_to_yaw(msg.pose.pose.orientation)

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
        if vx < 0.06:
            self._hesitation_samples += 1
        if vx < -0.02:
            self._reverse_samples += 1
        # Track forward speed specifically inside & turning into 35-40 cm corridors
        if self._gt_center_wall_d < 0.32:
            self._corridor_vx_sum += max(vx, 0.0)
            self._corridor_samples += 1

    def _reset_metrics(self) -> None:
        self._prev_xy = None
        self._path_length = 0.0
        self._min_body_clr = float('inf')
        self._collision = False
        self._odom_samples = 0
        self._hesitation_samples = 0
        self._reverse_samples = 0
        self._corridor_vx_sum = 0.0
        self._corridor_samples = 0
        self._prev_w_cmd = None
        self._dw_sum = 0.0
        self._dw_count = 0

    def _stop_robot(self) -> None:
        self._cmd_vel_pub.publish(Twist())

    def spin_wait(self, seconds: float) -> None:
        dl = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < dl:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_for_clock(self, timeout_wall_sec: float = 15.0) -> None:
        dl = time.monotonic() + timeout_wall_sec
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0:
            if time.monotonic() > dl:
                break
            rclpy.spin_once(self, timeout_sec=0.05)

    def reset_sim_robot(self, x: float, y: float, yaw: float = 0.0) -> None:
        self._stop_robot()
        if not self._set_state_cli.wait_for_service(timeout_sec=4.0):
            self.get_logger().warn('/gazebo/set_entity_state not available')
            return

        req = SetEntityState.Request()
        st = EntityState()
        st.name = self.model_name
        st.pose.position.x = float(x)
        st.pose.position.y = float(y)
        st.pose.position.z = 0.01
        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        st.pose.orientation.x, st.pose.orientation.y = qx, qy
        st.pose.orientation.z, st.pose.orientation.w = qz, qw
        st.reference_frame = 'world'
        req.state = st

        fut = self._set_state_cli.call_async(req)
        dl = time.monotonic() + 3.0
        while rclpy.ok() and not fut.done() and time.monotonic() < dl:
            rclpy.spin_once(self, timeout_sec=0.05)

        self._stop_robot()
        self.spin_wait(0.35)

        init_msg = PoseWithCovarianceStamped()
        init_msg.header.frame_id = 'map'
        init_msg.pose.pose.position.x = float(x)
        init_msg.pose.pose.position.y = float(y)
        init_msg.pose.pose.orientation.x, init_msg.pose.pose.orientation.y = qx, qy
        init_msg.pose.pose.orientation.z, init_msg.pose.pose.orientation.w = qz, qw
        init_msg.pose.covariance[0] = 0.01
        init_msg.pose.covariance[7] = 0.01
        init_msg.pose.covariance[35] = 0.01

        self._amcl_xy = None
        for _ in range(12):
            self._init_pose_pub.publish(init_msg)
            self.spin_wait(0.20)
            if self._amcl_xy is not None and math.hypot(self._amcl_xy[0] - x, self._amcl_xy[1] - y) < 0.20:
                break

        if self._clear_local_cli.wait_for_service(timeout_sec=1.5):
            clr_fut = self._clear_local_cli.call_async(ClearEntireCostmap.Request())
            dl = time.monotonic() + 2.0
            while rclpy.ok() and not clr_fut.done() and time.monotonic() < dl:
                rclpy.spin_once(self, timeout_sec=0.05)

        self._stop_robot()
        self.spin_wait(0.45)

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
        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        goal_msg.pose = pose

        self._reset_metrics()
        self._tracking = True
        start_time = self.get_clock().now()
        wall_start = time.monotonic()

        send_future = self._client.send_goal_async(goal_msg)
        send_dl = time.monotonic() + 15.0
        while rclpy.ok() and not send_future.done() and time.monotonic() < send_dl:
            rclpy.spin_once(self, timeout_sec=0.05)

        goal_handle = send_future.result() if send_future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            self._tracking = False
            return {
                'nav2_status': 'REJECTED', 'collision': self._collision, 'success': False,
                'elapsed_sec': 0.0, 'shortest_path_m': round(shortest_path_m, 3),
                'path_length_m': 0.0, 'effective_speed_mps': 0.0, 'corridor_speed_mps': 0.0,
                'hesitation_ratio': 1.0, 'reverse_ratio': 0.0, 'angular_jitter': 0.0,
                'min_body_clearance_m': -1.0, 'final_dist_m': -1.0, 'final_yaw_err': -1.0,
            }

        result_future = goal_handle.get_result_async()
        timed_out = False
        aborted_collision = False
        wall_cap = max(timeout_sec * 3.5, 110.0)
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.04)
            if self.stop_on_collision and self._collision:
                aborted_collision = True
                cf = goal_handle.cancel_goal_async()
                dl = time.monotonic() + 2.5
                while rclpy.ok() and not cf.done() and time.monotonic() < dl:
                    rclpy.spin_once(self, timeout_sec=0.05)
                self._stop_robot()
                break

            el_sim = (self.get_clock().now() - start_time).nanoseconds * 1e-9
            el_wall = time.monotonic() - wall_start
            if el_sim > timeout_sec or el_wall > wall_cap:
                timed_out = True
                cf = goal_handle.cancel_goal_async()
                dl = time.monotonic() + 2.5
                while rclpy.ok() and not cf.done() and time.monotonic() < dl:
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
            code = res.status if res is not None else GoalStatus.STATUS_UNKNOWN
            status_str = STATUS_NAMES.get(code, f'CODE_{code}')

        success = (status_str == 'SUCCEEDED') and (not self._collision)
        eff_speed = shortest_path_m / elapsed_sec if (shortest_path_m > 0.0 and elapsed_sec > 0.1) else 0.0
        corr_speed = self._corridor_vx_sum / self._corridor_samples if self._corridor_samples > 0 else eff_speed
        hesitation = self._hesitation_samples / self._odom_samples if self._odom_samples > 0 else 1.0
        reverse = self._reverse_samples / self._odom_samples if self._odom_samples > 0 else 0.0
        jitter = self._dw_sum / self._dw_count if self._dw_count > 0 else 0.0

        gt = self._gt_pose
        final_dist = math.hypot(gt[0] - x, gt[1] - y) if gt is not None else -1.0
        final_yaw_err = (
            abs(math.atan2(math.sin(yaw - gt[2]), math.cos(yaw - gt[2])))
            if gt is not None else -1.0
        )

        return {
            'nav2_status': status_str,
            'collision': self._collision,
            'success': success,
            'elapsed_sec': round(elapsed_sec, 2),
            'shortest_path_m': round(shortest_path_m, 3),
            'path_length_m': round(self._path_length, 3),
            'effective_speed_mps': round(eff_speed, 4),
            'corridor_speed_mps': round(corr_speed, 4),
            'hesitation_ratio': round(hesitation, 4),
            'reverse_ratio': round(reverse, 4),
            'angular_jitter': round(jitter, 4),
            'min_body_clearance_m': round(self._min_body_clr, 4) if math.isfinite(self._min_body_clr) else -1.0,
            'final_dist_m': round(final_dist, 3),
            'final_yaw_err': round(final_yaw_err, 3),
        }


def main() -> None:
    pkg_dir = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description='Ground-truth evaluator for 35-40 cm tight corridors.')
    ap.add_argument('--goals', default=str(pkg_dir / 'config' / 'goals_tight_35cm.yaml'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--min-body-clearance', type=float, default=0.005,
                    help='Physical Burger-edge-to-wall collision threshold in meters (default: 0.005 = 5 mm)')
    ap.add_argument('--base-timeout', type=float, default=40.0)
    ap.add_argument('--max-collisions', type=int, default=2)
    parsed, ros_args = ap.parse_known_args()

    goals = yaml.safe_load(Path(parsed.goals).read_text(encoding='utf-8'))['goals']
    out_path = Path(parsed.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init(args=ros_args)
    node = TightCorridorEvaluator(min_body_clearance_m=parsed.min_body_clearance, stop_on_collision=True)

    rows = []
    collisions_so_far = 0
    try:
        # Wait briefly for /gazebo/model_states
        node.spin_wait(1.0)
        g0 = goals[0]
        node.reset_sim_robot(float(g0['start_x']), float(g0['start_y']), float(g0.get('start_yaw', 0.0)))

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
                f'Leg {idx:2d}/{len(goals)} [{verdict}] {row["nav2_status"]:9s} '
                f't={row["elapsed_sec"]:4.1f}s eff_v={row["effective_speed_mps"]:.3f}m/s '
                f'corr_v={row["corridor_speed_mps"]:.3f}m/s hes={row["hesitation_ratio"]:.2f} '
                f'body_clr={row["min_body_clearance_m"]*100:.1f}cm'
            )

            if parsed.max_collisions > 0 and collisions_so_far >= parsed.max_collisions and idx < len(goals):
                node.get_logger().warn(f'Early abort after {collisions_so_far} collisions.')
                for rem_idx, rem_g in enumerate(goals[idx:], start=idx + 1):
                    rows.append({
                        'goal_idx': rem_idx,
                        'target_x': rem_g['x'], 'target_y': rem_g['y'],
                        'target_yaw': rem_g.get('yaw', 0.0),
                        'nav2_status': 'EARLY_ABORT', 'collision': False, 'success': False,
                        'elapsed_sec': 0.0, 'shortest_path_m': round(float(rem_g.get('shortest_path_m', 0.0)), 3),
                        'path_length_m': 0.0, 'effective_speed_mps': 0.0, 'corridor_speed_mps': 0.0,
                        'hesitation_ratio': 1.0, 'reverse_ratio': 0.0, 'angular_jitter': 0.0,
                        'min_body_clearance_m': -1.0, 'final_dist_m': -1.0, 'final_yaw_err': -1.0,
                    })
                break

            if (not row['success']) and idx < len(goals):
                ng = goals[idx]
                node.reset_sim_robot(float(ng['start_x']), float(ng['start_y']), float(ng.get('start_yaw', 0.0)))
            else:
                node.spin_wait(0.3)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if rows:
        with out_path.open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)


if __name__ == '__main__':
    main()
