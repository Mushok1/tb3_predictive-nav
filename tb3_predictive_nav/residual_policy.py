#!/usr/bin/env python3
"""Residual RL velocity layer between Nav2 (MPPI + prediction) and the predictive safety filter.

    velocity_smoother -> /cmd_vel_raw -> [residual_policy] -> /cmd_vel_residual -> safety filter -> /cmd_vel

The node adds a small learned correction (dv, dw) to the MPPI command:
    v = clip(v_mppi + dv_max * a0),  w = clip(w_mppi + dw_max * a1),  a in [-1, 1]^2

mode:
  off    : pass-through (a = 0). Behaves exactly like the stack without this node.
  train  : a comes from /rl/action (published by the Gymnasium env during training);
           a stale action (> action_timeout_sec) falls back to a = 0.
  policy : a comes from a trained Stable-Baselines3 model (model_path, .zip), deterministic.

In every mode the node publishes the observation vector on /rl/obs (Float32MultiArray) at
obs_rate_hz, so the training env and the deployed policy see exactly the same features.

Observation (OBS_DIM = 46, all roughly in [-1, 1]):
  [0:24]  LiDAR: min range per 15-deg sector (robot frame, sector 0 = straight ahead), / range_norm
  [24:26] MPPI command (v / 0.22, w / 2.2)
  [26:28] measured velocity from /odom (v / 0.22, w / 2.2)
  [28:31] local goal = point on Nav2's /plan ~lookahead_m ahead: (dist / lookahead_m, sin, cos)
  [31:46] 3 nearest confirmed tracks in robot frame: (x, y, vx, vy) / norms + valid flag (5 each)
"""

import json
import math
from typing import List, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener

N_SECTORS = 24
N_TRACKS = 3
OBS_DIM = N_SECTORS + 2 + 2 + 3 + 5 * N_TRACKS  # 46
# Fixed observation scales (independent of the clip limits, so sim-trained policies see the
# same feature scale on the real robot, whose limits are tighter).
V_NORM = 0.22
W_NORM = 2.2


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ResidualPolicy(Node):
    def __init__(self) -> None:
        super().__init__('residual_policy')
        p = self.declare_parameter
        self.mode = str(p('mode', 'off').value)
        self.model_path = str(p('model_path', '').value)
        self.dv_max = float(p('dv_max', 0.04).value)
        self.dw_max = float(p('dw_max', 0.4).value)
        # clip limits = MPPI limits (sim: 0.22 / -0.20 / 2.2; real: 0.18 / -0.16 / 1.6)
        self.v_max = float(p('max_vel_x', 0.22).value)
        self.v_min = float(p('min_vel_x', -0.20).value)
        self.w_max = float(p('max_vel_theta', 2.2).value)
        self.range_norm = float(p('range_norm', 3.5).value)
        self.lookahead = float(p('lookahead_m', 0.8).value)
        self.track_norm = float(p('track_pos_norm', 2.0).value)
        self.vel_norm = float(p('track_vel_norm', 0.5).value)
        self.action_timeout = float(p('action_timeout_sec', 0.5).value)
        self.cmd_timeout = float(p('cmd_timeout_sec', 0.5).value)
        self.obs_rate = float(p('obs_rate_hz', 10.0).value)
        self.global_frame = str(p('global_frame', 'map').value)
        self.base_frame = str(p('base_frame', 'base_footprint').value)

        self.scan: Optional[LaserScan] = None
        self.odom_v = 0.0
        self.odom_w = 0.0
        self.mppi = (0.0, 0.0)
        self.mppi_stamp = None
        self.plan: Optional[Path] = None
        self.tracks: List[dict] = []
        self.track_frame = 'odom'
        self.action = np.zeros(2, dtype=np.float32)
        self.action_stamp = None
        self.model = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Twist, '/cmd_vel_raw', self._cmd_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(Path, '/plan', self._plan_cb, 5)
        self.create_subscription(String, '/tracked_obstacles/json', self._track_cb, 10)
        self.create_subscription(Float32MultiArray, '/rl/action', self._action_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_residual', 10)
        self.obs_pub = self.create_publisher(Float32MultiArray, '/rl/obs', 10)
        self.create_timer(1.0 / self.obs_rate, self._obs_tick)

        if self.mode == 'policy':
            self._load_model()
        self.get_logger().info(
            f'residual_policy mode={self.mode} dv_max={self.dv_max} dw_max={self.dw_max} obs_dim={OBS_DIM}')

    # ------------------------------------------------------------------ inputs
    def _load_model(self) -> None:
        if not self.model_path:
            self.get_logger().error('mode=policy but model_path is empty -> falling back to off')
            self.mode = 'off'
            return
        from stable_baselines3 import SAC  # heavy import only when needed
        self.model = SAC.load(self.model_path, device='cpu')
        self.get_logger().info(f'loaded residual policy {self.model_path}')

    def _scan_cb(self, msg: LaserScan) -> None:
        self.scan = msg

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom_v = msg.twist.twist.linear.x
        self.odom_w = msg.twist.twist.angular.z

    def _plan_cb(self, msg: Path) -> None:
        self.plan = msg

    def _track_cb(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.tracks = d.get('tracks', [])
            self.track_frame = d.get('frame_id', 'odom')
        except (ValueError, TypeError):
            pass

    def _action_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) >= 2:
            self.action = np.clip(np.asarray(msg.data[:2], dtype=np.float32), -1.0, 1.0)
            self.action_stamp = self.get_clock().now()

    # ------------------------------------------------------------------ features
    def _age(self, stamp) -> float:
        if stamp is None:
            return float('inf')
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def _robot_pose(self, frame: str):
        try:
            tf = self.tf_buffer.lookup_transform(frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return t.x, t.y, yaw_of(tf.transform.rotation)

    def _scan_sectors(self) -> np.ndarray:
        out = np.ones(N_SECTORS, dtype=np.float32)
        s = self.scan
        if s is None:
            return out
        r = np.asarray(s.ranges, dtype=np.float32)
        ang = s.angle_min + np.arange(len(r), dtype=np.float32) * s.angle_increment
        valid = np.isfinite(r) & (r > max(s.range_min, 0.05))
        r = np.where(valid, np.minimum(r, self.range_norm), self.range_norm)
        # sector 0 centred straight ahead
        sec = np.floor(((ang + math.pi / N_SECTORS) % (2 * math.pi)) / (2 * math.pi / N_SECTORS))
        sec = sec.astype(np.int64) % N_SECTORS
        np.minimum.at(out, sec, r / self.range_norm)
        return out

    def _local_goal(self) -> np.ndarray:
        if self.plan is None or not self.plan.poses:
            return np.array([0.0, 0.0, 1.0], dtype=np.float32)
        pose = self._robot_pose(self.plan.header.frame_id or self.global_frame)
        if pose is None:
            return np.array([0.0, 0.0, 1.0], dtype=np.float32)
        rx, ry, rth = pose
        pts = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in self.plan.poses])
        d = np.hypot(pts[:, 0] - rx, pts[:, 1] - ry)
        i0 = int(np.argmin(d))
        target = pts[-1]
        for j in range(i0, len(pts)):
            if d[j] >= self.lookahead:
                target = pts[j]
                break
        dx, dy = target[0] - rx, target[1] - ry
        dist = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx) - rth
        return np.array([min(dist / self.lookahead, 1.5), math.sin(bearing), math.cos(bearing)],
                        dtype=np.float32)

    def _track_features(self) -> np.ndarray:
        out = np.zeros(5 * N_TRACKS, dtype=np.float32)
        pose = self._robot_pose(self.track_frame) if self.tracks else None
        if pose is None:
            return out
        rx, ry, rth = pose
        c, s = math.cos(-rth), math.sin(-rth)
        rel = []
        for tr in self.tracks:
            dx, dy = float(tr['x']) - rx, float(tr['y']) - ry
            rel.append((math.hypot(dx, dy), c * dx - s * dy, s * dx + c * dy,
                        c * float(tr['vx']) - s * float(tr['vy']),
                        s * float(tr['vx']) + c * float(tr['vy'])))
        rel.sort(key=lambda t: t[0])
        for k, (_, x, y, vx, vy) in enumerate(rel[:N_TRACKS]):
            out[5 * k:5 * k + 5] = [np.clip(x / self.track_norm, -1.5, 1.5),
                                    np.clip(y / self.track_norm, -1.5, 1.5),
                                    np.clip(vx / self.vel_norm, -1.5, 1.5),
                                    np.clip(vy / self.vel_norm, -1.5, 1.5), 1.0]
        return out

    def observation(self) -> np.ndarray:
        v, w = self.mppi if self._age(self.mppi_stamp) < self.cmd_timeout else (0.0, 0.0)
        obs = np.concatenate([
            self._scan_sectors(),
            np.array([v / V_NORM, w / W_NORM], dtype=np.float32),
            np.array([self.odom_v / V_NORM, self.odom_w / W_NORM], dtype=np.float32),
            self._local_goal(),
            self._track_features(),
        ]).astype(np.float32)
        return obs

    # ------------------------------------------------------------------ outputs
    def _obs_tick(self) -> None:
        obs = self.observation()
        self.obs_pub.publish(Float32MultiArray(data=obs.tolist()))
        if self.mode == 'policy' and self.model is not None:
            act, _ = self.model.predict(obs, deterministic=True)
            self.action = np.clip(np.asarray(act, dtype=np.float32), -1.0, 1.0)
            self.action_stamp = self.get_clock().now()

    def _current_action(self) -> np.ndarray:
        if self.mode == 'off' or self._age(self.action_stamp) > self.action_timeout:
            return np.zeros(2, dtype=np.float32)
        return self.action

    def _cmd_cb(self, msg: Twist) -> None:
        self.mppi = (msg.linear.x, msg.angular.z)
        self.mppi_stamp = self.get_clock().now()
        a = self._current_action()
        out = Twist()
        if self.mode == 'off':
            out = msg  # exact pass-through
        else:
            out.linear.x = float(np.clip(msg.linear.x + self.dv_max * a[0], self.v_min, self.v_max))
            out.angular.z = float(np.clip(msg.angular.z + self.dw_max * a[1], -self.w_max, self.w_max))
        self.cmd_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ResidualPolicy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
