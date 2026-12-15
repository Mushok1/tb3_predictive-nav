#!/usr/bin/env python3
"""Predicted obstacle costmap points from constant-velocity or reflected forecasts.

Subscribes to /tracked_obstacles/json (odom frame from Kalman tracker) and /map,
projects each moving track forward up to `horizon_sec` (default 1.6 s), clips any ray
that hits a mapped static wall or fixed box (preventing corridor over-blocking in S4),
and publishes:
  - /predicted_obstacles/points  (sensor_msgs/PointCloud2: x, y, z=radius, intensity=cost)
    consumed directly by tb3_predictive_nav::PredictedObstaclesLayer in local_costmap
  - /predicted_obstacles/markers (visualization_msgs/MarkerArray for RViz)
"""

import json
import math
import struct
from collections import defaultdict
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_pointcloud2(frame_id: str, stamp, pts: List[Tuple[float, float, float, float]]) -> PointCloud2:
    """Pack list of (x, y, radius, cost) tuples into a FLOAT32 PointCloud2."""
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(pts)
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * len(pts)
    msg.is_dense = True
    if pts:
        buf = bytearray(16 * len(pts))
        for idx, (x, y, z, inten) in enumerate(pts):
            struct.pack_into('<ffff', buf, idx * 16, float(x), float(y), float(z), float(inten))
        msg.data = bytes(buf)
    else:
        msg.data = b''
    return msg


class ObstaclePredictorNode(Node):
    def __init__(self) -> None:
        super().__init__('obstacle_predictor')

        self.declare_parameter('horizon_sec', 2.0)
        self.declare_parameter('dt_step', 0.20)
        self.declare_parameter('min_predict_speed', 0.03)
        self.declare_parameter('max_predict_speed', 0.50)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('cost_near', 250.0)   # firm avoidance for t = 0.2-0.8 s
        self.declare_parameter('cost_far', 130.0)    # smooth steering bias up to 2.0 s
        self.declare_parameter('max_missed_sec', 0.40)
        self.declare_parameter('min_radius', 0.08)
        self.declare_parameter('clip_to_static_map', True)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('motion_model', 'linear')  # 'linear' or 'reflect'
        self.declare_parameter('bounce_radius_inflation', 0.06)

        self.horizon_sec = float(self.get_parameter('horizon_sec').value)
        self.dt_step = float(self.get_parameter('dt_step').value)
        self.min_predict_speed = float(self.get_parameter('min_predict_speed').value)
        self.max_predict_speed = float(self.get_parameter('max_predict_speed').value)
        self.min_hits = int(self.get_parameter('min_hits').value)
        self.cost_near = float(self.get_parameter('cost_near').value)
        self.cost_far = float(self.get_parameter('cost_far').value)
        self.max_missed_sec = float(self.get_parameter('max_missed_sec').value)
        self.min_radius = float(self.get_parameter('min_radius').value)
        self.clip_to_static_map = bool(self.get_parameter('clip_to_static_map').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.motion_model = str(self.get_parameter('motion_model').value).strip().lower()
        self.bounce_radius_inflation = float(self.get_parameter('bounce_radius_inflation').value)
        if self.motion_model not in ('linear', 'reflect'):
            raise ValueError("motion_model must be 'linear' or 'reflect'")

        # Static map cache for clipping trajectories at walls / fixed boxes
        self._occ_grid: Optional[np.ndarray] = None
        self._map_res = 0.05
        self._map_ox = 0.0
        self._map_oy = 0.0
        self._map_w = 0
        self._map_h = 0
        self._gt_latest = {}
        self._gt_latest_stamp = 0.0
        self._forecast_queue = []
        self._forecast_errors = defaultdict(list)
        self._last_error_log = 0.0
        self._forecast_tracks_seen = 0
        self._forecast_associations = 0
        self._forecast_generated = 0
        self._forecast_matched = 0
        self.forecast_score_tolerance_sec = 0.15

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.create_subscription(String, '/tracked_obstacles/json', self._track_cb, 10)
        self.create_subscription(String, '/sim_obstacles/ground_truth', self._ground_truth_cb, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/predicted_obstacles/points', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/predicted_obstacles/markers', 10)

        self.get_logger().info(
            f'ObstaclePredictor ready | horizon={self.horizon_sec:.1f}s | dt={self.dt_step:.2f}s | '
            f'min_hits={self.min_hits} | cost=[{self.cost_near:.0f} -> {self.cost_far:.0f}] | '
            f'clip_map={self.clip_to_static_map} | motion_model={self.motion_model}'
        )

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._map_res = msg.info.resolution
        self._map_ox = msg.info.origin.position.x
        self._map_oy = msg.info.origin.position.y
        self._map_w = msg.info.width
        self._map_h = msg.info.height
        grid = np.array(msg.data, dtype=np.int16).reshape((self._map_h, self._map_w))
        self._occ_grid = grid >= 50

    def _is_static_wall(self, px_odom: float, py_odom: float, tf_params) -> bool:
        if self._occ_grid is None or tf_params is None:
            return False
        tx, ty, c, s = tf_params
        mx = tx + px_odom * c - py_odom * s
        my = ty + px_odom * s + py_odom * c
        col = int(math.floor((mx - self._map_ox) / self._map_res))
        row = int(math.floor((my - self._map_oy) / self._map_res))
        if col < 0 or col >= self._map_w or row < 0 or row >= self._map_h:
            return True
        return bool(self._occ_grid[row, col])

    def _ground_truth_cb(self, msg: String) -> None:
        """Score queued forecasts against simulator truth when Gazebo publishes it."""
        try:
            data = json.loads(msg.data)
            now_sec = float(data.get('stamp_sec', 0.0))
            self._gt_latest_stamp = now_sec
            self._gt_latest = {str(o['id']): (float(o['x']), float(o['y']))
                               for o in data.get('obstacles', [])}
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            return
        remaining = []
        for target_sec, gt_id, horizon, px, py in self._forecast_queue:
            if target_sec <= now_sec + self.forecast_score_tolerance_sec and self._gt_latest:
                if gt_id in self._gt_latest:
                    gx, gy = self._gt_latest[gt_id]
                else:
                    # Track identity can change after occlusion/crossing; fall back to
                    # the nearest current ground-truth obstacle for forecast scoring.
                    gx, gy = min(
                        self._gt_latest.values(),
                        key=lambda point: math.hypot(px - point[0], py - point[1]),
                    )
                self._forecast_errors[horizon].append(math.hypot(px - gx, py - gy))
                self._forecast_matched += 1
            elif target_sec <= now_sec + self.forecast_score_tolerance_sec:
                # Missing truth at the target time: don't score an unmatched obstacle.
                continue
            else:
                remaining.append((target_sec, gt_id, horizon, px, py))
        self._forecast_queue = remaining
        if now_sec - self._last_error_log >= 5.0:
            parts = []
            for horizon in (0.5, 1.0, 1.5):
                errs = self._forecast_errors[horizon]
                if errs:
                    recent = errs[-200:]
                    parts.append(f'{horizon:.1f}s n={len(errs)} mae={sum(recent)/len(recent):.3f}m')
            detail = ' | '.join(parts) if parts else 'no scored future samples yet'
            eta = min((entry[0] - now_sec for entry in self._forecast_queue), default=float('nan'))
            self.get_logger().info(
                f'forecast_metrics model={self.motion_model} tracks_seen={self._forecast_tracks_seen} '
                f'associations={self._forecast_associations} forecasts={self._forecast_generated} '
                f'matched={self._forecast_matched} pending={len(self._forecast_queue)} '
                f'next_eta={eta:.2f}s truth_ids={len(self._gt_latest)} | {detail}'
            )
            self._forecast_tracks_seen = self._forecast_associations = 0
            self._forecast_generated = self._forecast_matched = 0
            self._last_error_log = now_sec

    def _track_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        frame_id = str(data.get('frame_id', 'odom'))
        tracks = data.get('tracks', [])
        stamp = self.get_clock().now().to_msg()

        tf_params = None
        if self.clip_to_static_map and self._occ_grid is not None:
            try:
                tf_mo = self.tf_buffer.lookup_transform(
                    self.map_frame, frame_id, Time(), timeout=Duration(seconds=0.03)
                )
                yaw = quat_to_yaw(tf_mo.transform.rotation)
                tf_params = (
                    tf_mo.transform.translation.x,
                    tf_mo.transform.translation.y,
                    math.cos(yaw),
                    math.sin(yaw),
                )
            except TransformException:
                tf_params = None

        pred_pts: List[Tuple[float, float, float, float]] = []
        forecast_points = []
        n_steps = max(1, int(round(self.horizon_sec / max(self.dt_step, 0.05))))

        for tr in tracks:
            self._forecast_tracks_seen += 1
            if int(tr.get('hits', 0)) < self.min_hits:
                continue
            if float(tr.get('missed_sec', 0.0)) > self.max_missed_sec:
                continue

            x = float(tr['x'])
            y = float(tr['y'])
            vx = float(tr['vx'])
            vy = float(tr['vy'])
            speed = math.hypot(vx, vy)
            if speed < self.min_predict_speed:
                continue
            if speed > self.max_predict_speed:
                scale = self.max_predict_speed / speed
                vx *= scale
                vy *= scale

            rad = max(float(tr.get('radius', self.min_radius)), self.min_radius)
            px, py = x, y
            reflected = False
            for step_i in range(1, n_steps + 1):
                t = step_i * self.dt_step
                nx = px + vx * self.dt_step
                ny = py + vy * self.dt_step
                blocked = self._is_static_wall(nx, ny, tf_params)
                if blocked and self.motion_model == 'linear':
                    # Preserve the original constant-velocity baseline behavior.
                    break
                if blocked:
                    x_clear = not self._is_static_wall(nx, py, tf_params)
                    y_clear = not self._is_static_wall(px, ny, tf_params)
                    if x_clear and not y_clear:
                        vy = -vy
                    elif y_clear and not x_clear:
                        vx = -vx
                    else:
                        # Corner or thick-wall contact: reflect both components.
                        vx, vy = -vx, -vy
                    reflected = True
                    nx = px + vx * self.dt_step
                    ny = py + vy * self.dt_step
                    if self._is_static_wall(nx, ny, tf_params):
                        continue
                px, py = nx, ny
                # Imminent future (<= 0.6 s) gets INSCRIBED cost (253) so MPPI CostCritic rejects collisions;
                # longer lookahead decays smoothly (220 -> cost_far) for proactive routing without blocking gaps.
                if t <= 0.61:
                    cost = 253.0
                else:
                    frac = min(1.0, (t - 0.6) / max(self.horizon_sec - 0.6, 1e-3))
                    cost = 220.0 + frac * (self.cost_far - 220.0)
                point_radius = rad
                if reflected:
                    point_radius += self.bounce_radius_inflation
                pred_pts.append((px, py, point_radius, cost))
                if abs(t - 0.5) <= self.dt_step / 2 or abs(t - 1.0) <= self.dt_step / 2 or abs(t - 1.5) <= self.dt_step / 2:
                    forecast_points.append((t, px, py))

            # Associate the current estimate with a simulator obstacle only for evaluation.
            # This association never affects the online forecast or costmap.
            if self._gt_latest and tf_params is not None and forecast_points:
                tx, ty, c, s = tf_params
                mx = tx + x * c - y * s
                my = ty + x * s + y * c
                gt_id, gt_dist = min(
                    ((gid, math.hypot(mx - gx, my - gy)) for gid, (gx, gy) in self._gt_latest.items()),
                    key=lambda item: item[1], default=(None, float('inf'))
                )
                if gt_id is not None and gt_dist < 0.45:
                    self._forecast_associations += 1
                    stamp_sec = float(data.get('stamp_sec', 0.0))
                    for t, fx, fy in forecast_points:
                        fmx = tx + fx * c - fy * s
                        fmy = ty + fx * s + fy * c
                        horizon = round(t * 2.0) / 2.0
                        # Anchor evaluation to latest observed simulator timestamp to
                        # avoid systematic forecast/ground-truth callback latency skew.
                        target_sec = max(stamp_sec, self._gt_latest_stamp) + t
                        self._forecast_queue.append((target_sec, gt_id, horizon, fmx, fmy))
                        self._forecast_generated += 1

        self.cloud_pub.publish(make_pointcloud2(frame_id, stamp, pred_pts))
        self._publish_markers(frame_id, stamp, pred_pts)

    def _publish_markers(
        self,
        frame_id: str,
        stamp,
        pred_pts: List[Tuple[float, float, float, float]],
    ) -> None:
        markers = MarkerArray()
        clear = Marker()
        clear.header.frame_id = frame_id
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for idx, (px, py, rad, cost) in enumerate(pred_pts):
            m = Marker()
            m.header.frame_id = frame_id
            m.header.stamp = stamp
            m.ns = 'predicted_horizon'
            m.id = idx
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = px
            m.pose.position.y = py
            m.pose.position.z = 0.08
            m.pose.orientation.w = 1.0
            m.scale.x = 2.0 * rad
            m.scale.y = 2.0 * rad
            m.scale.z = 0.16
            norm_c = max(0.0, min(1.0, (cost - self.cost_far) / max(self.cost_near - self.cost_far, 1.0)))
            m.color.r = 0.85
            m.color.g = 0.10
            m.color.b = 0.95
            m.color.a = 0.25 + 0.55 * norm_c
            markers.markers.append(m)

        self.marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstaclePredictorNode()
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
