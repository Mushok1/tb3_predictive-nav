#!/usr/bin/env python3
"""Week 5: Multi-obstacle tracker using Nearest-Neighbour matching + Constant-Velocity Kalman Filter.

Subscribes to /detected_obstacles/json (odom-frame DBSCAN clusters from Week 4),
tracks each dynamic obstacle's [x, y, vx, vy] state with a 2D CV Kalman filter,
and publishes:
  - /tracked_obstacles/json    (std_msgs/String JSON for Week 6 predictor & velocity grader)
  - /tracked_obstacles/markers (visualization_msgs/MarkerArray with velocity arrows for RViz)
"""

import json
import math
from typing import Dict, List, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class KalmanTrack2D:
    """2D constant-velocity Kalman filter: state = [x, y, vx, vy]^T."""

    def __init__(
        self,
        track_id: int,
        x: float,
        y: float,
        radius: float,
        stamp_sec: float,
        meas_std: float = 0.025,
        accel_std: float = 0.25,
        max_init_speed: float = 0.60,
    ) -> None:
        self.id = track_id
        self.radius = radius
        self.meas_std = meas_std
        self.accel_std = accel_std
        self.max_init_speed = max_init_speed

        self.state = np.array([x, y, 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([0.05, 0.05, 0.25, 0.25]).astype(np.float64)
        self.H = np.array(
            [[1.0, 0.0, 0.0, 0.0],
             [0.0, 1.0, 0.0, 0.0]],
            dtype=np.float64,
        )
        self.R = np.diag([meas_std * meas_std, meas_std * meas_std]).astype(np.float64)

        self.created_sec = stamp_sec
        self.last_predict_sec = stamp_sec
        self.last_update_sec = stamp_sec
        self.first_z = (x, y, stamp_sec)
        self.hits = 1
        self.misses = 0

    def predict(self, stamp_sec: float) -> None:
        dt = stamp_sec - self.last_predict_sec
        if dt <= 0.0:
            return
        # Cap huge time jumps (e.g. bag loop restart)
        if dt > 2.0:
            self.last_predict_sec = stamp_sec
            return

        F = np.array(
            [[1.0, 0.0, dt, 0.0],
             [0.0, 1.0, 0.0, dt],
             [0.0, 0.0, 1.0, 0.0],
             [0.0, 0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        # Continuous white-noise acceleration process covariance
        q = self.accel_std * self.accel_std
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt
        Q = q * np.array(
            [[0.25 * dt4, 0.0, 0.5 * dt3, 0.0],
             [0.0, 0.25 * dt4, 0.0, 0.5 * dt3],
             [0.5 * dt3, 0.0, dt2, 0.0],
             [0.0, 0.5 * dt3, 0.0, dt2]],
            dtype=np.float64,
        )

        self.state = F @ self.state
        self.P = F @ self.P @ F.T + Q
        self.last_predict_sec = stamp_sec

    def update(self, mx: float, my: float, radius: float, stamp_sec: float) -> None:
        self.hits += 1
        self.misses = 0
        self.radius = 0.7 * self.radius + 0.3 * radius

        # Two-point velocity bootstrap on 2nd hit eliminates zero-velocity startup lag
        if self.hits == 2:
            dt = stamp_sec - self.first_z[2]
            if 0.02 <= dt <= 1.0:
                vx = (mx - self.first_z[0]) / dt
                vy = (my - self.first_z[1]) / dt
                spd = math.hypot(vx, vy)
                if spd > self.max_init_speed:
                    scale = self.max_init_speed / spd
                    vx *= scale
                    vy *= scale
                self.state = np.array([mx, my, vx, vy], dtype=np.float64)
                self.P = np.diag([
                    self.meas_std ** 2,
                    self.meas_std ** 2,
                    (2.0 * self.meas_std / dt) ** 2,
                    (2.0 * self.meas_std / dt) ** 2,
                ]).astype(np.float64)
                self.last_update_sec = stamp_sec
                return

        z = np.array([mx, my], dtype=np.float64)
        y = z - (self.H @ self.state)
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)

        self.state = self.state + K @ y
        I_KH = np.eye(4, dtype=np.float64) - K @ self.H
        # Joseph form preserves symmetry and positive-definiteness
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
        self.last_update_sec = stamp_sec

    @property
    def x(self) -> float:
        return float(self.state[0])

    @property
    def y(self) -> float:
        return float(self.state[1])

    @property
    def vx(self) -> float:
        return float(self.state[2])

    @property
    def vy(self) -> float:
        return float(self.state[3])

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


def match_nearest_neighbour(
    tracks: List[KalmanTrack2D],
    detections: List[Dict],
    max_dist: float,
) -> Tuple[List[Tuple[int, int]], List[int], List[int]]:
    """Greedy globally-nearest-neighbour matching between tracks and detections."""
    if not tracks or not detections:
        return [], list(range(len(tracks))), list(range(len(detections)))

    pairs: List[Tuple[float, int, int]] = []
    for ti, tr in enumerate(tracks):
        for di, det in enumerate(detections):
            d = math.hypot(tr.x - float(det['x']), tr.y - float(det['y']))
            if d <= max_dist:
                pairs.append((d, ti, di))

    pairs.sort(key=lambda item: item[0])
    used_t = set()
    used_d = set()
    matches: List[Tuple[int, int]] = []
    for _, ti, di in pairs:
        if ti not in used_t and di not in used_d:
            used_t.add(ti)
            used_d.add(di)
            matches.append((ti, di))

    unmatched_t = [i for i in range(len(tracks)) if i not in used_t]
    unmatched_d = [i for i in range(len(detections)) if i not in used_d]
    return matches, unmatched_t, unmatched_d


class ObstacleTrackerNode(Node):
    def __init__(self) -> None:
        super().__init__('obstacle_tracker')

        self.declare_parameter('max_assoc_dist', 0.45)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('max_missed_sec', 0.70)
        self.declare_parameter('meas_std', 0.025)
        self.declare_parameter('accel_std', 0.25)
        self.declare_parameter('max_tracks', 12)
        self.declare_parameter('min_moving_speed', 0.02)

        self.max_assoc_dist = float(self.get_parameter('max_assoc_dist').value)
        self.min_hits = int(self.get_parameter('min_hits').value)
        self.max_missed_sec = float(self.get_parameter('max_missed_sec').value)
        self.meas_std = float(self.get_parameter('meas_std').value)
        self.accel_std = float(self.get_parameter('accel_std').value)
        self.max_tracks = int(self.get_parameter('max_tracks').value)
        self.min_moving_speed = float(self.get_parameter('min_moving_speed').value)

        self._next_id = 1
        self._tracks: List[KalmanTrack2D] = []
        self._last_stamp = None

        self.create_subscription(String, '/detected_obstacles/json', self._det_cb, 10)
        self.json_pub = self.create_publisher(String, '/tracked_obstacles/json', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/tracked_obstacles/markers', 10)

        self.get_logger().info(
            f'ObstacleTracker ready | max_assoc={self.max_assoc_dist:.2f}m | '
            f'min_hits={self.min_hits} | max_missed={self.max_missed_sec:.2f}s | '
            f'meas_std={self.meas_std:.3f} | accel_std={self.accel_std:.2f}'
        )

    def _det_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        stamp_sec = float(data.get('stamp_sec', 0.0))
        frame_id = str(data.get('frame_id', 'odom'))
        clusters = data.get('clusters', [])

        # Handle ros2 bag --loop timestamp wrap-around cleanly
        if self._last_stamp is not None and stamp_sec < self._last_stamp - 0.5:
            self._tracks.clear()
        self._last_stamp = stamp_sec

        # 1. Predict all active tracks forward to current scan timestamp
        for tr in self._tracks:
            tr.predict(stamp_sec)

        # 2. Nearest-neighbour association
        matches, unmatched_t, unmatched_d = match_nearest_neighbour(
            self._tracks, clusters, self.max_assoc_dist
        )

        for ti, di in matches:
            det = clusters[di]
            self._tracks[ti].update(
                float(det['x']),
                float(det['y']),
                float(det.get('radius', 0.08)),
                stamp_sec,
            )

        for ti in unmatched_t:
            self._tracks[ti].misses += 1

        # 3. Spawn new tracks for unmatched detections
        for di in unmatched_d:
            if len(self._tracks) >= self.max_tracks:
                break
            det = clusters[di]
            self._tracks.append(
                KalmanTrack2D(
                    track_id=self._next_id,
                    x=float(det['x']),
                    y=float(det['y']),
                    radius=float(det.get('radius', 0.08)),
                    stamp_sec=stamp_sec,
                    meas_std=self.meas_std,
                    accel_std=self.accel_std,
                )
            )
            self._next_id += 1

        # 4. Prune expired tracks
        self._tracks = [
            tr for tr in self._tracks
            if (stamp_sec - tr.last_update_sec) <= self.max_missed_sec
        ]

        # 5. Publish confirmed tracks
        confirmed = [tr for tr in self._tracks if tr.hits >= self.min_hits]
        self._publish(stamp_sec, frame_id, confirmed)

    def _publish(self, stamp_sec: float, frame_id: str, tracks: List[KalmanTrack2D]) -> None:
        payload = {
            'stamp_sec': stamp_sec,
            'frame_id': frame_id,
            'tracks': [
                {
                    'id': tr.id,
                    'x': round(tr.x, 4),
                    'y': round(tr.y, 4),
                    'vx': round(tr.vx, 4),
                    'vy': round(tr.vy, 4),
                    'speed': round(tr.speed, 4),
                    # distance from where the track was first seen: static objects with LiDAR jitter
                    # stay within a few cm, a walking person covers 0.2 m in < 0.5 s
                    'travel': round(math.hypot(tr.x - tr.first_z[0], tr.y - tr.first_z[1]), 4),
                    'radius': round(tr.radius, 4),
                    'hits': tr.hits,
                    'missed_sec': round(max(0.0, stamp_sec - tr.last_update_sec), 3),
                }
                for tr in tracks
            ],
        }
        jmsg = String()
        jmsg.data = json.dumps(payload)
        self.json_pub.publish(jmsg)

        # RViz markers
        stamp_msg = self.get_clock().now().to_msg()
        markers = MarkerArray()
        clear = Marker()
        clear.header.frame_id = frame_id
        clear.header.stamp = stamp_msg
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for tr in tracks:
            cyl = Marker()
            cyl.header.frame_id = frame_id
            cyl.header.stamp = stamp_msg
            cyl.ns = 'tracked_obstacles'
            cyl.id = tr.id
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = tr.x
            cyl.pose.position.y = tr.y
            cyl.pose.position.z = 0.22
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 2.0 * tr.radius
            cyl.scale.y = 2.0 * tr.radius
            cyl.scale.z = 0.44
            cyl.color.r = 1.0
            cyl.color.g = 0.55
            cyl.color.b = 0.0
            cyl.color.a = 0.85
            markers.markers.append(cyl)

            if tr.speed >= self.min_moving_speed:
                arrow = Marker()
                arrow.header.frame_id = frame_id
                arrow.header.stamp = stamp_msg
                arrow.ns = 'tracked_velocities'
                arrow.id = tr.id
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.pose.position.x = tr.x
                arrow.pose.position.y = tr.y
                arrow.pose.position.z = 0.46
                yaw = math.atan2(tr.vy, tr.vx)
                arrow.pose.orientation.z = math.sin(yaw / 2.0)
                arrow.pose.orientation.w = math.cos(yaw / 2.0)
                arrow.scale.x = max(tr.speed * 2.0, 0.06)  # 2-second projected vector
                arrow.scale.y = 0.045
                arrow.scale.z = 0.045
                arrow.color.r = 1.0
                arrow.color.g = 0.95
                arrow.color.b = 0.0
                arrow.color.a = 0.95
                markers.markers.append(arrow)

            txt = Marker()
            txt.header.frame_id = frame_id
            txt.header.stamp = stamp_msg
            txt.ns = 'tracked_labels'
            txt.id = tr.id
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = tr.x
            txt.pose.position.y = tr.y
            txt.pose.position.z = 0.60
            txt.scale.z = 0.12
            txt.color.r = 1.0
            txt.color.g = 0.95
            txt.color.b = 0.3
            txt.color.a = 1.0
            txt.text = f'T{tr.id} {tr.speed:.2f}m/s'
            markers.markers.append(txt)

        self.marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleTrackerNode()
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
