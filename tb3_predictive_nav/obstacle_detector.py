#!/usr/bin/env python3
"""Week 4: Dynamic obstacle detector from 2D LaserScan.

Pipeline:
  1. Transform valid /scan points into the `odom` frame via TF2, using the pose at the scan's own time.
  2. Drop everything that has not moved (`motion_check`), by comparing with the scans 1 s and 2 s ago:
       spot was EMPTY then     -> the object moved there: keep
       spot was OCCUPIED then  -> it is still standing there (wall, box): drop
       spot was HIDDEN then    -> keep only an object that is fully in view; the tracker's speed / travel
                                  limits decide. A wall sticking out from behind something is cut off on
                                  one side, and its visible part slides along as the robot drives: drop
     Needs no map (works in unknown environments).
  3. Subtract mapped static walls & fixed obstacles using a dilated /map occupancy mask.
  4. Cluster remaining dynamic points using DBSCAN (or Week 4 fallback: distance threshold).
  5. Publish RViz markers (/detected_obstacles/markers), PoseArray (/detected_obstacles/centroids),
     and JSON (/detected_obstacles/json) for Week 5 Kalman tracking.
"""

import json
import math
import time
from collections import deque
from typing import List, NamedTuple, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def dbscan_2d(points: np.ndarray, eps: float, min_samples: int) -> np.ndarray:
    """Exact 2D DBSCAN returning integer cluster labels (-1 = noise) for shape (N, 2) points."""
    n = points.shape[0]
    if n == 0:
        return np.empty((0,), dtype=np.int32)

    # Vectorized pairwise squared distance matrix (fast for N <= ~500 LiDAR points)
    diff = points[:, None, :] - points[None, :, :]
    dist_sq = np.einsum('ijk,ijk->ij', diff, diff)
    eps_sq = eps * eps

    labels = np.full(n, -2, dtype=np.int32)  # -2 = unvisited, -1 = noise
    cluster_id = 0

    for i in range(n):
        if labels[i] != -2:
            continue
        neighbors = np.flatnonzero(dist_sq[i] <= eps_sq)
        if neighbors.size < min_samples:
            labels[i] = -1
            continue

        labels[i] = cluster_id
        queue = list(neighbors)
        q_idx = 0
        while q_idx < len(queue):
            pt = queue[q_idx]
            q_idx += 1
            if labels[pt] == -1:
                labels[pt] = cluster_id
            elif labels[pt] != -2:
                continue
            else:
                labels[pt] = cluster_id
                pt_neighbors = np.flatnonzero(dist_sq[pt] <= eps_sq)
                if pt_neighbors.size >= min_samples:
                    queue.extend(pt_neighbors.tolist())
        cluster_id += 1

    return labels


def threshold_cluster_2d(points: np.ndarray, jump_dist: float, min_samples: int) -> np.ndarray:
    """Week 4 fallback: simple sequential distance-threshold clustering (scan-ordered points)."""
    n = points.shape[0]
    if n == 0:
        return np.empty((0,), dtype=np.int32)

    raw_clusters: List[List[int]] = [[0]]
    for i in range(1, n):
        if float(np.linalg.norm(points[i] - points[i - 1])) <= jump_dist:
            raw_clusters[-1].append(i)
        else:
            raw_clusters.append([i])

    # Wrap-around check for 360-degree LiDAR seam
    if len(raw_clusters) > 1:
        if float(np.linalg.norm(points[0] - points[-1])) <= jump_dist:
            raw_clusters[0] = raw_clusters[-1] + raw_clusters[0]
            raw_clusters.pop()

    labels = np.full(n, -1, dtype=np.int32)
    cid = 0
    for idxs in raw_clusters:
        if len(idxs) >= min_samples:
            labels[idxs] = cid
            cid += 1
    return labels


class PastScan(NamedTuple):
    """A scan kept for the motion check: sensor pose in odom, turn rate, and ranges (NaN = no return)."""
    t: float
    x: float
    y: float
    yaw: float
    w: float
    ranges: np.ndarray
    a_min: float
    a_inc: float


def compare_with_past(points: np.ndarray, past: PastScan, margin: float, pad_rad: float):
    """Per point: was this spot (empty, occupied) when `past` was taken? Neither = hidden or no return.

    Empty: `past` looked straight through it, i.e. the closest return within +-pad_rad of its bearing lies
    at least `margin` behind it. Occupied: a return within +-pad_rad lies within `margin` of its distance.
    """
    dx, dy = points[:, 0] - past.x, points[:, 1] - past.y
    dist = np.hypot(dx, dy)
    centre = np.rint((np.arctan2(dy, dx) - past.yaw - past.a_min) / past.a_inc).astype(np.int64)
    pad = max(1, int(math.ceil(pad_rad / past.a_inc)))
    near = past.ranges[(centre[:, None] + np.arange(-pad, pad + 1)) % past.ranges.size]
    closest = np.min(np.where(np.isnan(near), np.inf, near), axis=1)
    empty = np.isfinite(closest) & (closest > dist + margin)
    with np.errstate(invalid='ignore'):
        occupied = np.any(np.abs(near - dist[:, None]) <= margin, axis=1)
    return empty, occupied


def scan_segments(points: np.ndarray, beams: np.ndarray, n_beams: int, a_inc: float, ranges: np.ndarray) -> np.ndarray:
    """Label runs of neighbouring beams that hit one continuous surface (scan-ordered points)."""
    n = points.shape[0]
    if n == 0:
        return np.empty((0,), dtype=np.int64)
    step = np.hypot(*(points - np.roll(points, 1, axis=0)).T)
    gap = (beams - np.roll(beams, 1)) % n_beams
    limit = 0.05 + 2.0 * a_inc * np.minimum(ranges, np.roll(ranges, 1))
    new_seg = (step > limit) | (gap > 3)
    labels = np.cumsum(new_seg)
    if not new_seg[0]:                     # first and last beam are neighbours: one surface across the seam
        labels[labels == labels[-1]] = labels[0]
    return labels


def dilate_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Binary morphological dilation with a circular structuring element of radius_cells."""
    if radius_cells <= 0:
        return mask.copy()
    h, w = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    r2 = radius_cells * radius_cells
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy > r2:
                continue
            y0_src = max(0, -dy)
            y1_src = min(h, h - dy)
            x0_src = max(0, -dx)
            x1_src = min(w, w - dx)
            out[y0_src + dy:y1_src + dy, x0_src + dx:x1_src + dx] |= mask[y0_src:y1_src, x0_src:x1_src]
    return out


class ObstacleDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__('obstacle_detector')

        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('use_static_map', True)
        self.declare_parameter('wall_clearance_m', 0.16)
        self.declare_parameter('occupied_threshold', 50)
        self.declare_parameter('min_scan_range', 0.14)
        self.declare_parameter('max_scan_range', 3.2)
        self.declare_parameter('method', 'dbscan')  # 'dbscan' or 'threshold' (Week 4 fallback)
        self.declare_parameter('dbscan_eps', 0.20)
        self.declare_parameter('dbscan_min_samples', 3)
        self.declare_parameter('max_cluster_diameter', 0.65)
        self.declare_parameter('radial_offset_m', 0.04)
        # Motion check (see module docstring)
        self.declare_parameter('motion_check', True)          # False = old behaviour: every cluster is tracked
        self.declare_parameter('motion_lookback_sec', [1.0, 2.0])
        self.declare_parameter('motion_margin_m', 0.10)       # range difference that counts as a change
        self.declare_parameter('motion_pad_deg', 2.0)         # bearing tolerance (pose error, beam spacing)
        self.declare_parameter('motion_min_fraction', 0.3)    # share of an object's points that decides
        self.declare_parameter('scan_skew_sec', 0.1)          # one LiDAR turn; widens the tolerance when turning
        self.declare_parameter('tf_wait_sec', 0.25)           # wait this long for the pose at the scan's time

        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.use_static_map = bool(self.get_parameter('use_static_map').value)
        self.wall_clearance_m = float(self.get_parameter('wall_clearance_m').value)
        self.occupied_threshold = int(self.get_parameter('occupied_threshold').value)
        self.min_scan_range = float(self.get_parameter('min_scan_range').value)
        self.max_scan_range = float(self.get_parameter('max_scan_range').value)
        self.method = str(self.get_parameter('method').value).strip().lower()
        self.dbscan_eps = float(self.get_parameter('dbscan_eps').value)
        self.dbscan_min_samples = int(self.get_parameter('dbscan_min_samples').value)
        self.max_cluster_diameter = float(self.get_parameter('max_cluster_diameter').value)
        self.radial_offset_m = float(self.get_parameter('radial_offset_m').value)

        self.motion_check = bool(self.get_parameter('motion_check').value)
        self.motion_lookback = [float(v) for v in self.get_parameter('motion_lookback_sec').value]
        self.motion_margin = float(self.get_parameter('motion_margin_m').value)
        self.motion_pad = math.radians(float(self.get_parameter('motion_pad_deg').value))
        self.motion_min_fraction = float(self.get_parameter('motion_min_fraction').value)
        self.scan_skew = float(self.get_parameter('scan_skew_sec').value)
        self.tf_wait = float(self.get_parameter('tf_wait_sec').value)
        self._history: deque = deque()
        self._pending: deque = deque(maxlen=5)

        # Static map state
        self._map_mask = None
        self._map_resolution = 0.05
        self._map_origin_x = 0.0
        self._map_origin_y = 0.0
        self._map_width = 0
        self._map_height = 0
        self._warned_no_map = False
        self._warned_no_tf = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

        self.marker_pub = self.create_publisher(MarkerArray, '/detected_obstacles/markers', 10)
        self.pose_pub = self.create_publisher(PoseArray, '/detected_obstacles/centroids', 10)
        self.json_pub = self.create_publisher(String, '/detected_obstacles/json', 10)

        # Scans wait here until the pose at their own time has arrived (wall clock: independent of /clock rate)
        self.create_timer(0.02, self._process_pending, clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.get_logger().info(
            f'ObstacleDetector ready | method={self.method} | eps={self.dbscan_eps:.2f}m | '
            f'min_samples={self.dbscan_min_samples} | wall_clearance={self.wall_clearance_m:.2f}m | '
            f'motion_check={self.motion_check}'
        )

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._map_resolution = msg.info.resolution
        self._map_origin_x = msg.info.origin.position.x
        self._map_origin_y = msg.info.origin.position.y
        self._map_width = msg.info.width
        self._map_height = msg.info.height

        grid = np.array(msg.data, dtype=np.int16).reshape((self._map_height, self._map_width))
        occupied = grid >= self.occupied_threshold
        radius_cells = int(math.ceil(self.wall_clearance_m / max(self._map_resolution, 1e-4)))
        self._map_mask = dilate_mask(occupied, radius_cells)
        self._warned_no_map = False
        self.get_logger().info(
            f'Loaded static /map ({self._map_width}x{self._map_height}, res={self._map_resolution:.3f}m, '
            f'dilated {radius_cells} cells)'
        )

    def _filter_static_map(self, pts_odom: np.ndarray) -> np.ndarray:
        if not self.use_static_map or pts_odom.shape[0] == 0:
            return pts_odom
        if self._map_mask is None:
            if not self._warned_no_map:
                self.get_logger().warn('Waiting for /map to subtract static walls (passing all points meanwhile).')
                self._warned_no_map = True
            return pts_odom

        try:
            tf_map_odom = self.tf_buffer.lookup_transform(
                self.map_frame, self.odom_frame, Time(), timeout=Duration(seconds=0.05)
            )
        except TransformException:
            if not self._warned_no_tf:
                self.get_logger().warn(f'TF {self.map_frame} <- {self.odom_frame} unavailable; skipping map subtraction.')
                self._warned_no_tf = True
            return pts_odom

        self._warned_no_tf = False
        tx = tf_map_odom.transform.translation.x
        ty = tf_map_odom.transform.translation.y
        yaw = quat_to_yaw(tf_map_odom.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)

        mx = tx + pts_odom[:, 0] * c - pts_odom[:, 1] * s
        my = ty + pts_odom[:, 0] * s + pts_odom[:, 1] * c

        cols = np.floor((mx - self._map_origin_x) / self._map_resolution).astype(np.int32)
        rows = np.floor((my - self._map_origin_y) / self._map_resolution).astype(np.int32)

        in_bounds = (
            (cols >= 0) & (cols < self._map_width) &
            (rows >= 0) & (rows < self._map_height)
        )
        keep = np.zeros(pts_odom.shape[0], dtype=bool)
        if np.any(in_bounds):
            valid_idx = np.flatnonzero(in_bounds)
            is_wall = self._map_mask[rows[valid_idx], cols[valid_idx]]
            keep[valid_idx] = ~is_wall
        return pts_odom[keep]

    def _scan_cb(self, msg: LaserScan) -> None:
        self._pending.append((msg, time.monotonic()))
        self._process_pending()

    def _process_pending(self) -> None:
        """Process waiting scans in order, each with the robot pose at the moment it was taken.

        Using the newest pose instead swings every wall sideways while the robot turns.
        """
        while self._pending:
            msg, received = self._pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            if self.tf_buffer.can_transform(self.odom_frame, msg.header.frame_id, stamp):
                self._pending.popleft()
                self._process_scan(msg, stamp)
            elif time.monotonic() - received > self.tf_wait:
                self._pending.popleft()    # no pose for that moment: cannot tell what moved
                self.get_logger().warn(
                    f'No robot pose for the scan time within {self.tf_wait:.2f} s: scan skipped, moving obstacles '
                    'may be missed (slow network?)', throttle_duration_sec=5.0)
            else:
                return

    def _moving_points(self, pts: np.ndarray, beams: np.ndarray, ranges: np.ndarray, now: PastScan) -> np.ndarray:
        """Mask of the points on objects that moved, or that may have (see step 2 of the module docstring)."""
        n = pts.shape[0]
        empty, occupied = np.zeros(n, dtype=bool), np.zeros(n, dtype=bool)
        for lookback in self.motion_lookback:
            past = min(self._history, key=lambda h: abs(now.t - lookback - h.t), default=None)
            if past is None or abs(now.t - lookback - past.t) > 0.3 * lookback:
                continue
            pad = self.motion_pad + self.scan_skew * (abs(now.w) + abs(past.w))
            was_empty, was_occupied = compare_with_past(pts, past, self.motion_margin, pad)
            empty |= was_empty
            occupied |= was_occupied
        if np.count_nonzero(empty) > 0.5 * n:
            # Most of the room cannot have moved: the robot's own pose jumped (picked up, wheels slipped)
            self._history.clear()
            empty[:], occupied[:] = False, False

        labels = scan_segments(pts, beams, now.ranges.size, now.a_inc, ranges)
        keep = np.zeros(n, dtype=bool)
        for lab in np.unique(labels):
            idx = np.flatnonzero(labels == lab)
            need = max(2.0, self.motion_min_fraction * idx.size)
            if np.count_nonzero(empty[idx]) >= need:
                keep[idx] = True
            elif np.count_nonzero(occupied[idx]) < need and self._fully_in_view(idx, labels, beams, now.ranges):
                keep[idx] = True
        return keep

    @staticmethod
    def _fully_in_view(idx: np.ndarray, labels: np.ndarray, beams: np.ndarray, scan: np.ndarray) -> bool:
        """True if the beams next to both ends of a segment pass behind it (nothing in front cuts it off)."""
        first = idx[labels[idx - 1] != labels[idx]]
        last = idx[labels[(idx + 1) % labels.size] != labels[idx]]
        if first.size != 1 or last.size != 1:
            return False
        for end, side in ((beams[first[0]], -1), (beams[last[0]], 1)):
            beside = scan[(end + side) % scan.size]
            if beside < scan[end] + 0.05:      # NaN (no return) compares False: open space
                return False
        return True

    def _process_scan(self, msg: LaserScan, stamp: Time) -> None:
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = msg.angle_min + np.arange(ranges.size, dtype=np.float64) * msg.angle_increment
        r_min = max(self.min_scan_range, float(msg.range_min))
        r_max = min(self.max_scan_range, float(msg.range_max) if msg.range_max > 0.0 else self.max_scan_range)

        valid = np.isfinite(ranges) & (ranges >= r_min) & (ranges <= r_max)
        if not np.any(valid):
            self._publish_results(msg.header.stamp, np.empty((0, 2)), [])
            return

        r_valid = ranges[valid]
        a_valid = angles[valid]
        xs = r_valid * np.cos(a_valid)
        ys = r_valid * np.sin(a_valid)

        # 1. Transform /scan points into odom frame (pose at the scan's own time)
        try:
            tf_odom_scan = self.tf_buffer.lookup_transform(self.odom_frame, msg.header.frame_id, stamp)
        except TransformException:
            return

        tx = tf_odom_scan.transform.translation.x
        ty = tf_odom_scan.transform.translation.y
        yaw = quat_to_yaw(tf_odom_scan.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)

        ox = tx + xs * c - ys * s
        oy = ty + xs * s + ys * c
        pts_odom = np.column_stack((ox, oy))

        # 2. Drop everything that has not moved since the scans 1-2 s ago
        if self.motion_check:
            t = stamp.nanoseconds * 1e-9
            if self._history and t < self._history[-1].t:     # time jumped back (sim reset, bag loop)
                self._history.clear()
            w = 0.0
            if self._history:
                last = self._history[-1]
                turn = math.atan2(math.sin(yaw - last.yaw), math.cos(yaw - last.yaw))
                w = turn / max(t - last.t, 0.05)
            now = PastScan(t, tx, ty, yaw, w, np.where(valid, ranges, np.nan),
                           float(msg.angle_min), float(msg.angle_increment))
            pts_odom = pts_odom[self._moving_points(pts_odom, np.flatnonzero(valid), r_valid, now)]
            self._history.append(now)
            while t - self._history[0].t > 1.4 * max(self.motion_lookback):
                self._history.popleft()

        # 3. Subtract mapped static walls & fixed obstacles
        dyn_pts = self._filter_static_map(pts_odom)

        # 4. Cluster dynamic points (DBSCAN or Week 4 threshold fallback)
        if dyn_pts.shape[0] == 0:
            self._publish_results(msg.header.stamp, dyn_pts, [])
            return

        if self.method == 'threshold':
            labels = threshold_cluster_2d(dyn_pts, self.dbscan_eps, self.dbscan_min_samples)
        else:
            labels = dbscan_2d(dyn_pts, self.dbscan_eps, self.dbscan_min_samples)

        clusters: List[Tuple[float, float, float, int]] = []
        unique_ids = sorted(int(cid) for cid in set(labels.tolist()) if cid >= 0)
        for cid in unique_ids:
            cpts = dyn_pts[labels == cid]
            # Pairwise max span (diameter)
            span_diff = cpts[:, None, :] - cpts[None, :, :]
            diameter = float(np.sqrt(np.max(np.einsum('ijk,ijk->ij', span_diff, span_diff))))
            if diameter > self.max_cluster_diameter:
                continue

            cx = float(np.mean(cpts[:, 0]))
            cy = float(np.mean(cpts[:, 1]))

            # Radial front-arc offset: LiDAR only sees the near face of a cylinder/box
            if self.radial_offset_m > 0.0:
                vx = cx - tx
                vy = cy - ty
                norm = math.hypot(vx, vy)
                if norm > 1e-3:
                    cx += (vx / norm) * self.radial_offset_m
                    cy += (vy / norm) * self.radial_offset_m

            est_radius = max(0.5 * diameter, 0.07)
            clusters.append((cx, cy, est_radius, int(cpts.shape[0])))

        self._publish_results(msg.header.stamp, dyn_pts, clusters)

    def _publish_results(
        self,
        stamp,
        dyn_pts: np.ndarray,
        clusters: List[Tuple[float, float, float, int]],
    ) -> None:
        # 1. PoseArray of cluster centroids in odom frame
        pose_arr = PoseArray()
        pose_arr.header.frame_id = self.odom_frame
        pose_arr.header.stamp = stamp
        for cx, cy, _, _ in clusters:
            p = Pose()
            p.position.x = cx
            p.position.y = cy
            p.position.z = 0.0
            p.orientation.w = 1.0
            pose_arr.poses.append(p)
        self.pose_pub.publish(pose_arr)

        # 2. JSON payload for Week 5 Kalman tracker
        stamp_sec = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        payload = {
            'stamp_sec': stamp_sec,
            'frame_id': self.odom_frame,
            'clusters': [
                {
                    'x': round(cx, 4),
                    'y': round(cy, 4),
                    'radius': round(rad, 4),
                    'num_points': npts,
                }
                for cx, cy, rad, npts in clusters
            ],
        }
        jmsg = String()
        jmsg.data = json.dumps(payload)
        self.json_pub.publish(jmsg)

        # 3. RViz MarkerArray (DELETEALL prevents stale markers)
        markers = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.odom_frame
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        # Filtered dynamic LiDAR points (lime green)
        if dyn_pts.shape[0] > 0:
            pts_m = Marker()
            pts_m.header.frame_id = self.odom_frame
            pts_m.header.stamp = stamp
            pts_m.ns = 'dynamic_scan_points'
            pts_m.id = 0
            pts_m.type = Marker.POINTS
            pts_m.action = Marker.ADD
            pts_m.scale.x = 0.03
            pts_m.scale.y = 0.03
            pts_m.color.r = 0.2
            pts_m.color.g = 1.0
            pts_m.color.b = 0.2
            pts_m.color.a = 0.9
            pts_m.points = [Point(x=float(p[0]), y=float(p[1]), z=0.17) for p in dyn_pts]
            markers.markers.append(pts_m)

        # DBSCAN cluster cylinders + labels (bright cyan)
        for idx, (cx, cy, rad, npts) in enumerate(clusters):
            cyl = Marker()
            cyl.header.frame_id = self.odom_frame
            cyl.header.stamp = stamp
            cyl.ns = 'dbscan_clusters'
            cyl.id = idx
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = cx
            cyl.pose.position.y = cy
            cyl.pose.position.z = 0.20
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 2.0 * rad
            cyl.scale.y = 2.0 * rad
            cyl.scale.z = 0.40
            cyl.color.r = 0.0
            cyl.color.g = 0.9
            cyl.color.b = 1.0
            cyl.color.a = 0.80
            markers.markers.append(cyl)

            txt = Marker()
            txt.header.frame_id = self.odom_frame
            txt.header.stamp = stamp
            txt.ns = 'dbscan_labels'
            txt.id = idx
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = cx
            txt.pose.position.y = cy
            txt.pose.position.z = 0.50
            txt.scale.z = 0.12
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            txt.text = f'C{idx} ({npts}pts)'
            markers.markers.append(txt)

        self.marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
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
