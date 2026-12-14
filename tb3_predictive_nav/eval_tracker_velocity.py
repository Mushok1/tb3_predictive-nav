#!/usr/bin/env python3
"""Week 5 Gate Grader: measure simulated Kalman tracker velocity error against ground truth.

Subscribes to:
  - /tracked_obstacles/json     (odom frame)
  - /sim_obstacles/ground_truth (map frame)
Transforms tracked positions & velocities into `map` via TF2, matches each track
to its nearest ground-truth cylinder, logs CSV, and checks the Week 5 Gate
(mean velocity error < 0.05 m/s).
"""

import argparse
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, List

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from tb3_predictive_nav.paths import pkg_src_dir


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TrackerVelocityEvaluator(Node):
    def __init__(self, target_samples: int, max_match_dist: float, min_hits: int) -> None:
        super().__init__('eval_tracker_velocity')
        self.target_samples = target_samples
        self.max_match_dist = max_match_dist
        self.min_hits = min_hits

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self._latest_gt: List[Dict] = []
        self.samples: List[Dict] = []
        self.done = False

        self.create_subscription(String, '/sim_obstacles/ground_truth', self._gt_cb, 10)
        self.create_subscription(String, '/tracked_obstacles/json', self._trk_cb, 10)

    def _gt_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self._latest_gt = data.get('obstacles', [])
        except json.JSONDecodeError:
            pass

    def _trk_cb(self, msg: String) -> None:
        if self.done or not self._latest_gt:
            return
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        frame_id = str(data.get('frame_id', 'odom'))
        stamp_sec = float(data.get('stamp_sec', 0.0))
        tracks = data.get('tracks', [])
        if not tracks:
            return

        try:
            tf_map_trk = self.tf_buffer.lookup_transform(
                'map', frame_id, Time(), timeout=Duration(seconds=0.05)
            )
        except TransformException:
            return

        tx = tf_map_trk.transform.translation.x
        ty = tf_map_trk.transform.translation.y
        yaw = quat_to_yaw(tf_map_trk.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)

        for tr in tracks:
            if int(tr.get('hits', 0)) < self.min_hits:
                continue
            ox, oy = float(tr['x']), float(tr['y'])
            ovx, ovy = float(tr['vx']), float(tr['vy'])

            mx = tx + ox * c - oy * s
            my = ty + ox * s + oy * c
            mvx = ovx * c - ovy * s
            mvy = ovx * s + ovy * c

            best_gt = None
            best_d = self.max_match_dist
            for gt in self._latest_gt:
                d = math.hypot(mx - float(gt['x']), my - float(gt['y']))
                if d < best_d:
                    best_d = d
                    best_gt = gt

            if best_gt is None:
                continue

            gvx, gvy = float(best_gt['vx']), float(best_gt['vy'])
            vel_err = math.hypot(mvx - gvx, mvy - gvy)
            speed_err = abs(math.hypot(mvx, mvy) - math.hypot(gvx, gvy))

            self.samples.append({
                'stamp_sec': round(stamp_sec, 3),
                'track_id': int(tr['id']),
                'gt_id': str(best_gt['id']),
                'hits': int(tr['hits']),
                'pos_err_m': round(best_d, 4),
                'est_vx': round(mvx, 4),
                'est_vy': round(mvy, 4),
                'gt_vx': round(gvx, 4),
                'gt_vy': round(gvy, 4),
                'vel_err_mps': round(vel_err, 4),
                'speed_err_mps': round(speed_err, 4),
            })

            if len(self.samples) % 20 == 0:
                recent = [r['vel_err_mps'] for r in self.samples[-20:]]
                self.get_logger().info(
                    f'Collected {len(self.samples)}/{self.target_samples} samples | '
                    f'recent mean vel_err = {float(np.mean(recent)):.4f} m/s'
                )

            if len(self.samples) >= self.target_samples:
                self.done = True
                return


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Evaluate Kalman tracker velocity error vs ground truth.')
    parser.add_argument('--samples', type=int, default=100,
                        help='Number of matched track samples to collect (default: 100)')
    parser.add_argument('--timeout', type=float, default=45.0,
                        help='Max wall-clock seconds to wait (default: 45.0)')
    parser.add_argument('--max-match-dist', type=float, default=0.40,
                        help='Max position distance (m) to match track to ground truth')
    parser.add_argument('--min-hits', type=int, default=5,
                        help='Minimum track hits before scoring velocity (default: 5)')
    parser.add_argument('--out', default='', help='Optional CSV output path')
    parsed, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = TrackerVelocityEvaluator(
        target_samples=parsed.samples,
        max_match_dist=parsed.max_match_dist,
        min_hits=parsed.min_hits,
    )

    deadline = time.monotonic() + parsed.timeout
    try:
        node.get_logger().info(
            f'Waiting for {parsed.samples} matched tracker samples (min_hits={parsed.min_hits})...'
        )
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        samples = list(node.samples)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if not samples:
        print('No matched tracker samples collected. Make sure detector, tracker, and moving_obstacles are running.')
        return

    vel_errs = np.array([s['vel_err_mps'] for s in samples], dtype=np.float64)
    pos_errs = np.array([s['pos_err_m'] for s in samples], dtype=np.float64)
    mean_v = float(np.mean(vel_errs))
    median_v = float(np.median(vel_errs))
    p90_v = float(np.percentile(vel_errs, 90))
    mean_p = float(np.mean(pos_errs))

    if parsed.out:
        out_path = Path(parsed.out)
    else:
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        out_path = pkg_src_dir() / 'results' / f'tracker_vel_{ts}.csv'
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(samples[0].keys()))
        writer.writeheader()
        writer.writerows(samples)

    print('\n' + '=' * 62)
    print(f'Matched samples:      {len(samples)}')
    print(f'Mean position error:  {mean_p:.4f} m')
    print(f'Mean velocity error:  {mean_v:.4f} m/s  (median={median_v:.4f}, p90={p90_v:.4f})')
    print(f'Week 5 Velocity Gate (< 0.05 m/s): {"PASSED" if mean_v < 0.05 else "NOT YET"}')
    print(f'CSV saved: {out_path}')
    print('=' * 62)


if __name__ == '__main__':
    main()
