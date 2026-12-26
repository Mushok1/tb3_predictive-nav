#!/usr/bin/env python3
"""Offline check: does the perception chain mistake walls / boxes for MOVING obstacles?

Ray-casts LiDAR scans in the wide-gap arena while a scripted robot drives through it, and feeds them to
the real ObstacleDetectorNode and ObstacleTrackerNode (no Gazebo, no Nav2, isolated ROS domains; the
scenarios run in parallel, under 1 min on 4 cores). A track counts as "moving" exactly when the predictor / safety filter would use it on the robot
(speed >= 0.08 m/s, travel >= 0.2 m, and the tracker's own 'moving' flag when it publishes one).

  phantom  = share of scans with at least one "moving" track that is not a real moving cylinder
  seen     = share of scans in which a visible, moving cylinder is reported as moving (near = within 1 m)
  delay    = median time from a cylinder becoming visible to it being reported as moving

  nice -n 19 taskset -c 0-3 python3 scripts/test_wall_tracks.py [--off] [--travel 0.2]
"""

import argparse
import json
import math
import multiprocessing
import os
import statistics

os.environ['ROS_LOCALHOST_ONLY'] = '1'
for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ[_v] = '1'

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

from tb3_predictive_nav.moving_obstacles import GAPS_WIDE_BOXES  # noqa: E402
from tb3_predictive_nav.obstacle_detector import ObstacleDetectorNode  # noqa: E402
from tb3_predictive_nav.obstacle_tracker import ObstacleTrackerNode  # noqa: E402

WALL = 1.5            # inner face of the outer walls
CYL_R = 0.08
LIDAR_X = -0.032      # base_footprint -> base_scan
N_BEAMS = 360
MIN_SPEED, MIN_TRAVEL, MIN_HITS, MAX_MISSED = 0.08, 0.20, 3, 0.40   # robot launch defaults
WAYPOINTS = [(-0.68, -0.55), (-0.68, 0.55), (0.36, 0.5), (0.36, -0.55), (0.25, -1.15), (1.2, -1.2),
             (1.2, -0.4), (0.36, -0.45), (0.36, 0.5), (1.2, 0.55), (1.15, 1.2), (0.45, 1.2), (0.36, 0.5),
             (-0.68, 0.5), (-1.2, 1.2), (-0.68, 0.55), (-0.68, -0.55), (-1.1, -1.1)]


def segments():
    s = [(-WALL, -WALL, WALL, -WALL), (WALL, -WALL, WALL, WALL), (WALL, WALL, -WALL, WALL), (-WALL, WALL, -WALL, -WALL)]
    for cx, cy, sx, sy in GAPS_WIDE_BOXES:
        x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
        s += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
    return np.array(s, dtype=float)


SEGS = segments()


def cast(px, py, yaw, cyls):
    """Ranges of all beams plus, per beam, the index of the cylinder hit (-1 = wall / box)."""
    a = yaw + np.arange(N_BEAMS) * 2 * math.pi / N_BEAMS
    dx, dy = np.cos(a)[:, None], np.sin(a)[:, None]
    x0, y0, x1, y1 = SEGS.T
    ex, ey = x1 - x0, y1 - y0
    den = dx * ey - dy * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((x0 - px) * ey - (y0 - py) * ex) / den
        u = ((x0 - px) * dy - (y0 - py) * dx) / den
    t = np.where((t > 1e-6) & (u >= 0) & (u <= 1), t, np.inf)
    r = t.min(axis=1)
    hit = np.full(N_BEAMS, -1)
    for i, (cx, cy) in enumerate(cyls):
        ox, oy = px - cx, py - cy
        b = ox * dx[:, 0] + oy * dy[:, 0]
        disc = b * b - (ox * ox + oy * oy - CYL_R ** 2)
        tc = np.where(disc >= 0, -b - np.sqrt(np.maximum(disc, 0)), np.inf)
        tc = np.where(tc > 0, tc, np.inf)
        closer = tc < r
        r = np.where(closer, tc, r)
        hit[closer] = i
    return r, hit


class Cylinder:
    """Patrols a lane back and forth; waits while the robot is close (as in the simulator)."""

    def __init__(self, a, b, speed, phase):
        self.a, self.b, self.v = np.array(a, float), np.array(b, float), speed
        self.len = float(np.linalg.norm(self.b - self.a))
        self.s, self.dir, self.moving = phase * self.len, 1.0, True

    @property
    def pos(self):
        return self.a + (self.b - self.a) * (self.s / self.len)

    def step(self, dt, rx, ry):
        p = self.pos
        self.moving = math.hypot(p[0] - rx, p[1] - ry) > 0.35
        if not self.moving:
            return
        self.s += self.dir * self.v * dt
        if self.s > self.len or self.s < 0:
            self.dir *= -1
            self.s = min(max(self.s, 0.0), self.len)


def drive(dt):
    """Yield (t, x, y, yaw, w): turn towards each waypoint (up to 1.6 rad/s), then drive at 0.18 m/s."""
    x, y, yaw, t = -1.1, -1.1, 0.0, 0.0
    for wx, wy in WAYPOINTS:
        while math.hypot(wx - x, wy - y) > 0.03:
            err = math.atan2(math.sin(math.atan2(wy - y, wx - x) - yaw), math.cos(math.atan2(wy - y, wx - x) - yaw))
            w = max(-1.6, min(1.6, 4.0 * err))
            v = 0.18 if abs(err) < 0.35 else 0.0
            yaw += w * dt
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            t += dt
            yield t, x, y, yaw, w


def tf(parent, child, t, x, y, yaw):
    m = TransformStamped()
    m.header.frame_id, m.child_frame_id = parent, child
    m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t % 1) * 1e9)) % 1000000000
    m.transform.translation.x, m.transform.translation.y = float(x), float(y)
    m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def wall_map():
    g = OccupancyGrid()
    g.info.resolution, g.info.width, g.info.height = 0.05, 68, 68
    g.info.origin.position.x = g.info.origin.position.y = -1.7
    d = np.zeros((68, 68), dtype=np.int8)
    c = -1.7 + (np.arange(68) + 0.5) * 0.05
    d[np.abs(c) > WALL, :] = 100
    d[:, np.abs(c) > WALL] = 100
    g.data = d.flatten().tolist()
    return g


def run(name, cylinders, known_walls, scan_hz, tf_lead, noise, skew, seed, motion_check=True, min_travel=MIN_TRAVEL):
    """tf_lead: how much newer the newest TF is than the scan [s]; skew: scan acquisition time [s]."""
    rng = np.random.default_rng(seed)
    det, trk = ObstacleDetectorNode(), ObstacleTrackerNode()
    det.motion_check = motion_check
    out_det, out_trk = [], []
    det.json_pub.publish = out_det.append
    trk.json_pub.publish = out_trk.append
    for p in (det.marker_pub, det.pose_pub, trk.marker_pub):
        p.publish = lambda m: None
    if known_walls:
        det._map_cb(wall_map())
    dt, cyls = 1 / 60.0, [Cylinder(*c) for c in cylinders]
    pending, next_scan, scans = [], 1.0, 0
    phantom, ph_radius = 0, []
    visible, found = {'near': 0, 'far': 0}, {'near': 0, 'far': 0}
    vis_since, delays = [None] * len(cyls), []
    hist = []
    for t, x, y, yaw, w in drive(dt):
        t += 100.0  # avoid stamps near zero (Time() means "latest" in tf2)
        for c in cyls:
            c.step(dt, x, y)
        hist.append((t, x, y, yaw))
        det.tf_buffer.set_transform(tf('odom', 'base_scan', t, x + LIDAR_X * math.cos(yaw),
                                       y + LIDAR_X * math.sin(yaw), yaw), 'test')
        det.tf_buffer.set_transform(tf('map', 'odom', t, 0, 0, 0), 'test')
        if t - 100.0 >= next_scan:
            next_scan += 1.0 / scan_hz
            pos = [tuple(c.pos) for c in cyls]
            r, hit = cast(x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw), yaw, pos)
            if skew > 0 and abs(w) > 1e-3:   # beams measured over `skew` s before the stamp while turning
                ang = -w * skew * (1 - np.arange(N_BEAMS) / N_BEAMS)
                r = np.interp((np.arange(N_BEAMS) + ang * N_BEAMS / (2 * math.pi)) % N_BEAMS,
                              np.arange(N_BEAMS + 1), np.append(r, r[0]))
            r = r + rng.normal(0, noise, N_BEAMS)
            m = LaserScan()
            m.header.frame_id = 'base_scan'
            m.header.stamp = tf('a', 'b', t, 0, 0, 0).header.stamp
            m.angle_min, m.angle_increment = 0.0, 2 * math.pi / N_BEAMS
            m.range_min, m.range_max = 0.12, 3.5
            m.ranges = np.where((r > 0.12) & (r < 3.5), r, np.inf).astype(np.float32).tolist()
            pending.append((t + tf_lead, m, pos, [c.moving for c in cyls], hit, (x, y)))
        if not pending or t < pending[0][0]:
            continue
        _, m, pos, moving, hit, (rx, ry) = pending.pop(0)
        out_det.clear(), out_trk.clear()
        det._scan_cb(m)
        if hasattr(det, '_process_pending'):
            det._process_pending()
        for o in list(out_det):
            trk._det_cb(o)
        if not out_trk:
            continue
        scans += 1
        tracks = [k for k in json.loads(out_trk[-1].data)['tracks']
                  if k['speed'] >= MIN_SPEED and k['travel'] >= min_travel and k['hits'] >= MIN_HITS
                  and k['missed_sec'] <= MAX_MISSED and k.get('moving', True)]
        ghosts = [k for k in tracks if all(math.hypot(k['x'] - a, k['y'] - b) > 0.30 for a, b in pos)]
        phantom += bool(ghosts)
        ph_radius += [k['radius'] for k in ghosts]
        for i, (a, b) in enumerate(pos):
            if not moving[i] or np.count_nonzero(hit == i) < 3:
                vis_since[i] = None
                continue
            if vis_since[i] is None:
                vis_since[i] = [t, False]
            ok = any(math.hypot(k['x'] - a, k['y'] - b) < 0.25 for k in tracks)
            zone = 'near' if math.hypot(a - rx, b - ry) < 1.0 else 'far'
            visible[zone] += 1
            found[zone] += ok
            if ok and not vis_since[i][1]:
                vis_since[i][1] = True
                delays.append(t - vis_since[i][0])
    det.destroy_node(), trk.destroy_node()
    near, far = (f'{100 * found[z] / visible[z]:3.0f}%' if visible[z] else '  - ' for z in ('near', 'far'))
    dly = f'{statistics.median(delays):4.1f}s' if delays else '  -  '
    rad = f'{statistics.mean(ph_radius):.2f} m' if ph_radius else '  -   '
    return (f'{name:42s} scans {scans:4d} | phantom {100 * phantom / max(scans, 1):5.1f}% (radius {rad}) | '
            f'seen near {near} far {far} | delay {dly}')


def worker(job):
    index, args, kwargs = job
    os.environ['ROS_DOMAIN_ID'] = str(78 + index)
    rclpy.init()
    for n in ('obstacle_detector', 'obstacle_tracker'):
        rclpy.logging.set_logger_level(n, rclpy.logging.LoggingSeverity.ERROR)
    line = run(*args, **kwargs)
    rclpy.shutdown()
    return line


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--off', action='store_true', help='without the motion check (every cluster is tracked)')
    ap.add_argument('--travel', type=float, default=MIN_TRAVEL, help='travel limit, as min_moving_travel [m]')
    a = ap.parse_args()
    slow = [((-0.68, -1.2), (-0.68, 1.2), 0.10, 0.9), ((0.36, 1.2), (0.36, -1.2), 0.18, 0.1)]
    side = [((-1.2, 0.55), (1.2, 0.55), 0.15, 0.8), ((1.2, -0.45), (-1.2, -0.45), 0.12, 0.1)]
    walker = [((-1.2, 0.55), (1.2, 0.55), 0.60, 0.8), ((1.2, -0.45), (-1.2, -0.45), 0.60, 0.1)]
    sim = dict(scan_hz=5, noise=0.01, skew=0.0, tf_lead=0.03)
    robot = dict(scan_hz=10, noise=0.02, skew=0.1, tf_lead=0.10)
    opt = dict(motion_check=not a.off, min_travel=a.travel)
    jobs = [(('nothing moves: simulator', [], True), dict(seed=1, **sim, **opt)),
            (('nothing moves: simulator, no map', [], False), dict(seed=1, **sim, **opt)),
            (('nothing moves: robot-like, no map', [], False), dict(seed=1, **robot, **opt)),
            (('cylinders in the gaps: simulator', slow, True), dict(seed=2, **sim, **opt)),
            (('cylinders along the boxes: simulator', side, True), dict(seed=3, **sim, **opt)),
            (('cylinders in the gaps: robot-like, no map', slow, False), dict(seed=2, **robot, **opt)),
            (('walking speed 0.6 m/s: robot-like, no map', walker, False), dict(seed=4, **robot, **opt))]
    with multiprocessing.get_context('spawn').Pool(4) as pool:
        for line in pool.imap(worker, [(i, *j) for i, j in enumerate(jobs)], chunksize=1):
            print(line, flush=True)


if __name__ == '__main__':
    main()
