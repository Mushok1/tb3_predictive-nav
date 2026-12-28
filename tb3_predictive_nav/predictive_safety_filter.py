#!/usr/bin/env python3
"""20 Hz True Space-Time Velocity-Obstacle (VO) Safety Filter for TurtleBot3 Burger.

Sits between Nav2 (/cmd_vel_raw) and the robot (/cmd_vel). On every control tick:
  1. Rolls out 73 feasible Burger (v, w) trajectories forward 1.5 s in odom frame.
  2. Evaluates true space-time clearance against Kalman-tracked moving obstacles
     (ox + ovx*t, oy + ovy*t) AND static clearance against non-tracked /scan points.
  3. Passes Nav2's (v_nav, w_nav) unchanged whenever it is space-time safe; otherwise
     selects the closest safe (v, w) that dodges moving obstacles without hitting walls.

Uses ONLY real robot sensors (/scan, /odom, /tracked_obstacles/json) — works identically
in Gazebo simulation and on physical TurtleBot3 Burger hardware.
"""

import json
import math
import time
from typing import Dict, List, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def build_candidate_grid(v_max: float, v_min: float, w_max: float) -> Tuple[np.ndarray, np.ndarray]:
    vs = np.array([v_min, 0.68 * v_min, 0.35 * v_min, 0.0, 0.28 * v_max, 0.55 * v_max, 0.82 * v_max, v_max])
    ws = np.array([-w_max, -0.68 * w_max, -0.40 * w_max, -0.18 * w_max, 0.0,
                   0.18 * w_max, 0.40 * w_max, 0.68 * w_max, w_max])
    vg, wg = np.meshgrid(vs, ws, indexing='ij')
    return vg.ravel(), wg.ravel()


def rollout_unicycle(
    rx: float,
    ry: float,
    ryaw: float,
    vs: np.ndarray,
    ws: np.ndarray,
    times: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Exact unicycle rollout for shape (C,) controls over shape (K,) times -> (C, K) x, y."""
    v = vs[:, None]       # (C, 1)
    w = ws[:, None]       # (C, 1)
    t = times[None, :]    # (1, K)

    straight = np.abs(w) < 1e-4
    w_safe = np.where(straight, 1.0, w)

    x_arc = rx + (v / w_safe) * (np.sin(ryaw + w_safe * t) - math.sin(ryaw))
    y_arc = ry - (v / w_safe) * (np.cos(ryaw + w_safe * t) - math.cos(ryaw))

    x_lin = rx + v * t * math.cos(ryaw)
    y_lin = ry + v * t * math.sin(ryaw)

    xs = np.where(straight, x_lin, x_arc)
    ys = np.where(straight, y_lin, y_arc)
    return xs, ys


def select_safe_velocity(
    v_nav: float,
    w_nav: float,
    rx: float,
    ry: float,
    ryaw: float,
    tracks: List[Dict],
    static_pts_odom: np.ndarray,
    grid_v: np.ndarray,
    grid_w: np.ndarray,
    dyn_times: np.ndarray,
    stat_steps: int,
    dyn_safe_dist: float,
    stat_safe_dist: float,
    stat_hard_dist: float,
    narrow_dist: float = 0.0,
    narrow_v: float = 0.0,
    allow_sliding: bool = False,
) -> Tuple[float, float, bool]:
    """Pure vectorized Space-Time VO selector returning (v_out, w_out, intervened).

    Narrow-passage mode (narrow_dist > 0): a candidate whose static clearance is below
    stat_safe_dist but still >= narrow_dist is allowed when it drives slowly (|v| <= narrow_v),
    so the robot can creep through gaps narrower than 2 * stat_safe_dist. Nav2's own heading at
    the narrow speed is added as a candidate so the filter slows the robot instead of steering it.

    allow_sliding: when the robot already is closer to something static than stat_safe_dist, commands that
    do not bring it any closer (driving along or away) are allowed, down to stat_hard_dist. Without it every
    command counts as unsafe there, even steering away, and the filter turns the robot at full rate.
    """
    narrow = narrow_dist > 0.0 and narrow_v > 0.0
    extra_v = [float(np.clip(v_nav, -narrow_v, narrow_v))] if narrow else []
    extra_w = [w_nav] if narrow else []
    vs = np.concatenate(([v_nav], extra_v, grid_v))
    ws = np.concatenate(([w_nav], extra_w, grid_w))
    n_cand = vs.shape[0]

    xs, ys = rollout_unicycle(rx, ry, ryaw, vs, ws, dyn_times)  # (C, K)

    # 1. Dynamic space-time clearance to every tracked moving obstacle at matching time t
    min_dyn = np.full(n_cand, 10.0, dtype=np.float64)
    if tracks:
        n_obs = len(tracks)
        ox0 = np.array([float(tr['x']) for tr in tracks], dtype=np.float64)    # (M,)
        oy0 = np.array([float(tr['y']) for tr in tracks], dtype=np.float64)
        ovx = np.array([float(tr['vx']) for tr in tracks], dtype=np.float64)
        ovy = np.array([float(tr['vy']) for tr in tracks], dtype=np.float64)
        orad = np.array([max(float(tr.get('radius', 0.08)), 0.08) for tr in tracks], dtype=np.float64)

        # Future obstacle positions: (K, M)
        ox_t = ox0[None, :] + ovx[None, :] * dyn_times[:, None]
        oy_t = oy0[None, :] + ovy[None, :] * dyn_times[:, None]

        # Distance from robot center to obstacle surface: (C, K, M)
        dx = xs[:, :, None] - ox_t[None, :, :]
        dy = ys[:, :, None] - oy_t[None, :, :]
        dist = np.hypot(dx, dy) - orad[None, None, :]
        min_dyn = np.min(dist, axis=(1, 2))

    # 2. Static clearance against non-tracked LiDAR hits (over shorter horizon stat_steps)
    min_stat = np.full(n_cand, 10.0, dtype=np.float64)
    if static_pts_odom.shape[0] > 0:
        xs_s = xs[:, :stat_steps]  # (C, Ks)
        ys_s = ys[:, :stat_steps]
        dx_s = xs_s[:, :, None] - static_pts_odom[None, None, :, 0]
        dy_s = ys_s[:, :, None] - static_pts_odom[None, None, :, 1]
        dist_s = np.hypot(dx_s, dy_s)
        min_stat = np.min(dist_s, axis=(1, 2))

    stat_ok = min_stat >= stat_safe_dist
    if allow_sliding and static_pts_odom.shape[0] > 0:
        here = float(np.min(np.hypot(static_pts_odom[:, 0] - rx, static_pts_odom[:, 1] - ry)))
        if here < stat_safe_dist:
            stat_ok |= min_stat >= max(stat_hard_dist, here - 0.002)
    if narrow:
        stat_ok |= (min_stat >= narrow_dist) & (np.abs(vs) <= narrow_v + 1e-6)

    # 3. Pass through Nav2 command untouched whenever it is space-time safe
    if min_dyn[0] >= dyn_safe_dist and stat_ok[0]:
        return float(v_nav), float(w_nav), False

    # 4. Otherwise pick the closest safe candidate to (v_nav, w_nav)
    safe_mask = (min_dyn >= dyn_safe_dist) & stat_ok
    if np.any(safe_mask):
        idxs = np.flatnonzero(safe_mask)
        dv = vs[idxs] - v_nav
        dw = ws[idxs] - w_nav
        # Prefer staying close to Nav2's forward progress once space-time safe (prevents corridor ping-pong)
        score = (
            4.0 * (dv * dv)
            + 0.15 * (dw * dw)
            - 0.15 * np.minimum(min_dyn[idxs], 0.35)
            - 0.08 * np.maximum(vs[idxs], 0.0)
        )
        best = idxs[int(np.argmin(score))]
        return float(vs[best]), float(ws[best]), True

    # 5. Emergency pinch: keep static clearance >= stat_hard_dist if possible, maximize worst-case clearance
    wall_ok = min_stat >= stat_hard_dist
    pool = np.flatnonzero(wall_ok) if np.any(wall_ok) else np.arange(n_cand)
    worst_clr = np.minimum(min_dyn[pool], min_stat[pool])
    best = pool[int(np.argmax(worst_clr))]
    return float(vs[best]), float(ws[best]), True


class PredictiveSafetyFilterNode(Node):
    def __init__(self) -> None:
        super().__init__('predictive_safety_filter')

        self.declare_parameter('max_vel_x', 0.22)
        self.declare_parameter('min_vel_x', -0.22)
        self.declare_parameter('max_vel_theta', 2.2)
        self.declare_parameter('horizon_sec', 1.45)
        self.declare_parameter('dt_step', 0.145)
        self.declare_parameter('static_horizon_sec', 0.58)
        self.declare_parameter('dyn_safe_dist', 0.235)
        self.declare_parameter('stat_safe_dist', 0.18)
        self.declare_parameter('stat_hard_dist', 0.15)
        self.declare_parameter('cmd_timeout_sec', 0.45)
        self.declare_parameter('track_timeout_sec', 0.60)
        self.declare_parameter('min_track_hits', 2)
        # Narrow passages: below stat_safe_dist but >= narrow_dist the robot may still creep at
        # <= narrow_speed (0 = off). Lets it pass gaps narrower than 2 * stat_safe_dist.
        self.declare_parameter('narrow_dist', 0.0)  # e.g. 0.135; off until validated
        self.declare_parameter('narrow_speed', 0.07)
        # Inside stat_safe_dist: allow commands that do not get any closer (off until validated)
        self.declare_parameter('allow_sliding', False)
        # Tracks slower than this are NOT treated as moving obstacles (real LiDAR jitter gives static
        # boxes 0.03-0.08 m/s of fake speed); their scan points stay in the static check instead.
        self.declare_parameter('min_dyn_speed', 0.0)
        self.declare_parameter('min_dyn_travel', 0.0)  # m moved since first seen; 0 = off
        self.declare_parameter('scan_crop_range', 1.35)
        self.declare_parameter('rate_hz', 20.0)

        self.v_max = float(self.get_parameter('max_vel_x').value)
        self.v_min = float(self.get_parameter('min_vel_x').value)
        self.w_max = float(self.get_parameter('max_vel_theta').value)
        horizon = float(self.get_parameter('horizon_sec').value)
        dt = float(self.get_parameter('dt_step').value)
        stat_h = float(self.get_parameter('static_horizon_sec').value)
        self.dyn_safe_dist = float(self.get_parameter('dyn_safe_dist').value)
        self.stat_safe_dist = float(self.get_parameter('stat_safe_dist').value)
        self.stat_hard_dist = float(self.get_parameter('stat_hard_dist').value)
        self.narrow_dist = float(self.get_parameter('narrow_dist').value)
        self.narrow_speed = float(self.get_parameter('narrow_speed').value)
        self.allow_sliding = bool(self.get_parameter('allow_sliding').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        self.track_timeout = float(self.get_parameter('track_timeout_sec').value)
        self.min_track_hits = int(self.get_parameter('min_track_hits').value)
        self.scan_crop = float(self.get_parameter('scan_crop_range').value)
        rate_hz = float(self.get_parameter('rate_hz').value)

        n_steps = max(2, int(round(horizon / max(dt, 0.05))))
        self.dyn_times = np.arange(1, n_steps + 1, dtype=np.float64) * dt
        self.stat_steps = max(1, min(n_steps, int(round(stat_h / max(dt, 0.05)))))
        self.grid_v, self.grid_w = build_candidate_grid(self.v_max, self.v_min, self.w_max)

        self._rx = 0.0
        self._ry = 0.0
        self._ryaw = 0.0
        self._has_odom = False

        self._v_nav = 0.0
        self._w_nav = 0.0
        self._last_cmd_wall = 0.0

        self._tracks: List[Dict] = []
        self._last_track_wall = 0.0
        self._scan_pts_odom = np.empty((0, 2), dtype=np.float64)

        self.create_subscription(Twist, '/cmd_vel_raw', self._cmd_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(String, '/tracked_obstacles/json', self._track_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(1.0 / rate_hz, self._control_tick)

        self.get_logger().info(
            f'PredictiveSafetyFilter ready ({rate_hz:.0f} Hz) | '
            f'v=[{self.v_min:.2f}, {self.v_max:.2f}] w=±{self.w_max:.1f} | '
            f'dyn_safe={self.dyn_safe_dist:.2f}m stat_safe={self.stat_safe_dist:.2f}m '
            f'narrow={self.narrow_dist:.3f}m@{self.narrow_speed:.2f}m/s'
        )

    def _cmd_cb(self, msg: Twist) -> None:
        self._v_nav = float(msg.linear.x)
        self._w_nav = float(msg.angular.z)
        self._last_cmd_wall = time.monotonic()

    def _odom_cb(self, msg: Odometry) -> None:
        self._rx = float(msg.pose.pose.position.x)
        self._ry = float(msg.pose.pose.position.y)
        self._ryaw = quat_to_yaw(msg.pose.pose.orientation)
        self._has_odom = True

    def _track_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        min_v = float(self.get_parameter('min_dyn_speed').value)
        self._tracks = [
            tr for tr in data.get('tracks', [])
            if int(tr.get('hits', 0)) >= self.min_track_hits
            and math.hypot(float(tr.get('vx', 0.0)), float(tr.get('vy', 0.0))) >= min_v
            and float(tr.get('travel', 1e9)) >= float(self.get_parameter('min_dyn_travel').value)
        ]
        self._last_track_wall = time.monotonic()

    def _scan_cb(self, msg: LaserScan) -> None:
        if not self._has_odom:
            return
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = msg.angle_min + np.arange(ranges.size, dtype=np.float64) * msg.angle_increment
        r_min = max(0.12, float(msg.range_min))
        r_max = min(self.scan_crop, float(msg.range_max) if msg.range_max > 0.0 else self.scan_crop)
        valid = np.isfinite(ranges) & (ranges >= r_min) & (ranges <= r_max)
        if not np.any(valid):
            self._scan_pts_odom = np.empty((0, 2), dtype=np.float64)
            return

        # Subsample every 2nd valid ray for ultra-fast <0.5 ms rollouts
        rv = ranges[valid][::2]
        av = angles[valid][::2]
        # Account for base_scan offset (-0.032 m in base_link)
        xs_b = rv * np.cos(av) - 0.032
        ys_b = rv * np.sin(av)
        c, s = math.cos(self._ryaw), math.sin(self._ryaw)
        ox = self._rx + xs_b * c - ys_b * s
        oy = self._ry + xs_b * s + ys_b * c
        self._scan_pts_odom = np.column_stack((ox, oy))

    def _filter_static_scan(self, active_tracks: List[Dict]) -> np.ndarray:
        pts = self._scan_pts_odom
        if pts.shape[0] == 0 or not active_tracks:
            return pts
        keep = np.ones(pts.shape[0], dtype=bool)
        for tr in active_tracks:
            tx, ty = float(tr['x']), float(tr['y'])
            rad = max(float(tr.get('radius', 0.08)), 0.08) + 0.09
            d2 = (pts[:, 0] - tx) ** 2 + (pts[:, 1] - ty) ** 2
            keep &= (d2 > rad * rad)
        return pts[keep]

    def _control_tick(self) -> None:
        now_w = time.monotonic()
        cmd_active = (now_w - self._last_cmd_wall) <= self.cmd_timeout
        if not cmd_active:
            return

        if not self._has_odom:
            out = Twist()
            out.linear.x = self._v_nav
            out.angular.z = self._w_nav
            self.cmd_pub.publish(out)
            return

        active_tracks = self._tracks if (now_w - self._last_track_wall) <= self.track_timeout else []
        static_pts = self._filter_static_scan(active_tracks)

        # When Nav2 commands full stop (goal reached or idle reset), pass (0, 0) through
        # unless a moving obstacle is directly converging within imminent range (< 0.19 m).
        if abs(self._v_nav) < 1e-3 and abs(self._w_nav) < 1e-3:
            imminent = False
            if active_tracks:
                for tr in active_tracks:
                    ox, oy = float(tr['x']), float(tr['y'])
                    ovx, ovy = float(tr['vx']), float(tr['vy'])
                    rad = max(float(tr.get('radius', 0.08)), 0.08)
                    ox_t = ox + ovx * self.dyn_times
                    oy_t = oy + ovy * self.dyn_times
                    if float(np.min(np.hypot(self._rx - ox_t, self._ry - oy_t)) - rad) < 0.19:
                        imminent = True
                        break
            if not imminent:
                self.cmd_pub.publish(Twist())
                return

        v_out, w_out, intervened = select_safe_velocity(
            v_nav=self._v_nav,
            w_nav=self._w_nav,
            rx=self._rx,
            ry=self._ry,
            ryaw=self._ryaw,
            tracks=active_tracks,
            static_pts_odom=static_pts,
            grid_v=self.grid_v,
            grid_w=self.grid_w,
            dyn_times=self.dyn_times,
            stat_steps=self.stat_steps,
            dyn_safe_dist=self.dyn_safe_dist,
            stat_safe_dist=self.stat_safe_dist,
            stat_hard_dist=self.stat_hard_dist,
            narrow_dist=self.narrow_dist,
            narrow_v=self.narrow_speed,
            allow_sliding=self.allow_sliding,
        )

        out = Twist()
        out.linear.x = v_out
        out.angular.z = w_out
        self.cmd_pub.publish(out)
        self._log_stats(intervened, v_out)

    def _log_stats(self, intervened: bool, v_out: float) -> None:
        """Diagnostics: every 2 s log how often / how hard the filter overrode Nav2 (only if it did)."""
        st = self.__dict__.setdefault('_st', {'n': 0, 'hit': 0, 'dv': 0.0, 'stop': 0, 't0': time.monotonic()})
        st['n'] += 1
        if intervened:
            st['hit'] += 1
            st['dv'] += max(0.0, self._v_nav - v_out)
            if abs(v_out) < 0.01 and abs(self._v_nav) >= 0.03:
                st['stop'] += 1
        now = time.monotonic()
        if now - st['t0'] >= 2.0:
            if st['hit']:
                self.get_logger().warn(
                    f"[filter] overrode Nav2 in {st['hit']}/{st['n']} ticks ({100.0 * st['hit'] / st['n']:.0f}%), "
                    f"mean speed cut {st['dv'] / st['hit']:.3f} m/s, full stops {st['stop']} | "
                    f"tracks {len(self._tracks)} | rate {st['n'] / (now - st['t0']):.1f} Hz")
            st.update(n=0, hit=0, dv=0.0, stop=0, t0=now)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PredictiveSafetyFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node.cmd_pub.publish(Twist())
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
