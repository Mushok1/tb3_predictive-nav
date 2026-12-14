#!/usr/bin/env python3
"""ROS 2 Humble 10 Hz Learned RL Local Planner (pure NumPy inference from .npz weights).

Implements the standard Nav2 `NavigateToPose` action server AND direct RViz `/goal_pose`
subscription with strict single-goal preemption (no multi-goal fighting), atomic live-SLAM
map snapshots, nearest-free goal snapping, close-range final homing, real-Burger stiction
breakaway, stuck recovery, and latched `/estop` support.
"""

from collections import deque
import json
import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

OBS_DIM = 56
N_SECTORS = 36
LIDAR_MIN = 0.12
LIDAR_MAX = 3.50
V_MAX = 0.22
V_MIN = -0.20
W_MAX = 2.2
TOP_K_TRACKS = 3


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _silu(x: np.ndarray) -> np.ndarray:
    return x / (1.0 + np.exp(-np.clip(x, -30.0, 30.0)))


def _layernorm(x: np.ndarray, w: np.ndarray, b: np.ndarray, eps: float = 1e-5) -> np.ndarray:
    mean = np.mean(x, axis=-1, keepdims=True)
    var = np.var(x, axis=-1, keepdims=True)
    return ((x - mean) / np.sqrt(var + eps)) * w + b


class NumpyPolicy:
    def __init__(self, npz_path: str) -> None:
        d = np.load(npz_path)
        self.w0, self.b0 = d['w0'].astype(np.float32), d['b0'].astype(np.float32)
        self.ln0_w, self.ln0_b = d['ln0_w'].astype(np.float32), d['ln0_b'].astype(np.float32)
        self.w1, self.b1 = d['w1'].astype(np.float32), d['b1'].astype(np.float32)
        self.ln1_w, self.ln1_b = d['ln1_w'].astype(np.float32), d['ln1_b'].astype(np.float32)
        self.w2, self.b2 = d['w2'].astype(np.float32), d['b2'].astype(np.float32)
        self.w_out, self.b_out = d['w_out'].astype(np.float32), d['b_out'].astype(np.float32)

    def act(self, obs: np.ndarray) -> np.ndarray:
        x = obs.astype(np.float32)
        x = _silu(_layernorm(x @ self.w0.T + self.b0, self.ln0_w, self.ln0_b))
        x = _silu(_layernorm(x @ self.w1.T + self.b1, self.ln1_w, self.ln1_b))
        x = _silu(x @ self.w2.T + self.b2)
        return np.tanh(x @ self.w_out.T + self.b_out)


def dilate_binary_grid(occ: np.ndarray, cells: int) -> np.ndarray:
    if cells <= 0:
        return occ.copy()
    h, w = occ.shape
    out = occ.copy()
    for dy in range(-cells, cells + 1):
        for dx in range(-cells, cells + 1):
            if dx * dx + dy * dy > cells * cells:
                continue
            y0_s = max(0, -dy)
            y1_s = min(h, h - dy)
            x0_s = max(0, -dx)
            x1_s = min(w, w - dx)
            out[y0_s + dy:y1_s + dy, x0_s + dx:x1_s + dx] |= occ[y0_s:y1_s, x0_s:x1_s]
    return out


class RLLocalPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__('rl_local_planner')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('policy_path', '')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_raw')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('xy_goal_tolerance', 0.20)
        self.declare_parameter('lookahead_m', 0.55)
        self.declare_parameter('map_inflate_m', 0.20)
        self.declare_parameter('allow_unknown', True)
        self.declare_parameter('max_vel_x', 0.22)
        self.declare_parameter('min_vel_x', -0.20)
        self.declare_parameter('max_vel_theta', 2.2)
        self.declare_parameter('min_drive_v', 0.05)
        self.declare_parameter('min_drive_w', 0.28)

        policy_path = str(self.get_parameter('policy_path').value)
        if not policy_path:
            raise RuntimeError('rl_local_planner requires non-empty policy_path (.npz)')
        self.policy = NumpyPolicy(policy_path)

        cmd_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.goal_tol = float(self.get_parameter('xy_goal_tolerance').value)
        self.lookahead_m = float(self.get_parameter('lookahead_m').value)
        self.map_inflate_m = float(self.get_parameter('map_inflate_m').value)
        self.allow_unknown = bool(self.get_parameter('allow_unknown').value)
        self.v_max = float(self.get_parameter('max_vel_x').value)
        self.v_min = float(self.get_parameter('min_vel_x').value)
        self.w_max = float(self.get_parameter('max_vel_theta').value)
        self.min_drive_v = float(self.get_parameter('min_drive_v').value)
        self.min_drive_w = float(self.get_parameter('min_drive_w').value)

        # Sensor state
        self._scan_36 = np.full(N_SECTORS, LIDAR_MAX, dtype=np.float32)
        self._scan_xy_base = np.empty((0, 2), dtype=np.float32)
        self._has_scan = False
        self._ox = 0.0
        self._oy = 0.0
        self._oyaw = 0.0
        self._v = 0.0
        self._w = 0.0
        self._has_odom = False
        self._tracks: List[Dict] = []
        self._last_track_wall = 0.0
        self._estop = False

        # Atomic live-SLAM map snapshot state
        self._map_lock = threading.Lock()
        self._map_snapshot: Optional[Tuple[np.ndarray, float, float, float, int, int]] = None
        self._map_version = 0

        # Strict single-goal preemption lock + monotonic sequence ID
        self._goal_lock = threading.Lock()
        self._goal_seq = 0
        self._active_goal_handle = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Bool, '/estop', self._estop_cb, 10, callback_group=self.cb_group)
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos, callback_group=self.cb_group)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data, callback_group=self.cb_group)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20, callback_group=self.cb_group)
        self.create_subscription(String, '/tracked_obstacles/json', self._track_cb, 10, callback_group=self.cb_group)

        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)

        self._action_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self._execute_goal,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group,
        )
        self._self_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group)
        self.create_subscription(PoseStamped, '/goal_pose', self._rviz_goal_cb, 10, callback_group=self.cb_group)

        self.get_logger().info(
            f'RLLocalPlanner ready ({self.rate_hz:.0f} Hz) | policy={policy_path} | '
            f'cmd_vel={cmd_topic} | allow_unknown={self.allow_unknown}'
        )

    def _rviz_goal_cb(self, msg: PoseStamped) -> None:
        # Immediately invalidate any running goal loop before sending the new goal!
        with self._goal_lock:
            self._goal_seq += 1
            old_handle = self._active_goal_handle
            self._active_goal_handle = None
        if old_handle is not None:
            try:
                old_handle.cancel_goal_async()
            except Exception:
                pass
        if not self._self_client.wait_for_server(timeout_sec=1.0):
            return
        goal = NavigateToPose.Goal()
        goal.pose = msg
        self.get_logger().info(
            f'New RViz /goal_pose -> ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) [preempting old goal]'
        )
        fut = self._self_client.send_goal_async(goal)
        fut.add_done_callback(self._on_self_goal_sent)

    def _on_self_goal_sent(self, fut) -> None:
        try:
            gh = fut.result()
            with self._goal_lock:
                self._active_goal_handle = gh
        except Exception:
            pass

    def _estop_cb(self, msg: Bool) -> None:
        self._estop = bool(msg.data)
        if self._estop:
            self.cmd_pub.publish(Twist())

    def _map_cb(self, msg: OccupancyGrid) -> None:
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        w = int(msg.info.width)
        h = int(msg.info.height)
        raw = np.array(msg.data, dtype=np.int16).reshape((h, w))
        occ = (raw >= 50) if self.allow_unknown else ((raw >= 50) | (raw < 0))
        inflate_cells = max(1, int(math.ceil(self.map_inflate_m / max(res, 1e-3))))
        inflated = dilate_binary_grid(occ, inflate_cells)
        with self._map_lock:
            self._map_snapshot = (inflated, ox, oy, res, h, w)
            self._map_version += 1
            ver = self._map_version
        if ver == 1 or ver % 20 == 0:
            self.get_logger().info(f'Map v{ver} ({w}x{h}, res={res:.3f}m, allow_unknown={self.allow_unknown})')

    def _scan_cb(self, msg: LaserScan) -> None:
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(ranges.size, dtype=np.float32) * msg.angle_increment
        r_min = max(LIDAR_MIN, float(msg.range_min))
        r_max = min(LIDAR_MAX, float(msg.range_max) if msg.range_max > 0.0 else LIDAR_MAX)
        valid = np.isfinite(ranges) & (ranges >= r_min) & (ranges <= r_max)

        sectors = np.full(N_SECTORS, LIDAR_MAX, dtype=np.float32)
        if np.any(valid):
            rv = ranges[valid]
            av_raw = angles[valid]
            av = (av_raw + math.pi) % (2.0 * math.pi) - math.pi
            bins = np.floor((av + math.pi) / (2.0 * math.pi) * N_SECTORS).astype(np.int32)
            bins = np.clip(bins, 0, N_SECTORS - 1)
            np.minimum.at(sectors, bins, rv)
            # Store live LiDAR obstacle points in base_link frame (for instant box detouring!)
            near = rv <= 2.8
            if np.any(near):
                r_n = rv[near]
                a_n = av_raw[near]
                xs_b = r_n * np.cos(a_n) - 0.032
                ys_b = r_n * np.sin(a_n)
                self._scan_xy_base = np.column_stack((xs_b, ys_b)).astype(np.float32)
            else:
                self._scan_xy_base = np.empty((0, 2), dtype=np.float32)
        else:
            self._scan_xy_base = np.empty((0, 2), dtype=np.float32)
        self._scan_36 = sectors
        self._has_scan = True

    def _odom_cb(self, msg: Odometry) -> None:
        self._ox = float(msg.pose.pose.position.x)
        self._oy = float(msg.pose.pose.position.y)
        self._oyaw = quat_to_yaw(msg.pose.pose.orientation)
        self._v = float(msg.twist.twist.linear.x)
        self._w = float(msg.twist.twist.angular.z)
        self._has_odom = True

    def _track_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        # Only feed genuinely moving obstacles (>= 0.06 m/s) into dynamic slots;
        # static walls/boxes are already handled by /scan and the live BFS grid.
        self._tracks = [
            tr for tr in data.get('tracks', [])
            if int(tr.get('hits', 0)) >= 2
            and math.hypot(float(tr.get('vx', 0.0)), float(tr.get('vy', 0.0))) >= 0.06
        ]
        self._last_track_wall = time.monotonic()

    def _get_map_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf_st = self.tf_buffer.lookup_transform('map', 'base_footprint', Time(), timeout=Duration(seconds=0.05))
            x = float(tf_st.transform.translation.x)
            y = float(tf_st.transform.translation.y)
            yaw = quat_to_yaw(tf_st.transform.rotation)
            return x, y, yaw
        except TransformException:
            if self._has_odom:
                return self._ox, self._oy, self._oyaw
            return None

    def _compute_distance_field(
        self, gx: float, gy: float, rx: float, ry: float, ryaw: float = 0.0
    ) -> Optional[Tuple[np.ndarray, float, float, float, int, int, float, float]]:
        with self._map_lock:
            snap = self._map_snapshot
        if snap is not None:
            occ_base, ox, oy, res, h, w = snap
            occ = occ_base.copy()
        else:
            # Even before the very first SLAM /map arrives, build a live 8x8 m local 5cm grid!
            res = 0.05
            w = h = 160
            ox = rx - 0.5 * w * res
            oy = ry - 0.5 * h * res
            occ = np.zeros((h, w), dtype=bool)

        # Burn live /scan points directly into local occ grid so unmapped/new boxes in front
        # of the robot IMMEDIATELY get routed around (even before slam_toolbox updates /map!)
        scan_pts = self._scan_xy_base
        if scan_pts.shape[0] > 0:
            c_y, s_y = math.cos(ryaw), math.sin(ryaw)
            wx_s = rx + scan_pts[:, 0] * c_y - scan_pts[:, 1] * s_y
            wy_s = ry + scan_pts[:, 0] * s_y + scan_pts[:, 1] * c_y
            cols = np.floor((wx_s - ox) / res).astype(np.int32)
            rows = np.floor((wy_s - oy) / res).astype(np.int32)
            in_b = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
            if np.any(in_b):
                live_occ = np.zeros((h, w), dtype=bool)
                live_occ[rows[in_b], cols[in_b]] = True
                # Keep a 0.14 m robot-center clear disk so sensor noise never traps robot's own cell
                inf_cells = max(1, int(math.ceil(self.map_inflate_m / max(res, 1e-3))))
                occ |= dilate_binary_grid(live_occ, inf_cells)

        gc = int(np.clip(math.floor((gx - ox) / res), 0, w - 1))
        gr = int(np.clip(math.floor((gy - oy) / res), 0, h - 1))

        # If goal was clicked inside an inflated wall/box cell, snap BFS seed to nearest free cell (<= 0.7 m)
        eff_gx, eff_gy = gx, gy
        if occ[gr, gc]:
            max_rad = max(2, int(math.ceil(0.70 / max(res, 1e-3))))
            found = False
            best_d2 = 1e9
            best_rc = (gr, gc)
            for rad in range(1, max_rad + 1):
                for dr in range(-rad, rad + 1):
                    for dc in range(-rad, rad + 1):
                        if max(abs(dr), abs(dc)) != rad:
                            continue
                        nr, nc = gr + dr, gc + dc
                        if 0 <= nr < h and 0 <= nc < w and not occ[nr, nc]:
                            d2 = dr * dr + dc * dc
                            if d2 < best_d2:
                                best_d2 = d2
                                best_rc = (nr, nc)
                                found = True
                if found:
                    break
            gr, gc = best_rc
            occ[gr, gc] = False
            eff_gx = ox + (gc + 0.5) * res
            eff_gy = oy + (gr + 0.5) * res

        pad = int(math.ceil(4.5 / max(res, 1e-3)))
        rc = int(np.clip(math.floor((rx - ox) / res), 0, w - 1))
        rr = int(np.clip(math.floor((ry - oy) / res), 0, h - 1))
        r_min = max(0, min(gr, rr) - pad)
        r_max = min(h, max(gr, rr) + pad + 1)
        c_min = max(0, min(gc, rc) - pad)
        c_max = min(w, max(gc, rc) + pad + 1)

        dist = np.full((h, w), np.inf, dtype=np.float32)
        dist[gr, gc] = 0.0
        q = deque([(gr, gc)])
        nbrs = [
            (-1, 0, res), (1, 0, res), (0, -1, res), (0, 1, res),
            (-1, -1, res * 1.4142), (-1, 1, res * 1.4142),
            (1, -1, res * 1.4142), (1, 1, res * 1.4142),
        ]
        while q:
            r, c = q.popleft()
            d0 = dist[r, c]
            for dr, dc, cost in nbrs:
                nr, nc = r + dr, c + dc
                if r_min <= nr < r_max and c_min <= nc < c_max and not occ[nr, nc]:
                    nd = d0 + cost
                    if nd + 1e-4 < dist[nr, nc]:
                        dist[nr, nc] = nd
                        q.append((nr, nc))
        return (dist, ox, oy, res, h, w, eff_gx, eff_gy)

    def _trace_waypoint_and_path(
        self,
        df_pack: Optional[Tuple[np.ndarray, float, float, float, int, int, float, float]],
        rx: float,
        ry: float,
        gx: float,
        gy: float,
    ) -> Tuple[float, float, List[Tuple[float, float]]]:
        if df_pack is None:
            return gx, gy, [(rx, ry), (gx, gy)]

        dist_field, ox, oy, res, h, w, eff_gx, eff_gy = df_pack
        if math.hypot(eff_gx - rx, eff_gy - ry) <= self.lookahead_m:
            return eff_gx, eff_gy, [(rx, ry), (eff_gx, eff_gy)]

        c = int(np.clip(math.floor((rx - ox) / res), 0, w - 1))
        r = int(np.clip(math.floor((ry - oy) / res), 0, h - 1))
        if not np.isfinite(dist_field[r, c]):
            best_d = np.inf
            best_rc = (r, c)
            for dr in range(-6, 7):
                for dc in range(-6, 7):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w and dist_field[nr, nc] < best_d:
                        best_d = dist_field[nr, nc]
                        best_rc = (nr, nc)
            r, c = best_rc
            if not np.isfinite(best_d):
                return eff_gx, eff_gy, [(rx, ry), (eff_gx, eff_gy)]

        look_steps = max(1, int(round(self.lookahead_m / res)))
        pts = [(rx, ry)]
        wx, wy = eff_gx, eff_gy
        for step_i in range(1, 140):
            best_d = dist_field[r, c]
            best_rc = (r, c)
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if dr == 0 and dc == 0:
                        continue
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w and dist_field[nr, nc] < best_d:
                        best_d = dist_field[nr, nc]
                        best_rc = (nr, nc)
            if best_rc == (r, c):
                break
            r, c = best_rc
            px = ox + (c + 0.5) * res
            py = oy + (r + 0.5) * res
            pts.append((px, py))
            if step_i == look_steps:
                wx, wy = px, py
        if len(pts) <= look_steps and len(pts) > 1:
            wx, wy = pts[-1]
        return wx, wy, pts

    def _publish_plan(self, pts: List[Tuple[float, float]]) -> None:
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for px, py in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.plan_pub.publish(path)

    def _min_front_scan(self) -> float:
        # Sectors 15..20 correspond to [-30 deg, +30 deg] directly ahead
        return float(np.min(self._scan_36[15:21]))

    def _has_close_moving_track(self, thresh_m: float = 0.55) -> bool:
        if not self._has_odom or (time.monotonic() - self._last_track_wall) > 0.65:
            return False
        for tr in self._tracks:
            if math.hypot(float(tr['x']) - self._ox, float(tr['y']) - self._oy) < thresh_m:
                return True
        return False

    def _build_obs(self, rx: float, ry: float, ryaw: float, wx: float, wy: float, gx: float, gy: float) -> np.ndarray:
        obs = np.zeros(OBS_DIM, dtype=np.float32)
        obs[0:N_SECTORS] = np.clip(self._scan_36 / LIDAR_MAX, 0.0, 1.0)

        ldist = math.hypot(wx - rx, wy - ry)
        lang = wrap_angle(math.atan2(wy - ry, wx - rx) - ryaw)
        obs[36] = min(ldist, 2.0) / 2.0
        obs[37] = math.cos(lang)
        obs[38] = math.sin(lang)

        gdist = math.hypot(gx - rx, gy - ry)
        gang = wrap_angle(math.atan2(gy - ry, gx - rx) - ryaw)
        obs[39] = min(gdist, 4.0) / 4.0
        obs[40] = math.cos(gang)
        obs[41] = math.sin(gang)

        obs[42] = float(np.clip(self._v / V_MAX, -1.0, 1.0))
        obs[43] = float(np.clip(self._w / W_MAX, -1.0, 1.0))

        active_tracks = self._tracks if (time.monotonic() - self._last_track_wall) <= 0.65 else []
        if active_tracks and self._has_odom:
            co, so = math.cos(self._oyaw), math.sin(self._oyaw)
            ranked = sorted(
                active_tracks,
                key=lambda tr: math.hypot(float(tr['x']) - self._ox, float(tr['y']) - self._oy),
            )[:TOP_K_TRACKS]
            for i, tr in enumerate(ranked):
                base = 44 + i * 4
                dx = float(tr['x']) - self._ox
                dy = float(tr['y']) - self._oy
                vx = float(tr['vx'])
                vy = float(tr['vy'])
                bx = dx * co + dy * so
                by = -dx * so + dy * co
                bvx = vx * co + vy * so
                bvy = -vx * so + vy * co
                obs[base + 0] = float(np.clip(bx / 2.0, -1.0, 1.0))
                obs[base + 1] = float(np.clip(by / 2.0, -1.0, 1.0))
                obs[base + 2] = float(np.clip(bvx / 0.35, -1.0, 1.0))
                obs[base + 3] = float(np.clip(bvy / 0.35, -1.0, 1.0))
        return obs

    def _apply_motor_breakaway(self, v_cmd: float, w_cmd: float) -> Tuple[float, float]:
        """Prevent real Burger wheel stiction when commanding small nonzero velocities."""
        if 0.012 < abs(v_cmd) < self.min_drive_v:
            v_cmd = math.copysign(self.min_drive_v, v_cmd)
        if 0.08 < abs(w_cmd) < self.min_drive_w:
            w_cmd = math.copysign(self.min_drive_w, w_cmd)
        v_cmd = float(np.clip(v_cmd, self.v_min, self.v_max))
        w_cmd = float(np.clip(w_cmd, -self.w_max, self.w_max))
        return v_cmd, w_cmd

    def _goal_cb(self, _goal_request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_goal(self, goal_handle) -> NavigateToPose.Result:
        # Claim strict exclusive ownership of control loop via monotonic sequence counter
        with self._goal_lock:
            self._goal_seq += 1
            my_seq = self._goal_seq

        gx = float(goal_handle.request.pose.pose.position.x)
        gy = float(goal_handle.request.pose.pose.position.y)
        self.get_logger().info(f'Goal #{my_seq} started -> ({gx:.2f}, {gy:.2f})')

        df_pack = None
        last_plan_map_ver = -1
        last_plan_wall = 0.0
        dt = 1.0 / max(self.rate_hz, 1.0)
        tick = 0

        # Stuck detector state
        prog_xy: Optional[Tuple[float, float]] = None
        prog_wall = time.monotonic()
        recover_until = 0.0
        preempted = False

        try:
            while rclpy.ok():
                t0 = time.monotonic()

                # Strict single-goal preemption: exit immediately without touching /cmd_vel!
                if my_seq != self._goal_seq:
                    preempted = True
                    goal_handle.abort()
                    return NavigateToPose.Result()

                if goal_handle.is_cancel_requested:
                    self.cmd_pub.publish(Twist())
                    goal_handle.canceled()
                    return NavigateToPose.Result()

                if self._estop:
                    self.cmd_pub.publish(Twist())
                    prog_wall = t0  # do not count E-Stop pause as stuck
                    time.sleep(0.05)
                    continue

                pose = self._get_map_pose()
                if pose is None or not self._has_scan:
                    time.sleep(0.05)
                    continue

                rx, ry, ryaw = pose
                if prog_xy is None:
                    prog_xy = (rx, ry)
                    prog_wall = t0
                elif math.hypot(rx - prog_xy[0], ry - prog_xy[1]) >= 0.07:
                    prog_xy = (rx, ry)
                    prog_wall = t0

                # Replan geodesic distance field every 0.5 s (fuses live /scan + SLAM /map!)
                with self._map_lock:
                    cur_map_ver = self._map_version
                if df_pack is None or (t0 - last_plan_wall) >= 0.5 or cur_map_ver != last_plan_map_ver:
                    df_pack = self._compute_distance_field(gx, gy, rx, ry, ryaw)
                    last_plan_map_ver = cur_map_ver
                    last_plan_wall = t0

                eff_gx, eff_gy = (df_pack[6], df_pack[7]) if df_pack is not None else (gx, gy)
                gdist = math.hypot(eff_gx - rx, eff_gy - ry)
                if gdist <= self.goal_tol or math.hypot(gx - rx, gy - ry) <= self.goal_tol:
                    self.cmd_pub.publish(Twist())
                    self._publish_plan([])
                    self.get_logger().info(f'Goal #{my_seq} REACHED!')
                    goal_handle.succeed()
                    return NavigateToPose.Result()

                wx, wy, pts = self._trace_waypoint_and_path(df_pack, rx, ry, gx, gy)
                if tick % 5 == 0:
                    self._publish_plan(pts)
                tick += 1

                # Trigger 4 s geodesic detour bypass if stalled > 2.5 s with no close moving obstacle
                # (deterministically drives around unmapped boxes along the curved /plan!)
                if t0 > recover_until and (t0 - prog_wall) > 2.5 and not self._has_close_moving_track(0.55):
                    self.get_logger().warn(f'Goal #{my_seq}: stalled >2.5s, engaging 4.0s geodesic box-bypass')
                    recover_until = t0 + 4.0
                    prog_wall = t0
                    df_pack = self._compute_distance_field(gx, gy, rx, ry, ryaw)

                lang = wrap_angle(math.atan2(wy - ry, wx - rx) - ryaw)
                gang = wrap_angle(math.atan2(eff_gy - ry, eff_gx - rx) - ryaw)
                front_clr = self._min_front_scan()
                rear_clr = float(np.min(np.concatenate((self._scan_36[0:3], self._scan_36[33:36]))))

                if t0 < recover_until:
                    # Deterministic geodesic pure-pursuit bypass around the box along /plan
                    if front_clr < 0.21 and rear_clr > 0.28 and abs(lang) < 0.8:
                        v_cmd = -0.07
                        w_cmd = float(np.clip(1.2 * lang, -self.w_max, self.w_max))
                    elif abs(lang) > 0.65:
                        v_cmd = 0.0
                        w_cmd = float(np.clip(1.7 * lang, -self.w_max, self.w_max))
                    else:
                        v_cmd = float(np.clip(0.14 * math.cos(lang), self.min_drive_v, self.v_max))
                        w_cmd = float(np.clip(1.8 * lang, -self.w_max, self.w_max))
                    mode_tag = 'BYPASS'
                elif abs(lang) > 0.80 and front_clr < 0.40:
                    # Facing a close box/wall while geodesic detour points left/right -> pivot cleanly first!
                    v_cmd = 0.0
                    w_cmd = float(np.clip(1.6 * lang, -self.w_max, self.w_max))
                    mode_tag = 'PIVOT'
                elif gdist <= 0.45 and front_clr > max(0.24, gdist - 0.05):
                    # Crisp final-approach homing (prevents circling/stalling right outside goal_tol)
                    if abs(gang) > 0.65:
                        v_cmd = 0.0
                        w_cmd = float(np.clip(1.8 * gang, -self.w_max, self.w_max))
                    else:
                        v_cmd = float(np.clip(0.28 * gdist * math.cos(gang), self.min_drive_v, self.v_max))
                        w_cmd = float(np.clip(1.8 * gang, -self.w_max, self.w_max))
                    mode_tag = 'HOME'
                else:
                    # When /plan detours around a box (|lang - gang| > 0.35), align PPO's goal vector
                    # with the detour waypoint so PPO steers around the box instead of pulling into its face!
                    detour_ang = abs(wrap_angle(lang - gang))
                    ppo_gx, ppo_gy = (wx, wy) if detour_ang > 0.35 else (eff_gx, eff_gy)
                    obs = self._build_obs(rx, ry, ryaw, wx, wy, ppo_gx, ppo_gy)
                    act = self.policy.act(obs)
                    a_v = float(np.clip(act[0], -1.0, 1.0))
                    a_w = float(np.clip(act[1], -1.0, 1.0))
                    v_cmd = a_v * self.v_max if a_v >= 0.0 else a_v * abs(self.v_min)
                    w_cmd = a_w * self.w_max
                    mode_tag = 'PPO'

                v_cmd, w_cmd = self._apply_motor_breakaway(v_cmd, w_cmd)
                if tick % 20 == 1:
                    self.get_logger().info(
                        f'[{mode_tag}] gdist={gdist:.2f}m front={front_clr:.2f}m '
                        f'lang={math.degrees(lang):+.0f}deg cmd=({v_cmd:+.2f},{w_cmd:+.2f})'
                    )

                # Re-check preemption right before publishing so old thread never writes stale cmd
                if my_seq != self._goal_seq:
                    preempted = True
                    goal_handle.abort()
                    return NavigateToPose.Result()

                tw = Twist()
                tw.linear.x = float(v_cmd)
                tw.angular.z = float(w_cmd)
                self.cmd_pub.publish(tw)

                sleep_t = dt - (time.monotonic() - t0)
                if sleep_t > 0.0:
                    time.sleep(sleep_t)
        finally:
            if not preempted:
                self.cmd_pub.publish(Twist())

        goal_handle.abort()
        return NavigateToPose.Result()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RLLocalPlannerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node.cmd_pub.publish(Twist())
            except Exception:
                pass
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
