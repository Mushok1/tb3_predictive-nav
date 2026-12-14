#!/usr/bin/env python3
"""Fast vectorized 2D dynamic simulator for TurtleBot3 Burger (500x faster than Gazebo).

Matches Gazebo Week 7 arenas (S1_fixed, S2_moving_patrol, S3_moving_dense, S4_fixed_and_moving)
plus S5_changing (randomized static layouts, non-linear / erratic moving obstacles that change
speed & direction mid-run, mid-episode pop-up unmapped obstacles, and sensor/motion noise).

Observation vector (54 floats, 100% real-sensor compatible with ROS 2 /scan, /odom, /plan, /tracked_obstacles/json):
  - [0:36]  36 min-pooled 360-deg LiDAR sectors (10 deg each, normalized range / 3.5)
  - [36:39] Lookahead waypoint in robot body frame: (dist / 2.0, cos(ang), sin(ang))
  - [39:42] Final goal in robot body frame: (dist / 4.0, cos(ang), sin(ang))
  - [42:44] Current robot velocity: (v / 0.22, w / 2.2)
  - [44:56] Top-3 nearest tracked moving obstacles in robot body frame:
            each (rel_x / 2.0, rel_y / 2.0, rel_vx / 0.35, rel_vy / 0.35) -> 12 floats
Total OBS_DIM = 56.
Action space (2 floats in [-1, 1]):
  - a_v -> linear velocity in [-0.20, 0.22] m/s
  - a_w -> angular velocity in [-2.2, 2.2] rad/s
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple

import numpy as np

OBS_DIM = 56
ACT_DIM = 2

ARENA_HALF = 1.50
GRID_RES = 0.05
GRID_N = int(round((2.0 * ARENA_HALF) / GRID_RES))  # 60x60

V_MAX = 0.22
V_MIN = -0.20
W_MAX = 2.2
ROBOT_RADIUS = 0.105
COLLISION_DIST = 0.125
GOAL_TOL = 0.18
LIDAR_MIN = 0.12
LIDAR_MAX = 3.50
N_SECTORS = 36
N_RAYS = 72  # 2 rays per 10-deg sector -> sector min catches sharp box corners
TOP_K_TRACKS = 3

# Exact fixed boxes from worlds/arena_3x3.world: (cx, cy, width, height)
FIXED_BOXES_ARENA: List[Tuple[float, float, float, float]] = [
    (-0.45,  0.55, 0.32, 0.32),
    ( 0.55, -0.45, 0.32, 0.32),
    ( 0.55,  0.65, 0.28, 0.28),
    (-0.55, -0.50, 0.28, 0.28),
]

PATROL_LANES_OPEN = [
    ((-0.80,  0.00), (0.80,  0.00)),
    (( 0.00, -0.80), (0.00,  0.80)),
    ((-0.80,  0.55), (0.80,  0.55)),
    ((-0.80, -0.55), (0.80, -0.55)),
    (( 0.55, -0.80), (0.55,  0.80)),
    ((-0.55, -0.80), (-0.55, 0.80)),
]

PATROL_LANES_BOTH = [
    ((-0.90,  0.02), (0.90,  0.02)),
    (( 0.05, -0.90), (0.05,  0.90)),
    ((-0.75, -1.05), (0.75, -1.05)),
    ((-0.75,  1.12), (0.75,  1.12)),
    (( 1.05, -0.75), (1.05,  0.75)),
    ((-1.05, -0.75), (-1.05, 0.75)),
]

WEEK2_GOALS = [
    ( 1.10, -1.10),
    ( 1.10,  1.10),
    (-1.10,  1.10),
    ( 0.00,  0.00),
    ( 1.10,  0.10),
    (-0.05,  1.15),
    (-1.15,  0.05),
    ( 0.00, -1.15),
    ( 1.10,  1.10),
    (-1.10, -1.10),
]


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def action_to_vw(action: np.ndarray) -> Tuple[float, float]:
    a_v = float(np.clip(action[0], -1.0, 1.0))
    a_w = float(np.clip(action[1], -1.0, 1.0))
    v = a_v * V_MAX if a_v >= 0.0 else a_v * abs(V_MIN)
    w = a_w * W_MAX
    return v, w


def vw_to_action(v: float, w: float) -> np.ndarray:
    a_v = v / V_MAX if v >= 0.0 else v / abs(V_MIN)
    a_w = w / W_MAX
    return np.array([np.clip(a_v, -1.0, 1.0), np.clip(a_w, -1.0, 1.0)], dtype=np.float32)


@dataclass
class MovingObstacle:
    x: float
    y: float
    vx: float
    vy: float
    radius: float
    mode: str  # 'patrol', 'bounce', 'erratic'
    p0: Tuple[float, float] = (0.0, 0.0)
    p1: Tuple[float, float] = (0.0, 0.0)
    speed: float = 0.12
    patrol_dir: int = 1
    change_timer: float = 0.0
    pause_timer: float = 0.0


def build_grid_distance_field(
    boxes: List[Tuple[float, float, float, float]],
    gx: float,
    gy: float,
    inflate_m: float = 0.215,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compute 60x60 5cm static occupancy + BFS geodesic distance field to (gx, gy) in <1 ms."""
    occ = np.zeros((GRID_N, GRID_N), dtype=bool)
    # Outer wall inflation (2 cells = 0.10 m, plus wall margin)
    wall_cells = max(1, int(math.ceil(inflate_m / GRID_RES)))
    occ[:wall_cells, :] = True
    occ[-wall_cells:, :] = True
    occ[:, :wall_cells] = True
    occ[:, -wall_cells:] = True

    xs = -ARENA_HALF + (np.arange(GRID_N) + 0.5) * GRID_RES
    ys = -ARENA_HALF + (np.arange(GRID_N) + 0.5) * GRID_RES
    Xg, Yg = np.meshgrid(xs, ys)  # (row=y, col=x)

    for cx, cy, bw, bh in boxes:
        hx = 0.5 * bw + inflate_m
        hy = 0.5 * bh + inflate_m
        occ |= (np.abs(Xg - cx) <= hx) & (np.abs(Yg - cy) <= hy)

    gc = int(np.clip(math.floor((gx + ARENA_HALF) / GRID_RES), 0, GRID_N - 1))
    gr = int(np.clip(math.floor((gy + ARENA_HALF) / GRID_RES), 0, GRID_N - 1))
    occ[gr, gc] = False

    dist = np.full((GRID_N, GRID_N), np.inf, dtype=np.float32)
    dist[gr, gc] = 0.0
    q = deque([(gr, gc)])
    # 8-connected Dijkstra-like BFS with 1.0 / 1.414 step costs
    nbrs = [
        (-1, 0, GRID_RES), (1, 0, GRID_RES), (0, -1, GRID_RES), (0, 1, GRID_RES),
        (-1, -1, GRID_RES * 1.4142), (-1, 1, GRID_RES * 1.4142),
        (1, -1, GRID_RES * 1.4142), (1, 1, GRID_RES * 1.4142),
    ]
    while q:
        r, c = q.popleft()
        d0 = dist[r, c]
        for dr, dc, cost in nbrs:
            nr, nc = r + dr, c + dc
            if 0 <= nr < GRID_N and 0 <= nc < GRID_N and not occ[nr, nc]:
                nd = d0 + cost
                if nd + 1e-4 < dist[nr, nc]:
                    dist[nr, nc] = nd
                    q.append((nr, nc))
    return occ, dist


def trace_lookahead(
    dist_field: np.ndarray,
    rx: float,
    ry: float,
    gx: float,
    gy: float,
    lookahead_m: float = 0.55,
) -> Tuple[float, float]:
    """Follow steepest descent on geodesic distance field for ~lookahead_m to get local waypoint."""
    if math.hypot(gx - rx, gy - ry) <= lookahead_m:
        return gx, gy

    c = int(np.clip(math.floor((rx + ARENA_HALF) / GRID_RES), 0, GRID_N - 1))
    r = int(np.clip(math.floor((ry + ARENA_HALF) / GRID_RES), 0, GRID_N - 1))

    # If robot is in an inflated cell, snap to nearest finite neighbor
    if not np.isfinite(dist_field[r, c]):
        best_d = np.inf
        best_rc = (r, c)
        for dr in range(-3, 4):
            for dc in range(-3, 4):
                nr, nc = r + dr, c + dc
                if 0 <= nr < GRID_N and 0 <= nc < GRID_N and dist_field[nr, nc] < best_d:
                    best_d = dist_field[nr, nc]
                    best_rc = (nr, nc)
        r, c = best_rc
        if not np.isfinite(best_d):
            return gx, gy

    steps = max(1, int(round(lookahead_m / GRID_RES)))
    for _ in range(steps):
        best_d = dist_field[r, c]
        best_rc = (r, c)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nr, nc = r + dr, c + dc
                if 0 <= nr < GRID_N and 0 <= nc < GRID_N and dist_field[nr, nc] < best_d:
                    best_d = dist_field[nr, nc]
                    best_rc = (nr, nc)
        if best_rc == (r, c):
            break
        r, c = best_rc

    wx = -ARENA_HALF + (c + 0.5) * GRID_RES
    wy = -ARENA_HALF + (r + 0.5) * GRID_RES
    return wx, wy


class DynamicTB3Env:
    """Fast 2D kinematic & raycast environment for BC + PPO fine-tuning."""

    def __init__(
        self,
        dt: float = 0.10,
        max_steps: int = 450,
        domain_rand: bool = True,
        seed: int = 42,
    ) -> None:
        self.dt = dt
        self.max_steps = max_steps
        self.domain_rand = domain_rand
        self.rng = np.random.default_rng(seed)

        # Precompute 72 ray angles in robot body frame [-pi, pi)
        # Sector k covers [-pi + k*10deg, -pi + (k+1)*10deg)
        self._ray_angles = np.linspace(-math.pi, math.pi, N_RAYS, endpoint=False) + (math.pi / N_RAYS)

        self.scenario = 'S5_changing'
        self.boxes: List[Tuple[float, float, float, float]] = []
        self.popup_boxes: List[Tuple[float, float, float, float]] = []
        self.obstacles: List[MovingObstacle] = []
        self.rx = -1.10
        self.ry = -1.10
        self.ryaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.prev_v = 0.0
        self.prev_w = 0.0
        self.gx = 1.10
        self.gy = 1.10
        self.step_count = 0
        self.path_len = 0.0
        self.min_clearance = 9.9
        self.popup_step = -1
        self.motor_alpha = 0.75
        self.lidar_noise_std = 0.012
        self.track_vel_noise = 0.02

        self._occ = np.zeros((GRID_N, GRID_N), dtype=bool)
        self._dist_field = np.zeros((GRID_N, GRID_N), dtype=np.float32)
        self._prev_geo = 0.0
        self._last_scan_72 = np.full(N_RAYS, LIDAR_MAX, dtype=np.float32)
        self._last_scan_36 = np.full(N_SECTORS, LIDAR_MAX, dtype=np.float32)
        self._last_tracks_odom: List[Dict] = []

    def _point_clearance_static(self, x: float, y: float, boxes: List[Tuple[float, float, float, float]]) -> float:
        d_wall = min(ARENA_HALF - x, x + ARENA_HALF, ARENA_HALF - y, y + ARENA_HALF)
        best = d_wall
        for cx, cy, bw, bh in boxes:
            dx = max(abs(x - cx) - 0.5 * bw, 0.0)
            dy = max(abs(y - cy) - 0.5 * bh, 0.0)
            best = min(best, math.hypot(dx, dy))
        return best

    def _sample_free_point(
        self,
        boxes: List[Tuple[float, float, float, float]],
        margin: float = 0.28,
        min_dist_from: Optional[Tuple[float, float, float]] = None,
    ) -> Tuple[float, float]:
        for _ in range(150):
            x = float(self.rng.uniform(-ARENA_HALF + margin, ARENA_HALF - margin))
            y = float(self.rng.uniform(-ARENA_HALF + margin, ARENA_HALF - margin))
            if self._point_clearance_static(x, y, boxes) < margin:
                continue
            if min_dist_from is not None:
                fx, fy, md = min_dist_from
                if math.hypot(x - fx, y - fy) < md:
                    continue
            return x, y
        return -1.10, -1.10

    def _spawn_patrol_obstacles(self, lanes: list, n_obs: int, v_lo: float, v_hi: float) -> List[MovingObstacle]:
        obs_list = []
        for i in range(min(n_obs, len(lanes))):
            p0, p1 = lanes[i]
            t0 = float(self.rng.uniform(0.15, 0.85))
            x = p0[0] + t0 * (p1[0] - p0[0])
            y = p0[1] + t0 * (p1[1] - p0[1])
            spd = float(self.rng.uniform(v_lo, v_hi))
            pdir = 1 if self.rng.random() < 0.5 else -1
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            L = max(math.hypot(dx, dy), 1e-6)
            vx = pdir * spd * (dx / L)
            vy = pdir * spd * (dy / L)
            obs_list.append(MovingObstacle(x, y, vx, vy, 0.08, 'patrol', p0, p1, spd, pdir))
        return obs_list

    def _spawn_bounce_or_erratic(
        self,
        n_obs: int,
        v_lo: float,
        v_hi: float,
        mode: str,
        boxes: List[Tuple[float, float, float, float]],
        rx: float,
        ry: float,
    ) -> List[MovingObstacle]:
        obs_list = []
        for _ in range(n_obs):
            x, y = self._sample_free_point(boxes, margin=0.26, min_dist_from=(rx, ry, 0.55))
            ang = float(self.rng.uniform(-math.pi, math.pi))
            spd = float(self.rng.uniform(v_lo, v_hi))
            rad = float(self.rng.uniform(0.075, 0.11)) if mode == 'erratic' else 0.08
            obs_list.append(MovingObstacle(
                x=x, y=y, vx=spd * math.cos(ang), vy=spd * math.sin(ang),
                radius=rad, mode=mode, speed=spd,
                change_timer=float(self.rng.uniform(1.5, 4.5)),
            ))
        return obs_list

    def reset(
        self,
        scenario: str = 'S5_changing',
        start_pose: Optional[Tuple[float, float, float]] = None,
        goal_xy: Optional[Tuple[float, float]] = None,
    ) -> np.ndarray:
        self.scenario = scenario
        self.popup_boxes = []
        self.popup_step = -1
        self.step_count = 0
        self.path_len = 0.0
        self.min_clearance = 9.9
        self.v = 0.0
        self.w = 0.0
        self.prev_v = 0.0
        self.prev_w = 0.0

        # Domain randomization of dynamics & noise
        if self.domain_rand:
            self.motor_alpha = float(self.rng.uniform(0.55, 0.90))
            self.lidar_noise_std = float(self.rng.uniform(0.005, 0.018))
            self.track_vel_noise = float(self.rng.uniform(0.010, 0.030))
        else:
            self.motor_alpha = 0.78
            self.lidar_noise_std = 0.008
            self.track_vel_noise = 0.015

        # 1. Static boxes
        if scenario in ('S1_fixed', 'S4_fixed_and_moving'):
            self.boxes = list(FIXED_BOXES_ARENA)
        elif scenario in ('S2_moving_patrol', 'S3_moving_dense'):
            self.boxes = []
        else:  # S5_changing: procedural randomized arena
            n_boxes = int(self.rng.integers(1, 6))
            self.boxes = []
            for _ in range(n_boxes):
                for _try in range(40):
                    cx = float(self.rng.uniform(-0.95, 0.95))
                    cy = float(self.rng.uniform(-0.95, 0.95))
                    bw = float(self.rng.uniform(0.22, 0.40))
                    bh = float(self.rng.uniform(0.22, 0.40))
                    # Keep >= 0.48 m gap between boxes so Burger always has navigable corridors
                    ok = True
                    for ox, oy, obw, obh in self.boxes:
                        if abs(cx - ox) < 0.5 * (bw + obw) + 0.46 and abs(cy - oy) < 0.5 * (bh + obh) + 0.46:
                            ok = False
                            break
                    if ok:
                        self.boxes.append((cx, cy, bw, bh))
                        break

        # 2. Robot start & goal
        if start_pose is not None:
            self.rx, self.ry, self.ryaw = start_pose
        else:
            self.rx, self.ry = self._sample_free_point(self.boxes, margin=0.28)
            self.ryaw = float(self.rng.uniform(-math.pi, math.pi))

        if goal_xy is not None:
            self.gx, self.gy = goal_xy
        else:
            self.gx, self.gy = self._sample_free_point(
                self.boxes, margin=0.28, min_dist_from=(self.rx, self.ry, 1.35)
            )

        # Build static geodesic distance field (5 cm grid)
        self._occ, self._dist_field = build_grid_distance_field(self.boxes, self.gx, self.gy)
        self._prev_geo = self._geodesic_dist(self.rx, self.ry)

        # 3. Moving obstacles
        if scenario == 'S1_fixed':
            self.obstacles = []
        elif scenario == 'S2_moving_patrol':
            self.obstacles = self._spawn_patrol_obstacles(PATROL_LANES_OPEN, 3, 0.05, 0.20)
        elif scenario == 'S3_moving_dense':
            self.obstacles = self._spawn_bounce_or_erratic(5, 0.08, 0.20, 'bounce', self.boxes, self.rx, self.ry)
        elif scenario == 'S4_fixed_and_moving':
            self.obstacles = self._spawn_patrol_obstacles(PATROL_LANES_BOTH, 3, 0.05, 0.20)
        else:  # S5_changing
            n_dyn = int(self.rng.integers(2, 7))
            n_err = max(1, n_dyn // 2)
            n_bnc = n_dyn - n_err
            self.obstacles = (
                self._spawn_bounce_or_erratic(n_err, 0.06, 0.26, 'erratic', self.boxes, self.rx, self.ry)
                + self._spawn_bounce_or_erratic(n_bnc, 0.06, 0.22, 'bounce', self.boxes, self.rx, self.ry)
            )
            # 60% chance of a mid-episode pop-up unmapped obstacle!
            if self.rng.random() < 0.60:
                self.popup_step = int(self.rng.integers(50, 140))

        # Push away any patrol obstacle spawned right on top of start pose
        for ob in self.obstacles:
            if math.hypot(ob.x - self.rx, ob.y - self.ry) < 0.45:
                ob.x, ob.y = self._sample_free_point(self.boxes, margin=0.26, min_dist_from=(self.rx, self.ry, 0.60))

        self._update_sensors()
        return self.get_obs()

    def _geodesic_dist(self, x: float, y: float) -> float:
        c = int(np.clip(math.floor((x + ARENA_HALF) / GRID_RES), 0, GRID_N - 1))
        r = int(np.clip(math.floor((y + ARENA_HALF) / GRID_RES), 0, GRID_N - 1))
        d = float(self._dist_field[r, c])
        if math.isfinite(d):
            return d
        return math.hypot(self.gx - x, self.gy - y) + 0.5

    def _step_obstacles(self) -> None:
        all_boxes = self.boxes + self.popup_boxes
        for ob in self.obstacles:
            if ob.mode == 'patrol':
                target = ob.p1 if ob.patrol_dir > 0 else ob.p0
                dx, dy = target[0] - ob.x, target[1] - ob.y
                rem = math.hypot(dx, dy)
                step_d = ob.speed * self.dt
                if rem <= step_d + 1e-4:
                    ob.x, ob.y = target
                    ob.patrol_dir *= -1
                    nxt = ob.p1 if ob.patrol_dir > 0 else ob.p0
                    ndx, ndy = nxt[0] - ob.x, nxt[1] - ob.y
                    nL = max(math.hypot(ndx, ndy), 1e-6)
                    ob.vx = ob.speed * ndx / nL
                    ob.vy = ob.speed * ndy / nL
                else:
                    ob.vx = ob.speed * dx / rem
                    ob.vy = ob.speed * dy / rem
                    ob.x += ob.vx * self.dt
                    ob.y += ob.vy * self.dt
            else:
                # Bounce or erratic (non-stationary velocity/direction/pause changes)
                if ob.mode == 'erratic':
                    if ob.pause_timer > 0.0:
                        ob.pause_timer -= self.dt
                        ob.vx, ob.vy = 0.0, 0.0
                        continue
                    ob.change_timer -= self.dt
                    if ob.change_timer <= 0.0:
                        ob.change_timer = float(self.rng.uniform(1.8, 4.5))
                        if self.rng.random() < 0.18:
                            ob.pause_timer = float(self.rng.uniform(0.8, 2.0))
                            ob.vx, ob.vy = 0.0, 0.0
                            continue
                        ang = math.atan2(ob.vy, ob.vx) + float(self.rng.uniform(-1.3, 1.3))
                        ob.speed = float(self.rng.uniform(0.06, 0.26))
                        ob.vx = ob.speed * math.cos(ang)
                        ob.vy = ob.speed * math.sin(ang)

                nx = ob.x + ob.vx * self.dt
                ny = ob.y + ob.vy * self.dt
                lim = ARENA_HALF - ob.radius - 0.08
                if nx < -lim or nx > lim:
                    ob.vx = -ob.vx
                    nx = float(np.clip(nx, -lim, lim))
                if ny < -lim or ny > lim:
                    ob.vy = -ob.vy
                    ny = float(np.clip(ny, -lim, lim))

                # Reflect off static boxes cleanly
                for cx, cy, bw, bh in all_boxes:
                    hx = 0.5 * bw + ob.radius + 0.04
                    hy = 0.5 * bh + ob.radius + 0.04
                    if abs(nx - cx) < hx and abs(ny - cy) < hy:
                        pen_x = hx - abs(nx - cx)
                        pen_y = hy - abs(ny - cy)
                        if pen_x < pen_y:
                            ob.vx = -ob.vx
                            nx = ob.x
                        else:
                            ob.vy = -ob.vy
                            ny = ob.y
                        break
                ob.x, ob.y = nx, ny

    def _raycast_72(self) -> np.ndarray:
        """Exact vectorized 72-ray 2D LiDAR against walls, static boxes, popup boxes, and moving cylinders."""
        # Account for Burger base_scan offset (-0.032 m in base_link)
        sx = self.rx - 0.032 * math.cos(self.ryaw)
        sy = self.ry - 0.032 * math.sin(self.ryaw)
        angles_w = self.ryaw + self._ray_angles  # (R,)
        dx = np.cos(angles_w)
        dy = np.sin(angles_w)
        dx_safe = np.where(np.abs(dx) < 1e-8, 1e-8, dx)
        dy_safe = np.where(np.abs(dy) < 1e-8, 1e-8, dy)

        ranges = np.full(N_RAYS, LIDAR_MAX, dtype=np.float64)

        # 1. Arena boundary walls at x=+-ARENA_HALF, y=+-ARENA_HALF
        for wx in (-ARENA_HALF, ARENA_HALF):
            t = (wx - sx) / dx_safe
            y_hit = sy + t * dy
            hit = (t > 0.0) & (np.abs(y_hit) <= ARENA_HALF + 1e-6)
            ranges = np.where(hit & (t < ranges), t, ranges)
        for wy in (-ARENA_HALF, ARENA_HALF):
            t = (wy - sy) / dy_safe
            x_hit = sx + t * dx
            hit = (t > 0.0) & (np.abs(x_hit) <= ARENA_HALF + 1e-6)
            ranges = np.where(hit & (t < ranges), t, ranges)

        # 2. All boxes (slab intersection)
        for cx, cy, bw, bh in (self.boxes + self.popup_boxes):
            x0, x1 = cx - 0.5 * bw, cx + 0.5 * bw
            y0, y1 = cy - 0.5 * bh, cy + 0.5 * bh
            tx1 = (x0 - sx) / dx_safe
            tx2 = (x1 - sx) / dx_safe
            tmin_x = np.minimum(tx1, tx2)
            tmax_x = np.maximum(tx1, tx2)
            ty1 = (y0 - sy) / dy_safe
            ty2 = (y1 - sy) / dy_safe
            tmin_y = np.minimum(ty1, ty2)
            tmax_y = np.maximum(ty1, ty2)
            t_enter = np.maximum(tmin_x, tmin_y)
            t_exit = np.minimum(tmax_x, tmax_y)
            hit = (t_exit >= np.maximum(t_enter, 0.0)) & (t_enter > 0.0)
            ranges = np.where(hit & (t_enter < ranges), t_enter, ranges)

        # 3. Moving cylinders (ray-circle intersection)
        for ob in self.obstacles:
            ocx = sx - ob.x
            ocy = sy - ob.y
            b = ocx * dx + ocy * dy
            c = ocx * ocx + ocy * ocy - ob.radius * ob.radius
            disc = b * b - c
            valid = disc >= 0.0
            sqrt_d = np.sqrt(np.maximum(disc, 0.0))
            t = -b - sqrt_d
            hit = valid & (t > 0.0)
            ranges = np.where(hit & (t < ranges), t, ranges)

        if self.lidar_noise_std > 0.0:
            ranges = ranges + self.rng.normal(0.0, self.lidar_noise_std, size=N_RAYS)
        return np.clip(ranges, LIDAR_MIN, LIDAR_MAX).astype(np.float32)

    def _update_sensors(self) -> None:
        self._last_scan_72 = self._raycast_72()
        scan_noisy = self._last_scan_72.copy()
        if self.domain_rand:
            # 2% random ray dropouts (set to max range, like real LDS-01/02)
            drop = self.rng.random(N_RAYS) < 0.02
            scan_noisy[drop] = LIDAR_MAX
        # Min-pool pairs into 36 sectors (10 deg each)
        self._last_scan_36 = np.min(scan_noisy.reshape(N_SECTORS, 2), axis=1)

        # Build simulated Kalman-tracked obstacles (only line-of-sight visible within 3.2 m!)
        tracks = []
        for idx, ob in enumerate(self.obstacles):
            d = math.hypot(ob.x - self.rx, ob.y - self.ry)
            if d > 3.2:
                continue
            # Check simple occlusion: does LiDAR ray toward obstacle reach near it?
            ang_rel = wrap_angle(math.atan2(ob.y - self.ry, ob.x - self.rx) - self.ryaw)
            ray_idx = int(np.clip(math.floor((ang_rel + math.pi) / (2.0 * math.pi) * N_RAYS), 0, N_RAYS - 1))
            if self._last_scan_72[ray_idx] + 0.18 < d - ob.radius:
                continue  # occluded behind a fixed box (realistic 2D LiDAR!)
            vx_m = ob.vx + float(self.rng.normal(0.0, self.track_vel_noise))
            vy_m = ob.vy + float(self.rng.normal(0.0, self.track_vel_noise))
            tracks.append({
                'id': idx,
                'x': ob.x + float(self.rng.normal(0.0, 0.015)),
                'y': ob.y + float(self.rng.normal(0.0, 0.015)),
                'vx': vx_m,
                'vy': vy_m,
                'radius': ob.radius,
                'hits': 5,
            })
        self._last_tracks_odom = tracks

    def get_true_clearance(self) -> float:
        all_boxes = self.boxes + self.popup_boxes
        clr = self._point_clearance_static(self.rx, self.ry, all_boxes)
        for ob in self.obstacles:
            clr = min(clr, math.hypot(self.rx - ob.x, self.ry - ob.y) - ob.radius)
        return clr

    def get_lookahead_xy(self) -> Tuple[float, float]:
        return trace_lookahead(self._dist_field, self.rx, self.ry, self.gx, self.gy, lookahead_m=0.55)

    def get_obs(self) -> np.ndarray:
        obs = np.zeros(OBS_DIM, dtype=np.float32)
        obs[0:N_SECTORS] = np.clip(self._last_scan_36 / LIDAR_MAX, 0.0, 1.0)

        c, s = math.cos(self.ryaw), math.sin(self.ryaw)

        # Lookahead waypoint in body frame
        wx, wy = self.get_lookahead_xy()
        ldx, ldy = wx - self.rx, wy - self.ry
        ldist = math.hypot(ldx, ldy)
        lang = wrap_angle(math.atan2(ldy, ldx) - self.ryaw)
        obs[36] = min(ldist, 2.0) / 2.0
        obs[37] = math.cos(lang)
        obs[38] = math.sin(lang)

        # Final goal in body frame
        gdx, gdy = self.gx - self.rx, self.gy - self.ry
        gdist = math.hypot(gdx, gdy)
        gang = wrap_angle(math.atan2(gdy, gdx) - self.ryaw)
        obs[39] = min(gdist, 4.0) / 4.0
        obs[40] = math.cos(gang)
        obs[41] = math.sin(gang)

        # Robot current velocity
        obs[42] = float(np.clip(self.v / V_MAX, -1.0, 1.0))
        obs[43] = float(np.clip(self.w / W_MAX, -1.0, 1.0))

        # Top-3 nearest visible tracked obstacles in robot body frame
        ranked = sorted(
            self._last_tracks_odom,
            key=lambda tr: math.hypot(tr['x'] - self.rx, tr['y'] - self.ry),
        )[:TOP_K_TRACKS]
        for i, tr in enumerate(ranked):
            base = 44 + i * 4
            dx_w = tr['x'] - self.rx
            dy_w = tr['y'] - self.ry
            bx = dx_w * c + dy_w * s
            by = -dx_w * s + dy_w * c
            bvx = tr['vx'] * c + tr['vy'] * s
            bvy = -tr['vx'] * s + tr['vy'] * c
            obs[base + 0] = float(np.clip(bx / 2.0, -1.0, 1.0))
            obs[base + 1] = float(np.clip(by / 2.0, -1.0, 1.0))
            obs[base + 2] = float(np.clip(bvx / 0.35, -1.0, 1.0))
            obs[base + 3] = float(np.clip(bvy / 0.35, -1.0, 1.0))
        return obs

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, Dict]:
        self.step_count += 1
        v_cmd, w_cmd = action_to_vw(action)

        # First-order velocity smoothing (matches Burger motor inertia)
        self.prev_v, self.prev_w = self.v, self.w
        self.v = self.motor_alpha * v_cmd + (1.0 - self.motor_alpha) * self.v
        self.w = self.motor_alpha * w_cmd + (1.0 - self.motor_alpha) * self.w

        # Exact unicycle integration
        old_x, old_y = self.rx, self.ry
        if abs(self.w) < 1e-4:
            self.rx += self.v * self.dt * math.cos(self.ryaw)
            self.ry += self.v * self.dt * math.sin(self.ryaw)
        else:
            r_arc = self.v / self.w
            self.rx += r_arc * (math.sin(self.ryaw + self.w * self.dt) - math.sin(self.ryaw))
            self.ry -= r_arc * (math.cos(self.ryaw + self.w * self.dt) - math.cos(self.ryaw))
        self.ryaw = wrap_angle(self.ryaw + self.w * self.dt)
        self.path_len += math.hypot(self.rx - old_x, self.ry - old_y)

        # Advance moving obstacles
        self._step_obstacles()

        # Optional mid-episode pop-up unmapped obstacle in S5_changing
        if self.popup_step > 0 and self.step_count == self.popup_step:
            px, py = self._sample_free_point(
                self.boxes, margin=0.35, min_dist_from=(self.rx, self.ry, 0.70)
            )
            if math.hypot(px - self.gx, py - self.gy) > 0.45:
                self.popup_boxes.append((px, py, 0.24, 0.24))

        self._update_sensors()

        # Check true clearance & goal
        clr = self.get_true_clearance()
        self.min_clearance = min(self.min_clearance, clr)
        goal_dist = math.hypot(self.gx - self.rx, self.gy - self.ry)

        collision = clr < COLLISION_DIST
        reached = (goal_dist <= GOAL_TOL) and (not collision)
        timeout = (self.step_count >= self.max_steps) and (not reached) and (not collision)
        done = collision or reached or timeout

        # Dense geodesic progress + safety + smoothness reward
        geo_now = self._geodesic_dist(self.rx, self.ry)
        progress = self._prev_geo - geo_now
        self._prev_geo = geo_now

        reward = 10.0 * progress - 0.035  # strong geodesic progress + mild time pressure
        # Smooth clearance shaping inside 0.25 m so policy keeps a safe buffer
        if clr < 0.25:
            reward -= 2.5 * (0.25 - clr)
        # Smoothness penalty
        dv = self.v - self.prev_v
        dw = self.w - self.prev_w
        reward -= 0.08 * (dv * dv) + 0.008 * (dw * dw)
        # Slight penalty for excessive reversing when clear
        if self.v < -0.02 and clr > 0.30:
            reward -= 0.04

        if reached:
            reward += 35.0
        elif collision:
            reward -= 45.0
        elif timeout:
            reward -= 10.0

        info = {
            'success': reached,
            'collision': collision,
            'timeout': timeout,
            'min_clearance': self.min_clearance,
            'path_length': self.path_len,
            'elapsed_sec': self.step_count * self.dt,
            'goal_dist': goal_dist,
        }
        return self.get_obs(), float(reward), done, info
