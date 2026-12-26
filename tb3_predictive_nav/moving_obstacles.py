#!/usr/bin/env python3
"""Seeded moving-cylinder obstacle controller for Gazebo Classic (ROS 2 Humble).

Spawns 3-6 kinematic cylinders (0.05-0.20 m/s) in the 3x3 m arena, moves them
smoothly via /gazebo/set_entity_state, and publishes ground-truth poses/velocities
for Week 4-5 detection and tracking evaluation.
"""

import json
import math
import random
import time
from dataclasses import dataclass
from typing import List, Tuple

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SpawnEntity
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

# Matches worlds/arena_3x3.world interior bounds and fixed boxes
ARENA_HALF = 1.50
WALL_MARGIN = 0.22
FIXED_BOXES: List[Tuple[float, float, float, float]] = [
    (-0.45, 0.55, 0.32, 0.32),
    (0.55, -0.45, 0.32, 0.32),
    (0.55, 0.65, 0.28, 0.28),
    (-0.55, -0.50, 0.28, 0.28),
]

# Patrol lanes for open arena (no fixed boxes): interior crossing lanes
PATROL_LANES_OPEN = [
    ((-0.80,  0.00), (0.80,  0.00)),  # horizontal center
    (( 0.00, -0.80), (0.00,  0.80)),  # vertical center
    ((-0.80,  0.55), (0.80,  0.55)),  # upper-mid horizontal
    ((-0.80, -0.55), (0.80, -0.55)),  # lower-mid horizontal
    (( 0.55, -0.80), (0.55,  0.80)),  # right-mid vertical
    ((-0.55, -0.80), (-0.55, 0.80)),  # left-mid vertical
]

# Patrol lanes for arena_3x3 (with 4 fixed boxes): strictly in clear corridors (>= 0.33 m from boxes)
PATROL_LANES_BOTH = [
    ((-0.90,  0.02), (0.90,  0.02)),  # horizontal center corridor
    (( 0.05, -0.90), (0.05,  0.90)),  # vertical center corridor
    ((-0.75, -1.05), (0.75, -1.05)),  # south corridor
    ((-0.75,  1.12), (0.75,  1.12)),  # north corridor
    (( 1.05, -0.75), (1.05,  0.75)),  # east corridor
    ((-1.05, -0.75), (-1.05, 0.75)),  # west corridor
]

# Patrol lanes for crossroads (4-way hallway intersection)
PATROL_LANES_CROSSROADS = [
    ((-1.40,  0.32), ( 1.40,  0.32)),  # east-west upper lane
    (( 1.40, -0.32), (-1.40, -0.32)),  # east-west lower lane
    (( 0.32, -1.40), ( 0.32,  1.40)),  # north-south right lane
    ((-0.32,  1.40), (-0.32, -1.40)),  # north-south left lane
]

# Patrol lanes for slalom (weaving cleanly between the 3 staggered baffles)
PATROL_LANES_SLALOM = [
    ((-0.42, -1.05), (-0.42,  1.05)),  # vertical lane between baffle 1 & 2
    (( 0.42,  1.05), ( 0.42, -1.05)),  # vertical lane between baffle 2 & 3
    (( 1.40, -1.00), ( 1.40,  1.00)),  # vertical lane east of baffle 3
    ((-1.40,  1.00), (-1.40, -1.00)),  # vertical lane west of baffle 1
]


# worlds/arena_gaps.world: box row across y=0 with gaps of 0.34 m (x -0.85..-0.51) and 0.40 m
# (x 0.16..0.56), plus two clutter boxes. (cx, cy, sx, sy)
GAPS_BOXES: List[Tuple[float, float, float, float]] = [
    (-1.175, 0.0, 0.65, 0.30),
    (-0.175, 0.0, 0.67, 0.30),
    (1.03, 0.0, 0.94, 0.30),
    (0.0, 0.85, 0.28, 0.28),
    (0.75, -0.75, 0.28, 0.28),
]
# arena_gaps_wide: same layout, gaps widened to 0.40 m (x = -0.68) and 0.45 m (x = 0.36)
GAPS_WIDE_BOXES: List[Tuple[float, float, float, float]] = [
    (-1.19, 0.0, 0.62, 0.30),
    (-0.1725, 0.0, 0.615, 0.30),
    (1.0425, 0.0, 0.915, 0.30),
    (0.0, 0.85, 0.28, 0.28),
    (0.75, -0.75, 0.28, 0.28),
]
# Patrol lanes for arena_gaps: two along the box row, two straight THROUGH the gaps
PATROL_LANES_GAPS = [
    ((-0.68, -1.20), (-0.68,  1.20)),  # through the 0.34 m gap
    (( 0.36,  1.20), ( 0.36, -1.20)),  # through the 0.40 m gap
    ((-1.20,  0.55), ( 1.20,  0.55)),  # north of the row
    (( 1.20, -0.45), (-1.20, -0.45)),  # south of the row
]

# worlds/complex_gauntlet.world: 6.0 x 6.0 m multi-zone arena with 35-45 cm doorways,
# cluttered static boxes, central crossroads island, and 62-68 cm east bypass.
COMPLEX_GAUNTLET_WALLS: List[Tuple[float, float, float, float]] = [
    ( 0.00,  3.05, 6.20, 0.10),
    ( 0.00, -3.05, 6.20, 0.10),
    ( 3.05,  0.00, 0.10, 6.00),
    (-3.05,  0.00, 0.10, 6.00),
]
COMPLEX_GAUNTLET_BOXES: List[Tuple[float, float, float, float]] = [
    # Dividers
    ( 0.000, -2.690, 0.60, 0.62),
    ( 0.000, -1.410, 0.60, 1.22),
    (-2.625, -0.575, 0.75, 0.45),
    (-0.175, -0.575, 3.35, 0.45),
    ( 2.115, -0.575, 0.53, 0.45),
    (-2.600,  1.175, 0.80, 0.45),
    (-0.710,  1.175, 2.22, 0.45),
    ( 1.585,  1.175, 1.47, 0.45),
    ( 0.000,  1.850, 0.30, 0.90),
    # Clutter boxes, pillars, baffles, central island
    (-1.350, -2.150, 0.26, 0.26),
    (-1.550, -1.200, 0.90, 0.24),
    ( 1.250, -1.350, 0.32, 0.32),
    ( 2.200, -2.150, 0.34, 0.34),
    ( 0.950, -2.650, 0.26, 0.26),
    ( 0.000,  0.300, 0.40, 0.36),
    (-1.150,  2.180, 0.28, 0.28),
    (-2.350,  2.200, 0.28, 0.28),
    ( 1.950,  2.380, 0.24, 0.50),
]
PATROL_LANES_COMPLEX_GAUNTLET = [
    ((-2.55,  0.72), ( 2.55,  0.72)),  # hub EW upper
    (( 2.55, -0.10), (-2.55, -0.10)),  # hub EW lower
    (( 2.66, -2.55), ( 2.66,  2.55)),  # east express vertical crossing
    (( 0.62, -1.74), ( 2.50, -1.74)),  # SE crate room EW
    ((-2.55,  2.68), ( 1.55,  2.68)),  # north corridor EW
    ((-2.55, -1.67), (-0.62, -1.67)),  # SW slalom EW
    (( 0.625, 0.05), ( 0.625, 2.00)),  # through the 45 cm Hub->NE doorway
    ((-2.01,  1.78), (-2.01,  0.58)),  # through the 38 cm Hub->NW doorway
]
def make_cylinder_sdf(name: str, radius: float, height: float) -> str:
    """Return a kinematic non-gravity SDF cylinder visible to Gazebo LiDAR."""
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="link">
      <gravity>false</gravity>
      <kinematic>true</kinematic>
      <inertial>
        <mass>1.0</mass>
        <inertia>
          <ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz>
          <ixy>0.0</ixy><ixz>0.0</ixz><iyz>0.0</iyz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry>
          <cylinder>
            <radius>{radius:.4f}</radius>
            <length>{height:.4f}</length>
          </cylinder>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <cylinder>
            <radius>{radius:.4f}</radius>
            <length>{height:.4f}</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.85 0.15 0.15 1</ambient>
          <diffuse>0.90 0.20 0.20 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


@dataclass
class CylinderObstacle:
    name: str
    x: float
    y: float
    vx: float
    vy: float
    radius: float
    height: float
    # Patrol endpoints (used only in 'patrol' mode)
    p0: Tuple[float, float] = (0.0, 0.0)
    p1: Tuple[float, float] = (0.0, 0.0)
    speed: float = 0.10
    direction: float = 1.0
    t: float = 0.5


class MovingObstaclesNode(Node):
    def __init__(self) -> None:
        super().__init__('moving_obstacles')

        self.declare_parameter('num_obstacles', 4)
        self.declare_parameter('min_speed', 0.05)
        self.declare_parameter('max_speed', 0.20)
        self.declare_parameter('seed', 42)
        self.declare_parameter('mode', 'bounce')  # 'bounce' or 'patrol'
        self.declare_parameter('world_preset', 'auto')  # 'auto', 'crossroads', 'slalom', 'gaps', 'gaps_wide', 'complex_gauntlet'
        self.declare_parameter('include_fixed_boxes', True)
        self.declare_parameter('arena_half', ARENA_HALF)
        self.declare_parameter('cylinder_radius', 0.08)
        self.declare_parameter('cylinder_height', 0.40)
        self.declare_parameter('update_rate', 20.0)
        self.declare_parameter('robot_spawn_x', -1.10)
        self.declare_parameter('robot_spawn_y', -1.10)
        # RL training: spawn this many cylinders once; /sim_obstacles/randomize re-lays out
        # up to pool_size of them per episode and parks the rest outside the arena.
        self.declare_parameter('pool_size', 0)

        self.num_obstacles = int(self.get_parameter('num_obstacles').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.seed = int(self.get_parameter('seed').value)
        self.mode = str(self.get_parameter('mode').value).strip().lower()
        self.world_preset = str(self.get_parameter('world_preset').value).strip().lower()
        self.include_fixed_boxes = bool(self.get_parameter('include_fixed_boxes').value)
        self.arena_half = float(self.get_parameter('arena_half').value)
        self.radius = float(self.get_parameter('cylinder_radius').value)
        self.height = float(self.get_parameter('cylinder_height').value)
        self.update_rate = float(self.get_parameter('update_rate').value)
        self.robot_spawn = (
            float(self.get_parameter('robot_spawn_x').value),
            float(self.get_parameter('robot_spawn_y').value),
        )

        self.arena_walls: List[Tuple[float, float, float, float]] = []
        if self.world_preset == 'gaps':
            self.fixed_boxes = GAPS_BOXES
        elif self.world_preset == 'gaps_wide':
            self.fixed_boxes = GAPS_WIDE_BOXES
        elif self.world_preset == 'complex_gauntlet':
            self.fixed_boxes = COMPLEX_GAUNTLET_BOXES
            self.arena_walls = COMPLEX_GAUNTLET_WALLS
        else:
            self.fixed_boxes = FIXED_BOXES if self.include_fixed_boxes else []
        self.rng = random.Random(self.seed)

        self.gt_pub = self.create_publisher(String, '/sim_obstacles/ground_truth', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sim_obstacles/markers', 10)

        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_cli = self.create_client(DeleteEntity, '/delete_entity')
        self.set_state_cli = self._connect_set_state_client()

        self.obstacles: List[CylinderObstacle] = self._init_obstacles()
        self.pool_size = max(int(self.get_parameter('pool_size').value), len(self.obstacles))
        self.parked: List[CylinderObstacle] = [self._parked(i) for i in range(len(self.obstacles), self.pool_size)]
        self._spawned_names: List[str] = []
        self._spawn_all()
        self.create_subscription(String, '/sim_obstacles/randomize', self._randomize_cb, 10)

        self._last_time = None
        self.timer = self.create_timer(1.0 / self.update_rate, self._step)
        self.get_logger().info(
            f'Moving {len(self.obstacles)} cylinders | mode={self.mode} | '
            f'speed=[{self.min_speed:.2f}, {self.max_speed:.2f}] m/s | seed={self.seed}'
        )

    def _connect_set_state_client(self):
        candidates = ['/gazebo/set_entity_state', '/set_entity_state']
        for _ in range(30):
            for srv_name in candidates:
                cli = self.create_client(SetEntityState, srv_name)
                if cli.wait_for_service(timeout_sec=0.5):
                    self.get_logger().info(f'Connected to {srv_name}')
                    return cli
        raise RuntimeError(
            'Could not connect to /gazebo/set_entity_state or /set_entity_state. '
            'Ensure arena_3x3.world loads libgazebo_ros_state.so.'
        )

    def _point_clear(self, x: float, y: float, existing: List[CylinderObstacle]) -> bool:
        limit = self.arena_half - self.radius - WALL_MARGIN
        if abs(x) > limit or abs(y) > limit:
            return False
        # Keep clear of robot initial spawn so trial never starts in collision
        if math.hypot(x - self.robot_spawn[0], y - self.robot_spawn[1]) < 0.70:
            return False
        # Keep clear of fixed boxes
        pad = self.radius + 0.08
        for cx, cy, sx, sy in self.fixed_boxes:
            if abs(x - cx) < (sx / 2.0 + pad) and abs(y - cy) < (sy / 2.0 + pad):
                return False
        # Keep clear of other cylinders
        for obs in existing:
            if math.hypot(x - obs.x, y - obs.y) < (2.0 * self.radius + 0.25):
                return False
        return True

    def _init_obstacles(self) -> List[CylinderObstacle]:
        obstacles: List[CylinderObstacle] = []
        if self.mode == 'patrol':
            if self.world_preset == 'crossroads':
                lanes = list(PATROL_LANES_CROSSROADS)
            elif self.world_preset == 'slalom':
                lanes = list(PATROL_LANES_SLALOM)
            elif self.world_preset in ('gaps', 'gaps_wide'):
                lanes = list(PATROL_LANES_GAPS)
                self.rng.shuffle(lanes)
            elif self.world_preset == 'complex_gauntlet':
                lanes = list(PATROL_LANES_COMPLEX_GAUNTLET)
                self.rng.shuffle(lanes)
            else:
                lanes = list(PATROL_LANES_BOTH if self.include_fixed_boxes else PATROL_LANES_OPEN)
                self.rng.shuffle(lanes)
            count = min(self.num_obstacles, len(lanes))
            for p0, p1 in lanes:
                if len(obstacles) >= count:
                    break
                i = len(obstacles)
                speed = self.rng.uniform(self.min_speed, self.max_speed)
                t = self.rng.uniform(0.25, 0.75)
                direction = 1.0 if self.rng.random() < 0.5 else -1.0
                # start point on the lane kept >= 0.70 m from the robot spawn (as in bounce mode),
                # otherwise a trial could start in collision; re-draw t, skip the lane if impossible.
                # (rng order unchanged when the first draw is clear -> benchmark layouts unchanged)
                for _ in range(20):
                    x = p0[0] + t * (p1[0] - p0[0])
                    y = p0[1] + t * (p1[1] - p0[1])
                    if math.hypot(x - self.robot_spawn[0], y - self.robot_spawn[1]) >= 0.70:
                        break
                    t = self.rng.uniform(0.25, 0.75)
                else:
                    continue
                dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                length = max(math.hypot(dx, dy), 1e-6)
                vx = direction * speed * (dx / length)
                vy = direction * speed * (dy / length)
                obstacles.append(
                    CylinderObstacle(
                        name=f'dyn_obs_{i}',
                        x=x, y=y, vx=vx, vy=vy,
                        radius=self.radius, height=self.height,
                        p0=p0, p1=p1, speed=speed, direction=direction, t=t,
                    )
                )
            return obstacles

        # Default: 'bounce' mode
        limit = self.arena_half - self.radius - WALL_MARGIN
        for i in range(self.num_obstacles):
            placed = False
            for _ in range(500):
                x = self.rng.uniform(-limit, limit)
                y = self.rng.uniform(-limit, limit)
                if self._point_clear(x, y, obstacles):
                    speed = self.rng.uniform(self.min_speed, self.max_speed)
                    angle = self.rng.uniform(0.0, 2.0 * math.pi)
                    obstacles.append(
                        CylinderObstacle(
                            name=f'dyn_obs_{i}',
                            x=x, y=y,
                            vx=speed * math.cos(angle),
                            vy=speed * math.sin(angle),
                            radius=self.radius, height=self.height,
                            speed=speed,
                        )
                    )
                    placed = True
                    break
            if not placed:
                self.get_logger().warn(f'Could not place dyn_obs_{i} without overlap; skipping.')
        return obstacles

    def _spawn_all(self) -> None:
        if not self.spawn_cli.wait_for_service(timeout_sec=15.0):
            raise RuntimeError('Gazebo /spawn_entity service not available.')

        for obs in self.obstacles + self.parked:
            # Delete stale obstacle of same name if a previous run crashed
            if self.delete_cli.wait_for_service(timeout_sec=1.0):
                del_req = DeleteEntity.Request()
                del_req.name = obs.name
                fut = self.delete_cli.call_async(del_req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=1.5)

            req = SpawnEntity.Request()
            req.name = obs.name
            req.xml = make_cylinder_sdf(obs.name, obs.radius, obs.height)
            req.initial_pose.position.x = obs.x
            req.initial_pose.position.y = obs.y
            req.initial_pose.position.z = obs.height / 2.0
            req.initial_pose.orientation.w = 1.0
            req.reference_frame = 'world'

            fut = self.spawn_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            res = fut.result()
            if res is not None and res.success:
                self._spawned_names.append(obs.name)
            else:
                msg = res.status_message if res else 'timeout'
                self.get_logger().warn(f'Spawn {obs.name} status: {msg}')

    def _parked(self, i: int) -> CylinderObstacle:
        return CylinderObstacle(name=f'dyn_obs_{i}', x=10.0 + 0.5 * i, y=10.0, vx=0.0, vy=0.0,
                                radius=self.radius, height=self.height, speed=0.0)

    def _randomize_cb(self, msg: String) -> None:
        """Re-lay out the cylinders for a new episode (JSON: seed, num_obstacles, min_speed,
        max_speed, mode, robot_x, robot_y - all optional)."""
        try:
            cfg = json.loads(msg.data) if msg.data else {}
        except ValueError:
            self.get_logger().warn('randomize: bad JSON, ignored')
            return
        self.seed = int(cfg.get('seed', self.seed + 1))
        self.num_obstacles = min(int(cfg.get('num_obstacles', self.num_obstacles)), self.pool_size)
        self.min_speed = float(cfg.get('min_speed', self.min_speed))
        self.max_speed = float(cfg.get('max_speed', self.max_speed))
        self.mode = str(cfg.get('mode', self.mode)).strip().lower()
        self.robot_spawn = (float(cfg.get('robot_x', self.robot_spawn[0])),
                            float(cfg.get('robot_y', self.robot_spawn[1])))
        self.rng = random.Random(self.seed)
        active = self._init_obstacles()
        self.parked = [self._parked(i) for i in range(len(active), self.pool_size)]
        self.obstacles = active
        self._last_time = None
        for obs in self.obstacles + self.parked:   # jump everything to its new start pose now
            self._send_state(obs)
        self.get_logger().info(f'randomized: {len(active)} cylinders, mode={self.mode}, '
                               f'speed=[{self.min_speed:.2f}, {self.max_speed:.2f}], seed={self.seed}')

    def _send_state(self, obs: CylinderObstacle) -> None:
        req = SetEntityState.Request()
        st = EntityState()
        st.name = obs.name
        st.pose.position.x = obs.x
        st.pose.position.y = obs.y
        st.pose.position.z = obs.height / 2.0
        st.pose.orientation.w = 1.0
        st.twist.linear.x = obs.vx
        st.twist.linear.y = obs.vy
        st.reference_frame = 'world'
        req.state = st
        self.set_state_cli.call_async(req)

    def cleanup(self) -> None:
        if not self._spawned_names:
            return
        if not self.delete_cli.wait_for_service(timeout_sec=2.0):
            return
        for name in self._spawned_names:
            req = DeleteEntity.Request()
            req.name = name
            fut = self.delete_cli.call_async(req)
            deadline = time.monotonic() + 1.0
            while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

    def _step_patrol(self, obs: CylinderObstacle, dt: float) -> None:
        dx = obs.p1[0] - obs.p0[0]
        dy = obs.p1[1] - obs.p0[1]
        length = max(math.hypot(dx, dy), 1e-6)
        obs.t += obs.direction * (obs.speed * dt) / length
        if obs.t >= 1.0:
            obs.t = 1.0
            obs.direction = -1.0
        elif obs.t <= 0.0:
            obs.t = 0.0
            obs.direction = 1.0
        obs.x = obs.p0[0] + obs.t * dx
        obs.y = obs.p0[1] + obs.t * dy
        obs.vx = obs.direction * obs.speed * (dx / length)
        obs.vy = obs.direction * obs.speed * (dy / length)

    def _step_bounce(self, obs: CylinderObstacle, dt: float) -> None:
        obs.x += obs.vx * dt
        obs.y += obs.vy * dt

        limit = self.arena_half - obs.radius - WALL_MARGIN
        if obs.x > limit:
            obs.x = limit
            obs.vx = -abs(obs.vx)
        elif obs.x < -limit:
            obs.x = -limit
            obs.vx = abs(obs.vx)

        if obs.y > limit:
            obs.y = limit
            obs.vy = -abs(obs.vy)
        elif obs.y < -limit:
            obs.y = -limit
            obs.vy = abs(obs.vy)

        # Elastic reflection off fixed box bounding boxes
        pad = obs.radius + 0.04
        for cx, cy, sx, sy in self.fixed_boxes:
            hx = sx / 2.0 + pad
            hy = sy / 2.0 + pad
            dx = obs.x - cx
            dy = obs.y - cy
            if abs(dx) < hx and abs(dy) < hy:
                pen_x = hx - abs(dx)
                pen_y = hy - abs(dy)
                if pen_x < pen_y:
                    obs.x = cx + (hx if dx >= 0 else -hx)
                    obs.vx = abs(obs.vx) if dx >= 0 else -abs(obs.vx)
                else:
                    obs.y = cy + (hy if dy >= 0 else -hy)
                    obs.vy = abs(obs.vy) if dy >= 0 else -abs(obs.vy)

    def _resolve_pair_bounces(self) -> None:
        min_sep = 2.0 * self.radius + 0.04
        n = len(self.obstacles)
        for i in range(n):
            for j in range(i + 1, n):
                a = self.obstacles[i]
                b = self.obstacles[j]
                dx = b.x - a.x
                dy = b.y - a.y
                dist = math.hypot(dx, dy)
                if 1e-6 < dist < min_sep:
                    nx, ny = dx / dist, dy / dist
                    overlap = 0.5 * (min_sep - dist)
                    a.x -= nx * overlap
                    a.y -= ny * overlap
                    b.x += nx * overlap
                    b.y += ny * overlap
                    # Reflect relative velocity along contact normal
                    rvn = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny
                    if rvn < 0.0:
                        a.vx += rvn * nx
                        a.vy += rvn * ny
                        b.vx -= rvn * nx
                        b.vy -= rvn * ny

    def _step(self) -> None:
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        if self._last_time is None:
            self._last_time = now
            return

        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now
        if dt <= 0.0 or dt > 0.5:
            return

        for obs in self.obstacles:
            if self.mode == 'patrol':
                self._step_patrol(obs, dt)
            else:
                self._step_bounce(obs, dt)

        if self.mode == 'bounce':
            self._resolve_pair_bounces()

        # Update Gazebo entity states (non-blocking)
        for obs in self.obstacles:
            req = SetEntityState.Request()
            st = EntityState()
            st.name = obs.name
            st.pose.position.x = obs.x
            st.pose.position.y = obs.y
            st.pose.position.z = obs.height / 2.0
            st.pose.orientation.w = 1.0
            st.twist.linear.x = obs.vx
            st.twist.linear.y = obs.vy
            st.reference_frame = 'world'
            req.state = st
            self.set_state_cli.call_async(req)

        self._publish_ground_truth(now)

    def _publish_ground_truth(self, now) -> None:
        stamp = now.to_msg()
        payload = {
            'stamp_sec': now.nanoseconds * 1e-9,
            'frame_id': 'map',
            'obstacles': [
                {
                    'id': obs.name,
                    'x': round(obs.x, 4),
                    'y': round(obs.y, 4),
                    'vx': round(obs.vx, 4),
                    'vy': round(obs.vy, 4),
                    'radius': obs.radius,
                }
                for obs in self.obstacles
            ],
            # static boxes (cx, cy, size_x, size_y), for exact contact checks in the goal evaluator
            'boxes': [list(bx) for bx in self.fixed_boxes],
        }
        if self.arena_walls:
            payload['walls'] = [list(w) for w in self.arena_walls]
        gt_msg = String()
        gt_msg.data = json.dumps(payload)
        self.gt_pub.publish(gt_msg)

        markers = MarkerArray()
        for idx, obs in enumerate(self.obstacles):
            cyl = Marker()
            cyl.header.frame_id = 'map'
            cyl.header.stamp = stamp
            cyl.ns = 'gt_cylinders'
            cyl.id = idx
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = obs.x
            cyl.pose.position.y = obs.y
            cyl.pose.position.z = obs.height / 2.0
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 2.0 * obs.radius
            cyl.scale.y = 2.0 * obs.radius
            cyl.scale.z = obs.height
            cyl.color.r = 1.0
            cyl.color.g = 0.2
            cyl.color.b = 0.2
            cyl.color.a = 0.55
            markers.markers.append(cyl)

            arrow = Marker()
            arrow.header.frame_id = 'map'
            arrow.header.stamp = stamp
            arrow.ns = 'gt_velocity'
            arrow.id = idx
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = obs.x
            arrow.pose.position.y = obs.y
            arrow.pose.position.z = obs.height + 0.05
            yaw = math.atan2(obs.vy, obs.vx)
            arrow.pose.orientation.z = math.sin(yaw / 2.0)
            arrow.pose.orientation.w = math.cos(yaw / 2.0)
            speed = math.hypot(obs.vx, obs.vy)
            arrow.scale.x = max(speed * 2.0, 0.05)  # 2 s velocity projection arrow
            arrow.scale.y = 0.04
            arrow.scale.z = 0.04
            arrow.color.r = 1.0
            arrow.color.g = 0.85
            arrow.color.b = 0.0
            arrow.color.a = 0.9
            markers.markers.append(arrow)

        self.marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MovingObstaclesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
