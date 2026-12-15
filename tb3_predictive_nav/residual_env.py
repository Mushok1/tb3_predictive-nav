#!/usr/bin/env python3
"""Gymnasium environment for training the residual policy in Gazebo (Nav2 stays in the loop).

Requires a running sim stack in residual train mode, e.g.
    ros2 launch tb3_predictive_nav week6_pred.launch.py gui:=false rviz:=false \
        scenario:=both residual_mode:=train pool_size:=5

One env step = one /rl/obs message (10 Hz sim time):
    publish action on /rl/action -> wait for the next /rl/obs -> reward.

Episode (domain randomization on every reset):
  * random start + goal in free space of the 3 x 3 m arena (>= min_goal_dist apart),
  * 1..pool_size moving cylinders, random seed / speeds / bounce-or-patrol motion,
  * Nav2 NavigateToPose to the goal; the policy only corrects MPPI's command.
Termination: Nav2 SUCCEEDED (success), LiDAR < collision_dist (collision, same rule as the
600-run benchmark), Nav2 ABORTED/CANCELED (failure); truncation after max_episode_sec.

Reward per step:
    + w_progress * (d_prev - d)        progress towards the goal (m)
    - w_time                          time cost
    - w_clear * max(0, c0 - scan_min) / c0   proximity penalty
    - w_act * |a|^2                   stay close to MPPI unless it helps
  terminal: + r_success, - r_collision, - r_fail
"""

import json
import math
import random
import time
from typing import Optional

import gymnasium as gym
import numpy as np
import rclpy
import rclpy.parameter
from gymnasium import spaces
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from tb3_predictive_nav.goal_evaluator import GoalEvaluator, yaw_to_quaternion
from tb3_predictive_nav.moving_obstacles import ARENA_HALF, FIXED_BOXES
from tb3_predictive_nav.residual_policy import OBS_DIM

SUCCEEDED, CANCELED, ABORTED = 4, 5, 6


class _EnvNode(GoalEvaluator):
    """GoalEvaluator (sim reset, collision detection, Nav2 client) + RL topics."""

    def __init__(self, collision_dist: float):
        super().__init__(collision_dist=collision_dist, stop_on_collision=True)
        # episode timing in *simulated* seconds (a dead Gazebo must not look like a timeout)
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
        self.obs: Optional[np.ndarray] = None
        self.obs_count = 0
        self.create_subscription(Float32MultiArray, '/rl/obs', self._obs_cb, 10)
        self.action_pub = self.create_publisher(Float32MultiArray, '/rl/action', 10)
        self.rand_pub = self.create_publisher(String, '/sim_obstacles/randomize', 10)
        self.pause_cli = self.create_client(Empty, '/pause_physics')
        self.unpause_cli = self.create_client(Empty, '/unpause_physics')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def _obs_cb(self, msg: Float32MultiArray) -> None:
        self.obs = np.asarray(msg.data, dtype=np.float32)
        self.obs_count += 1

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform.translation
            return t.x, t.y
        except TransformException:
            return None


class ResidualNavEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, seed: int = 0, include_fixed_boxes: bool = True, pool_size: int = 5,
                 min_obstacles: int = 1, speed_range=(0.05, 0.22), min_goal_dist: float = 1.6,
                 max_episode_sec: float = 60.0, collision_dist: float = 0.125,
                 w_progress: float = 10.0, w_time: float = 0.01, w_clear: float = 1.0,
                 clear_c0: float = 0.30, w_act: float = 0.1, r_success: float = 20.0,
                 r_collision: float = 50.0, r_fail: float = 5.0):
        super().__init__()
        try:
            rclpy.init()          # once per process; a relaunched sim reuses the context
        except RuntimeError:
            pass
        self.node = _EnvNode(collision_dist)
        self.missed_obs = 0       # consecutive steps without a fresh /rl/obs
        self.rng = random.Random(seed)
        self.include_fixed_boxes = include_fixed_boxes
        self.pool_size = pool_size
        self.min_obstacles = min_obstacles
        self.speed_range = speed_range
        self.min_goal_dist = min_goal_dist
        self.max_episode_sec = max_episode_sec
        self.w = dict(progress=w_progress, time=w_time, clear=w_clear, c0=clear_c0, act=w_act,
                      success=r_success, collision=r_collision, fail=r_fail)
        self.observation_space = spaces.Box(-2.0, 2.0, shape=(OBS_DIM,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)

        self.goal_handle = None
        self.result_future = None
        self.goal_xy = (0.0, 0.0)
        self.prev_dist = 0.0
        self.t_start = None
        self.episode = 0
        self.stats = {}

    # ------------------------------------------------------------------ helpers
    def wait_until_ready(self, timeout: float = 180.0) -> bool:
        """True once Nav2's navigate_to_pose server is up and /rl/obs is flowing."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.node.obs_count > 5 and self.node._client.server_is_ready():
                self._spin(5.0)  # let AMCL / costmaps settle
                return True
        return False

    def _call_empty(self, cli) -> bool:
        if not cli.wait_for_service(timeout_sec=2.0):
            return False
        fut = cli.call_async(Empty.Request())
        end = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return fut.done()

    def pause(self) -> bool:
        """Freeze Gazebo (sim time stops, so Nav2 and the obstacles stop) - used while SAC learns."""
        return self._call_empty(self.node.pause_cli)

    def unpause(self) -> bool:
        if not self._call_empty(self.node.unpause_cli):
            raise RuntimeError('unpause_physics failed (Gazebo gone?)')
        self._wait_obs(timeout=3.0)  # raises if the sim does not resume
        return True

    def _spin(self, sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _free(self, x: float, y: float, margin: float = 0.30, wall_margin: float = 0.40) -> bool:
        # wall_margin >= robot_radius 0.135 + inflation 0.24: start/goal outside the wall inflation
        lim = ARENA_HALF - wall_margin
        if abs(x) > lim or abs(y) > lim:
            return False
        if self.include_fixed_boxes:
            for cx, cy, sx, sy in FIXED_BOXES:
                if abs(x - cx) < sx / 2 + margin and abs(y - cy) < sy / 2 + margin:
                    return False
        return True

    def _sample_free(self):
        for _ in range(2000):
            x = self.rng.uniform(-ARENA_HALF, ARENA_HALF)
            y = self.rng.uniform(-ARENA_HALF, ARENA_HALF)
            if self._free(x, y):
                return x, y
        return -1.1, -1.1

    def _approach_yaw(self, pose: PoseStamped, fallback: float) -> float:
        """Goal heading = direction of the planned path's last ~0.3 m.

        With the straight start->goal heading, paths that reach the goal from the side made MPPI's
        GoalAngleCritic cancel its GoalCritic ~0.25 m before the goal (robot froze until timeout)."""
        if not self.node.path_client.wait_for_server(timeout_sec=2.0):
            return fallback
        req = ComputePathToPose.Goal()
        req.goal = pose
        req.use_start = False
        send = self.node.path_client.send_goal_async(req)
        end = time.monotonic() + 3.0
        while not send.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        gh = send.result() if send.done() else None
        if gh is None or not gh.accepted:
            return fallback
        res = gh.get_result_async()
        while not res.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        if not res.done() or res.result() is None:
            return fallback
        pts = [(p.pose.position.x, p.pose.position.y) for p in res.result().result.path.poses]
        if len(pts) < 2:
            return fallback
        lx, ly = pts[-1]
        for px, py in reversed(pts[:-1]):
            if math.hypot(lx - px, ly - py) >= 0.3:
                return math.atan2(ly - py, lx - px)
        px, py = pts[0]
        return math.atan2(ly - py, lx - px) if (lx, ly) != (px, py) else fallback

    def _cancel_goal(self) -> None:
        if self.goal_handle is not None and self.result_future is not None \
                and not self.result_future.done():
            fut = self.goal_handle.cancel_goal_async()
            end = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.02)
        self.goal_handle = None
        self.result_future = None

    def _send_action(self, a) -> None:
        self.node.action_pub.publish(Float32MultiArray(data=[float(a[0]), float(a[1])]))

    def _wait_obs(self, timeout: float = 2.0) -> np.ndarray:
        n0 = self.node.obs_count
        end = time.monotonic() + timeout
        while self.node.obs_count == n0 and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
        self.missed_obs = 0 if self.node.obs_count != n0 else self.missed_obs + 1
        if self.missed_obs >= 3:
            # /rl/obs runs on sim time: no obs for ~6 s wall = Gazebo dead or frozen
            raise RuntimeError('sim stalled: no /rl/obs for 3 consecutive steps')
        if self.node.obs is None:
            return np.zeros(OBS_DIM, dtype=np.float32)
        return np.clip(self.node.obs, -2.0, 2.0)

    def _goal_dist(self) -> float:
        xy = self.node.robot_xy()
        if xy is None:
            return self.prev_dist
        return math.hypot(self.goal_xy[0] - xy[0], self.goal_xy[1] - xy[1])

    # ------------------------------------------------------------------ gym API
    def reset(self, *, seed: Optional[int] = None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng.seed(seed)
        self._cancel_goal()
        self._send_action([0.0, 0.0])

        sx, sy = self._sample_free()
        for _ in range(200):
            gx, gy = self._sample_free()
            if math.hypot(gx - sx, gy - sy) >= self.min_goal_dist:
                break
        syaw = self.rng.uniform(-math.pi, math.pi)

        # new obstacle layout first (kept clear of the robot start), then the robot
        cfg = {
            'seed': self.rng.randrange(1_000_000),
            'num_obstacles': self.rng.randint(self.min_obstacles, self.pool_size),
            'min_speed': self.speed_range[0],
            'max_speed': self.rng.uniform(self.speed_range[0] + 0.05, self.speed_range[1]),
            'mode': self.rng.choice(['bounce', 'patrol']),
            'robot_x': sx, 'robot_y': sy,
        }
        # park every cylinder while the robot is moved and re-localised (that takes a few s of sim
        # time; moving cylinders could otherwise drive into the new start), then lay out the new
        # obstacles, which are placed >= 0.70 m from the start
        self.node.rand_pub.publish(String(data=json.dumps(dict(cfg, num_obstacles=0))))
        self._spin(0.2)
        self.node.reset_sim_robot(sx, sy, syaw)
        self.node.rand_pub.publish(String(data=json.dumps(cfg)))
        self._spin(0.3)

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = gx, gy
        gyaw = self._approach_yaw(pose, fallback=math.atan2(gy - sy, gx - sx))
        _, _, qz, qw = yaw_to_quaternion(gyaw)
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        goal.pose = pose
        if not self.node._client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError('navigate_to_pose server not available - is the sim stack running?')
        self.goal_handle, self.result_future = None, None
        for attempt in range(3):
            pose.header.stamp = self.node.get_clock().now().to_msg()
            send = self.node._client.send_goal_async(goal)
            end = time.monotonic() + 5.0
            while not send.done() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.02)
            gh = send.result() if send.done() else None
            if gh is not None and gh.accepted:
                self.goal_handle, self.result_future = gh, gh.get_result_async()
                break
            self._spin(2.0)
        if self.result_future is None:
            # Nav2 is down / not active: let the trainer save and relaunch the sim
            raise RuntimeError('Nav2 rejected the goal 3 times')

        self.goal_xy = (gx, gy)
        self.node._reset_metrics()
        self.node._tracking = True
        self.prev_dist = math.hypot(gx - sx, gy - sy)
        self.t_start = self.node.get_clock().now()
        self.episode += 1
        self.stats = dict(start=(sx, sy), goal=(gx, gy), obstacles=cfg['num_obstacles'],
                          mode=cfg['mode'], max_speed=round(cfg['max_speed'], 2))
        return self._wait_obs(), dict(self.stats)

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        self._send_action(a)
        obs = self._wait_obs()

        d = self._goal_dist()
        scan_min = self.node._latest_scan_min
        w = self.w
        reward = w['progress'] * (self.prev_dist - d) - w['time'] \
            - w['clear'] * max(0.0, w['c0'] - scan_min) / w['c0'] \
            - w['act'] * float(np.dot(a, a))
        self.prev_dist = d

        terminated, truncated, outcome = False, False, None
        if self.node._collision:
            terminated, outcome = True, 'collision'
            reward -= w['collision']
        elif self.result_future is None:
            terminated, outcome = True, 'rejected'
            reward -= w['fail']
        elif self.result_future.done():
            status = self.result_future.result().status
            terminated = True
            if status == SUCCEEDED:
                outcome = 'success'
                reward += w['success']
            else:
                outcome = 'aborted'
                reward -= w['fail']
        else:
            elapsed = (self.node.get_clock().now() - self.t_start).nanoseconds * 1e-9
            if elapsed > self.max_episode_sec:
                truncated, outcome = True, 'timeout'

        info = {}
        if terminated or truncated:
            self.node._tracking = False
            self._cancel_goal()
            self._send_action([0.0, 0.0])
            self.node._stop_robot()
            elapsed = (self.node.get_clock().now() - self.t_start).nanoseconds * 1e-9
            info = dict(self.stats, outcome=outcome, elapsed=round(elapsed, 1),
                        min_clearance=round(self.node._min_clearance, 3))
        return obs, float(reward), terminated, truncated, info

    def close(self) -> None:
        self._cancel_goal()
        self.node.destroy_node()
