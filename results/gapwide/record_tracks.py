#!/usr/bin/env python3
"""Compare the tracks used as "moving" with the simulator's true cylinder positions (run next to a sim).

  record_tracks.py <out.json>     summary is rewritten every 5 s, so the recorder can simply be killed
"""
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class Recorder(Node):
    def __init__(self, out):
        super().__init__('track_recorder')
        self.out, self.gt, self.robot, self.prev, self.last = out, None, None, {}, time.monotonic()
        self.n = dict(messages=0, with_phantom=0, phantom_within_1m=0, cylinder_near=0, cylinder_near_seen=0)
        self.radius = []
        self.create_subscription(String, '/sim_obstacles/ground_truth', self.on_gt, 10)
        self.create_subscription(String, '/tracked_obstacles/json', self.on_tracks, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_gt(self, m):
        self.gt = json.loads(m.data)

    def on_odom(self, m):
        self.robot = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_tracks(self, m):
        if self.gt is None or self.robot is None:
            return
        rx, ry = self.robot
        cyl = [(o['x'], o['y']) for o in self.gt['obstacles']]
        used = [k for k in json.loads(m.data)['tracks'] if k['speed'] >= 0.08 and k['travel'] >= 0.2
                and k['hits'] >= 3 and k['missed_sec'] <= 0.4]
        ghosts = [k for k in used if all(math.hypot(k['x'] - a, k['y'] - b) > 0.30 for a, b in cyl)]
        self.n['messages'] += 1
        self.n['with_phantom'] += bool(ghosts)
        self.n['phantom_within_1m'] += any(math.hypot(k['x'] - rx, k['y'] - ry) < 1.0 for k in ghosts)
        self.radius += [k['radius'] for k in ghosts]
        for i, (a, b) in enumerate(cyl):
            moved = i in self.prev and math.hypot(a - self.prev[i][0], b - self.prev[i][1]) > 0.004
            self.prev[i] = (a, b)
            if moved and math.hypot(a - rx, b - ry) < 1.0:
                self.n['cylinder_near'] += 1
                self.n['cylinder_near_seen'] += any(math.hypot(k['x'] - a, k['y'] - b) < 0.25 for k in used)
        if time.monotonic() - self.last > 5.0:
            self.last = time.monotonic()
            r = sum(self.radius) / len(self.radius) if self.radius else 0.0
            json.dump({**self.n, 'phantom_radius_m': round(r, 3)}, open(self.out, 'w'))


rclpy.init()
rclpy.spin(Recorder(sys.argv[1]))
