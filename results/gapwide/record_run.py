#!/usr/bin/env python3
"""Log what the robot plans, is told and does, one JSON line per event (run next to a sim; kill to stop).

  record_run.py <out.jsonl>
Every line: [sim_time, kind, data]. Kinds: odom [x,y,yaw,v,w] (10 Hz), tf [x,y,yaw] (map->odom, 2 Hz),
nav / raw / cmd [v,w] (controller, after smoother, after safety filter; 10 Hz), plan [[x,y]..] (5 cm steps),
gt [[x,y]..], trk [[x,y,vx,vy,radius,speed,travel]..] (5 Hz), bt [node,status].
"""
import json
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self, out):
        super().__init__('run_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.f, self.last = open(out, 'w', buffering=1), {}
        sub = self.create_subscription
        sub(Odometry, '/odom', self.on_odom, 10)
        sub(TFMessage, '/tf', self.on_tf, 50)
        for topic, kind in (('/cmd_vel_nav', 'nav'), ('/cmd_vel_raw', 'raw'), ('/cmd_vel', 'cmd')):
            sub(Twist, topic, lambda m, k=kind: self.log(k, [m.linear.x, m.angular.z], 0.1), 10)
        sub(Path, '/plan', self.on_plan, 10)
        sub(String, '/sim_obstacles/ground_truth', self.on_gt, 10)
        sub(String, '/tracked_obstacles/json', self.on_trk, 10)
        sub(BehaviorTreeLog, '/behavior_tree_log', self.on_bt, 50)

    def log(self, kind, data, period=0.0):
        t = self.get_clock().now().nanoseconds * 1e-9
        if period and 0 <= t - self.last.get(kind, -1e9) < period * 0.95:
            return
        self.last[kind] = t
        r = json.loads(json.dumps(data), parse_float=lambda s: round(float(s), 3))
        self.f.write(json.dumps([round(t, 2), kind, r]) + '\n')

    def on_odom(self, m):
        p, t = m.pose.pose, m.twist.twist
        self.log('odom', [p.position.x, p.position.y, yaw(p.orientation), t.linear.x, t.angular.z], 0.1)

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                q = t.transform
                self.log('tf', [q.translation.x, q.translation.y, yaw(q.rotation)], 0.5)

    def on_plan(self, m):
        pts, out = [(p.pose.position.x, p.pose.position.y) for p in m.poses], []
        for p in pts:
            if not out or math.dist(p, out[-1]) >= 0.05:
                out.append(p)
        self.log('plan', out + pts[-1:])

    def on_gt(self, m):
        self.log('gt', [[o['x'], o['y']] for o in json.loads(m.data)['obstacles']], 0.2)

    def on_trk(self, m):
        keys = ('x', 'y', 'vx', 'vy', 'radius', 'speed', 'travel')
        self.log('trk', [[k[i] for i in keys] for k in json.loads(m.data)['tracks']], 0.2)

    def on_bt(self, m):
        for e in m.event_log:
            if e.current_status in ('RUNNING', 'FAILURE', 'SUCCESS'):
                self.log('bt', [e.node_name, e.current_status])


rclpy.init()
rclpy.spin(Recorder(sys.argv[1]))
