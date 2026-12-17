#!/usr/bin/env python3
"""Read-only latency monitor for real-robot runs (subscribes only; never publishes).

Every 2 s prints how old /scan, /odom and the odom->base TF are when they reach this computer
(laptop clock minus message stamp), plus their rates, and whether map->odom (Cartographer) is
fresh. Large or growing ages mean data is delayed in transport (Wi-Fi/DDS) or the host is overloaded.

    python3 scripts/check_latency.py [--duration 600] [--out results/latency.csv]
"""

import argparse
import csv
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


class Probe(Node):
    KEYS = ('scan', 'odom', 'tf_odom', 'tf_map')

    def __init__(self):
        super().__init__('latency_probe')
        self.ages = {k: [] for k in self.KEYS}
        self.create_subscription(LaserScan, '/scan', lambda m: self._add('scan', m.header.stamp),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda m: self._add('odom', m.header.stamp),
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self._tf, 100)

    def _add(self, key, stamp):
        self.ages[key].append(time.time() - (stamp.sec + stamp.nanosec * 1e-9))

    def _tf(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == 'odom':
                self._add('tf_odom', t.header.stamp)
            elif t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                self._add('tf_map', t.header.stamp)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=600.0)
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    rclpy.init()
    node = Probe()
    writer = None
    if args.out:
        f = open(args.out, 'w', newline='')
        writer = csv.writer(f)
        writer.writerow(['t'] + [f'{k}_{s}' for k in Probe.KEYS for s in ('hz', 'med_age', 'max_age')])
    t_end = time.time() + args.duration
    t_win = time.time()
    try:
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.time() - t_win >= 2.0:
                dt = time.time() - t_win
                row, parts = [round(time.time(), 1)], []
                for k in Probe.KEYS:
                    v = sorted(node.ages[k])
                    hz = len(v) / dt
                    med = v[len(v) // 2] if v else float('nan')
                    mx = v[-1] if v else float('nan')
                    row += [round(hz, 1), round(med, 3), round(mx, 3)]
                    parts.append(f'{k} {hz:4.1f}Hz age {med:+.2f}/{mx:+.2f}s' if v else f'{k} --')
                    node.ages[k] = []
                print(time.strftime('%H:%M:%S'), ' | '.join(parts), flush=True)
                if writer:
                    writer.writerow(row)
                    f.flush()
                t_win = time.time()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
