#!/usr/bin/env python3
"""Week 6: Constant-velocity obstacle trajectory predictor (up to 2.0 s ahead).

Subscribes to /tracked_obstacles/json (odom frame from Week 5 Kalman tracker),
projects each moving track forward up to `horizon_sec` (default 2.0 s), and publishes:
  - /predicted_obstacles/points  (sensor_msgs/PointCloud2: x, y, z=radius, intensity=cost)
    consumed directly by tb3_predictive_nav::PredictedObstaclesLayer in local_costmap
  - /predicted_obstacles/markers (visualization_msgs/MarkerArray for RViz)
"""

import json
import math
import struct
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def make_pointcloud2(frame_id: str, stamp, pts: List[Tuple[float, float, float, float]]) -> PointCloud2:
    """Pack list of (x, y, radius, cost) tuples into a FLOAT32 PointCloud2."""
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(pts)
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * len(pts)
    msg.is_dense = True
    if pts:
        buf = bytearray(16 * len(pts))
        for idx, (x, y, z, inten) in enumerate(pts):
            struct.pack_into('<ffff', buf, idx * 16, float(x), float(y), float(z), float(inten))
        msg.data = bytes(buf)
    else:
        msg.data = b''
    return msg


class ObstaclePredictorNode(Node):
    def __init__(self) -> None:
        super().__init__('obstacle_predictor')

        self.declare_parameter('horizon_sec', 2.0)
        self.declare_parameter('dt_step', 0.20)
        self.declare_parameter('min_predict_speed', 0.03)
        self.declare_parameter('max_predict_speed', 0.50)
        self.declare_parameter('min_hits', 4)
        self.declare_parameter('cost_near', 250.0)   # cost at t = dt_step (near-future collision avoidance)
        self.declare_parameter('cost_far', 130.0)    # cost at t = horizon_sec (soft trajectory bias)
        self.declare_parameter('max_missed_sec', 0.35)
        self.declare_parameter('min_radius', 0.08)

        self.horizon_sec = float(self.get_parameter('horizon_sec').value)
        self.dt_step = float(self.get_parameter('dt_step').value)
        self.min_predict_speed = float(self.get_parameter('min_predict_speed').value)
        self.max_predict_speed = float(self.get_parameter('max_predict_speed').value)
        self.min_hits = int(self.get_parameter('min_hits').value)
        self.cost_near = float(self.get_parameter('cost_near').value)
        self.cost_far = float(self.get_parameter('cost_far').value)
        self.max_missed_sec = float(self.get_parameter('max_missed_sec').value)
        self.min_radius = float(self.get_parameter('min_radius').value)

        self.create_subscription(String, '/tracked_obstacles/json', self._track_cb, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/predicted_obstacles/points', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/predicted_obstacles/markers', 10)

        self.get_logger().info(
            f'ObstaclePredictor ready | horizon={self.horizon_sec:.1f}s | dt={self.dt_step:.2f}s | '
            f'cost=[{self.cost_near:.0f} -> {self.cost_far:.0f}]'
        )

    def _track_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        frame_id = str(data.get('frame_id', 'odom'))
        tracks = data.get('tracks', [])
        stamp = self.get_clock().now().to_msg()

        pred_pts: List[Tuple[float, float, float, float]] = []
        n_steps = max(1, int(round(self.horizon_sec / max(self.dt_step, 0.05))))

        for tr in tracks:
            if int(tr.get('hits', 0)) < self.min_hits:
                continue
            if float(tr.get('missed_sec', 0.0)) > self.max_missed_sec:
                continue

            x = float(tr['x'])
            y = float(tr['y'])
            vx = float(tr['vx'])
            vy = float(tr['vy'])
            speed = math.hypot(vx, vy)
            if speed < self.min_predict_speed:
                continue
            if speed > self.max_predict_speed:
                scale = self.max_predict_speed / speed
                vx *= scale
                vy *= scale

            rad = max(float(tr.get('radius', self.min_radius)), self.min_radius)
            for step_i in range(1, n_steps + 1):
                t = step_i * self.dt_step
                frac = min(1.0, (t - self.dt_step) / max(self.horizon_sec - self.dt_step, 1e-3))
                cost = self.cost_near + frac * (self.cost_far - self.cost_near)
                px = x + vx * t
                py = y + vy * t
                pred_pts.append((px, py, rad, cost))

        # Always publish (even empty) so PredictedObstaclesLayer clears immediately when tracks leave
        self.cloud_pub.publish(make_pointcloud2(frame_id, stamp, pred_pts))
        self._publish_markers(frame_id, stamp, pred_pts)

    def _publish_markers(
        self,
        frame_id: str,
        stamp,
        pred_pts: List[Tuple[float, float, float, float]],
    ) -> None:
        markers = MarkerArray()
        clear = Marker()
        clear.header.frame_id = frame_id
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for idx, (px, py, rad, cost) in enumerate(pred_pts):
            m = Marker()
            m.header.frame_id = frame_id
            m.header.stamp = stamp
            m.ns = 'predicted_horizon'
            m.id = idx
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = px
            m.pose.position.y = py
            m.pose.position.z = 0.08
            m.pose.orientation.w = 1.0
            m.scale.x = 2.0 * rad
            m.scale.y = 2.0 * rad
            m.scale.z = 0.16
            # Fade alpha smoothly from near-future (bright magenta) to far-future (translucent)
            norm_c = max(0.0, min(1.0, (cost - self.cost_far) / max(self.cost_near - self.cost_far, 1.0)))
            m.color.r = 0.85
            m.color.g = 0.10
            m.color.b = 0.95
            m.color.a = 0.25 + 0.55 * norm_c
            markers.markers.append(m)

        self.marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstaclePredictorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
