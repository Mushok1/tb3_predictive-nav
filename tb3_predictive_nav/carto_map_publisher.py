#!/usr/bin/env python3
"""Non-blocking replacement for cartographer_occupancy_grid_node.

The stock node fetches every submap with a blocking /submap_query call inside its subscription
callback. On the real Burger (Wi-Fi + full Nav2 stack) it regularly hangs forever and never
publishes /map again. This node does the same job without ever blocking:

  * /submap_list callback only records which submaps exist and their versions/poses;
  * changed submaps are requested with async service calls (one at a time, with a timeout);
  * a 1 Hz timer composites the cached submap textures and publishes /map.

Compositing reproduces cartographer_ros' painter + CreateOccupancyGridMsg:
  each texture pixel stores (intensity, alpha) of the cell's probability; slices are painted in
  submap order with Cairo OVER onto a background of red=128, and the cell value is
  round((1 - red/255) * 100), or -1 where nothing was ever observed.
"""

import gzip
import math

import numpy as np
import rclpy
from cartographer_ros_msgs.msg import SubmapList
from cartographer_ros_msgs.srv import SubmapQuery
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def pose_to_2d(pose):
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return pose.position.x, pose.position.y, yaw


def compose(a, b):
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return ax + c * bx - s * by, ay + s * bx + c * by, at + bt


class Slice:
    __slots__ = ('version', 'width', 'height', 'res', 'slice_pose', 'intensity', 'alpha')


class CartoMapPublisher(Node):
    def __init__(self) -> None:
        super().__init__('carto_map_publisher')
        self.resolution = float(self.declare_parameter('resolution', 0.05).value)
        self.period = float(self.declare_parameter('publish_period_sec', 1.0).value)
        self.query_timeout = float(self.declare_parameter('query_timeout_sec', 2.0).value)
        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)

        self.entries = {}   # (traj, idx) -> (version, submap_pose_2d)
        self.slices = {}    # (traj, idx) -> Slice
        self.pending = None  # (key, version, future, start_time)

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, 'map', qos)
        self.client = self.create_client(SubmapQuery, 'submap_query')
        self.create_subscription(SubmapList, 'submap_list', self._list_cb, 10)
        self.create_timer(0.05, self._fetch_step)
        self.create_timer(self.period, self._publish)
        self.timeouts = 0
        self.get_logger().info('carto_map_publisher ready (non-blocking /map builder)')

    # ------------------------------------------------------------------ inputs
    def _list_cb(self, msg: SubmapList) -> None:
        seen = set()
        for e in msg.submap:
            key = (e.trajectory_id, e.submap_index)
            seen.add(key)
            self.entries[key] = (e.submap_version, pose_to_2d(e.pose))
        for key in list(self.entries):
            if key not in seen:  # trimmed submaps
                self.entries.pop(key, None)
                self.slices.pop(key, None)

    def _fetch_step(self) -> None:
        now = self.get_clock().now()
        if self.pending is not None:
            key, version, fut, t0 = self.pending
            if fut.done():
                self.pending = None
                try:
                    self._store(key, version, fut.result())
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warn(f'submap {key} decode failed: {exc}')
            elif (now - t0).nanoseconds * 1e-9 > self.query_timeout:
                self.pending = None
                self.timeouts += 1
                if self.client.remove_pending_request(fut):
                    pass
                if self.timeouts % 10 == 1:
                    self.get_logger().warn(f'/submap_query timed out ({self.timeouts} so far)')
            else:
                return
        if not self.client.service_is_ready():
            return
        # pick the stalest submap (missing first, then highest version gap)
        todo = None
        for key, (version, _) in self.entries.items():
            have = self.slices.get(key)
            if have is None:
                todo = (key, version)
                break
            if have.version != version and (todo is None or key > todo[0]):
                todo = (key, version)
        if todo is None:
            return
        req = SubmapQuery.Request()
        req.trajectory_id, req.submap_index = todo[0]
        self.pending = (todo[0], todo[1], self.client.call_async(req), now)

    def _store(self, key, version, resp) -> None:
        if resp is None or resp.status.code != 0 or not resp.textures:
            return
        tex = resp.textures[0]  # 2D: single high-resolution slice
        raw = gzip.decompress(bytes(tex.cells))
        cells = np.frombuffer(raw, dtype=np.uint8).reshape(tex.height, tex.width, 2)
        s = Slice()
        s.version = version
        s.width, s.height, s.res = tex.width, tex.height, tex.resolution
        s.slice_pose = pose_to_2d(tex.slice_pose)
        s.intensity = cells[:, :, 0].astype(np.float32)
        s.alpha = cells[:, :, 1].astype(np.float32)
        self.slices[key] = s

    # ------------------------------------------------------------------ output
    def _publish(self) -> None:
        items = []
        for key in sorted(self.slices):
            if key not in self.entries:
                continue
            s = self.slices[key]
            pose = compose(self.entries[key][1], s.slice_pose)
            items.append((s, pose))
        if not items:
            return

        # Bounds of all slices in map frame. Texture pixel (row i, col j) sits at slice-frame
        # point (-(i+.5)*res, -(j+.5)*res)  (same convention as cartographer's Cairo painter).
        xs, ys = [], []
        for s, (tx, ty, th) in items:
            c, si = math.cos(th), math.sin(th)
            for px, py in ((0, 0), (-s.height * s.res, 0), (0, -s.width * s.res),
                           (-s.height * s.res, -s.width * s.res)):
                xs.append(tx + c * px - si * py)
                ys.append(ty + si * px + c * py)
        r = self.resolution
        x0, y0 = math.floor(min(xs) / r) * r, math.floor(min(ys) / r) * r
        w = int(math.ceil((max(xs) - x0) / r)) + 1
        h = int(math.ceil((max(ys) - y0) / r)) + 1

        red = np.full((h, w), 128.0, dtype=np.float32)
        obs = np.zeros((h, w), dtype=np.float32)
        gx = x0 + (np.arange(w) + 0.5) * r
        gy = y0 + (np.arange(h) + 0.5) * r

        for s, (tx, ty, th) in items:
            c, si = math.cos(th), math.sin(th)
            # bounding box of this slice in grid indices
            cx = [tx + c * px - si * py for px, py in
                  ((0, 0), (-s.height * s.res, 0), (0, -s.width * s.res),
                   (-s.height * s.res, -s.width * s.res))]
            cy = [ty + si * px + c * py for px, py in
                  ((0, 0), (-s.height * s.res, 0), (0, -s.width * s.res),
                   (-s.height * s.res, -s.width * s.res))]
            c0 = max(int((min(cx) - x0) / r) - 1, 0)
            c1 = min(int((max(cx) - x0) / r) + 2, w)
            r0 = max(int((min(cy) - y0) / r) - 1, 0)
            r1 = min(int((max(cy) - y0) / r) + 2, h)
            if c0 >= c1 or r0 >= r1:
                continue
            mx, my = np.meshgrid(gx[c0:c1] - tx, gy[r0:r1] - ty)
            # inverse rotation: slice-frame coordinates of each grid cell centre
            px = c * mx + si * my
            py = -si * mx + c * my
            ii = np.floor(-px / s.res).astype(np.int64)
            jj = np.floor(-py / s.res).astype(np.int64)
            inside = (ii >= 0) & (ii < s.height) & (jj >= 0) & (jj < s.width)
            if not inside.any():
                continue
            I = np.zeros_like(px, dtype=np.float32)
            A = np.zeros_like(px, dtype=np.float32)
            I[inside] = s.intensity[ii[inside], jj[inside]]
            A[inside] = s.alpha[ii[inside], jj[inside]]
            O = np.where((I > 0) | (A > 0), 255.0, 0.0).astype(np.float32)
            keep = 1.0 - A / 255.0
            sub_r = red[r0:r1, c0:c1]
            sub_o = obs[r0:r1, c0:c1]
            red[r0:r1, c0:c1] = np.where(inside, np.minimum(I + sub_r * keep, 255.0), sub_r)
            obs[r0:r1, c0:c1] = np.where(inside, np.minimum(O + sub_o * keep, 255.0), sub_o)

        red8 = np.floor(red + 0.5)
        value = np.rint((1.0 - red8 / 255.0) * 100.0).astype(np.int8)
        value[np.floor(obs + 0.5) == 0] = -1

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = r
        msg.info.width, msg.info.height = w, h
        msg.info.origin.position.x, msg.info.origin.position.y = x0, y0
        msg.info.origin.orientation.w = 1.0
        msg.data = value.ravel().tolist()
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = CartoMapPublisher()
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
