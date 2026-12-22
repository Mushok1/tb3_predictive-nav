#!/usr/bin/env python3
"""Camera V2 + 2D LiDAR Obstacle Fusion & Semantic Tracking Node (Stage 2 + Stage 3).

Combines RPi Camera V2 (IMX219, 62.2° x 48.8° FOV) with TurtleBot3 Burger 2D LiDAR (/scan):
  - Stage 2 (always on, pure OpenCV): Detects LiDAR-blind low obstacles / short boxes below
    the scan plane (~z < 17 cm) using adaptive floor-color segmentation + edge density and
    projects bottom contact pixels onto the ground plane via calibrated pinhole geometry.
  - Stage 3 (semantic classification & tracking):
      * 'auto' (default): uses YOLOv8n (ultralytics) if installed -> OpenCV DNN ONNX if
        `onnx_model` is provided -> built-in OpenCV HOG people detector (zero extra downloads).
      * Fuses each detected bounding box with /scan depth inside its horizontal bearing wedge
        ('lidar+cam') or falls back to ground-plane projection ('cam_only').
      * Tracks all objects with a 2D Constant-Velocity Kalman filter (reusing KalmanTrack2D)
        so each person / object / low box gets a stable ID, semantic label, range, and velocity.

Publishes:
  - /vision_obstacles/json                      (odom-frame tracks + low-obstacle points)
  - /vision_obstacles/points                    (PointCloud2 in odom frame)
  - /vision_obstacles/markers                   (RViz MarkerArray: red=person, amber=low, blue=obj)
  - /vision_obstacles/image_annotated/compressed (live annotated HUD JPEG for rqt_image_view)
"""

import json
import math
import struct
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan, PointCloud2, PointField
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from tb3_predictive_nav.obstacle_tracker import KalmanTrack2D, match_nearest_neighbour

# Default indoor classes for YOLO / ONNX when enabled
DEFAULT_TARGET_CLASSES = {
    'person', 'chair', 'couch', 'dining table', 'backpack', 'suitcase',
    'handbag', 'bottle', 'cup', 'potted plant', 'dog', 'cat', 'bench',
    'umbrella', 'sports ball', 'bicycle', 'box',
}


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def imgmsg_to_bgr(msg: Image) -> Optional[np.ndarray]:
    """Convert common ROS 2 sensor_msgs/Image encodings to BGR uint8 without cv_bridge C++ ABI issues."""
    enc = msg.encoding.lower()
    h, w = int(msg.height), int(msg.width)
    if enc == 'bgr8':
        return np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3)).copy()
    if enc == 'rgb8':
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if enc == 'bgra8':
        bgra = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 4))
        return cv2.cvtColor(bgra, cv2.COLOR_BGRA2BGR)
    if enc == 'rgba8':
        rgba = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 4))
        return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
    if enc in ('mono8', '8uc1'):
        gray = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w))
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if enc == 'yuyv':
        yuyv = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 2))
        return cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUYV)
    return None


def compute_intrinsics(width: int, height: int, hfov_deg: float, vfov_deg: float) -> Tuple[float, float, float, float]:
    """Compute pinhole intrinsics (fx, fy, cx, cy) from sensor FOV (RPi Cam V2: 62.2° x 48.8°)."""
    fx = (0.5 * width) / max(math.tan(math.radians(0.5 * hfov_deg)), 1e-4)
    fy = (0.5 * height) / max(math.tan(math.radians(0.5 * vfov_deg)), 1e-4)
    return fx, fy, 0.5 * width, 0.5 * height


def project_pixel_to_ground(
    u: float,
    v: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    cam_height_m: float,
    cam_x_m: float,
    cam_pitch_rad: float = 0.0,
    min_range_m: float = 0.16,
    max_range_m: float = 2.6,
) -> Optional[Tuple[float, float, float]]:
    """Project a ground-contact pixel (u, v) into ROS base_link (x_fwd, y_left, range_m)."""
    bearing = -math.atan2(u - cx, fx)  # left in image -> +y in ROS base_link
    depression = cam_pitch_rad + math.atan2(v - cy, fy)
    if depression < math.radians(2.2):
        return None
    dist_fwd = cam_height_m / math.tan(depression)
    if not (min_range_m <= dist_fwd <= max_range_m):
        return None
    # Horizontal offset along base_link y
    y_lat = dist_fwd * math.tan(bearing)
    x_fwd = cam_x_m + dist_fwd
    return x_fwd, y_lat, math.hypot(dist_fwd, y_lat)


def fuse_bbox_with_scan(
    x1: float,
    x2: float,
    y2: float,
    scan_ranges: np.ndarray,
    scan_angles: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    cam_height_m: float,
    cam_x_m: float,
    cam_pitch_rad: float = 0.0,
    min_range_m: float = 0.15,
    max_range_m: float = 3.0,
) -> Optional[Tuple[float, float, float, float, str]]:
    """Fuse a 2D image bounding box with 2D LiDAR /scan inside its bearing wedge.

    Returns (x_base, y_base, est_radius_m, dist_m, source) where source is 'lidar+cam' or 'cam_only'.
    """
    ang_left = -math.atan2(x1 - cx, fx)
    ang_right = -math.atan2(x2 - cx, fx)
    ang_lo, ang_hi = min(ang_left, ang_right), max(ang_left, ang_right)
    ang_center = 0.5 * (ang_lo + ang_hi)
    ang_width = max(ang_hi - ang_lo, math.radians(4.0))

    # Check LiDAR hits inside the slightly shrunk center 70% of the box wedge to reject background walls
    if scan_ranges.size > 0:
        margin = 0.15 * ang_width
        w_lo = ang_lo + margin
        w_hi = ang_hi - margin
        wrapped = (scan_angles + math.pi) % (2.0 * math.pi) - math.pi
        in_wedge = (wrapped >= w_lo) & (wrapped <= w_hi) & np.isfinite(scan_ranges)
        in_wedge &= (scan_ranges >= min_range_m) & (scan_ranges <= max_range_m)
        if np.any(in_wedge):
            wedge_r = scan_ranges[in_wedge]
            # 25th percentile robustly selects the front face of the object (not wall behind legs)
            depth = float(np.percentile(wedge_r, 25))
            # Convert from base_scan (-0.032 m) into base_link
            x_base = depth * math.cos(ang_center) - 0.032
            y_base = depth * math.sin(ang_center)
            est_rad = float(np.clip(depth * math.tan(0.5 * ang_width), 0.08, 0.45))
            return x_base, y_base, est_rad, depth, 'lidar+cam'

    # LiDAR missed it (short box / thin legs / below scan plane) -> ground-plane projection
    proj = project_pixel_to_ground(
        0.5 * (x1 + x2), y2, fx, fy, cx, cy, cam_height_m, cam_x_m, cam_pitch_rad,
        min_range_m=min_range_m, max_range_m=min(max_range_m, 2.6),
    )
    if proj is None:
        return None
    x_base, y_base, dist_m = proj
    est_rad = float(np.clip(dist_m * math.tan(0.5 * ang_width), 0.07, 0.40))
    return x_base, y_base, est_rad, dist_m, 'cam_only'


def detect_low_obstacles_opencv(
    bgr: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    cam_height_m: float,
    cam_x_m: float,
    cam_pitch_rad: float = 0.0,
    color_thresh: float = 28.0,
    min_area_px: int = 350,
    horizon_frac: float = 0.54,
) -> List[Dict]:
    """Stage 2: Fast pure-OpenCV low-obstacle detector (finds short boxes/objects on the floor)."""
    h, w = bgr.shape[:2]
    y_roi = int(max(0, min(h - 10, round(horizon_frac * h))))
    roi = bgr[y_roi:h, :]
    rh = roi.shape[0]
    if rh < 16:
        return []

    lab = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)

    # Adaptive floor reference: bottom-center safe patch directly ahead of the Burger wheels
    py0 = int(0.76 * rh)
    py1 = int(0.96 * rh)
    px0 = int(0.32 * w)
    px1 = int(0.68 * w)
    patch = lab[py0:py1, px0:px1]
    if patch.size == 0:
        return []
    floor_med = np.median(patch.reshape(-1, 3), axis=0)
    # Use heavier weight on chroma (a, b) than lightness (L) to stay robust to shadows!
    weights = np.array([0.45, 1.35, 1.35], dtype=np.float32)
    diff = (lab - floor_med[None, None, :]) * weights[None, None, :]
    color_dist = np.linalg.norm(diff, axis=2)

    mask = (color_dist > color_thresh).astype(np.uint8) * 255
    # Clean speckle noise and close holes inside textured boxes
    k_open = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    k_close = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    detections: List[Dict] = []
    # Scale min area linearly relative to 320x240 baseline
    scale_area = (w * h) / (320.0 * 240.0)
    area_thresh = max(120.0, min_area_px * scale_area)

    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < area_thresh:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        # Skip huge blobs covering >60% of the floor (lighting change / full wall shadow)
        if area > 0.60 * (w * rh):
            continue
        x1, y1 = float(x), float(y_roi + y)
        x2, y2 = float(x + bw), float(y_roi + y + bh)
        # Ignore flat floor edges hugging the very bottom row unless tall enough
        if bh < max(12, int(0.05 * h)):
            continue
        detections.append({
            'bbox': (x1, y1, x2, y2),
            'label': 'low_obstacle',
            'conf': float(min(0.95, 0.45 + 0.5 * (area / (w * rh * 0.25)))),
            'kind': 'low',
        })
    return detections


def make_pointcloud2(frame_id: str, stamp, pts: List[Tuple[float, float, float, float]]) -> PointCloud2:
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


class SemanticTrack(KalmanTrack2D):
    """Extends KalmanTrack2D with semantic class label, confidence, and fusion source."""

    def __init__(
        self,
        track_id: int,
        x: float,
        y: float,
        radius: float,
        stamp_sec: float,
        label: str,
        conf: float,
        source: str,
        meas_std: float = 0.06,
        accel_std: float = 0.35,
    ) -> None:
        super().__init__(
            track_id=track_id, x=x, y=y, radius=radius, stamp_sec=stamp_sec,
            meas_std=meas_std, accel_std=accel_std, max_init_speed=1.20,
        )
        self.label = label
        self.conf = conf
        self.source = source

    def update_semantic(
        self, mx: float, my: float, radius: float, stamp_sec: float, label: str, conf: float, source: str
    ) -> None:
        super().update(mx, my, radius, stamp_sec)
        # Prefer semantic labels (e.g. 'person') over generic 'low_obstacle' when matched
        if label != 'low_obstacle' or self.label == 'low_obstacle':
            self.label = label
        self.conf = 0.6 * self.conf + 0.4 * conf
        # Upgrade source to 'lidar+cam' if either recent frame has LiDAR depth
        if source == 'lidar+cam':
            self.source = 'lidar+cam'
        elif self.source != 'lidar+cam':
            self.source = source


class SemanticDetectorBackend:
    """Auto-selects YOLOv8n (ultralytics) -> OpenCV DNN ONNX -> built-in OpenCV HOG person detector."""

    def __init__(self, backend: str, yolo_model: str, onnx_model: str, conf_thresh: float, logger) -> None:
        self.conf_thresh = conf_thresh
        self.mode = 'none'
        self._yolo = None
        self._net = None
        self._hog = None
        self._names: Dict[int, str] = {}

        if backend == 'none':
            logger.info('Semantic detector backend disabled (Stage 2 low-obstacle detector still active).')
            return

        if backend in ('auto', 'yolo'):
            try:
                from ultralytics import YOLO  # type: ignore
                self._yolo = YOLO(yolo_model)
                self._names = dict(self._yolo.names)
                self.mode = 'yolo'
                logger.info(f'Semantic detector: YOLOv8 ({yolo_model}) loaded!')
                return
            except Exception as exc:
                if backend == 'yolo':
                    logger.warn(f'YOLOv8 requested but unavailable ({exc}); falling back.')

        if backend in ('auto', 'onnx') and onnx_model:
            try:
                self._net = cv2.dnn.readNetFromONNX(onnx_model)
                self.mode = 'onnx'
                logger.info(f'Semantic detector: OpenCV DNN ONNX ({onnx_model}) loaded!')
                return
            except Exception as exc:
                logger.warn(f'ONNX model load failed ({exc}); falling back to HOG.')

        if backend in ('auto', 'hog', 'yolo', 'onnx'):
            self._hog = cv2.HOGDescriptor()
            self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
            self.mode = 'hog'
            logger.info(
                'Semantic detector: OpenCV HOG people detector active (zero downloads). '
                'Install `ultralytics` for full YOLOv8n 80-class tracking!'
            )

    def detect(self, bgr: np.ndarray) -> List[Dict]:
        if self.mode == 'none':
            return []
        if self.mode == 'yolo' and self._yolo is not None:
            results = self._yolo.predict(bgr, conf=self.conf_thresh, verbose=False, imgsz=320)
            out: List[Dict] = []
            for r in results:
                for b in r.boxes:
                    cls_id = int(b.cls[0].item())
                    label = str(self._names.get(cls_id, f'cls_{cls_id}'))
                    if label not in DEFAULT_TARGET_CLASSES:
                        continue
                    x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].tolist()]
                    out.append({
                        'bbox': (x1, y1, x2, y2),
                        'label': label,
                        'conf': float(b.conf[0].item()),
                        'kind': 'semantic',
                    })
            return out

        if self.mode == 'hog' and self._hog is not None:
            h, w = bgr.shape[:2]
            if h < 128 or w < 64:
                return []
            rects, weights = self._hog.detectMultiScale(
                bgr, winStride=(8, 8), padding=(4, 4), scale=1.08
            )
            out = []
            for (x, y, bw, bh), wt in zip(rects, weights):
                conf = float(1.0 / (1.0 + math.exp(-float(wt))))
                if conf < max(0.55, self.conf_thresh):
                    continue
                out.append({
                    'bbox': (float(x), float(y), float(x + bw), float(y + bh)),
                    'label': 'person',
                    'conf': conf,
                    'kind': 'semantic',
                })
            return out

        return []


class VisionObstacleFusionNode(Node):
    def __init__(self) -> None:
        super().__init__('vision_obstacle_fusion')

        self.declare_parameter('image_topic', '/image_raw/compressed')
        self.declare_parameter('use_compressed', True)
        self.declare_parameter('detector_backend', 'auto')  # auto | yolo | onnx | hog | none
        self.declare_parameter('yolo_model', 'yolov8n.pt')
        self.declare_parameter('onnx_model', '')
        self.declare_parameter('conf_thresh', 0.35)
        self.declare_parameter('enable_low_obstacles', True)
        self.declare_parameter('low_color_thresh', 30.0)
        self.declare_parameter('low_min_area_px', 380)

        # RPi Camera V2 (IMX219) geometry on TurtleBot3 Burger (measure & tune if mounted differently!)
        self.declare_parameter('hfov_deg', 62.2)
        self.declare_parameter('vfov_deg', 48.8)
        self.declare_parameter('cam_height_m', 0.115)
        self.declare_parameter('cam_x_m', 0.065)
        self.declare_parameter('cam_pitch_deg', 0.0)
        self.declare_parameter('max_range_m', 2.8)
        self.declare_parameter('max_process_hz', 8.0)

        # Tracking params
        self.declare_parameter('max_assoc_dist', 0.50)
        self.declare_parameter('min_hits', 2)
        self.declare_parameter('max_missed_sec', 0.85)
        self.declare_parameter('odom_frame', 'odom')

        img_topic = str(self.get_parameter('image_topic').value)
        self.use_compressed = bool(self.get_parameter('use_compressed').value)
        backend = str(self.get_parameter('detector_backend').value).strip().lower()
        yolo_model = str(self.get_parameter('yolo_model').value)
        onnx_model = str(self.get_parameter('onnx_model').value)
        conf_thresh = float(self.get_parameter('conf_thresh').value)
        self.enable_low = bool(self.get_parameter('enable_low_obstacles').value)
        self.low_color_thresh = float(self.get_parameter('low_color_thresh').value)
        self.low_min_area_px = int(self.get_parameter('low_min_area_px').value)

        self.hfov_deg = float(self.get_parameter('hfov_deg').value)
        self.vfov_deg = float(self.get_parameter('vfov_deg').value)
        self.cam_height_m = float(self.get_parameter('cam_height_m').value)
        self.cam_x_m = float(self.get_parameter('cam_x_m').value)
        self.cam_pitch_rad = math.radians(float(self.get_parameter('cam_pitch_deg').value))
        self.max_range_m = float(self.get_parameter('max_range_m').value)
        self.min_frame_dt = 1.0 / max(float(self.get_parameter('max_process_hz').value), 1.0)

        self.max_assoc_dist = float(self.get_parameter('max_assoc_dist').value)
        self.min_hits = int(self.get_parameter('min_hits').value)
        self.max_missed_sec = float(self.get_parameter('max_missed_sec').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)

        self.detector = SemanticDetectorBackend(backend, yolo_model, onnx_model, conf_thresh, self.get_logger())

        # Latest sensor state
        self._scan_ranges = np.empty((0,), dtype=np.float32)
        self._scan_angles = np.empty((0,), dtype=np.float32)
        self._rx = 0.0
        self._ry = 0.0
        self._ryaw = 0.0
        self._has_odom = False

        # Tracker state
        self._tracks: List[SemanticTrack] = []
        self._next_id = 1
        self._last_proc_wall = 0.0
        self._fps_ema = 0.0

        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        if self.use_compressed:
            self.create_subscription(CompressedImage, img_topic, self._comp_img_cb, qos_profile_sensor_data)
        else:
            self.create_subscription(Image, img_topic, self._raw_img_cb, qos_profile_sensor_data)

        self.json_pub = self.create_publisher(String, '/vision_obstacles/json', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/vision_obstacles/points', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/vision_obstacles/markers', 10)
        self.annot_pub = self.create_publisher(CompressedImage, '/vision_obstacles/image_annotated/compressed', 5)

        self.get_logger().info(
            f'VisionObstacleFusion ready | topic={img_topic} (compressed={self.use_compressed}) | '
            f'backend={self.detector.mode} | low_obs={self.enable_low} | '
            f'cam_h={self.cam_height_m:.3f}m fov={self.hfov_deg:.1f}x{self.vfov_deg:.1f}deg'
        )

    def _odom_cb(self, msg: Odometry) -> None:
        self._rx = float(msg.pose.pose.position.x)
        self._ry = float(msg.pose.pose.position.y)
        self._ryaw = quat_to_yaw(msg.pose.pose.orientation)
        self._has_odom = True

    def _scan_cb(self, msg: LaserScan) -> None:
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        self._scan_ranges = ranges
        self._scan_angles = msg.angle_min + np.arange(ranges.size, dtype=np.float32) * msg.angle_increment

    def _comp_img_cb(self, msg: CompressedImage) -> None:
        now_w = time.monotonic()
        if (now_w - self._last_proc_wall) < self.min_frame_dt:
            return
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is not None:
            self._process_frame(bgr, msg.header.stamp, now_w)

    def _raw_img_cb(self, msg: Image) -> None:
        now_w = time.monotonic()
        if (now_w - self._last_proc_wall) < self.min_frame_dt:
            return
        bgr = imgmsg_to_bgr(msg)
        if bgr is not None:
            self._process_frame(bgr, msg.header.stamp, now_w)

    def _base_to_odom(self, xb: float, yb: float) -> Tuple[float, float]:
        c, s = math.cos(self._ryaw), math.sin(self._ryaw)
        return self._rx + xb * c - yb * s, self._ry + xb * s + yb * c

    def _process_frame(self, bgr: np.ndarray, stamp, now_w: float) -> None:
        t0 = time.perf_counter()
        self._last_proc_wall = now_w
        h, w = bgr.shape[:2]
        fx, fy, cx, cy = compute_intrinsics(w, h, self.hfov_deg, self.vfov_deg)
        stamp_sec = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if stamp_sec <= 0.0:
            stamp_sec = time.time()

        # 1. Run Stage 3 semantic detector + Stage 2 low-obstacle detector
        raw_dets = self.detector.detect(bgr)
        if self.enable_low:
            low_dets = detect_low_obstacles_opencv(
                bgr, fx, fy, cx, cy, self.cam_height_m, self.cam_x_m, self.cam_pitch_rad,
                color_thresh=self.low_color_thresh, min_area_px=self.low_min_area_px,
            )
            # Suppress low-obstacle blobs that substantially overlap an already-classified semantic box
            for ld in low_dets:
                lx1, ly1, lx2, ly2 = ld['bbox']
                lcx, lcy = 0.5 * (lx1 + lx2), 0.5 * (ly1 + ly2)
                overlaps = any(
                    (sd['bbox'][0] <= lcx <= sd['bbox'][2] and sd['bbox'][1] <= lcy <= sd['bbox'][3])
                    for sd in raw_dets
                )
                if not overlaps:
                    raw_dets.append(ld)

        # 2. Fuse each bounding box with /scan (or ground-plane pinhole projection) & map to odom
        fused_dets: List[Dict] = []
        annot = bgr.copy()
        for d in raw_dets:
            x1, y1, x2, y2 = d['bbox']
            fused = fuse_bbox_with_scan(
                x1, x2, y2, self._scan_ranges, self._scan_angles,
                fx, fy, cx, cy, self.cam_height_m, self.cam_x_m, self.cam_pitch_rad,
                max_range_m=self.max_range_m,
            )
            if fused is None:
                continue
            xb, yb, rad, dist_m, source = fused
            ox, oy = self._base_to_odom(xb, yb) if self._has_odom else (xb, yb)
            det = {
                'x': ox,
                'y': oy,
                'radius': rad,
                'dist_m': dist_m,
                'label': d['label'],
                'conf': d['conf'],
                'source': source,
                'bbox': d['bbox'],
            }
            fused_dets.append(det)

            # Draw annotated HUD box
            color = (0, 0, 255) if d['label'] == 'person' else ((0, 165, 255) if d['label'] == 'low_obstacle' else (255, 180, 0))
            cv2.rectangle(annot, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            tag = f"{d['label']} {dist_m:.2f}m [{'L+C' if source == 'lidar+cam' else 'CAM'}]"
            cv2.putText(annot, tag, (int(x1), max(14, int(y1) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv2.LINE_AA)

        # 3. Update 2D Kalman tracker
        for tr in self._tracks:
            tr.predict(stamp_sec)
        matches, unmatched_t, unmatched_d = match_nearest_neighbour(self._tracks, fused_dets, self.max_assoc_dist)
        for ti, di in matches:
            det = fused_dets[di]
            self._tracks[ti].update_semantic(
                det['x'], det['y'], det['radius'], stamp_sec, det['label'], det['conf'], det['source']
            )
        for ti in unmatched_t:
            self._tracks[ti].misses += 1
        for di in unmatched_d:
            det = fused_dets[di]
            self._tracks.append(
                SemanticTrack(
                    track_id=self._next_id,
                    x=det['x'],
                    y=det['y'],
                    radius=det['radius'],
                    stamp_sec=stamp_sec,
                    label=det['label'],
                    conf=det['conf'],
                    source=det['source'],
                )
            )
            self._next_id += 1
        self._tracks = [tr for tr in self._tracks if (stamp_sec - tr.last_update_sec) <= self.max_missed_sec]
        confirmed = [tr for tr in self._tracks if tr.hits >= self.min_hits]

        # 4. Publish JSON, PointCloud2, RViz Markers, and annotated compressed HUD
        dt_ms = (time.perf_counter() - t0) * 1000.0
        inst_fps = 1000.0 / max(dt_ms, 1.0)
        self._fps_ema = inst_fps if self._fps_ema == 0.0 else (0.8 * self._fps_ema + 0.2 * inst_fps)
        cv2.putText(
            annot,
            f"backend={self.detector.mode} dets={len(fused_dets)} trk={len(confirmed)} {dt_ms:.1f}ms",
            (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 255, 0), 1, cv2.LINE_AA,
        )
        self._publish_all(stamp, stamp_sec, confirmed, annot)

    def _publish_all(self, stamp, stamp_sec: float, tracks: List[SemanticTrack], annot: np.ndarray) -> None:
        cam_only_pts = [
            {'x': round(tr.x, 4), 'y': round(tr.y, 4), 'radius': round(tr.radius, 4), 'label': tr.label}
            for tr in tracks if tr.source == 'cam_only'
        ]
        payload = {
            'stamp_sec': stamp_sec,
            'frame_id': self.odom_frame,
            'backend': self.detector.mode,
            'tracks': [
                {
                    'id': tr.id,
                    'label': tr.label,
                    'conf': round(tr.conf, 3),
                    'source': tr.source,
                    'x': round(tr.x, 4),
                    'y': round(tr.y, 4),
                    'vx': round(tr.vx, 4),
                    'vy': round(tr.vy, 4),
                    'speed': round(tr.speed, 4),
                    'radius': round(tr.radius, 4),
                    'hits': tr.hits,
                }
                for tr in tracks
            ],
            'cam_only_points': cam_only_pts,
        }
        jmsg = String()
        jmsg.data = json.dumps(payload)
        self.json_pub.publish(jmsg)

        cloud_pts = [
            (tr.x, tr.y, 0.05 if tr.source == 'cam_only' else 0.18, 250.0 if tr.source == 'cam_only' else 180.0)
            for tr in tracks
        ]
        self.cloud_pub.publish(make_pointcloud2(self.odom_frame, stamp, cloud_pts))

        # RViz markers
        markers = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.odom_frame
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for tr in tracks:
            if tr.label == 'person':
                r, g, b, z_h = 1.0, 0.15, 0.15, 0.90
            elif tr.label == 'low_obstacle':
                r, g, b, z_h = 1.0, 0.65, 0.05, 0.16
            else:
                r, g, b, z_h = 0.25, 0.55, 1.0, 0.45

            cyl = Marker()
            cyl.header.frame_id = self.odom_frame
            cyl.header.stamp = stamp
            cyl.ns = 'vision_objects'
            cyl.id = tr.id
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = tr.x
            cyl.pose.position.y = tr.y
            cyl.pose.position.z = 0.5 * z_h
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 2.0 * tr.radius
            cyl.scale.y = 2.0 * tr.radius
            cyl.scale.z = z_h
            cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = r, g, b, 0.72
            markers.markers.append(cyl)

            txt = Marker()
            txt.header.frame_id = self.odom_frame
            txt.header.stamp = stamp
            txt.ns = 'vision_labels'
            txt.id = tr.id
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = tr.x
            txt.pose.position.y = tr.y
            txt.pose.position.z = z_h + 0.14
            txt.scale.z = 0.12
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 1.0, 1.0, 1.0
            src_short = 'L+C' if tr.source == 'lidar+cam' else 'CAM'
            txt.text = f'V{tr.id} {tr.label} [{src_short}] {tr.speed:.2f}m/s'
            markers.markers.append(txt)

            if tr.speed >= 0.08:
                arr = Marker()
                arr.header.frame_id = self.odom_frame
                arr.header.stamp = stamp
                arr.ns = 'vision_velocities'
                arr.id = tr.id
                arr.type = Marker.ARROW
                arr.action = Marker.ADD
                arr.pose.position.x = tr.x
                arr.pose.position.y = tr.y
                arr.pose.position.z = 0.5 * z_h
                yaw = math.atan2(tr.vy, tr.vx)
                arr.pose.orientation.z = math.sin(0.5 * yaw)
                arr.pose.orientation.w = math.cos(0.5 * yaw)
                arr.scale.x = max(tr.speed * 1.8, 0.08)
                arr.scale.y = 0.04
                arr.scale.z = 0.04
                arr.color.r, arr.color.g, arr.color.b, arr.color.a = 1.0, 0.95, 0.2, 0.95
                markers.markers.append(arr)

        self.marker_pub.publish(markers)

        ok, jpg = cv2.imencode('.jpg', annot, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if ok:
            cimg = CompressedImage()
            cimg.header.stamp = stamp
            cimg.header.frame_id = 'camera_link'
            cimg.format = 'jpeg'
            cimg.data = jpg.tobytes()
            self.annot_pub.publish(cimg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionObstacleFusionNode()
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
