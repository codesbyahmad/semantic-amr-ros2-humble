#!/usr/bin/env python3
"""Semantic mapping node for mini_bot (ROS 2 Humble, namespace /bot_1).

Pipeline
--------
1. Subscribe to ``camera/image_raw`` (``/bot_1/camera/image_raw``) and
   ``camera/camera_info`` (``/bot_1/camera/camera_info``) with sensor QoS.
2. Run YOLOv8 (``ultralytics``) on the image when the package and model weights
   are available. When they are not, fall back gracefully to a deterministic
   mock detector so that the rest of the semantic stack can still be developed
   and demonstrated offline (``source`` field is ``"mock"`` vs ``"yolov8"``).
3. Project each bounding-box bottom-centre pixel onto the ground plane using
   the CameraInfo intrinsics and the map <- camera_optical_frame transform from
   tf2 (``cv_bridge`` converts the ROS image to OpenCV BGR).
4. Merge detections of the same label within ``merge_radius_m`` and assign
   stable ids (``<label>_<n>``).
5. Publish ``mini_bot_interfaces/msg/SemanticMap`` on ``semantic_map``
   (transient local, reliable), persist the same content atomically to
   ``semantic_map.json`` and answer ``get_semantic_object`` service calls.

Topic/namespace contract: relative names are used so the node can be launched
under any namespace; launch files put it in /bot_1.
"""

import json
import math
import os
import re
import threading
import time

import numpy as np

from builtin_interfaces.msg import Time as TimeMsg
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from mini_bot_interfaces.msg import SemanticMap, SemanticObject
from mini_bot_interfaces.srv import GetSemanticObject

try:
    from cv_bridge import CvBridge
except ImportError:  # pragma: no cover - only when cv_bridge is not installed
    CvBridge = None


class SemanticMapper(Node):
    """YOLOv8 + tf2 monocular semantic mapper with mock fallback."""

    # Fractional bounding boxes (x1, y1, x2, y2) used by the mock detector.
    # Chosen so that the bottom-centre projection lands roughly 0.9-1.2 m in
    # front of the robot when no CameraInfo / TF is available yet (640x480,
    # 60 deg horizontal FOV).
    MOCK_DETECTIONS = (
        {'label': 'chair', 'confidence': 0.78, 'bbox': (0.20, 0.38, 0.42, 0.68)},
        {'label': 'backpack', 'confidence': 0.71, 'bbox': (0.60, 0.42, 0.74, 0.66)},
        {'label': 'bottle', 'confidence': 0.66, 'bbox': (0.46, 0.48, 0.52, 0.63)},
    )

    def __init__(self) -> None:
        super().__init__('semantic_mapper')

        # ---------------------------------------------------------- parameters
        self.declare_parameter('camera_topic', 'camera/image_raw')
        self.declare_parameter('camera_info_topic', 'camera/camera_info')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('camera_frame', 'camera_optical_frame')
        self.declare_parameter('map_id', 'bot_1_semantic_map')
        self.declare_parameter('output_json', 'semantic_map.json')

        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('confidence_threshold', 0.35)
        self.declare_parameter('mock_fallback', True)
        self.declare_parameter('max_detections_per_frame', 12)
        self.declare_parameter('detection_period_sec', 0.5)
        self.declare_parameter('mock_period_sec', 2.0)
        self.declare_parameter('mock_after_no_image_sec', 5.0)

        self.declare_parameter('merge_radius_m', 0.75)
        self.declare_parameter('max_objects', 100)
        self.declare_parameter('max_projection_distance_m', 8.0)
        self.declare_parameter('fallback_distance_m', 1.5)
        self.declare_parameter('ground_z', 0.0)
        self.declare_parameter('publish_period_sec', 1.0)

        # Fallback mounting of camera_optical_frame in base_footprint. Keep in
        # sync with mini_bot_description/urdf/mini_bot.urdf.xacro:
        #   base_footprint -> base_link      (z = 0.075)
        #   base_link      -> camera_link    (x = 0.115, z = 0.045)
        #   camera_link    -> camera_optical (rpy = -pi/2 0 -pi/2)
        self.declare_parameter('camera_mount_xyz', [0.079, 0.0, 0.118])
        self.declare_parameter('camera_mount_rpy', [-math.pi / 2.0, 0.0, -math.pi / 2.0])

        # Defaults until the first CameraInfo message arrives (60 deg HFOV).
        self.declare_parameter('default_image_width', 640)
        self.declare_parameter('default_image_height', 480)
        self.declare_parameter('default_horizontal_fov_deg', 60.0)

        self._camera_topic = str(self.get_parameter('camera_topic').value)
        self._camera_info_topic = str(self.get_parameter('camera_info_topic').value)
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self._camera_frame = str(self.get_parameter('camera_frame').value)
        self._map_id = str(self.get_parameter('map_id').value)
        self._output_json = str(self.get_parameter('output_json').value)
        self._model_path = str(self.get_parameter('model_path').value)
        self._confidence_threshold = float(self.get_parameter('confidence_threshold').value)
        self._mock_fallback = bool(self.get_parameter('mock_fallback').value)
        self._max_detections = int(self.get_parameter('max_detections_per_frame').value)
        self._detection_period = float(self.get_parameter('detection_period_sec').value)
        self._mock_period = float(self.get_parameter('mock_period_sec').value)
        self._mock_after_no_image = float(self.get_parameter('mock_after_no_image_sec').value)
        self._merge_radius = float(self.get_parameter('merge_radius_m').value)
        self._max_objects = int(self.get_parameter('max_objects').value)
        self._max_projection_distance = float(
            self.get_parameter('max_projection_distance_m').value
        )
        self._fallback_distance = float(self.get_parameter('fallback_distance_m').value)
        self._ground_z = float(self.get_parameter('ground_z').value)
        self._publish_period = float(self.get_parameter('publish_period_sec').value)
        self._default_image_width = int(self.get_parameter('default_image_width').value)
        self._default_image_height = int(self.get_parameter('default_image_height').value)
        self._default_hfov_deg = float(self.get_parameter('default_horizontal_fov_deg').value)
        self._camera_mount_xyz = [
            float(v) for v in self.get_parameter('camera_mount_xyz').value
        ]
        self._camera_mount_rpy = [
            float(v) for v in self.get_parameter('camera_mount_rpy').value
        ]

        # ------------------------------------------------------------- state
        self._lock = threading.Lock()
        self._objects = {}
        self._counters = {}
        self._camera_K = None
        self._bridge = CvBridge() if CvBridge is not None else None
        self._model = None
        self._last_detection_mono = 0.0
        self._last_image_mono = 0.0
        self._last_mock_synth_mono = 0.0

        self.backend = 'mock'
        self._init_detector()

        # --------------------------------------------------------------- ROS
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        semantic_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._map_pub = self.create_publisher(SemanticMap, 'semantic_map', semantic_qos)
        self._get_srv = self.create_service(
            GetSemanticObject, 'get_semantic_object', self._handle_get_semantic_object
        )

        self._image_sub = self.create_subscription(
            Image, self._camera_topic, self._on_image, qos_profile_sensor_data
        )
        self._info_sub = self.create_subscription(
            CameraInfo, self._camera_info_topic, self._on_camera_info, qos_profile_sensor_data
        )

        self._publish_timer = self.create_timer(
            self._publish_period, self._on_publish_timer
        )
        self._mock_timer = self.create_timer(self._mock_period, self._on_mock_timer)

        self.get_logger().info(
            f"semantic_mapper started: detector='{self.backend}', "
            f"output_json='{os.path.abspath(self._output_json)}', "
            f"namespace='{self.get_namespace()}'"
        )

    # ----------------------------------------------------------- detector
    def _init_detector(self) -> None:
        try:
            from ultralytics import YOLO  # type: ignore

            self._model = YOLO(self._model_path)
            self.backend = 'yolov8'
            self.get_logger().info(f"Loaded YOLOv8 model '{self._model_path}'.")
        except Exception as exc:  # ImportError, download failure, invalid model...
            self._model = None
            if self._mock_fallback:
                self.backend = 'mock'
                self.get_logger().warning(
                    'YOLOv8/ultralytics unavailable '
                    f'({type(exc).__name__}: {exc}); using deterministic mock detector.'
                )
            else:
                raise

    def _mock_detections(self, width: int, height: int):
        detections = []
        for item in self.MOCK_DETECTIONS:
            fx1, fy1, fx2, fy2 = item['bbox']
            detections.append(
                {
                    'label': item['label'],
                    'confidence': item['confidence'],
                    'bbox': (fx1 * width, fy1 * height, fx2 * width, fy2 * height),
                }
            )
        return detections

    def _detect(self, frame_bgr) -> list:
        if self.backend == 'yolov8' and self._model is not None:
            try:
                height, width = frame_bgr.shape[:2]
                results = self._model.predict(
                    frame_bgr, conf=self._confidence_threshold, verbose=False
                )
                detections = []
                for result in results:
                    boxes = getattr(result, 'boxes', None)
                    if boxes is None:
                        continue
                    names = getattr(result, 'names', None) or {}
                    for box in boxes:
                        xyxy = box.xyxy[0].tolist()
                        cls_id = int(box.cls[0].item())
                        if isinstance(names, dict):
                            label = names.get(cls_id, str(cls_id))
                        else:
                            label = str(cls_id)
                        confidence = float(box.conf[0].item())
                        detections.append(
                            {
                                'label': str(label),
                                'confidence': confidence,
                                'bbox': (
                                    float(xyxy[0]),
                                    float(xyxy[1]),
                                    float(xyxy[2]),
                                    float(xyxy[3]),
                                ),
                            }
                        )
                detections.sort(key=lambda d: d['confidence'], reverse=True)
                return detections[: self._max_detections]
            except Exception as exc:
                self.get_logger().warning(
                    f'YOLOv8 inference failed ({type(exc).__name__}: {exc})',
                    throttle_duration_sec=5.0,
                )
                if self._mock_fallback:
                    h, w = frame_bgr.shape[:2]
                    return self._mock_detections(w, h)
                return []
        return self._mock_detections(self._default_image_width, self._default_image_height)

    # ------------------------------------------------------- image bridge
    def _imgmsg_to_bgr(self, msg: Image):
        if self._bridge is not None:
            return self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        # Fallback for minimal environments without cv_bridge.
        encoding = msg.encoding.lower()
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if encoding == 'bgr8':
            return raw.reshape((msg.height, msg.width, 3)).copy()
        if encoding == 'rgb8':
            return raw.reshape((msg.height, msg.width, 3))[:, :, ::-1].copy()
        if encoding == 'mono8':
            gray = raw.reshape((msg.height, msg.width, 1))
            return np.repeat(gray, 3, axis=2)
        raise ValueError(f'unsupported image encoding: {msg.encoding}')

    # ---------------------------------------------------------- callbacks
    def _on_camera_info(self, msg: CameraInfo) -> None:
        if len(msg.k) >= 9 and msg.k[0] > 1e-6 and msg.k[4] > 1e-6:
            self._camera_K = (
                float(msg.k[0]),
                float(msg.k[4]),
                float(msg.k[2]),
                float(msg.k[5]),
            )

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_detection_mono < self._detection_period:
            return
        self._last_image_mono = now
        try:
            frame = self._imgmsg_to_bgr(msg)
        except Exception as exc:
            self.get_logger().warning(
                f'Image conversion failed: {exc}', throttle_duration_sec=5.0
            )
            return

        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        self._last_detection_mono = now
        height, width = frame.shape[:2]
        detections = self._detect(frame)
        self._process_detections(detections, stamp, (width, height))

    def _on_mock_timer(self) -> None:
        """Keep the map alive when no camera frames are arriving in mock mode."""
        if self.backend != 'mock' or not self._mock_fallback:
            return
        now = time.monotonic()
        if now - self._last_image_mono < self._mock_after_no_image:
            return
        if now - self._last_mock_synth_mono < self._mock_period:
            return
        if now - self._last_detection_mono < self._detection_period:
            return
        self._last_mock_synth_mono = now
        self._last_detection_mono = now
        stamp = self.get_clock().now().to_msg()
        detections = self._mock_detections(
            self._default_image_width, self._default_image_height
        )
        self._process_detections(
            detections,
            stamp,
            (self._default_image_width, self._default_image_height),
        )

    def _on_publish_timer(self) -> None:
        self._publish_map(self.get_clock().now().to_msg())

    def _handle_get_semantic_object(self, request, response):
        label_filter = request.label.strip().lower()
        object_id = request.object_id.strip()
        min_confidence = max(0.0, float(request.min_confidence))
        with self._lock:
            objects = [dict(obj) for obj in self._objects.values()]

        if not objects:
            response.success = False
            response.message = 'Semantic map is empty.'
            return response

        matches = []
        for obj in objects:
            if object_id and obj['id'] != object_id:
                continue
            if label_filter and label_filter not in obj['label'].lower():
                continue
            if obj['confidence'] + 1e-6 < min_confidence:
                continue
            matches.append(obj)

        if not matches:
            available = sorted({obj['label'] for obj in objects})
            response.success = False
            response.message = (
                f"No object matched label='{request.label}' id='{request.object_id}' "
                f"min_confidence={min_confidence:.2f}. Available labels: {available}"
            )
            return response

        best = max(matches, key=lambda obj: obj['confidence'])
        response.success = True
        response.message = f"Found {len(matches)} matching object(s)."
        response.object = self._object_to_msg(best)
        return response

    # ------------------------------------------------------ geometry / TF
    @staticmethod
    def _transform_to_matrix(tf) -> np.ndarray:
        t = tf.translation
        q = tf.rotation
        x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
        norm = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
        x, y, z, w = x / norm, y / norm, z / norm, w / norm
        rotation = np.array(
            [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
                [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
                [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
            ],
            dtype=float,
        )
        matrix = np.eye(4, dtype=float)
        matrix[:3, :3] = rotation
        matrix[:3, 3] = [float(t.x), float(t.y), float(t.z)]
        return matrix

    @staticmethod
    def _rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
        ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
        rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
        return rz @ ry @ rx

    def _base_to_optical_matrix(self) -> np.ndarray:
        matrix = np.eye(4, dtype=float)
        matrix[:3, :3] = self._rpy_to_matrix(*self._camera_mount_rpy)
        matrix[:3, 3] = self._camera_mount_xyz
        return matrix

    def _lookup_matrix(self, target: str, source: str, time_obj: Time, timeout_sec: float):
        try:
            tf = self._tf_buffer.lookup_transform(
                target, source, time_obj, timeout=Duration(seconds=timeout_sec)
            )
            return self._transform_to_matrix(tf.transform)
        except Exception:
            return None

    def _camera_pose_in_map(self, stamp) -> np.ndarray:
        """Return T_map_optical with graceful degradation for early startup."""
        try:
            stamp_time = Time.from_msg(stamp)
        except Exception:
            stamp_time = Time()
        # 1. Exact timestamp map <- camera_optical_frame.
        matrix = self._lookup_matrix(self._map_frame, self._camera_frame, stamp_time, 0.05)
        if matrix is not None:
            return matrix
        # 2. Latest map <- camera_optical_frame.
        matrix = self._lookup_matrix(self._map_frame, self._camera_frame, Time(), 0.02)
        if matrix is not None:
            return matrix
        # 3. Latest map <- base_footprint composed with the static mount transform.
        base_matrix = self._lookup_matrix(
            self._map_frame, self._robot_base_frame, Time(), 0.02
        )
        if base_matrix is not None:
            return base_matrix @ self._base_to_optical_matrix()
        # 4. No TF yet (pre-SLAM / standalone demo): robot at map origin.
        return self._base_to_optical_matrix()

    def _effective_K(self):
        if self._camera_K is not None:
            return self._camera_K
        width = float(self._default_image_width)
        height = float(self._default_image_height)
        fov = math.radians(self._default_hfov_deg)
        focal = (width / 2.0) / math.tan(fov / 2.0)
        return focal, focal, width / 2.0, height / 2.0

    def _project_pixel_to_ground(self, u: float, v: float, K, t_map_opt: np.ndarray):
        """Intersect pixel ray with ground plane z = ground_z.

        Returns (x, y) in the map frame or None. If the ray is parallel to the
        ground (pixel on/above the horizon) or the intersection is out of range,
        fall back to a point ``fallback_distance_m`` ahead of the camera along
        its horizontal optical axis.
        """
        fx, fy, cx, cy = K
        if fx <= 1e-6 or fy <= 1e-6:
            return None
        ray_optical = np.array([(u - cx) / fx, (v - cy) / fy, 1.0], dtype=float)
        ray_map = t_map_opt[:3, :3] @ ray_optical
        origin = t_map_opt[:3, 3]

        if ray_map[2] < -1e-4:
            distance = (self._ground_z - origin[2]) / ray_map[2]
            if 0.15 <= distance <= self._max_projection_distance:
                hit = origin + distance * ray_map
                return float(hit[0]), float(hit[1])

        forward = t_map_opt[:3, :3] @ np.array([0.0, 0.0, 1.0], dtype=float)
        horizontal_norm = math.hypot(forward[0], forward[1])
        if horizontal_norm < 1e-6:
            return None
        return (
            float(origin[0] + self._fallback_distance * forward[0] / horizontal_norm),
            float(origin[1] + self._fallback_distance * forward[1] / horizontal_norm),
        )

    # ------------------------------------------------------- map building
    def _process_detections(self, detections, stamp, image_size) -> None:
        if not detections:
            return
        width, height = image_size
        K = self._effective_K()
        t_map_opt = self._camera_pose_in_map(stamp)
        rotation = t_map_opt[:3, :3]
        # Direction the camera looks (optical +Z). A viewed object is assumed
        # to face the camera, i.e. its yaw is the opposite horizontal heading.
        yaw_rad = math.atan2(-rotation[1, 2], -rotation[0, 2])

        added_or_updated = False
        for det in detections:
            x1, y1, x2, y2 = [float(v) for v in det['bbox']]
            x1 = max(0.0, min(width - 1.0, x1))
            x2 = max(0.0, min(width - 1.0, x2))
            y1 = max(0.0, min(height - 1.0, y1))
            y2 = max(0.0, min(height - 1.0, y2))
            if x2 - x1 < 2.0 or y2 - y1 < 2.0:
                continue

            u = 0.5 * (x1 + x2)
            v = y2
            hit = self._project_pixel_to_ground(u, v, K, t_map_opt)
            if hit is None:
                continue
            label = re.sub(r'[^a-z0-9_]+', '_', str(det['label']).strip().lower()).strip('_')
            if not label:
                continue
            confidence = max(0.0, min(1.0, float(det['confidence'])))
            self._integrate_detection(
                label=label,
                confidence=confidence,
                x=hit[0],
                y=hit[1],
                yaw_rad=yaw_rad,
                bbox_center_x=u,
                bbox_center_y=0.5 * (y1 + y2),
                bbox_width=x2 - x1,
                bbox_height=y2 - y1,
                source=self.backend,
                stamp=stamp,
            )
            added_or_updated = True

        if added_or_updated:
            self._publish_map(stamp)

    def _integrate_detection(
        self,
        label: str,
        confidence: float,
        x: float,
        y: float,
        yaw_rad: float,
        bbox_center_x: float,
        bbox_center_y: float,
        bbox_width: float,
        bbox_height: float,
        source: str,
        stamp,
    ) -> None:
        with self._lock:
            best_id = None
            best_distance = self._merge_radius
            for obj_id, obj in self._objects.items():
                if obj['label'] != label:
                    continue
                distance = math.hypot(obj['x'] - x, obj['y'] - y)
                if distance <= best_distance:
                    best_distance = distance
                    best_id = obj_id

            if best_id is not None:
                obj = self._objects[best_id]
                n = int(obj['observations'])
                obj['x'] = (obj['x'] * n + x) / (n + 1)
                obj['y'] = (obj['y'] * n + y) / (n + 1)
                obj['observations'] = n + 1
                obj['confidence'] = max(obj['confidence'], confidence)
                obj['yaw_rad'] = yaw_rad
                obj['bbox_center_x'] = bbox_center_x
                obj['bbox_center_y'] = bbox_center_y
                obj['bbox_width'] = bbox_width
                obj['bbox_height'] = bbox_height
                obj['source'] = source
                obj['last_seen_sec'] = int(stamp.sec)
                obj['last_seen_nanosec'] = int(stamp.nanosec)
                return

            if len(self._objects) >= self._max_objects:
                return
            counter = self._counters.get(label, 0) + 1
            obj_id = f'{label}_{counter}'
            while obj_id in self._objects:
                counter += 1
                obj_id = f'{label}_{counter}'
            self._counters[label] = counter
            self._objects[obj_id] = {
                'id': obj_id,
                'label': label,
                'confidence': confidence,
                'x': x,
                'y': y,
                'yaw_rad': yaw_rad,
                'bbox_center_x': bbox_center_x,
                'bbox_center_y': bbox_center_y,
                'bbox_width': bbox_width,
                'bbox_height': bbox_height,
                'source': source,
                'observations': 1,
                'last_seen_sec': int(stamp.sec),
                'last_seen_nanosec': int(stamp.nanosec),
            }

    # ------------------------------------------------------------ outputs
    def _object_to_msg(self, obj: dict) -> SemanticObject:
        message = SemanticObject()
        message.id = obj['id']
        message.label = obj['label']
        message.confidence = float(obj['confidence'])
        message.position.x = float(obj['x'])
        message.position.y = float(obj['y'])
        message.position.z = float(self._ground_z)
        message.yaw_rad = float(obj['yaw_rad'])
        message.bbox_center_px.x = float(obj['bbox_center_x'])
        message.bbox_center_px.y = float(obj['bbox_center_y'])
        message.bbox_center_px.z = 0.0
        message.bbox_width_px = float(obj['bbox_width'])
        message.bbox_height_px = float(obj['bbox_height'])
        message.source = obj['source']
        message.observations = int(obj['observations'])
        last_seen = TimeMsg()
        last_seen.sec = int(obj['last_seen_sec'])
        last_seen.nanosec = int(obj['last_seen_nanosec'])
        message.last_seen = last_seen
        return message

    def _publish_map(self, stamp) -> None:
        with self._lock:
            objects = [dict(obj) for obj in self._objects.values()]

        msg = SemanticMap()
        msg.header.stamp = stamp
        msg.header.frame_id = self._map_frame
        msg.map_id = self._map_id
        msg.detector = self.backend
        msg.objects = [self._object_to_msg(obj) for obj in objects]
        self._map_pub.publish(msg)
        self._write_json(objects, stamp)

    def _write_json(self, objects: list, stamp) -> None:
        if not self._output_json:
            return
        document = {
            'map_id': self._map_id,
            'frame_id': self._map_frame,
            'stamp': {'sec': int(stamp.sec), 'nanosec': int(stamp.nanosec)},
            'detector': self.backend,
            'objects': [
                {
                    'id': obj['id'],
                    'label': obj['label'],
                    'confidence': round(float(obj['confidence']), 4),
                    'position': {
                        'x': round(float(obj['x']), 4),
                        'y': round(float(obj['y']), 4),
                        'z': round(float(self._ground_z), 4),
                    },
                    'yaw_rad': round(float(obj['yaw_rad']), 4),
                    'bbox': {
                        'center_px': {
                            'x': round(float(obj['bbox_center_x']), 2),
                            'y': round(float(obj['bbox_center_y']), 2),
                        },
                        'width_px': round(float(obj['bbox_width']), 2),
                        'height_px': round(float(obj['bbox_height']), 2),
                    },
                    'source': obj['source'],
                    'observations': int(obj['observations']),
                    'last_seen': {
                        'sec': int(obj['last_seen_sec']),
                        'nanosec': int(obj['last_seen_nanosec']),
                    },
                }
                for obj in sorted(objects, key=lambda item: item['id'])
            ],
        }
        path = os.path.abspath(os.path.expanduser(self._output_json))
        tmp_path = f'{path}.tmp.{os.getpid()}'
        try:
            parent = os.path.dirname(path)
            if parent:
                os.makedirs(parent, exist_ok=True)
            with open(tmp_path, 'w', encoding='utf-8') as handle:
                json.dump(document, handle, indent=2, sort_keys=True)
                handle.write('\n')
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp_path, path)
        except OSError as exc:
            self.get_logger().warning(
                f'Could not write {path}: {exc}', throttle_duration_sec=5.0
            )
            try:
                if os.path.exists(tmp_path):
                    os.remove(tmp_path)
            except OSError:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SemanticMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._publish_map(node.get_clock().now().to_msg())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
