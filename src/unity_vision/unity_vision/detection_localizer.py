"""Aligned depth localization with acquisition-time TF.

Box localization does not fabricate the unavailable liquid segmentation mask.

Sampled pixels are undistorted with the camera's own K/D before the pinhole
backprojection in localizer_core.localize() (which assumes ideal,
distortion-free pixel coordinates). This means a raw lens with real
distortion (the common case - see docs/34's rectification investigation)
works directly off /camera/color/camera_info's reported model, with no
separate image_proc rectification node required. A camera_info that
already reports zero distortion (e.g. one republished by such a pipeline
anyway) skips the undistort step as a no-op.
"""

import copy
import math
import statistics
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from unity_interfaces.msg import LocalizedDetection, LocalizedDetectionArray
from unity_vision.frame_cache import FrameCache, header_key
from unity_vision.localizer_core import Transform, localize
from vision_msgs.msg import Detection2DArray

IMPLEMENTATION_STATUS = 'implemented_missing_system_dependency'

# Sanity cap on the geometric ground-plane radius estimate below - a single
# bad/noisy depth reading must not be able to register an unbounded keepout
# zone. Downstream (unity_navigation) applies its own configured minimum.
MAX_EXTENT_RADIUS_M = 2.0


class DetectionLocalizer(Node):
    """Keep source indices even when depth, calibration or TF is unavailable."""

    def __init__(self):
        super().__init__('unity_detection_localizer')
        self.declare_parameter('depth_is_aligned_to_color', False)
        if not self.get_parameter('depth_is_aligned_to_color').value:
            raise ValueError('explicit aligned-depth configuration required')
        self.values = {}
        for name in ('sync_tolerance_sec', 'cache_ttl_sec', 'min_depth_m',
                     'max_depth_m', 'min_valid_depth_ratio'):
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
            value = self.get_parameter(name).value
            if value is None or not math.isfinite(value) or value <= 0:
                raise ValueError(f'positive finite {name} required')
            self.values[name] = value
        if (self.values['min_valid_depth_ratio'] > 1
                or self.values['max_depth_m'] <= self.values['min_depth_m']):
            raise ValueError('invalid depth bounds or valid-depth ratio')
        self.declare_parameter('cache_frames', 8)
        self.declare_parameter('pixel_stride', 4)
        self.stride = self.get_parameter('pixel_stride').value
        if type(self.stride) is not int or self.stride <= 0:
            raise ValueError('positive pixel_stride required')
        self.depth = FrameCache(self.get_parameter('cache_frames').value,
                                self.values['cache_ttl_sec'])
        self.info = FrameCache(self.get_parameter('cache_frames').value,
                               self.values['cache_ttl_sec'])
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(
            LocalizedDetectionArray, '/unity/localized_detections', 10)
        for name, msg_type, cache in (
                ('aligned_depth_topic', Image, self.depth),
                ('camera_info_topic', CameraInfo, self.info)):
            self.declare_parameter(name, rclpy.Parameter.Type.STRING)
            topic = self.get_parameter(name).value
            if not topic:
                raise ValueError(f'explicit {name} required')
            self.create_subscription(
                msg_type, topic,
                lambda msg, target=cache: target.put(
                    header_key(msg.header), msg, time.monotonic()),
                qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/unity/detections',
                                 self.on_detections, 10)

    def project(self, detection, depth, info, header):
        """Undistort sampled pixels per info's own model, then query TF."""
        if depth.width != info.width or depth.height != info.height:
            raise ValueError('DEPTH_CALIBRATION_SIZE_MISMATCH')
        d = list(info.d)
        expected_len = {'': 0, 'plumb_bob': 5, 'rational_polynomial': 8}
        if info.distortion_model not in expected_len:
            raise ValueError('UNSUPPORTED_DISTORTION_MODEL')
        if len(d) != expected_len[info.distortion_model]:
            raise ValueError('DISTORTION_COEFFICIENT_COUNT_MISMATCH')
        if not all(math.isfinite(v) for v in d):
            raise ValueError('INVALID_DISTORTION_COEFFICIENTS')
        if depth.encoding not in ('16UC1', '32FC1'):
            raise ValueError('UNSUPPORTED_DEPTH_ENCODING')
        pixels = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        box = detection.bbox
        cx, cy = box.center.position.x, box.center.position.y
        if (not all(math.isfinite(v) for v in
                    (cx, cy, box.size_x, box.size_y, box.center.theta))
                or box.size_x <= 0 or box.size_y <= 0
                or abs(box.center.theta) > 1e-8):
            raise ValueError('INVALID_AXIS_ALIGNED_ROI')
        x0, x1 = max(0, math.floor(cx - box.size_x / 2)), min(
            depth.width, math.ceil(cx + box.size_x / 2))
        y0, y1 = max(0, math.floor(cy - box.size_y / 2)), min(
            depth.height, math.ceil(cy + box.size_y / 2))
        scale = 0.001 if depth.encoding == '16UC1' else 1.0
        raw_pixels = [(u, v) for v in range(y0, y1, self.stride)
                     for u in range(x0, x1, self.stride)]
        if not raw_pixels:
            raise ValueError('EMPTY_ROI')
        depths = [float(pixels[v, u]) * scale for u, v in raw_pixels]
        fx, fy, px, py = (float(info.k[0]), float(info.k[4]),
                          float(info.k[2]), float(info.k[5]))
        if not any(d):
            # Already-rectified geometry (or a genuinely distortion-free
            # lens) - the raw pixel coordinates need no correction.
            corrected = raw_pixels
        else:
            k_matrix = np.array([[fx, 0., px], [0., fy, py], [0., 0., 1.]])
            src = np.array(raw_pixels, dtype=np.float64).reshape(-1, 1, 2)
            # Undistort, then reproject through the SAME K so the pinhole
            # backprojection below can keep using fx/fy/cx/cy unchanged.
            undistorted = cv2.undistortPoints(
                src, k_matrix, np.array(d, dtype=np.float64), P=k_matrix)
            corrected = [tuple(point) for point in undistorted.reshape(-1, 2)]
        samples = [(u, v, depth) for (u, v), depth in zip(corrected, depths)]
        tf = self.tf.lookup_transform(
            'map', header.frame_id, Time.from_msg(header.stamp)).transform
        result = localize(
            samples, fx=fx, fy=fy, cx=px, cy=py,
            transform=Transform(
                (tf.translation.x, tf.translation.y, tf.translation.z),
                (tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w)),
            roi_pixel_count=len(samples),
            min_valid_depth_ratio=self.values['min_valid_depth_ratio'],
            min_depth=self.values['min_depth_m'],
            max_depth=self.values['max_depth_m'])
        extent_radius_m = self._extent_radius(
            depths, box.size_x, box.size_y, fx, fy)
        return result, extent_radius_m

    def _extent_radius(self, depths, size_x_px, size_y_px, fx, fy):
        """Ground-plane radius estimate from the box's own pixel size.

        Independent of localize()'s internal median-depth tie-break - this
        only needs a coarse representative depth, not the exact same pixel
        localize() picked as the detection's location.
        """
        valid = [d for d in depths
                 if self.values['min_depth_m'] <= d <= self.values['max_depth_m']]
        if not valid:
            return 0.0
        depth_estimate = statistics.median(valid)
        width_m = size_x_px * depth_estimate / fx
        height_m = size_y_px * depth_estimate / fy
        return min(max(width_m, height_m) / 2.0, MAX_EXTENT_RADIUS_M)

    def on_detections(self, message):
        output = LocalizedDetectionArray()
        output.header = copy.deepcopy(message.header)
        output.header.frame_id = 'map'
        frame, stamp = header_key(message.header)
        tolerance = int(self.values['sync_tolerance_sec'] * 1e9)
        now = time.monotonic()
        depth = self.depth.nearest(frame, stamp, tolerance, now)
        info = self.info.nearest(frame, stamp, tolerance, now)
        for index, detection in enumerate(message.detections):
            item = LocalizedDetection()
            item.header = copy.deepcopy(output.header)
            item.detection.source_header = copy.deepcopy(message.header)
            item.detection.detection_index = index
            try:
                if not detection.results:
                    raise ValueError('MISSING_HYPOTHESIS')
                best = max(detection.results, key=lambda r: r.hypothesis.score)
                item.class_id = best.hypothesis.class_id
                score = float(best.hypothesis.score)
                if not math.isfinite(score) or not 0 <= score <= 1:
                    raise ValueError('INVALID_CONFIDENCE')
                item.confidence = score
                if stamp <= 0 or not frame:
                    raise ValueError('INVALID_SOURCE_HEADER')
                if depth is None or info is None:
                    raise ValueError('SYNCHRONIZED_DEPTH_UNAVAILABLE')
                result, extent_radius_m = self.project(
                    detection, depth, info, message.header)
                item.location_valid = result.location_valid
                item.location_quality = result.location_quality
                item.reason_code = result.reason_code
                if result.location_valid:
                    item.extent_radius_m = extent_radius_m
                if result.location_valid:
                    for axis, value in result.map_position.items():
                        setattr(item.map_position, axis, value)
            except TransformException:
                item.reason_code = 'TF_UNAVAILABLE'
            except (ValueError, TypeError, IndexError, RuntimeError) as exc:
                item.reason_code = str(exc)
            output.detections.append(item)
        self.pub.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DetectionLocalizer()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
