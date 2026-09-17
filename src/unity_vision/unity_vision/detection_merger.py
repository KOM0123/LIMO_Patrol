"""동일 카메라 프레임의 탐지 결과를 하나의 배열과 주석 영상으로 합친다."""

import copy
import math
import time
from collections import OrderedDict

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray
from unity_vision.frame_cache import FrameCache, header_key


class DetectionMerger(Node):
    def __init__(self):
        super().__init__("unity_detection_merger")
        self.bridge = CvBridge()
        self.frames = FrameCache(90, 3.0)
        self.pending = OrderedDict()
        self.finished = OrderedDict()
        self.output = self.create_publisher(Detection2DArray, "/unity/detections", 10)
        self.images = self.create_publisher(Image, "/unity/detection_image", 10)
        self.create_subscription(
            Image, "/camera/color/image_raw", self.on_image, qos_profile_sensor_data
        )
        for source in ("liquid", "yolo"):
            self.create_subscription(
                Detection2DArray,
                f"/unity/{source}_detections",
                lambda msg, origin=source: self.on_detection(origin, msg),
                10,
            )
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_image(self, msg):
        self.frames.put(header_key(msg.header), msg, time.monotonic())

    def on_detection(self, source, msg):
        key = header_key(msg.header)
        if key in self.finished or not key[0] or key[1] <= 0:
            return
        if key not in self.pending:
            if len(self.pending) >= 32:
                self.get_logger().warning("MERGER_CAPACITY: 프레임을 버립니다.")
                return
            self.pending[key] = (time.monotonic(), {})
        self.pending[key][1].setdefault(source, copy.deepcopy(msg))

    def tick(self):
        now = time.monotonic()
        for key, (started, sources) in list(self.pending.items()):
            if len(sources) < 2 and now - started < 0.5:
                continue
            frame = self.frames.get(key, now)
            if frame is None and now - started < 2.0:
                continue
            del self.pending[key]
            self.finished[key] = now
            if frame is None:
                self.get_logger().warning("MERGER_SOURCE_FRAME_UNAVAILABLE")
                continue
            try:
                pixels = self.bridge.imgmsg_to_cv2(frame, "bgr8").copy()
                batch = Detection2DArray(header=copy.deepcopy(frame.header))
                for source in sorted(sources):
                    for detection in sources[source].detections:
                        # 원래 배열별 index 대신 병합 배열의 고유 순서를 사용한다.
                        batch.detections.append(detection)
                        box = detection.bbox
                        x, y = box.center.position.x, box.center.position.y
                        w, h = box.size_x, box.size_y
                        if not all(math.isfinite(v) for v in (x, y, w, h)):
                            raise ValueError("INVALID_BOX")
                        start, end = (int(x - w / 2), int(y - h / 2)), (
                            int(x + w / 2),
                            int(y + h / 2),
                        )
                        cv2.rectangle(pixels, start, end, (0, 0, 255), 2)
                        label = source
                        if detection.results:
                            label += ":" + detection.results[0].hypothesis.class_id
                        cv2.putText(
                            pixels, label, start, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1
                        )
                image = self.bridge.cv2_to_imgmsg(pixels, "bgr8")
                image.header = copy.deepcopy(frame.header)
                self.images.publish(image)
                self.output.publish(batch)
            except (ValueError, TypeError, cv2.error) as exc:
                self.get_logger().error(f"MERGER_REJECTED: {exc}")
        while len(self.finished) > 256:
            self.finished.popitem(last=False)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DetectionMerger()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
