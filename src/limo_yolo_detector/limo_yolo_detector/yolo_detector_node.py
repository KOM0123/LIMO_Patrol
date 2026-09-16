#!/usr/bin/env python3
"""ROS2 이미지 토픽을 구독하고 YOLOv8n TensorRT 추론을 실행한다."""

import json
import threading

import numpy as np
from rclpy import init, ok, shutdown, spin
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

IMPLEMENTATION_STATUS = 'implemented_missing_system_dependency'


class LimoYoloDetector(Node):
    """JSON 탐지 결과와 바운딩 박스 영상을 발행한다."""

    def __init__(self):
        super().__init__("limo_yolo_detector")

        self.declare_parameter(
            "model_path", "/home/wego/yolo_object_detection/models/best.engine"
        )
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("detections_topic", "/yolo/detections")
        self.declare_parameter("annotated_image_topic", "/yolo/annotated_image")
        self.declare_parameter("confidence", 0.60)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("device", "0")
        self.declare_parameter("class_ids", [0, 1, 2, 3])
        # 순간 오탐을 막기 위해 필요한 연속 탐지 횟수와 위치 겹침 기준
        self.declare_parameter("confirmation_frames", 3)
        self.declare_parameter("confirmation_iou", 0.1)
        self.declare_parameter("publish_annotated", True)

        self.inference_lock = threading.Lock()

        model_path = self.get_parameter("model_path").value
        self.get_logger().info(f"Loading TensorRT model: {model_path}")
        self.model = YOLO(model_path, task="detect")
        self.class_ids = [
            int(class_id) for class_id in self.get_parameter("class_ids").value
        ]
        self.confirmation_frames = max(
            1, int(self.get_parameter("confirmation_frames").value)
        )
        self.confirmation_iou = float(
            self.get_parameter("confirmation_iou").value
        )
        # 이전 프레임의 클래스, 위치, 연속 탐지 횟수를 저장
        self.tracks = []

        image_topic = self.get_parameter("image_topic").value
        detections_topic = self.get_parameter("detections_topic").value
        annotated_image_topic = self.get_parameter("annotated_image_topic").value
        self.publish_annotated = self.get_parameter("publish_annotated").value

        self.detections_publisher = self.create_publisher(String, detections_topic, 10)
        # Same Detection2DArray dialect and topic unity_vision's liquid
        # detector already publishes on - detection_localizer/confirmer/
        # event_manager are class_id-generic and need no changes to also
        # localize and respond to these (see 대화기록.md 2026-09-16).
        self.unity_detections_publisher = self.create_publisher(
            Detection2DArray, "/unity/detections", 10
        )
        self.annotated_publisher = self.create_publisher(
            Image, annotated_image_topic, qos_profile_sensor_data
        )
        self.subscription = self.create_subscription(
            Image, image_topic, self.image_callback, qos_profile_sensor_data
        )

        self.get_logger().info(
            f"Ready: {image_topic} -> {detections_topic}, {annotated_image_topic}"
        )
        self.get_logger().info(
            f"Enabled class IDs: {self.class_ids}"
        )
        self.get_logger().info(
            "Temporal confirmation: "
            f"{self.confirmation_frames} frames, IoU >= {self.confirmation_iou:.2f}"
        )

    def image_callback(self, message: Image):
        # TensorRT 처리 중 들어온 오래된 프레임은 쌓지 않고 건너뜀
        if not self.inference_lock.acquire(blocking=False):
            return

        try:
            frame = self.image_message_to_bgr(message)
        except Exception as error:
            self.get_logger().error(f"Image conversion failed: {error}")
            self.inference_lock.release()
            return

        try:
            results = self.model.predict(
                source=frame,
                conf=float(self.get_parameter("confidence").value),
                imgsz=int(self.get_parameter("imgsz").value),
                device=str(self.get_parameter("device").value),
                classes=self.class_ids,
                verbose=False,
            )
            result = results[0]
            # 원본 탐지 결과를 연속 프레임 판정에 사용할 후보로 변환
            candidates = []

            if result.boxes is not None:
                for box_index, box in enumerate(result.boxes):
                    x_min, y_min, x_max, y_max = [
                        float(value) for value in box.xyxy[0].cpu().tolist()
                    ]
                    class_id = int(box.cls[0].item())
                    candidates.append(
                        {
                            "box_index": box_index,
                            "class_id": class_id,
                            "bbox": (x_min, y_min, x_max, y_max),
                            "payload": {
                                "class_id": class_id,
                                "class_name": str(result.names[class_id]),
                                "confidence": round(float(box.conf[0].item()), 4),
                                "bbox_xyxy": {
                                    "x_min": round(x_min, 2),
                                    "y_min": round(y_min, 2),
                                    "x_max": round(x_max, 2),
                                    "y_max": round(y_max, 2),
                                },
                            },
                        }
                    )

            # 같은 물체가 연속으로 확인된 경우에만 최종 탐지로 사용
            detections, confirmed_box_indices, confirmed_candidates = (
                self.confirm_detections(candidates)
            )

            payload = {
                "header": {
                    "stamp": {
                        "sec": message.header.stamp.sec,
                        "nanosec": message.header.stamp.nanosec,
                    },
                    "frame_id": message.header.frame_id,
                },
                "model": "YOLOv8n",
                "detections": detections,
            }
            self.detections_publisher.publish(String(data=json.dumps(payload)))
            self.unity_detections_publisher.publish(
                self.build_unity_detections(confirmed_candidates, message)
            )

            if self.publish_annotated:
                # 확정되지 않은 후보는 바운딩 박스 영상에서도 제거
                if result.boxes is not None:
                    if confirmed_box_indices:
                        result.boxes = result.boxes[confirmed_box_indices]
                    else:
                        result.boxes = result.boxes[:0]
                annotated = result.plot()
                self.annotated_publisher.publish(
                    self.bgr_to_image_message(annotated, message)
                )
        except Exception as error:  # 프레임 하나에 오류가 있어도 노드는 계속 실행
            self.get_logger().error(f"TensorRT inference or publish failed: {error}")
        finally:
            self.inference_lock.release()

    def confirm_detections(self, candidates):
        """비슷한 위치에서 여러 프레임 유지된 탐지만 반환한다."""
        current_tracks = []
        used_track_indices = set()
        confirmed_detections = []
        confirmed_box_indices = []
        confirmed_candidates = []

        for candidate in candidates:
            best_track_index = None
            best_iou = self.confirmation_iou

            # 같은 클래스 중 바운딩 박스가 가장 잘 겹치는 이전 탐지를 찾음
            for track_index, track in enumerate(self.tracks):
                if track_index in used_track_indices:
                    continue
                if track["class_id"] != candidate["class_id"]:
                    continue

                iou = self.bbox_iou(track["bbox"], candidate["bbox"])
                if iou >= best_iou:
                    best_iou = iou
                    best_track_index = track_index

            consecutive_frames = 1
            if best_track_index is not None:
                used_track_indices.add(best_track_index)
                consecutive_frames = self.tracks[best_track_index]["count"] + 1

            current_tracks.append(
                {
                    "class_id": candidate["class_id"],
                    "bbox": candidate["bbox"],
                    "count": consecutive_frames,
                }
            )

            # 설정한 연속 프레임 수를 채운 물체만 JSON과 영상에 표시
            if consecutive_frames >= self.confirmation_frames:
                confirmed_detections.append(candidate["payload"])
                confirmed_box_indices.append(candidate["box_index"])
                confirmed_candidates.append(candidate)

        self.tracks = current_tracks
        return confirmed_detections, confirmed_box_indices, confirmed_candidates

    @staticmethod
    def build_unity_detections(confirmed_candidates, source_message):
        """Detection2DArray matching unity_vision/object_detector.py's own
        construction exactly, so detection_localizer/confirmer/event_manager
        need no code change to also handle these (class_id-generic)."""
        array = Detection2DArray(header=source_message.header)
        for candidate in confirmed_candidates:
            x_min, y_min, x_max, y_max = candidate["bbox"]
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = candidate["payload"]["class_name"]
            hypothesis.hypothesis.score = candidate["payload"]["confidence"]
            detection = Detection2D(
                header=source_message.header, results=[hypothesis], id=""
            )
            detection.bbox.center.position.x = (x_min + x_max) / 2.0
            detection.bbox.center.position.y = (y_min + y_max) / 2.0
            detection.bbox.size_x = x_max - x_min
            detection.bbox.size_y = y_max - y_min
            array.detections.append(detection)
        return array

    @staticmethod
    def bbox_iou(first, second):
        """두 바운딩 박스의 겹침 비율(IoU)을 계산한다."""
        x_min = max(first[0], second[0])
        y_min = max(first[1], second[1])
        x_max = min(first[2], second[2])
        y_max = min(first[3], second[3])

        intersection_width = max(0.0, x_max - x_min)
        intersection_height = max(0.0, y_max - y_min)
        intersection = intersection_width * intersection_height

        first_area = max(0.0, first[2] - first[0]) * max(
            0.0, first[3] - first[1]
        )
        second_area = max(0.0, second[2] - second[0]) * max(
            0.0, second[3] - second[1]
        )
        union = first_area + second_area - intersection
        return intersection / union if union > 0.0 else 0.0

    @staticmethod
    def image_message_to_bgr(message: Image) -> np.ndarray:
        """cv_bridge 없이 rgb8 또는 bgr8 ROS 이미지를 BGR 배열로 변환한다."""
        if message.encoding not in {"rgb8", "bgr8"}:
            raise ValueError(
                f"Unsupported image encoding '{message.encoding}'; expected rgb8 or bgr8"
            )

        row_width = message.width * 3
        data = np.frombuffer(message.data, dtype=np.uint8)
        if data.size < message.height * message.step:
            raise ValueError("Image data is shorter than height * step")

        image = data.reshape(message.height, message.step)[:, :row_width]
        image = image.reshape(message.height, message.width, 3)
        return image[:, :, ::-1].copy() if message.encoding == "rgb8" else image.copy()

    @staticmethod
    def bgr_to_image_message(image: np.ndarray, source: Image) -> Image:
        """바운딩 박스가 표시된 BGR 배열을 ROS 이미지 메시지로 변환한다."""
        message = Image()
        message.header = source.header
        message.height, message.width = image.shape[:2]
        message.encoding = "bgr8"
        message.is_bigendian = 0
        message.step = message.width * 3
        message.data = image.tobytes()
        return message


def main():
    init()
    node = LimoYoloDetector()
    try:
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if ok():
            shutdown()


if __name__ == "__main__":
    main()
