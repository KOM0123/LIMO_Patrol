#!/usr/bin/env python3
"""Subscribe to a ROS2 image topic and run YOLO11n TensorRT inference."""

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


class LimoYoloDetector(Node):
    """Publishes JSON detections and an optional annotated image."""

    def __init__(self):
        super().__init__("limo_yolo_detector")

        self.declare_parameter(
            "model_path", "/home/wego/yolo_object_detection/models/best.engine"
        )
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("detections_topic", "/yolo/detections")
        self.declare_parameter("annotated_image_topic", "/yolo/annotated_image")
        self.declare_parameter("confidence", 0.25)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("device", "0")
        self.declare_parameter("class_ids", [0, 1, 2, 3])
        self.declare_parameter("publish_annotated", True)

        self.inference_lock = threading.Lock()

        model_path = self.get_parameter("model_path").value
        self.get_logger().info(f"Loading TensorRT model: {model_path}")
        self.model = YOLO(model_path, task="detect")
        self.class_ids = [
            int(class_id) for class_id in self.get_parameter("class_ids").value
        ]

        image_topic = self.get_parameter("image_topic").value
        detections_topic = self.get_parameter("detections_topic").value
        annotated_image_topic = self.get_parameter("annotated_image_topic").value
        self.publish_annotated = self.get_parameter("publish_annotated").value

        self.detections_publisher = self.create_publisher(String, detections_topic, 10)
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
            f"Enabled class IDs: {self.class_ids} (pipe/class 4 excluded)"
        )

    def image_callback(self, message: Image):
        # Do not accumulate stale frames while TensorRT is processing one image.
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
            detections = []

            if result.boxes is not None:
                for box in result.boxes:
                    x_min, y_min, x_max, y_max = [
                        float(value) for value in box.xyxy[0].cpu().tolist()
                    ]
                    class_id = int(box.cls[0].item())
                    detections.append(
                        {
                            "class_id": class_id,
                            "class_name": str(result.names[class_id]),
                            "confidence": round(float(box.conf[0].item()), 4),
                            "bbox_xyxy": {
                                "x_min": round(x_min, 2),
                                "y_min": round(y_min, 2),
                                "x_max": round(x_max, 2),
                                "y_max": round(y_max, 2),
                            },
                        }
                    )

            payload = {
                "header": {
                    "stamp": {
                        "sec": message.header.stamp.sec,
                        "nanosec": message.header.stamp.nanosec,
                    },
                    "frame_id": message.header.frame_id,
                },
                "model": "YOLO11n",
                "detections": detections,
            }
            self.detections_publisher.publish(String(data=json.dumps(payload)))

            if self.publish_annotated:
                annotated = result.plot()
                self.annotated_publisher.publish(
                    self.bgr_to_image_message(annotated, message)
                )
        except Exception as error:  # Keep the node alive if one frame is malformed.
            self.get_logger().error(f"TensorRT inference or publish failed: {error}")
        finally:
            self.inference_lock.release()

    @staticmethod
    def image_message_to_bgr(message: Image) -> np.ndarray:
        """Convert rgb8 or bgr8 ROS image bytes without cv_bridge/OpenCV."""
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
        """Publish an annotated BGR NumPy image without cv_bridge/OpenCV."""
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
