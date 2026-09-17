"""limo_yolo_detector가 발행하는 JSON String 결과를 Detection2DArray로 변환한다.

limo_yolo_detector(별도 소스, unity_ws가 소유하지 않음)는 /yolo/detections를
std_msgs/String(JSON 직렬화)으로 발행하지만, unity_detection_merger는
/unity/yolo_detections에서 vision_msgs/Detection2DArray를 기대한다. 두 노드가
원래부터 이 형식/이름 불일치로 연결되지 않고 있었다(2026-09-17 실측).
"""

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

IMPLEMENTATION_STATUS = "implemented_build_verified"


class YoloDetectionBridge(Node):
    def __init__(self, **kwargs):
        super().__init__("unity_yolo_detection_bridge", **kwargs)
        input_topic = self.declare_parameter("input_topic", "/yolo/detections").value
        output_topic = self.declare_parameter("output_topic", "/unity/yolo_detections").value
        self._publisher = self.create_publisher(Detection2DArray, output_topic, 10)
        self.create_subscription(String, input_topic, self._on_message, 10)

    def _on_message(self, message):
        try:
            payload = json.loads(message.data)
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warning("BRIDGE_INVALID_JSON: 페이로드를 건너뜁니다.")
            return
        header = payload.get("header", {})
        stamp = header.get("stamp", {})
        array = Detection2DArray()
        array.header.frame_id = header.get("frame_id", "")
        array.header.stamp.sec = int(stamp.get("sec", 0))
        array.header.stamp.nanosec = int(stamp.get("nanosec", 0))
        for entry in payload.get("detections", []):
            box = entry.get("bbox_xyxy", {})
            try:
                x_min, y_min, x_max, y_max = (
                    float(box["x_min"]),
                    float(box["y_min"]),
                    float(box["x_max"]),
                    float(box["y_max"]),
                )
            except (KeyError, TypeError, ValueError):
                continue
            detection = Detection2D(header=array.header, id="")
            detection.bbox.center.position.x = (x_min + x_max) / 2.0
            detection.bbox.center.position.y = (y_min + y_max) / 2.0
            detection.bbox.size_x = max(0.0, x_max - x_min)
            detection.bbox.size_y = max(0.0, y_max - y_min)
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = str(entry.get("class_name", entry.get("class_id", "")))
            result.hypothesis.score = float(entry.get("confidence", 0.0))
            detection.results = [result]
            array.detections.append(detection)
        self._publisher.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloDetectionBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
