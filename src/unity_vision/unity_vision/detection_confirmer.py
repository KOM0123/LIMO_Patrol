"""ROS 2 adapter that confirms raw localized detections before
unity_event_manager will treat anything as a real event.

See detection_confirmer_core.py's module docstring for why a raw single
detection is not enough. This node subscribes to the raw
/unity/localized_detections stream and republishes only the detections
whose spatial cluster has been confirmed, on /unity/confirmed_detections -
the topic unity_event_manager's confirmed_input_topic parameter should
point at (it explicitly refuses to be pointed at the raw topic).
"""

import time

import rclpy
from rclpy.node import Node
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import LocalizedDetectionArray

from unity_vision.detection_confirmer_core import DetectionConfirmer

IMPLEMENTATION_STATUS = 'implemented_build_verified'


def _required(node, name, parameter_type):
    node.declare_parameter(name, parameter_type)
    value = node.get_parameter(name).value
    if value is None:
        raise ValueError(f'{node.get_name()}: required parameter "{name}" was '
                         'not set; this threshold has no code default (TBD-TEST).')
    return value


class DetectionConfirmerAdapter(Node):
    """Forwards only detections whose spatial cluster has been confirmed."""

    def __init__(self):
        super().__init__('unity_detection_confirmer')
        confirm_count = _required(
            self, 'confirm_count', rclpy.Parameter.Type.INTEGER)
        window_sec = _required(
            self, 'confirm_window_sec', rclpy.Parameter.Type.DOUBLE)
        radius_m = _required(
            self, 'confirm_radius_m', rclpy.Parameter.Type.DOUBLE)
        try:
            self._confirmer = DetectionConfirmer(
                confirm_count=confirm_count, window_sec=window_sec,
                radius_m=radius_m)
        except ValueError as exc:
            raise ValueError(f'invalid confirmation parameters: {exc}') from exc
        self._pub = self.create_publisher(
            LocalizedDetectionArray, '/unity/confirmed_detections', 10)
        self.create_subscription(
            LocalizedDetectionArray, '/unity/localized_detections',
            self.on_detections, 10)

    def on_detections(self, message):
        now = time.monotonic()
        confirmed = []
        for detection in message.detections:
            value = message_to_ordereddict(detection)
            if self._confirmer.observe(value, now) is not None:
                confirmed.append(detection)
        if not confirmed:
            return
        batch = LocalizedDetectionArray()
        batch.header = message.header
        batch.detections = confirmed
        self._pub.publish(batch)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DetectionConfirmerAdapter()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
