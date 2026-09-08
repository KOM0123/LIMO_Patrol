"""Adapt vendor status to receipt-time snapshots; never command motion."""

import math
import time

from limo_msgs.msg import LimoStatus
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from unity_interfaces.msg import LimoStatusSnapshot

from unity_utils.limo_status_model import LimoStatusModel

IMPLEMENTATION_STATUS = 'implemented_mock_tested'


class LimoStatusAdapter(Node):
    """Publish fresh/stale status on receipt and on a steady-clock timer."""

    def __init__(self, **kwargs):
        super().__init__('unity_limo_status_adapter', **kwargs)
        try:
            self._configure()
        except Exception:
            self.destroy_node()
            raise

    def _configure(self):
        descriptor = ParameterDescriptor(
            read_only=True,
            description='Startup-only development value; tune on real LIMO.',
        )
        timeout = self.declare_parameter(
            'stale_timeout_sec', 1.5, descriptor).value
        rate = self.declare_parameter(
            'publish_rate_hz', 10.0, descriptor).value
        self._model = LimoStatusModel(timeout)
        if (isinstance(rate, bool) or not isinstance(rate, (int, float))
                or not math.isfinite(rate) or not 0 < rate <= 1000):
            raise ValueError('publish_rate_hz must be finite and in (0, 1000]')
        self._last_stale = None
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher = self.create_publisher(
            LimoStatusSnapshot, '/unity/limo_status', qos)
        self._subscription = self.create_subscription(
            LimoStatus, '/limo_status', self._on_status, qos)
        # Continue reporting timeout even if simulated ROS time stops.
        self._timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(
            1.0 / rate, self._publish_snapshot, clock=self._timer_clock)
        self._publish_snapshot()

    def _on_status(self, message):
        received_ros_ns = self.get_clock().now().nanoseconds
        received_steady_ns = time.monotonic_ns()
        self._model.receive(message, received_ros_ns, received_steady_ns)
        self._publish_snapshot()

    def _publish_snapshot(self):
        snapshot = self._model.snapshot(
            self.get_clock().now().nanoseconds, time.monotonic_ns())
        self._publisher.publish(snapshot)
        if snapshot.stale != self._last_stale:
            if snapshot.stale:
                self.get_logger().warning(
                    'LIMO status unavailable, expired or clock invalid; '
                    'this adapter does not issue stop commands.')
            else:
                self.get_logger().info(
                    'LIMO status received; freshness is not motion approval.')
            self._last_stale = snapshot.stale


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LimoStatusAdapter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
