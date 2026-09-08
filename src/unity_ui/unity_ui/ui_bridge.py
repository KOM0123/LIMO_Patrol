"""Monitoring-only heartbeat and local file history transport."""

import math
from pathlib import Path
from threading import Thread
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from unity_interfaces.msg import Heartbeat, NetworkState
from unity_ui.history_api import make_server

IMPLEMENTATION_STATUS = 'implemented_build_verified'


def connection_state(age, degraded_sec, disconnected_sec):
    if (not all(math.isfinite(v) for v in (degraded_sec, disconnected_sec))
            or not 0 < degraded_sec < disconnected_sec):
        raise ValueError('ordered finite heartbeat thresholds required')
    if age is None or not math.isfinite(age) or age < 0 or age >= disconnected_sec:
        return 'DISCONNECTED'
    return 'DEGRADED' if age >= degraded_sec else 'CONNECTED'


class UiBridge(Node):
    """Heartbeat freshness is not authorization or a robot readiness input."""

    def __init__(self):
        super().__init__('unity_ui_bridge')
        self.declare_parameter('runtime_root', rclpy.Parameter.Type.STRING)
        root = self.get_parameter('runtime_root').value
        if not root or not Path(root).is_absolute() or not Path(root).is_dir():
            raise ValueError('existing absolute runtime_root required')
        self.declare_parameter('history_port', 8081)
        self.declare_parameter('degraded_sec', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('disconnected_sec', rclpy.Parameter.Type.DOUBLE)
        self.degraded = self.get_parameter('degraded_sec').value
        self.disconnected = self.get_parameter('disconnected_sec').value
        if self.degraded is None or self.disconnected is None:
            raise ValueError('explicit heartbeat thresholds required')
        connection_state(None, self.degraded, self.disconnected)
        self.received = None
        self.last_stamp = None
        self.pub = self.create_publisher(NetworkState, '/unity/network/state', 1)
        self.create_subscription(Heartbeat, '/unity/admin/heartbeat', self.heartbeat, 10)
        self.create_timer(.5, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.server = make_server(root, self.get_parameter('history_port').value)
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def heartbeat(self, message):
        if message.source != 'unity_admin_ui':
            return
        stamp = message.stamp.sec * 1000000000 + message.stamp.nanosec
        if stamp <= 0 or (self.last_stamp is not None and stamp <= self.last_stamp):
            return
        self.last_stamp = stamp
        self.received = time.monotonic()

    def tick(self):
        now = time.monotonic()
        age = None if self.received is None else now - self.received
        state = NetworkState()
        state.stamp = self.get_clock().now().to_msg()
        state.state = connection_state(age, self.degraded, self.disconnected)
        state.heartbeat_age_sec = -1.0 if age is None else float(age)
        if self.last_stamp is not None:
            state.last_admin_heartbeat.sec = self.last_stamp // 1000000000
            state.last_admin_heartbeat.nanosec = self.last_stamp % 1000000000
        # No receipt/ack sync protocol exists yet; do not claim successful sync.
        self.pub.publish(state)

    def destroy_node(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = UiBridge()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
