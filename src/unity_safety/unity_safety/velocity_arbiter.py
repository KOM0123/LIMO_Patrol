"""unity_velocity_arbiter: ROS 2 node wrapping safety_core.VelocityModel.

Owns the ONLY /cmd_vel publisher (07_IS.md section 1: the final base
command publisher). Nav2 serves both ordinary patrol goals and the
return-to-home goal through the same /cmd_vel_nav output; this node
classifies each sample as RETURN or NAV2 priority using
/unity/mission/state.state (2026-09-04 C-01 decision, docs/05_DS.md
section 8). No separate return-velocity topic exists.

All timeouts/accelerations are required launch parameters with no code
default (TBD-TEST, see docs/16_INTEGRATION_AUDIT.md section 5).

NOT VERIFIED: this file has not been colcon-built, sourced or run against a
real or simulated ROS graph in this session (by user request). Only
classify_nav_source() has automated test coverage; see
test/test_velocity_arbiter_helpers.py.
"""

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TwistStamped
from unity_interfaces.msg import MissionState, SafetyState, VelocitySource

from unity_safety.safety_core import SafetyDecision, VelocityModel

IMPLEMENTATION_STATUS = 'implemented_build_verified'


def classify_nav_source(mission_state, *, now, mission_state_timeout_sec):
    """RETURN or NAV2 for a /cmd_vel_nav sample, or None if unusable.

    `mission_state` needs `.stamp.sec`, `.stamp.nanosec` and `.state`
    (a unity_interfaces/msg/MissionState), or None if never received.
    A missing or stale mission state must not be guessed as NAV2.
    """
    if mission_state is None:
        return None
    stamp_sec = mission_state.stamp.sec + mission_state.stamp.nanosec / 1e9
    age = now - stamp_sec
    if age < 0 or age > mission_state_timeout_sec:
        return None
    return 'RETURN' if mission_state.state == 'RETURNING' else 'NAV2'


def _required_double(node, name):
    node.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(
            f'{node.get_name()}: required parameter "{name}" was not set; '
            'this threshold has no code default (TBD-TEST).')
    return value


class VelocityArbiter(Node):
    """See module docstring; not build-verified in this session."""

    def __init__(self):
        super().__init__('unity_velocity_arbiter')
        self._model = VelocityModel(
            source_timeouts={
                'RETURN': _required_double(self, 'return_timeout_sec'),
                'MANUAL': _required_double(self, 'manual_timeout_sec'),
                'NAV2': _required_double(self, 'nav2_timeout_sec'),
            },
            safety_timeout=_required_double(self, 'safety_timeout_sec'),
            linear_acceleration=_required_double(
                self, 'linear_acceleration_mps2'),
            angular_acceleration=_required_double(
                self, 'angular_acceleration_radps2'),
            max_ramp_seconds=_required_double(self, 'max_ramp_seconds'),
        )
        self._mission_state_timeout = _required_double(
            self, 'mission_state_timeout_sec')
        output_rate_hz = _required_double(self, 'output_rate_hz')
        self._latest_mission_state = None
        self._last_received = {}
        self._latest_safety_limits = (0.0, 0.0)

        self.create_subscription(
            Twist, '/cmd_vel_nav', self._on_nav_cmd, 10)
        self.create_subscription(
            TwistStamped, '/unity/cmd_vel_manual', self._on_manual_cmd, 10)
        self.create_subscription(
            MissionState, '/unity/mission/state', self._on_mission_state, 10)
        self.create_subscription(
            SafetyState, '/unity/safety/state', self._on_safety_state, 10)

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._final_pub = self.create_publisher(
            TwistStamped, '/unity/cmd_vel_final', 10)
        self._source_pub = self.create_publisher(
            VelocitySource, '/unity/velocity/source', 10)

        self.create_timer(1.0 / output_rate_hz, self._publish_selection)

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_nav_cmd(self, msg):
        now = self._now()
        source = classify_nav_source(
            self._latest_mission_state, now=now,
            mission_state_timeout_sec=self._mission_state_timeout)
        if source is None:
            # Cannot tell RETURN from NAV2 right now; withhold both rather
            # than guessing.
            self._model.invalidate('NAV2', now=now)
            self._model.invalidate('RETURN', now=now)
            return
        # Only one of RETURN/NAV2 is active at a time; drop the other so a
        # stale command doesn't linger under the wrong priority label.
        other = 'NAV2' if source == 'RETURN' else 'RETURN'
        self._model.invalidate(other, now=now)
        self._model.receive_command(
            source, now=now, linear_x=msg.linear.x, angular_z=msg.angular.z)
        self._last_received[source] = now

    def _on_manual_cmd(self, msg):
        now = self._now()
        self._model.receive_command(
            'MANUAL', now=now, linear_x=msg.twist.linear.x,
            angular_z=msg.twist.angular.z)
        self._last_received['MANUAL'] = now

    def _on_mission_state(self, msg):
        self._latest_mission_state = msg

    def _on_safety_state(self, msg):
        self._model.receive_safety(SafetyDecision(
            state=msg.state, linear_limit=msg.linear_speed_limit,
            angular_limit=msg.angular_speed_limit, reason=msg.reason_code,
            latched=msg.latched), now=self._now())
        self._latest_safety_limits = (
            msg.linear_speed_limit, msg.angular_speed_limit)

    def _publish_selection(self):
        now = self._now()
        result = self._model.select(now=now)
        stamp = self.get_clock().now().to_msg()

        cmd = Twist()
        cmd.linear.x = result.linear_x
        cmd.angular.z = result.angular_z
        self._cmd_pub.publish(cmd)

        final = TwistStamped()
        final.header.stamp = stamp
        final.header.frame_id = 'base_link'
        final.twist.linear.x = result.linear_x
        final.twist.angular.z = result.angular_z
        self._final_pub.publish(final)

        source_msg = VelocitySource()
        source_msg.stamp = stamp
        source_msg.source = result.source
        received_at = self._last_received.get(result.source)
        source_msg.age_sec = (float(now - received_at)
                              if received_at is not None else 0.0)
        source_msg.linear_limit, source_msg.angular_limit = (
            self._latest_safety_limits)
        source_msg.reason = result.reason
        self._source_pub.publish(source_msg)


def main(args=None):
    rclpy.init(args=args)
    node = VelocityArbiter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
