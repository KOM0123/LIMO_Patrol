"""Test node wiring using fake ROS boundaries, without DDS or live robots."""

from types import SimpleNamespace
from unittest.mock import Mock

from limo_msgs.msg import LimoStatus
import pytest
from rclpy.clock import ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from unity_interfaces.msg import LimoStatusSnapshot

from unity_utils import limo_status_adapter as adapter


@pytest.fixture
def boundary(monkeypatch):
    state = SimpleNamespace(
        ros_ns=100_000_000_000, steady_ns=10_000_000_000,
        parameters={}, declarations={}, publisher=Mock(), logger=Mock(),
        destroy=Mock(), publishers=[], subscriptions=[], timers=[],
    )
    monkeypatch.setattr(Node, '__init__', lambda self, *a, **kw: None)
    monkeypatch.setattr(Node, 'destroy_node', state.destroy)
    monkeypatch.setattr(Node, 'get_logger', lambda self: state.logger)
    clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=state.ros_ns))
    monkeypatch.setattr(Node, 'get_clock', lambda self: clock)
    monkeypatch.setattr(adapter.time, 'monotonic_ns', lambda: state.steady_ns)

    def declare(self, name, default, descriptor):
        state.declarations[name] = (default, descriptor)
        return SimpleNamespace(value=state.parameters.get(name, default))

    def publisher(self, message_type, topic, qos):
        state.publishers.append((message_type, topic, qos))
        return state.publisher

    def subscription(self, message_type, topic, callback, qos):
        state.subscriptions.append((message_type, topic, callback, qos))
        return Mock()

    def timer(self, period, callback, *, clock):
        state.timers.append((period, callback, clock))
        return Mock()

    monkeypatch.setattr(Node, 'declare_parameter', declare)
    monkeypatch.setattr(Node, 'create_publisher', publisher)
    monkeypatch.setattr(Node, 'create_subscription', subscription)
    monkeypatch.setattr(Node, 'create_timer', timer)
    return state


def test_only_status_topics_and_steady_timer_are_created(boundary):
    adapter.LimoStatusAdapter()
    assert len(boundary.publishers) == len(boundary.subscriptions) == 1
    msg_type, topic, qos = boundary.publishers[0]
    assert msg_type is LimoStatusSnapshot
    assert topic == '/unity/limo_status'
    assert qos.depth == 1
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.VOLATILE
    assert boundary.subscriptions[0][:2] == (LimoStatus, '/limo_status')
    period, _, clock = boundary.timers[0]
    assert period == pytest.approx(0.1)
    assert clock.clock_type == ClockType.STEADY_TIME
    assert all(item[1].read_only
               for item in boundary.declarations.values())
    initial = boundary.publisher.publish.call_args.args[0]
    assert initial.stale and not initial.has_received


def test_callbacks_cover_receipt_timeout_and_recovery(boundary):
    adapter.LimoStatusAdapter()
    receive = boundary.subscriptions[0][2]
    tick = boundary.timers[0][1]
    raw = LimoStatus(battery_voltage=11.8, motion_mode=0, error_code=0)
    receive(raw)
    fresh = boundary.publisher.publish.call_args.args[0]
    assert fresh.raw == raw
    assert fresh.received_at.sec == 100
    assert fresh.has_received and not fresh.stale
    boundary.steady_ns += 2_000_000_000
    tick()
    assert boundary.publisher.publish.call_args.args[0].stale
    # Recovery only changes data freshness, never publishes motion.
    raw.error_code = 12
    receive(raw)
    recovered = boundary.publisher.publish.call_args.args[0]
    assert not recovered.stale
    assert recovered.raw.error_code == 12
    tick()
    assert boundary.logger.info.call_count == 2
    assert boundary.logger.warning.call_count == 2


def test_parameter_overrides_are_applied(boundary):
    boundary.parameters.update(stale_timeout_sec=0.5, publish_rate_hz=20.0)
    node = adapter.LimoStatusAdapter()
    assert node._model.timeout_ns == 500_000_000
    assert boundary.timers[0][0] == pytest.approx(0.05)


@pytest.mark.parametrize('name,value', [
    ('stale_timeout_sec', 0.0), ('stale_timeout_sec', float('nan')),
    ('publish_rate_hz', 0.0), ('publish_rate_hz', -1.0),
    ('publish_rate_hz', float('inf')), ('publish_rate_hz', float('nan')),
    ('publish_rate_hz', 1001.0), ('publish_rate_hz', True),
])
def test_invalid_parameters_fail_before_topics_are_created(
        boundary, name, value):
    boundary.parameters[name] = value
    with pytest.raises(ValueError):
        adapter.LimoStatusAdapter()
    boundary.destroy.assert_called_once()
    assert not boundary.publishers
    assert not boundary.subscriptions


@pytest.mark.parametrize('spin_error', [
    KeyboardInterrupt(), adapter.ExternalShutdownException(),
])
def test_main_shutdown_cleanup(monkeypatch, spin_error):
    init, shutdown = Mock(), Mock()
    node = Mock()
    monkeypatch.setattr(adapter.rclpy, 'init', init)
    monkeypatch.setattr(adapter.rclpy, 'shutdown', shutdown)
    monkeypatch.setattr(adapter.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(adapter.rclpy, 'spin', Mock(side_effect=spin_error))
    monkeypatch.setattr(adapter, 'LimoStatusAdapter', Mock(return_value=node))
    adapter.main(args=[])
    init.assert_called_once_with(args=[])
    node.destroy_node.assert_called_once()
    shutdown.assert_called_once()
