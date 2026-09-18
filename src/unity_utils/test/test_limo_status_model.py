from copy import deepcopy

from builtin_interfaces.msg import Time
from limo_msgs.msg import LimoStatus
import pytest
from rclpy.serialization import deserialize_message, serialize_message

from unity_utils.limo_status_model import LimoStatusModel, NANOSECONDS


NS = NANOSECONDS


def sample():
    raw = LimoStatus(
        vehicle_state=1,
        control_mode=1,
        battery_voltage=11.8,
        error_code=0,
        motion_mode=0,
    )
    raw.header.frame_id = "base_link"
    raw.header.stamp = Time(sec=1, nanosec=700)
    return raw


@pytest.mark.parametrize(
    "timeout",
    [
        0,
        -1,
        float("nan"),
        float("inf"),
        -float("inf"),
        True,
        "1.5",
        None,
        1e-12,
        2**31,
    ],
)
def test_reject_invalid_timeout(timeout):
    with pytest.raises(ValueError):
        LimoStatusModel(timeout)


def test_no_sample_is_stale_even_at_ros_epoch_zero():
    snapshot = LimoStatusModel(1.5).snapshot(0, 0)
    assert not snapshot.has_received
    assert snapshot.stale
    assert not snapshot.source_stamp_valid
    assert snapshot.age.sec == snapshot.age.nanosec == 0


def test_receipt_stamp_replaces_neither_original_data_nor_original_stamp():
    raw = sample()
    model = LimoStatusModel(1.5)
    model.receive(raw, 100 * NS + 123, 20 * NS)
    snapshot = model.snapshot(100 * NS + 456, 20 * NS + 333)
    assert snapshot.raw == raw
    assert snapshot.received_at == Time(sec=100, nanosec=123)
    assert snapshot.stamp == Time(sec=100, nanosec=456)
    assert snapshot.age.sec == 0
    assert snapshot.age.nanosec == 333
    assert snapshot.has_received
    assert not snapshot.stale
    assert not snapshot.source_stamp_valid
    assert snapshot.raw.header.stamp != snapshot.received_at
    assert deserialize_message(serialize_message(snapshot), type(snapshot)) == snapshot


@pytest.mark.parametrize(
    "age_ns,stale",
    [
        (0, False),
        (1_499_999_999, False),
        (1_500_000_000, True),
        (2 * NS, True),
    ],
)
def test_timeout_boundary(age_ns, stale):
    model = LimoStatusModel(1.5)
    model.receive(sample(), 100 * NS, 10 * NS)
    result = model.snapshot(100 * NS + age_ns, 10 * NS + age_ns)
    assert result.stale is stale
    assert result.age.sec * NS + result.age.nanosec == age_ns


def test_stopped_ros_clock_cannot_hide_missing_samples():
    model = LimoStatusModel(1.5)
    model.receive(sample(), 100 * NS, 10 * NS)
    result = model.snapshot(100 * NS, 12 * NS)
    assert result.stale
    assert result.age.sec == result.age.nanosec == 0


@pytest.mark.parametrize(
    "ros_now,steady_now",
    [
        (99 * NS, 10 * NS),
        (100 * NS, 9 * NS),
    ],
)
def test_clock_rewind_invalidates_until_next_receipt(ros_now, steady_now):
    model = LimoStatusModel(1.5)
    raw = sample()
    model.receive(raw, 100 * NS, 10 * NS)
    rewound = model.snapshot(ros_now, steady_now)
    assert rewound.stale
    assert rewound.age.sec >= 0
    assert model.snapshot(100 * NS, 10 * NS).stale
    model.receive(raw, 101 * NS, 11 * NS)
    assert not model.snapshot(101 * NS, 11 * NS).stale


def test_rewind_after_evaluation_even_if_later_than_receipt_is_stale():
    model = LimoStatusModel(1.5)
    model.receive(sample(), 100 * NS, 10 * NS)
    assert not model.snapshot(101 * NS, 11 * NS).stale
    assert model.snapshot(100 * NS + 500, 11 * NS).stale


def test_forward_jump_and_later_correction_do_not_revive_old_sample():
    model = LimoStatusModel(1.5)
    model.receive(sample(), 100 * NS, 10 * NS)
    assert model.snapshot(200 * NS, 10 * NS).stale
    assert model.snapshot(100 * NS, 10 * NS).stale


def test_reception_at_zero_is_distinguishable_from_no_sample():
    model = LimoStatusModel(1.5)
    model.receive(sample(), 0, 0)
    snapshot = model.snapshot(0, 0)
    assert snapshot.has_received and not snapshot.stale


def test_next_receipt_updates_all_fields_and_clears_only_freshness():
    model = LimoStatusModel(1.5)
    model.receive(sample(), 100 * NS, 10 * NS)
    assert model.snapshot(102 * NS, 12 * NS).stale
    fault = sample()
    fault.error_code = 65535
    fault.motion_mode = 2
    fault.battery_voltage = 9.1
    model.receive(fault, 103 * NS, 13 * NS)
    snapshot = model.snapshot(103 * NS, 13 * NS)
    assert not snapshot.stale

    assert snapshot.raw.error_code == 65535
    assert snapshot.raw.motion_mode == 2
    assert snapshot.raw.battery_voltage == 9.1


def test_snapshots_and_input_are_independent_copies():
    model = LimoStatusModel(1.5)
    raw = sample()
    original = deepcopy(raw)
    model.receive(raw, 100 * NS, 10 * NS)
    raw.error_code = 1
    first = model.snapshot(100 * NS, 10 * NS)
    first.raw.error_code = 2
    first.received_at.sec = 0
    second = model.snapshot(100 * NS, 10 * NS)
    assert second.raw == original
    assert second.received_at.sec == 100


@pytest.mark.parametrize(
    "stamp",
    [
        Time(),
        Time(sec=100),
        Time(sec=2_000_000_000),
        Time(sec=1, nanosec=4_000_000_000),
    ],
)
def test_vendor_stamp_never_determines_freshness(stamp):
    raw = sample()
    raw.header.stamp = stamp
    model = LimoStatusModel(1.5)
    model.receive(raw, 100 * NS, 10 * NS)
    snapshot = model.snapshot(100 * NS, 10 * NS)
    assert snapshot.raw.header.stamp == stamp
    assert not snapshot.source_stamp_valid
    assert not snapshot.stale


def test_large_age_is_wire_representable_and_stale():
    model = LimoStatusModel(1.5)
    model.receive(sample(), -(2**31) * NS, 0)
    snapshot = model.snapshot((2**31 - 1) * NS, 2**33 * NS)
    assert snapshot.stale
    assert snapshot.age.sec == 2**31 - 1
    assert snapshot.age.nanosec == NS - 1


def test_wrong_sample_type_does_not_replace_last_sample():
    model = LimoStatusModel(1.5)
    model.receive(sample(), 100 * NS, 10 * NS)
    with pytest.raises(TypeError):
        model.receive(None, 101 * NS, 11 * NS)
    assert model.snapshot(100 * NS, 10 * NS).raw == sample()
