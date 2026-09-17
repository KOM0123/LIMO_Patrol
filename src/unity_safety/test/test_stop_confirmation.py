import pytest

from unity_safety.stop_confirmation import StopConfirmation


def tracker():
    value = StopConfirmation(
        linear_tolerance=0.01,
        angular_tolerance=0.02,
        dwell_sec=0.5,
        sample_timeout_sec=0.3,
        response_timeout_sec=2.0,
    )
    value.gate_applied(0.0, 1000000000)
    return value


def observe(value, t, **changes):
    args = dict(
        now=t, ros_ns=int((1 + t) * 1e9), stamp_ns=int((1 + t) * 1e9), linear=0.0, angular=0.0
    )
    args.update(changes)
    value.observe(**args)


def test_continuous_new_stationary_samples_complete():
    value = tracker()
    for t in (0.1, 0.3, 0.5):
        observe(value, t)
        assert value.state == "RUNNING"
    observe(value, 0.7)
    assert value.state == "SUCCEEDED"
    assert value.reason == "ODOMETRY_STOP_CONFIRMED"


def test_wall_clock_wait_alone_does_not_prove_stop():
    value = tracker()
    observe(value, 0.1)
    value.tick(0.8, 1800000000)
    assert value.state == "RUNNING" and value.reason == "ODOMETRY_STALE"
    value.tick(2.0, 3000000000)
    assert value.state == "BLOCKED"


@pytest.mark.parametrize(
    "bad",
    [
        {"linear": 0.1},
        {"angular": 0.1},
        {"linear": float("nan")},
        {"valid": False},
        {"stamp_ns": 1000000000},
        {"stamp_ns": 2000000000},
        {"stamp_ns": 1100000000},
    ],
)
def test_invalid_or_moving_sample_breaks_dwell(bad):
    value = tracker()
    observe(value, 0.1)
    observe(value, 0.3, **bad)
    observe(value, 0.5)
    observe(value, 0.7)
    assert value.state == "RUNNING"


def test_long_gap_resets_dwell_even_with_new_sample():
    value = tracker()
    observe(value, 0.1)
    observe(value, 0.8)
    assert value.state == "RUNNING"


@pytest.mark.parametrize("now,ros_ns", [(0.05, 1300000000), (0.2, 1050000000)])
def test_clock_rollback_blocks(now, ros_ns):
    value = tracker()
    observe(value, 0.1)
    value.tick(now, ros_ns)
    assert value.state == "BLOCKED" and value.reason == "CLOCK_ROLLBACK"


def test_timeout_cannot_be_reversed_by_late_zero_velocity():
    value = tracker()
    observe(value, 2.1)
    observe(value, 2.3)
    assert value.state == "BLOCKED"


def test_samples_before_gate_cannot_complete():
    value = StopConfirmation(
        linear_tolerance=0.0,
        angular_tolerance=0.0,
        dwell_sec=0.5,
        sample_timeout_sec=0.3,
        response_timeout_sec=2.0,
    )
    for t in (0.1, 0.3, 0.5, 0.7):
        observe(value, t)
    assert value.state == "RUNNING"
    assert value.applied is None
