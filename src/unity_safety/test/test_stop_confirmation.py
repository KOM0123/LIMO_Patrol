"""STOP evidence tests use synthetic clocks and measurements only."""

import pytest

from unity_safety.stop_confirmation import StopConfirmation


def tracker():
    value = StopConfirmation(linear_tolerance=.01, angular_tolerance=.02,
                             dwell_sec=.5, sample_timeout_sec=.3,
                             response_timeout_sec=2.)
    value.gate_applied(0., 1000000000)
    return value


def observe(value, t, **changes):
    args = dict(now=t, ros_ns=int((1 + t) * 1e9),
                stamp_ns=int((1 + t) * 1e9), linear=0., angular=0.)
    args.update(changes)
    value.observe(**args)


def test_continuous_new_stationary_samples_complete():
    value = tracker()
    for t in (.1, .3, .5):
        observe(value, t)
        assert value.state == 'RUNNING'
    observe(value, .7)
    assert value.state == 'SUCCEEDED'
    assert value.reason == 'ODOMETRY_STOP_CONFIRMED'


def test_wall_clock_wait_alone_does_not_prove_stop():
    value = tracker()
    observe(value, .1)
    value.tick(.8, 1800000000)
    assert value.state == 'RUNNING' and value.reason == 'ODOMETRY_STALE'
    value.tick(2., 3000000000)
    assert value.state == 'BLOCKED'


@pytest.mark.parametrize('bad', [
    {'linear': .1}, {'angular': .1}, {'linear': float('nan')},
    {'valid': False}, {'stamp_ns': 1000000000},
    {'stamp_ns': 2000000000}, {'stamp_ns': 1100000000},
])
def test_invalid_or_moving_sample_breaks_dwell(bad):
    value = tracker()
    observe(value, .1)
    observe(value, .3, **bad)
    observe(value, .5)
    observe(value, .7)
    assert value.state == 'RUNNING'


def test_long_gap_resets_dwell_even_with_new_sample():
    value = tracker()
    observe(value, .1)
    observe(value, .8)
    assert value.state == 'RUNNING'


@pytest.mark.parametrize('now,ros_ns', [(.05, 1300000000), (.2, 1050000000)])
def test_clock_rollback_blocks(now, ros_ns):
    value = tracker()
    observe(value, .1)
    value.tick(now, ros_ns)
    assert value.state == 'BLOCKED' and value.reason == 'CLOCK_ROLLBACK'


def test_timeout_cannot_be_reversed_by_late_zero_velocity():
    value = tracker()
    observe(value, 2.1)
    observe(value, 2.3)
    assert value.state == 'BLOCKED'


def test_samples_before_gate_cannot_complete():
    value = StopConfirmation(linear_tolerance=0., angular_tolerance=0.,
                             dwell_sec=.5, sample_timeout_sec=.3,
                             response_timeout_sec=2.)
    for t in (.1, .3, .5, .7):
        observe(value, t)
    assert value.state == 'RUNNING'
    assert value.applied is None
