"""Test fail-closed startup readiness independently of ROS and hardware."""

import pytest

from unity_utils.startup_core import StartupReadinessModel


def model():
    """Return a two-component test model."""
    return StartupReadinessModel(('base', 'camera'), 1.0)


def test_initial_state_is_not_ready_with_per_component_reason():
    """No default value may authorize departure."""
    results = model().evaluate(0)
    assert not any(item.ready for item in results)
    assert [item.reason_code for item in results] == [
        'NOT_OBSERVED', 'NOT_OBSERVED']


def test_all_checks_must_be_fresh_and_ready():
    """One failed component keeps the whole system unavailable."""
    state = model()
    state.observe('base', ready=True, reason_code='OK', message='', now_ns=0)
    state.observe('camera', ready=False, reason_code='FAULT', message='',
                  now_ns=0)
    assert not state.ready(0)
    state.observe('camera', ready=True, reason_code='OK', message='', now_ns=1)
    assert state.ready(1)


def test_timeout_boundary_fails_closed_and_new_sample_recovers():
    """A sample expires at the exact timeout boundary."""
    state = model()
    for name in state.components:
        state.observe(
            name, ready=True, reason_code='OK', message='', now_ns=0)
    assert state.ready(999_999_999)
    assert not state.ready(1_000_000_000)
    assert all(item.reason_code == 'STALE'
               for item in state.evaluate(1_000_000_000))
    for name in state.components:
        state.observe(name, ready=True, reason_code='OK', message='',
                      now_ns=1_000_000_001)
    assert state.ready(1_000_000_001)


def test_clock_rollback_clears_all_observations():
    """A corrected clock cannot revive previous readiness."""
    state = model()
    for name in state.components:
        state.observe(
            name, ready=True, reason_code='OK', message='', now_ns=10)
    assert state.ready(10)
    assert not state.ready(9)
    assert all(item.reason_code == 'NOT_OBSERVED'
               for item in state.evaluate(9))


def test_old_constituent_receipt_does_not_rewind_evaluation_clock():
    """A composite check keeps its oldest input receipt time."""
    state = model()
    state.observe('base', ready=True, reason_code='OK', message='', now_ns=10)
    state.observe('camera', ready=True, reason_code='OK', message='',
                  now_ns=11, observed_ns=5)
    results = {item.component: item for item in state.evaluate(11)}
    assert results['base'].ready
    assert results['camera'].observed_ns == 5


@pytest.mark.parametrize('components,timeout', [
    ((), 1), (('base', 'base'), 1), (('',), 1), (('base',), 0),
    (('base',), float('nan')), (('base',), True),
])
def test_invalid_configuration_is_rejected(components, timeout):
    """Ambiguous component sets and unusable timeouts are rejected."""
    with pytest.raises(ValueError):
        StartupReadinessModel(components, timeout)
