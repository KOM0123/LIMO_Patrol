"""Unit tests for the ROS-free unity_safety.safety_core module.

2026-09-04: safety_core.py existed with no test coverage anywhere in the
repository; this closes that gap so it can be registered as a support
library in system_skeleton.yaml alongside event_core/file_log/history_loader.
"""

import pytest

from unity_safety.safety_core import SafetyDecision, SafetyModel, \
    VelocityDecision, VelocityModel


def _safety_model(**overrides):
    kwargs = dict(
        stop_distance=0.3, slow_distance=1.0, clear_distance=0.5,
        clear_seconds=3.0, observation_timeout=100.0, replan_timeout=5.0,
        linear_limit=0.3, angular_limit=0.5, slow_linear=0.1,
        slow_angular=0.2,
    )
    kwargs.update(overrides)
    return SafetyModel(**kwargs)


# -- SafetyModel construction --------------------------------------------

def test_rejects_non_positive_thresholds():
    with pytest.raises(ValueError):
        _safety_model(stop_distance=0.0)


def test_rejects_distance_ordering_violation():
    with pytest.raises(ValueError):
        _safety_model(stop_distance=0.6, clear_distance=0.5, slow_distance=1.0)


def test_rejects_slow_limits_exceeding_normal_limits():
    with pytest.raises(ValueError):
        _safety_model(slow_linear=0.5, linear_limit=0.3)


# -- baseline observation states -----------------------------------------

def test_no_observation_is_unknown():
    model = _safety_model()
    decision = model.decision(now=0.0)
    assert decision == SafetyDecision()


def test_far_clear_reading_is_normal():
    model = _safety_model()
    decision = model.observe(now=0.0, healthy=True, distance=2.0,
                             motion_mode=0, self_check=True)
    assert decision == SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL')


def test_mid_range_reading_is_slow():
    model = _safety_model()
    decision = model.observe(now=0.0, healthy=True, distance=0.8,
                             motion_mode=0, self_check=True)
    assert decision == SafetyDecision('SLOW', 0.1, 0.2, 'SLOW')


def test_return_required_overrides_state_label():
    model = _safety_model()
    decision = model.observe(now=0.0, healthy=True, distance=2.0,
                             motion_mode=0, self_check=True,
                             return_required=True)
    assert decision.state == 'RETURN_REQUIRED'
    assert decision.reason == 'RETURN_REQUIRED'
    assert (decision.linear_limit, decision.angular_limit) == (0.3, 0.5)


def test_hazard_stop_is_not_latched():
    model = _safety_model()
    decision = model.observe(now=0.0, healthy=True, distance=2.0,
                             motion_mode=0, self_check=True,
                             hazard_stop=True)
    assert decision == SafetyDecision('STOPPED', reason='HAZARD_STOP')
    assert decision.latched is False


def test_wrong_motion_mode_is_unhealthy_and_latches_fault():
    model = _safety_model()
    decision = model.observe(now=0.0, healthy=True, distance=2.0,
                             motion_mode=1, self_check=True)
    assert decision == SafetyDecision('FAULT_LATCHED', reason='HEALTH_OR_CLOCK',
                                      latched=True)


def test_unhealthy_observation_latches_fault():
    model = _safety_model()
    decision = model.observe(now=0.0, healthy=False, distance=2.0,
                             motion_mode=0, self_check=True)
    assert decision.state == 'FAULT_LATCHED' and decision.latched is True


# -- obstacle stop / auto-clear -------------------------------------------

def test_near_obstacle_stops_and_counts_episode():
    model = _safety_model()
    model.observe(now=0.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    decision = model.observe(now=1.0, healthy=True, distance=0.2,
                             motion_mode=0, self_check=True)
    assert decision == SafetyDecision('STOPPED', reason='LIDAR_OBSTACLE')
    assert model.obstacle_episode == 1


def test_obstacle_persists_until_clear_seconds_and_confirmed_replan():
    model = _safety_model()
    model.observe(now=0.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    model.observe(now=1.0, healthy=True, distance=0.2, motion_mode=0,
                  self_check=True)
    episode = model.obstacle_episode
    # Safe distance again, but clear_seconds has not elapsed yet.
    decision = model.observe(now=2.0, healthy=True, distance=0.6,
                             motion_mode=0, self_check=True)
    assert decision.state == 'STOPPED'
    assert model.confirm_replan(now=2.5, episode=episode) is True
    # clear_seconds elapsed (5.5-2=3.5>=3.0) and replan is fresh enough
    # (5.5-2.5=3.0<5.0).
    decision = model.decision(now=5.5)
    assert decision == SafetyDecision('SLOW', 0.1, 0.2, 'SLOW')


def test_obstacle_does_not_clear_without_confirmed_replan():
    model = _safety_model()
    model.observe(now=0.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    model.observe(now=1.0, healthy=True, distance=0.2, motion_mode=0,
                  self_check=True)
    model.observe(now=2.0, healthy=True, distance=0.6, motion_mode=0,
                  self_check=True)
    decision = model.decision(now=5.5)
    assert decision.state == 'STOPPED' and decision.reason == 'LIDAR_OBSTACLE'


def test_stale_replan_confirmation_does_not_clear_obstacle():
    model = _safety_model()
    model.observe(now=0.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    model.observe(now=1.0, healthy=True, distance=0.2, motion_mode=0,
                  self_check=True)
    episode = model.obstacle_episode
    model.observe(now=2.0, healthy=True, distance=0.6, motion_mode=0,
                  self_check=True)
    assert model.confirm_replan(now=2.1, episode=episode) is True
    # clear_seconds satisfied (10-2=8>=3) but replan is stale
    # (10-2.1=7.9 is not < replan_timeout=5.0).
    decision = model.decision(now=10.0)
    assert decision.state == 'STOPPED' and decision.reason == 'LIDAR_OBSTACLE'


def test_confirm_replan_rejects_wrong_episode():
    model = _safety_model()
    model.observe(now=0.0, healthy=True, distance=0.2, motion_mode=0,
                  self_check=True)
    model.observe(now=1.0, healthy=True, distance=0.6, motion_mode=0,
                  self_check=True)
    assert model.confirm_replan(now=1.5, episode=999) is False


def test_confirm_replan_rejects_before_clear_zone_reached():
    model = _safety_model()
    model.observe(now=0.0, healthy=True, distance=0.2, motion_mode=0,
                  self_check=True)
    episode = model.obstacle_episode
    assert model.confirm_replan(now=0.5, episode=episode) is False


# -- estop / release ------------------------------------------------------

def test_estop_latches_regardless_of_observation():
    model = _safety_model()
    decision = model.activate_estop(now=0.0)
    assert decision == SafetyDecision('ESTOP_LATCHED', reason='ESTOP',
                                      latched=True)


def test_release_requires_fresh_self_check_after_latch():
    model = _safety_model()
    model.activate_estop(now=0.0)
    model.observe(now=1.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    assert model.release(now=2.0, authorized=True,
                         acknowledgement=True) is True
    decision = model.decision(now=2.0)
    assert decision.state == 'NORMAL'


def test_release_fails_with_self_check_from_before_the_latch():
    model = _safety_model()
    model.observe(now=0.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    model.activate_estop(now=1.0)
    assert model.release(now=2.0, authorized=True,
                         acknowledgement=True) is False


def test_release_fails_without_authorization_or_acknowledgement():
    model = _safety_model()
    model.activate_estop(now=0.0)
    model.observe(now=1.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    assert model.release(now=2.0, authorized=False,
                         acknowledgement=True) is False
    assert model.release(now=2.0, authorized=True,
                         acknowledgement=False) is False


def test_release_fails_when_self_check_reports_unhealthy():
    model = _safety_model()
    model.activate_estop(now=0.0)
    model.observe(now=1.0, healthy=False, distance=2.0, motion_mode=0,
                  self_check=True)
    assert model.release(now=2.0, authorized=True,
                         acknowledgement=True) is False


# -- clock discipline ------------------------------------------------------

def test_observation_staleness_latches_fault():
    model = _safety_model(observation_timeout=1.0)
    model.observe(now=0.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    decision = model.decision(now=2.0)
    assert decision.state == 'FAULT_LATCHED'


def test_clock_rollback_latches_fault():
    model = _safety_model()
    model.observe(now=5.0, healthy=True, distance=2.0, motion_mode=0,
                  self_check=True)
    decision = model.decision(now=3.0)
    assert decision.state == 'FAULT_LATCHED'


# -- VelocityModel --------------------------------------------------------

def _velocity_model(**overrides):
    kwargs = dict(
        source_timeouts={'RETURN': 1.0, 'MANUAL': 0.5, 'NAV2': 1.0},
        safety_timeout=1.0, linear_acceleration=1.0,
        angular_acceleration=1.0, max_ramp_seconds=1.0,
    )
    kwargs.update(overrides)
    return VelocityModel(**kwargs)


def test_velocity_model_requires_timeout_for_every_source():
    with pytest.raises(ValueError):
        VelocityModel(source_timeouts={'MANUAL': 0.5, 'NAV2': 1.0},
                     safety_timeout=1.0, linear_acceleration=1.0,
                     angular_acceleration=1.0, max_ramp_seconds=1.0)


def test_no_safety_yet_yields_zero_and_unknown_reason():
    model = _velocity_model()
    result = model.select(now=0.0)
    assert result == VelocityDecision(reason='UNKNOWN')


def test_latched_safety_blocks_a_valid_command():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL',
                                        latched=True), now=0.0)
    model.receive_command('NAV2', now=0.0, linear_x=0.2, angular_z=0.1)
    result = model.select(now=0.0)
    assert result == VelocityDecision(reason='NORMAL')


def test_first_selection_cannot_ramp_from_undefined_output_age():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL'),
                         now=0.0)
    model.receive_command('NAV2', now=0.0, linear_x=0.2, angular_z=0.1)
    result = model.select(now=0.0)
    assert (result.linear_x, result.angular_z) == (0.0, 0.0)
    assert result.source == 'NAV2'


def test_selection_ramps_toward_target_over_time():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL'),
                         now=0.0)
    model.receive_command('NAV2', now=0.0, linear_x=0.2, angular_z=0.1)
    model.select(now=0.0)
    result = model.select(now=0.1)
    assert result.linear_x == pytest.approx(0.1)
    assert result.angular_z == pytest.approx(0.1)
    assert (result.source, result.reason) == ('NAV2', 'SELECTED')


def test_return_outranks_manual_and_nav2():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL'),
                         now=0.0)
    model.receive_command('NAV2', now=0.0, linear_x=0.2, angular_z=0.0)
    model.receive_command('MANUAL', now=0.0, linear_x=0.1, angular_z=0.0)
    model.receive_command('RETURN', now=0.0, linear_x=0.05, angular_z=0.0)
    result = model.select(now=0.0)
    assert result.source == 'RETURN'


def test_manual_outranks_nav2():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL'),
                         now=0.0)
    model.receive_command('NAV2', now=0.0, linear_x=0.2, angular_z=0.0)
    model.receive_command('MANUAL', now=0.0, linear_x=0.1, angular_z=0.0)
    result = model.select(now=0.0)
    assert result.source == 'MANUAL'


def test_command_expires_after_its_source_timeout():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL'),
                         now=0.0)
    model.receive_command('MANUAL', now=0.0, linear_x=0.1, angular_z=0.0)
    result = model.select(now=0.6)  # MANUAL timeout is 0.5s
    assert result.source != 'MANUAL'
    assert result == VelocityDecision(reason='NO_VALID_INPUT')


def test_safety_expires_after_safety_timeout():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL'),
                         now=0.0)
    model.receive_command('NAV2', now=0.0, linear_x=0.2, angular_z=0.0)
    result = model.select(now=1.5)  # safety_timeout is 1.0s
    assert result == VelocityDecision(reason='UNKNOWN')


def test_invalidate_removes_a_command_immediately():
    model = _velocity_model()
    model.receive_safety(SafetyDecision('NORMAL', 0.3, 0.5, 'NORMAL'),
                         now=0.0)
    model.receive_command('MANUAL', now=0.0, linear_x=0.1, angular_z=0.0)
    model.invalidate('MANUAL', now=0.0)
    result = model.select(now=0.0)
    assert result.source != 'MANUAL'


def test_velocity_target_is_clamped_to_safety_limits():
    model = _velocity_model(
        source_timeouts={'RETURN': 1.0, 'MANUAL': 0.5, 'NAV2': 20.0},
        safety_timeout=20.0)
    model.receive_safety(SafetyDecision('SLOW', 0.1, 0.2, 'SLOW'), now=0.0)
    model.receive_command('NAV2', now=0.0, linear_x=5.0, angular_z=5.0)
    model.select(now=0.0)
    result = model.select(now=10.0)  # dt clamped by max_ramp_seconds=1.0
    assert result.linear_x == pytest.approx(0.1)
    assert result.angular_z == pytest.approx(0.2)


def test_receive_command_rejects_non_finite_velocity():
    model = _velocity_model()
    with pytest.raises(ValueError):
        model.receive_command('NAV2', now=0.0, linear_x=float('inf'),
                              angular_z=0.0)


def test_receive_command_rejects_unknown_source():
    model = _velocity_model()
    with pytest.raises(ValueError):
        model.receive_command('WARP_DRIVE', now=0.0, linear_x=0.0,
                              angular_z=0.0)
