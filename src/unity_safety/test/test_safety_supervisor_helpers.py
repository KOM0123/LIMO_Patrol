"""Unit tests for the ROS-free helper functions in safety_supervisor.py.

These do not import rclpy or any generated message type, so they run
without a colcon build (see module docstring: the Node class itself is
NOT verified in this session).
"""

import math
from types import SimpleNamespace

import pytest

from unity_safety.safety_supervisor import determine_healthy, front_min_range


def _scan(ranges, *, angle_min=-math.pi, angle_increment=None,
          range_min=0.05, range_max=12.0):
    if angle_increment is None:
        angle_increment = (2 * math.pi) / max(len(ranges), 1)
    return dict(ranges=ranges, angle_min=angle_min,
               angle_increment=angle_increment, range_min=range_min,
               range_max=range_max)


def _front_min(ranges, half_angle_rad, **overrides):
    scan = _scan(ranges, **overrides)
    return front_min_range(
        scan['ranges'], angle_min=scan['angle_min'],
        angle_increment=scan['angle_increment'],
        range_min=scan['range_min'], range_max=scan['range_max'],
        half_angle_rad=half_angle_rad)


def test_picks_nearest_reading_inside_the_cone():
    # 5 rays spanning -90deg..+90deg in 45deg steps: [-90,-45,0,45,90].
    ranges = [1.0, 2.0, 0.5, 3.0, 1.5]
    result = _front_min(
        ranges, half_angle_rad=math.radians(45), angle_min=-math.pi / 2,
        angle_increment=math.pi / 4)
    assert result == pytest.approx(0.5)


def test_ignores_readings_outside_the_cone():
    # Only the center ray (0.5) and its immediate 45deg neighbors are kept
    # for a 45deg half-angle; the far side rays (1.0, 1.5) are excluded.
    ranges = [1.0, 2.0, 0.5, 3.0, 1.5]
    result = _front_min(
        ranges, half_angle_rad=math.radians(44), angle_min=-math.pi / 2,
        angle_increment=math.pi / 4)
    assert result == pytest.approx(0.5)
    result_wide = _front_min(
        ranges, half_angle_rad=math.radians(46), angle_min=-math.pi / 2,
        angle_increment=math.pi / 4)
    assert result_wide == pytest.approx(0.5)


def test_no_return_reading_is_not_an_obstacle():
    ranges = [math.inf, math.nan, math.inf]
    result = _front_min(ranges, half_angle_rad=math.pi,
                        angle_min=-0.2, angle_increment=0.2)
    assert result == math.inf


def test_reading_outside_sensor_range_is_ignored():
    ranges = [0.01, 20.0, 1.0]
    result = _front_min(ranges, half_angle_rad=math.pi, angle_min=-0.2,
                        angle_increment=0.2, range_min=0.05, range_max=12.0)
    assert result == pytest.approx(1.0)


def test_empty_scan_has_no_obstacle():
    result = _front_min([], half_angle_rad=math.pi)
    assert result == math.inf


def test_rejects_non_positive_half_angle():
    with pytest.raises(ValueError):
        _front_min([1.0], half_angle_rad=0.0)


def _limo_status(*, has_received=True, stale=False, error_code=0,
                 motion_mode=0):
    return SimpleNamespace(
        has_received=has_received, stale=stale,
        raw=SimpleNamespace(error_code=error_code, motion_mode=motion_mode))


def test_healthy_requires_a_received_fresh_status():
    assert determine_healthy(None) is False
    assert determine_healthy(_limo_status(has_received=False)) is False
    assert determine_healthy(_limo_status(stale=True)) is False


def test_healthy_requires_zero_error_code():
    assert determine_healthy(_limo_status(error_code=3)) is False


def test_healthy_requires_four_differential_motion_mode():
    assert determine_healthy(_limo_status(motion_mode=1)) is False


def test_healthy_true_when_all_conditions_pass():
    assert determine_healthy(_limo_status()) is True
