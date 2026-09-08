"""Unit tests for the ROS-free unity_mission.geometry_utils module.

2026-09-04: nav2_msgs was installed on this dev machine, so
mission_manager.py now imports cleanly too (see
test_mission_manager_event_step.py); its Node class itself is still not
exercised against a real ROS graph, only its plain-function helpers.
"""

import math

import pytest

from unity_mission.geometry_utils import yaw_to_quaternion


def test_zero_yaw_is_identity():
    assert yaw_to_quaternion(0.0) == pytest.approx((0.0, 0.0, 0.0, 1.0))


def test_half_turn_yaw():
    x, y, z, w = yaw_to_quaternion(math.pi)
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert z == pytest.approx(1.0)
    assert w == pytest.approx(0.0, abs=1e-9)


def test_quarter_turn_yaw_matches_localizer_core_fixture():
    # Same quaternion used in unity_vision's 90deg rotation test, cross-
    # checking the two independently derived formulas agree.
    x, y, z, w = yaw_to_quaternion(math.pi / 2)
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert z == pytest.approx(math.sqrt(0.5))
    assert w == pytest.approx(math.sqrt(0.5))


def test_rejects_non_finite_yaw():
    with pytest.raises(ValueError):
        yaw_to_quaternion(float('nan'))


def test_rejects_non_numeric_yaw():
    with pytest.raises(ValueError):
        yaw_to_quaternion('0.0')
