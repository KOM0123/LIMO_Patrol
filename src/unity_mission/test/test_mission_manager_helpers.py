"""Unit tests for the ROS-free unity_mission.geometry_utils module.

2026-09-04: nav2_msgs was installed on this dev machine, so
mission_manager.py now imports cleanly too (see
test_mission_manager_event_step.py); its Node class itself is still not
exercised against a real ROS graph, only its plain-function helpers.
"""

import math

import pytest

import unity_mission.mission_manager as mission_manager
from unity_mission.geometry_utils import yaw_to_quaternion
from unity_mission.mission_manager import resolve_catalog_path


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


def test_resolve_catalog_path_supports_package_uri(monkeypatch):
    monkeypatch.setattr(
        mission_manager, 'get_package_share_directory',
        lambda package_name: f'/opt/ros/share/{package_name}')
    assert resolve_catalog_path(
        'package://unity_navigation/trajectories/trajectories.filled.yaml') == (
            '/opt/ros/share/unity_navigation/trajectories/'
            'trajectories.filled.yaml')


def test_resolve_catalog_path_keeps_normal_path():
    assert resolve_catalog_path('relative/catalog.yaml') == 'relative/catalog.yaml'


def test_resolve_catalog_path_rejects_incomplete_package_uri():
    with pytest.raises(RuntimeError, match='invalid package URI'):
        resolve_catalog_path('package://unity_navigation')
