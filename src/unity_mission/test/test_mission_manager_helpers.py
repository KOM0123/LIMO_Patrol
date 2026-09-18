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
    x, y, z, w = yaw_to_quaternion(math.pi / 2)
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert z == pytest.approx(math.sqrt(0.5))
    assert w == pytest.approx(math.sqrt(0.5))


def test_rejects_non_finite_yaw():
    with pytest.raises(ValueError):
        yaw_to_quaternion(float("nan"))


def test_rejects_non_numeric_yaw():
    with pytest.raises(ValueError):
        yaw_to_quaternion("0.0")


def test_resolve_catalog_path_supports_package_uri(monkeypatch):
    monkeypatch.setattr(
        mission_manager,
        "get_package_share_directory",
        lambda package_name: f"/opt/ros/share/{package_name}",
    )
    assert resolve_catalog_path(
        "package://unity_navigation/trajectories/trajectories.filled.yaml"
    ) == ("/opt/ros/share/unity_navigation/trajectories/" "trajectories.filled.yaml")


def test_resolve_catalog_path_keeps_normal_path():
    assert resolve_catalog_path("relative/catalog.yaml") == "relative/catalog.yaml"


def test_resolve_catalog_path_rejects_incomplete_package_uri():
    with pytest.raises(RuntimeError, match="invalid package URI"):
        resolve_catalog_path("package://unity_navigation")


def test_action_response_exception_is_contained_and_locks_restart():
    from types import MethodType, SimpleNamespace
    from unity_mission.mission_manager import MissionManager

    commands, errors = [], []
    node = SimpleNamespace(
        _nav_pending=True,
        _nav_pending_since=1.0,
        _nav_generation=1,
        _goal_handle=None,
        _now=lambda: 2.0,
        _model=SimpleNamespace(accept_command=lambda command, **_: commands.append(command)),
        get_logger=lambda: SimpleNamespace(error=errors.append),
    )
    node._navigation_transport_failed = MethodType(
        MissionManager._navigation_transport_failed, node
    )

    def failed():
        raise RuntimeError("connection lost")

    MissionManager._on_goal_response(node, SimpleNamespace(result=failed), None, 1)
    assert node._nav_fault and not node._nav_pending
    assert commands == ["PAUSE"] and "connection lost" in errors[0]
