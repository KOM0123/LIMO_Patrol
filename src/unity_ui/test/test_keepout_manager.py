import threading
from types import SimpleNamespace

import pytest
from builtin_interfaces.msg import Time
from unity_interfaces.msg import EventResponseState
from unity_interfaces.srv import ExecuteEventStep, ReleaseManualKeepout

from keepout_manager import KeepoutManager, MANUAL_EVENT_PREFIX


class FakeFuture:
    def __init__(self, result=None):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


def make_node(service_ready=True, execute_response=None, release_response=None):
    execute_client = SimpleNamespace(
        wait_for_service=lambda timeout_sec: service_ready,
        call_async=lambda request: FakeFuture(execute_response),
    )
    release_client = SimpleNamespace(
        wait_for_service=lambda timeout_sec: service_ready,
        call_async=lambda request: FakeFuture(release_response),
    )
    node = SimpleNamespace(
        lock=threading.RLock(),
        mask=None,
        received_at=None,
        manual_zones={},
        execute_client=execute_client,
        release_client=release_client,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time())),
    )
    node._call = KeepoutManager._call.__get__(node)
    return node


def test_add_zone_rejects_non_finite_coordinates():
    node = make_node()
    with pytest.raises(ValueError, match="좌표가 올바르지 않습니다"):
        KeepoutManager.add_zone(node, float("nan"), 0.0)


def test_add_zone_tracks_a_pending_manual_zone_and_returns_on_success():
    response = ExecuteEventStep.Response(accepted=True)
    node = make_node(execute_response=response)
    result = KeepoutManager.add_zone(node, 1.0, 2.0, radius_m=0.9)
    assert result["center_x"] == 1.0 and result["center_y"] == 2.0
    event_id = result["event_id"]
    assert event_id.startswith(MANUAL_EVENT_PREFIX)
    record = node.manual_zones[event_id]
    assert record == {
        "zone_id": None,
        "state": "PENDING",
        "result_code": "",
        "center_x": 1.0,
        "center_y": 2.0,
        "radius_m": 0.9,
    }


def test_add_zone_uses_zero_radius_when_not_given():
    node = make_node(execute_response=ExecuteEventStep.Response(accepted=True))
    result = KeepoutManager.add_zone(node, 1.0, 2.0)
    record = node.manual_zones[result["event_id"]]
    assert record["radius_m"] is None


def test_add_zone_cleans_up_tracking_when_registration_rejected():
    response = ExecuteEventStep.Response(accepted=False, message="NOPE")
    node = make_node(execute_response=response)
    with pytest.raises(RuntimeError, match="NOPE"):
        KeepoutManager.add_zone(node, 1.0, 2.0)
    assert node.manual_zones == {}


def test_add_zone_cleans_up_tracking_when_service_unavailable():
    node = make_node(service_ready=False)
    with pytest.raises(RuntimeError, match="연결할 수 없습니다"):
        KeepoutManager.add_zone(node, 1.0, 2.0)
    assert node.manual_zones == {}


def test_remove_zone_rejects_empty_zone_id():
    node = make_node()
    with pytest.raises(ValueError, match="zone_id가 필요합니다"):
        KeepoutManager.remove_zone(node, "")


def test_remove_zone_raises_key_error_when_release_refused():
    response = ReleaseManualKeepout.Response(released=False, message="NOT_A_MANUAL_ZONE")
    node = make_node(release_response=response)
    with pytest.raises(KeyError, match="NOT_A_MANUAL_ZONE"):
        KeepoutManager.remove_zone(node, "zone-1")


def test_remove_zone_forgets_the_matching_tracked_event_on_success():
    node = make_node(release_response=ReleaseManualKeepout.Response(released=True))
    node.manual_zones = {
        "manual-abc": {"zone_id": "zone-1", "state": "SUCCEEDED"},
        "manual-def": {"zone_id": "zone-2", "state": "SUCCEEDED"},
    }
    result = KeepoutManager.remove_zone(node, "zone-1")
    assert result == {"zone_id": "zone-1"}
    assert "manual-abc" not in node.manual_zones
    assert "manual-def" in node.manual_zones


def test_on_response_state_ignores_unknown_event_id():
    node = SimpleNamespace(lock=threading.RLock(), manual_zones={})
    message = EventResponseState(event_id="ghost", state="SUCCEEDED")
    KeepoutManager._on_response_state(node, message)


def test_on_response_state_resolves_zone_id_only_on_succeeded():
    node = SimpleNamespace(
        lock=threading.RLock(),
        manual_zones={"manual-abc": {"zone_id": None, "state": "PENDING", "result_code": ""}},
    )
    running = EventResponseState(
        event_id="manual-abc", state="RUNNING", result_code="AWAITING_COSTMAP"
    )
    KeepoutManager._on_response_state(node, running)
    assert node.manual_zones["manual-abc"]["zone_id"] is None
    succeeded = EventResponseState(
        event_id="manual-abc",
        state="SUCCEEDED",
        result_code="GLOBAL_COSTMAP_OBSERVED",
        keepout_zone_id="zone-42",
    )
    KeepoutManager._on_response_state(node, succeeded)
    assert node.manual_zones["manual-abc"]["zone_id"] == "zone-42"
    assert node.manual_zones["manual-abc"]["state"] == "SUCCEEDED"


def test_status_reports_unavailable_with_no_mask():
    node = SimpleNamespace(lock=threading.RLock(), mask=None, received_at=None, manual_zones={})
    assert KeepoutManager.status(node) == {
        "available": False,
        "occupied_cells": 0,
        "age_seconds": None,
        "source": "unity_navigation",
        "zones": [],
    }


def test_status_counts_occupied_cells_and_lists_zones():
    mask = SimpleNamespace(data=[0, 100, 0, 100, 100])
    node = SimpleNamespace(
        lock=threading.RLock(),
        mask=mask,
        received_at=0.0,
        manual_zones={"manual-abc": {"zone_id": "zone-1", "state": "SUCCEEDED"}},
    )
    status = KeepoutManager.status(node)
    assert status["available"] is True
    assert status["occupied_cells"] == 3
    assert status["zones"] == [
        {"event_id": "manual-abc", "zone_id": "zone-1", "state": "SUCCEEDED"}
    ]


@pytest.fixture(autouse=True)
def administrator_token(tmp_path, monkeypatch):
    token = tmp_path / "admin.token"
    token.write_text("test-only-token-" * 4)
    token.chmod(0o600)
    monkeypatch.setenv("UNITY_ADMIN_TOKEN_FILE", str(token))
