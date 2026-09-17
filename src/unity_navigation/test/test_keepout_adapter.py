import pytest
import copy
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from nav_msgs.msg import OccupancyGrid
from unity_interfaces.msg import Event, EventArray
from unity_interfaces.srv import ExecuteEventStep, ReleaseManualKeepout
from unity_navigation.keepout_core import KeepoutRegistry
from unity_navigation.keepout_filter_adapter import KeepoutFilterAdapter, MANUAL_EVENT_PREFIX
import unity_navigation.keepout_filter_adapter as keepout_adapter_module


def adapter():
    outputs = []
    pub = SimpleNamespace(publish=lambda msg: outputs.append(copy.deepcopy(msg)))
    journal = SimpleNamespace(
        active={}, calls=[], append=lambda op, zone: journal.calls.append((op, zone))
    )
    node = SimpleNamespace(
        map=None,
        grid=None,
        map_changed=False,
        commands={},
        event_updates={},
        timeout=5.0,
        registry=KeepoutRegistry(default_radius_m=0.2),
        journal=journal,
        info_pub=pub,
        mask_pub=pub,
        result_pub=pub,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=10))),
    )
    node.publish_mask = lambda: KeepoutFilterAdapter.publish_mask(node)
    node.tick = lambda: KeepoutFilterAdapter.tick(node)
    node.get_logger = lambda: SimpleNamespace(error=lambda *_: None)
    return node, outputs


def map_message(stamp=1):
    message = OccupancyGrid()
    message.header.frame_id = "map"
    message.header.stamp.sec = stamp
    message.info.width = message.info.height = 10
    message.info.resolution = 1.0
    message.info.origin.orientation.w = 1.0
    message.data = [0] * 100
    return message


def request():
    message = ExecuteEventStep.Request(
        command_id="c1",
        response_id="r1",
        event_id="e1",
        actor="event_manager",
        scenario_id=1,
        step="REGISTER_KEEPOUT",
        location_valid=True,
    )
    message.location.header.frame_id = "map"
    message.location.point.x = message.location.point.y = 5.0
    return message


def test_publish_is_not_completion_and_old_costmap_cannot_ack():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    response = KeepoutFilterAdapter.on_request(node, request(), ExecuteEventStep.Response())
    assert response.accepted and response.current_state == "RUNNING"
    costmap = map_message(stamp=9)
    costmap.data = [100] * 100
    KeepoutFilterAdapter.on_costmap(node, costmap)
    assert node.commands["c1"]["result"].state == "RUNNING"
    costmap.header.stamp.sec = 11
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=12))
    )
    KeepoutFilterAdapter.on_costmap(node, costmap)
    result = node.commands["c1"]["result"]
    assert result.state == "SUCCEEDED"
    assert result.response_id == "r1"
    assert result.keepout_zone_id


def test_duplicate_does_not_register_again_and_conflict_rejected():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    message = request()
    for _ in range(2):
        assert KeepoutFilterAdapter.on_request(node, message, ExecuteEventStep.Response()).accepted
    assert node.registry.active_count == 1
    message.event_id = "other"
    response = KeepoutFilterAdapter.on_request(node, message, ExecuteEventStep.Response())
    assert not response.accepted
    assert response.result_code == "COMMAND_ID_CONFLICT"


def test_new_command_for_same_event_reuses_active_zone():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    first = request()
    assert KeepoutFilterAdapter.on_request(node, first, ExecuteEventStep.Response()).accepted
    zone_id = node.registry.latest_zone_for_event("e1").zone_id
    second = request()
    second.command_id = "c2"
    assert KeepoutFilterAdapter.on_request(node, second, ExecuteEventStep.Response()).accepted
    assert node.registry.active_count == 1
    assert node.registry.latest_zone_for_event("e1").zone_id == zone_id
    assert [call[0] for call in node.journal.calls].count("REGISTER") == 1


def test_map_change_blocks_pending_application():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    KeepoutFilterAdapter.on_request(node, request(), ExecuteEventStep.Response())
    changed = map_message()
    changed.data[0] = 100
    KeepoutFilterAdapter.on_map(node, changed)
    node.tick()
    assert node.commands["c1"]["result"].state == "BLOCKED"


def test_cleared_releases_scenarios_one_to_four_only():
    node, outputs = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    for event_id, scenario in (("auto", 1), ("admin", 5), ("false", 2)):
        zone = node.registry.register(
            event_id=event_id, map_position={"x": scenario, "y": scenario}
        )
        node.journal.append("REGISTER", zone)
    batch = EventArray(
        events=[
            Event(event_id="auto", scenario_id=1, status="CLEARED"),
            Event(event_id="admin", scenario_id=5, status="CLEARED"),
            Event(event_id="false", scenario_id=2, status="FALSE_POSITIVE"),
        ]
    )
    for event in batch.events:
        event.header.stamp.sec = 10
    before = len(outputs)
    KeepoutFilterAdapter.on_events(node, batch)
    assert not node.registry.zones_for_event("auto")
    assert node.registry.zones_for_event("admin")
    assert node.registry.zones_for_event("false")
    assert node.journal.calls[-1][0] == "RELEASE"
    assert len(outputs) == before + 2


def test_stale_cleared_cannot_remove_reactivated_event_zone():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    zone = node.registry.register(event_id="e1", map_position={"x": 1.0, "y": 1.0})
    node.journal.append("REGISTER", zone)
    active = EventArray(events=[Event(event_id="e1", scenario_id=1, status="ACTIVE")])
    active.events[0].header.stamp.sec = 20
    KeepoutFilterAdapter.on_events(node, active)
    stale = EventArray(events=[Event(event_id="e1", scenario_id=1, status="CLEARED")])
    stale.events[0].header.stamp.sec = 10
    KeepoutFilterAdapter.on_events(node, stale)
    assert node.registry.zone(zone.zone_id) == zone


def test_zone_radius_m_from_request_is_used_for_the_zone():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    message = request()
    message.zone_radius_m = 1.5
    response = KeepoutFilterAdapter.on_request(node, message, ExecuteEventStep.Response())
    assert response.accepted
    zone = node.registry.latest_zone_for_event("e1")
    assert zone.radius_m == 1.5


def test_zero_zone_radius_m_falls_back_to_configured_default():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    response = KeepoutFilterAdapter.on_request(node, request(), ExecuteEventStep.Response())
    assert response.accepted
    zone = node.registry.latest_zone_for_event("e1")
    assert zone.radius_m == 0.2


def test_release_manual_removes_a_manual_zone():
    node, outputs = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    zone = node.registry.register(
        event_id=f"{MANUAL_EVENT_PREFIX}abc", map_position={"x": 1.0, "y": 1.0}
    )
    before = len(outputs)
    response = KeepoutFilterAdapter.on_release_manual(
        node,
        ReleaseManualKeepout.Request(
            zone_id=zone.zone_id, actor="admin", auth_token="test-only-token-" * 4
        ),
        ReleaseManualKeepout.Response(),
    )
    assert response.released
    assert node.registry.zone(zone.zone_id) is None
    assert node.journal.calls[-1] == ("RELEASE", zone)
    assert len(outputs) == before + 2


def test_release_manual_refuses_a_real_hazard_zone():
    node, _ = adapter()
    KeepoutFilterAdapter.on_map(node, map_message())
    zone = node.registry.register(event_id="real-hazard-1", map_position={"x": 1.0, "y": 1.0})
    response = KeepoutFilterAdapter.on_release_manual(
        node,
        ReleaseManualKeepout.Request(
            zone_id=zone.zone_id, actor="admin", auth_token="test-only-token-" * 4
        ),
        ReleaseManualKeepout.Response(),
    )
    assert not response.released
    assert response.message == "NOT_A_MANUAL_ZONE"
    assert node.registry.zone(zone.zone_id) is not None


def test_release_manual_unknown_zone_is_reported():
    node, _ = adapter()
    response = KeepoutFilterAdapter.on_release_manual(
        node,
        ReleaseManualKeepout.Request(
            zone_id="ghost", actor="admin", auth_token="test-only-token-" * 4
        ),
        ReleaseManualKeepout.Response(),
    )
    assert not response.released
    assert response.message == "ZONE_NOT_FOUND"


def test_main_does_not_shutdown_an_already_stopped_context(monkeypatch):
    calls = []
    fake_node = SimpleNamespace(
        journal=SimpleNamespace(close=lambda: calls.append("close")),
        destroy_node=lambda: calls.append("destroy"),
    )
    monkeypatch.setattr(keepout_adapter_module, "KeepoutFilterAdapter", lambda: fake_node)
    monkeypatch.setattr(keepout_adapter_module.rclpy, "init", lambda args=None: None)
    monkeypatch.setattr(keepout_adapter_module.rclpy, "spin", lambda node: None)
    monkeypatch.setattr(keepout_adapter_module.rclpy, "ok", lambda: False)
    monkeypatch.setattr(keepout_adapter_module.rclpy, "shutdown", lambda: calls.append("shutdown"))
    keepout_adapter_module.main()
    assert calls == ["close", "destroy"]


def test_main_treats_keyboard_interrupt_as_clean_stop(monkeypatch):
    calls = []
    fake_node = SimpleNamespace(
        journal=SimpleNamespace(close=lambda: calls.append("close")),
        destroy_node=lambda: calls.append("destroy"),
    )
    monkeypatch.setattr(keepout_adapter_module, "KeepoutFilterAdapter", lambda: fake_node)
    monkeypatch.setattr(keepout_adapter_module.rclpy, "init", lambda args=None: None)
    monkeypatch.setattr(
        keepout_adapter_module.rclpy,
        "spin",
        lambda node: (_ for _ in ()).throw(KeyboardInterrupt()),
    )
    monkeypatch.setattr(keepout_adapter_module.rclpy, "ok", lambda: False)
    keepout_adapter_module.main()
    assert calls == ["close", "destroy"]


@pytest.fixture(autouse=True)
def administrator_token(tmp_path, monkeypatch):
    from unity_utils.authorization import authorized
    import unity_navigation.keepout_filter_adapter as adapter_module

    token = tmp_path / "admin.token"
    token.write_text("test-only-token-" * 4)
    token.chmod(0o600)
    monkeypatch.setattr(
        adapter_module, "authorized", lambda _path, supplied: authorized(token, supplied)
    )
