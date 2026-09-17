from types import MethodType, SimpleNamespace

from builtin_interfaces.msg import Time
import numpy as np
import pytest
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_event.event_core import EventProcessor
from unity_event.event_manager import EventManager
from unity_event.file_log import read_log
from unity_event.response_core import ResponseSequence
from unity_interfaces.msg import AudioEvent, EventResponseState, LocalizedDetection
from unity_interfaces.srv import SetEventStatus


def make_node(root, scenario):
    core = EventProcessor(
        root, class_scenarios={"fixture": scenario}, dedup_radius_m=0.5, dedup_window_ns=1000000000
    )
    sent, audio_sent = [], []
    pub = SimpleNamespace(publish=sent.append)
    audio_pub = SimpleNamespace(publish=audio_sent.append)
    future = SimpleNamespace(add_done_callback=lambda callback: None)
    client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: future)
    node = SimpleNamespace(
        core=core,
        config=dict(
            source_stream="camera", source_session_id="test", map_id="test", map_version="v1"
        ),
        epoch="test-boot",
        flows={},
        events_pub=pub,
        result_pub=pub,
        audio_pub=audio_pub,
        bridge=SimpleNamespace(imgmsg_to_cv2=lambda *_: np.zeros((4, 4, 3), np.uint8)),
        _event_clients={
            name: client
            for name in (
                "unity_safety_supervisor",
                "unity_navigation_adapter",
                "unity_mission_manager",
            )
        },
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=2000000000, to_msg=lambda: Time(sec=2))
        ),
        get_logger=lambda: SimpleNamespace(error=lambda *_: None),
    )
    node.audio_sent = audio_sent
    for name in ("advance", "local_step", "on_result", "publish_events"):
        setattr(node, name, MethodType(getattr(EventManager, name), node))
    detection = LocalizedDetection(
        class_id="fixture",
        confidence=0.9,
        location_valid=True,
        location_quality="OK",
        extent_radius_m=0.35,
    )
    detection.header.frame_id = "map"
    detection.header.stamp.sec = 1
    detection.detection.source_header.frame_id = "camera"
    detection.detection.source_header.stamp.sec = 1
    detection.map_position.x = 1.0
    value = message_to_ordereddict(detection)
    eid = core.reserve_event_id(
        value, map_id="test", map_version="v1", clock_epoch="test-boot", received_at_ns=100
    )
    flow = dict(
        sequence=ResponseSequence(eid, scenario, 30.0),
        detection=value,
        original=object(),
        annotated=object(),
        received_ns=100,
        event=None,
        request=None,
    )
    node.flows[eid] = flow
    return node, flow, sent


def test_cabinet_commits_before_continue_and_queues_alert(tmp_path):
    node, flow, _ = make_node(tmp_path, 6)
    try:
        node.advance(flow)
        assert flow["sequence"].request.step == "CONTINUE"
        assert flow["sequence"].state == "RUNNING"
        events = read_log(tmp_path)
        assert events.complete and len(events.records) == 1
        assert events.records[0]["payload"]["event"]["event_id"] == (flow["sequence"].event_id)
        alerts = read_log(tmp_path, "sync_update")
        assert alerts.complete
        assert alerts.records[0]["payload"]["sync_state"] == "PENDING"
        responses = read_log(tmp_path, "response_snapshot")
        assert responses.complete
        assert responses.records[-1]["payload"]["state"]["step"] == "ALERT"
    finally:
        node.core.close()


def test_hazard_waits_for_real_stop_and_rejects_unproven_success(tmp_path):
    node, flow, _ = make_node(tmp_path, 1)
    try:
        node.advance(flow)
        request = flow["request"]
        assert request.step == "STOP"
        assert not read_log(tmp_path).loaded
        node.on_result(
            EventResponseState(
                event_id=request.event_id,
                response_id=request.response_id,
                command_id=request.command_id,
                scenario_id=1,
                step="STOP",
                component="unity_safety_supervisor",
                state="SUCCEEDED",
                result_code="REQUEST_ACCEPTED",
            )
        )
        assert flow["sequence"].state == "BLOCKED"
        assert not read_log(tmp_path).loaded
    finally:
        node.core.close()


def test_actor_string_does_not_authorize_admin_write(tmp_path):
    node, _, _ = make_node(tmp_path, 1)
    try:
        request = SetEventStatus.Request(actor="admin", command_id="forged")
        response = EventManager.set_status(node, request, SetEventStatus.Response())
        assert not response.accepted
        assert response.result_code == "AUTHENTICATION_NOT_CONFIGURED"
    finally:
        node.core.close()


def test_alert_step_publishes_a_deduplicated_audio_event(tmp_path):
    node, flow, _ = make_node(tmp_path, 6)
    try:
        node.advance(flow)
        assert flow["sequence"].request.step == "CONTINUE"
        assert len(node.audio_sent) == 1
        event = node.audio_sent[0]
        assert isinstance(event, AudioEvent)
        assert event.source == "unity_event_manager"
        assert event.priority == AudioEvent.INFO
        assert event.sound_key == ""
        assert flow["event"]["event_type"] in event.text
        assert event.dedup_key == flow["sequence"].event_id
    finally:
        node.core.close()


def test_hazard_alert_uses_danger_priority(tmp_path):
    node, flow, _ = make_node(tmp_path, 1)
    try:
        node.advance(flow)
        request = flow["request"]
        node.on_result(
            EventResponseState(
                event_id=request.event_id,
                response_id=request.response_id,
                command_id=request.command_id,
                scenario_id=1,
                step="STOP",
                component="unity_safety_supervisor",
                state="SUCCEEDED",
                result_code="ODOMETRY_STOP_CONFIRMED",
            )
        )

        assert len(node.audio_sent) == 1
        assert node.audio_sent[0].priority == AudioEvent.DANGER
    finally:
        node.core.close()


def test_register_keepout_request_carries_the_detection_extent_radius(tmp_path):
    node, flow, _ = make_node(tmp_path, 1)
    try:
        node.advance(flow)
        request = flow["request"]
        node.on_result(
            EventResponseState(
                event_id=request.event_id,
                response_id=request.response_id,
                command_id=request.command_id,
                scenario_id=1,
                step="STOP",
                component="unity_safety_supervisor",
                state="SUCCEEDED",
                result_code="ODOMETRY_STOP_CONFIRMED",
            )
        )
        keepout_request = flow["request"]
        assert keepout_request.step == "REGISTER_KEEPOUT"
        assert keepout_request.zone_radius_m == pytest.approx(0.35)
    finally:
        node.core.close()


def test_restore_flows_recovers_a_blocked_mid_sequence_flow(tmp_path):
    node, flow, _ = make_node(tmp_path, 1)
    node.config["response_timeout_sec"] = 30.0
    try:
        node.advance(flow)
        request = flow["request"]
        eid = request.event_id
        node.on_result(
            EventResponseState(
                event_id=request.event_id,
                response_id=request.response_id,
                command_id=request.command_id,
                scenario_id=1,
                step="STOP",
                component="unity_safety_supervisor",
                state="SUCCEEDED",
                result_code="ODOMETRY_STOP_CONFIRMED",
            )
        )

        assert flow["sequence"].steps[flow["sequence"].index] == "REGISTER_KEEPOUT"
        assert flow["sequence"].state == "RUNNING"
    finally:
        node.core.close()

    core2 = EventProcessor(
        tmp_path, class_scenarios={"fixture": 1}, dedup_radius_m=0.5, dedup_window_ns=1000000000
    )
    node2 = SimpleNamespace(
        core=core2,
        config=dict(runtime_root=tmp_path, response_timeout_sec=30.0),
        flows={},
        result_pub=SimpleNamespace(publish=lambda *_: None),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=9))),
    )
    try:
        EventManager.restore_flows(node2)
        assert eid in node2.flows
        restored = node2.flows[eid]
        assert restored["sequence"].state == "BLOCKED"
        assert restored["sequence"].reason == "RESTART_RECOVERY_PENDING"
        assert restored["sequence"].steps[restored["sequence"].index] == "REGISTER_KEEPOUT"
        assert restored["request"] is None
        assert restored["event"] is not None
        assert restored["detection"]["location_valid"] is True
        assert restored["detection"]["map_position"]["x"] == 1.0
    finally:
        core2.close()


def test_restore_flows_skips_a_fully_finished_sequence(tmp_path):
    node, flow, _ = make_node(tmp_path, 6)
    try:
        node.advance(flow)
        assert flow["sequence"].request.step == "CONTINUE"
        request = flow["sequence"].request
        node.on_result(
            EventResponseState(
                event_id=request.event_id,
                response_id=request.response_id,
                command_id=request.command_id,
                scenario_id=6,
                step="CONTINUE",
                component="unity_mission_manager",
                state="SUCCEEDED",
                result_code="OK",
            )
        )
        assert flow["sequence"].state == "SUCCEEDED"
        eid = request.event_id
    finally:
        node.core.close()

    core2 = EventProcessor(
        tmp_path, class_scenarios={"fixture": 6}, dedup_radius_m=0.5, dedup_window_ns=1000000000
    )
    node2 = SimpleNamespace(
        core=core2,
        config=dict(runtime_root=tmp_path, response_timeout_sec=30.0),
        flows={},
        result_pub=SimpleNamespace(publish=lambda *_: None),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=9))),
    )
    try:
        EventManager.restore_flows(node2)
        assert eid not in node2.flows
    finally:
        core2.close()


def test_detour_retry_hook_requires_authorization_and_rewinds(tmp_path):
    node, flow, _ = make_node(tmp_path, 1)
    try:
        sequence = flow["sequence"]
        sequence.index = sequence.steps.index("DETOUR")
        sequence.state = "PENDING"
        request = sequence.next_request(1.0)
        sequence.complete(
            dict(
                event_id=request.event_id,
                response_id=request.response_id,
                command_id=request.command_id,
                scenario_id=request.scenario_id,
                step="DETOUR",
                component="unity_mission_manager",
                state="BLOCKED",
                result_code="NAV2_ACTION_FAILED",
            ),
            1.1,
        )
        calls = []
        node.advance = calls.append
        assert not EventManager.retry_detour(node, request.event_id, authorized=False)
        assert EventManager.retry_detour(node, request.event_id, authorized=True)
        assert calls == [flow]
        assert sequence.state == "PENDING" and sequence.request is None
        assert sequence.steps[sequence.index] == "REGISTER_KEEPOUT"
    finally:
        node.core.close()


def test_evidence_waits_for_exact_late_image(tmp_path, monkeypatch):
    import time
    from unity_vision.frame_cache import FrameCache, header_key

    node, flow, _ = make_node(tmp_path, 6)
    clock = [10.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node.config["frame_ttl_sec"] = 2.0
    flow["received_ns"] = int(clock[0] * 1e9)
    flow["original"] = flow["annotated"] = None
    node.original = FrameCache(10, 2.0)
    node.annotated = FrameCache(10, 2.0)
    try:
        node.advance(flow)
        assert flow["waiting_evidence"] and flow["sequence"].state == "RUNNING"
        key = header_key(flow["request"].observations[0].source_header)
        node.original.put(key, object(), clock[0])
        node.annotated.put(key, object(), clock[0])
        EventManager.tick(node)
        assert flow["event"] is not None and not flow["waiting_evidence"]
    finally:
        node.core.close()


def test_completed_flows_release_admission_capacity(tmp_path):
    node, flow, _ = make_node(tmp_path, 6)
    try:
        flow["sequence"].state = "SUCCEEDED"
        EventManager.tick(node)
        assert node.flows == {}
    finally:
        node.core.close()
