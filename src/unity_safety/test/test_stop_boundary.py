import copy
from types import MethodType, SimpleNamespace

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import EventResponseState
from unity_interfaces.srv import ExecuteEventStep
from unity_safety.safety_core import LiquidCandidateGate, SafetyDecision
from unity_safety.safety_supervisor import SafetySupervisor
from unity_safety.detour_guard import DetourGuard


def boundary():
    clock = [0.0]
    safety, results = [], []
    node = SimpleNamespace(
        _latest_limo_status=None,
        _readiness_seen=0.0,
        _health_timeout=10.0,
        _self_check_ok=True,
        _hazard_active=False,
        _liquid_score_threshold=0.5,
        _liquid_scenario_id=1,
        _liquid_gate=LiquidCandidateGate(
            pair_window_sec=2.0, clear_seconds=1.0, stream_timeout_sec=1.0
        ),
        _stop_commands={},
        _event_holds=set(),
        _stop_odom_frame="base_link",
        _stop_config=dict(
            linear_tolerance=0.01,
            angular_tolerance=0.02,
            dwell_sec=0.5,
            sample_timeout_sec=0.3,
            response_timeout_sec=2.0,
        ),
        _model=SimpleNamespace(
            slow_linear=0.12,
            slow_angular=0.28,
            decision=lambda **_: SafetyDecision(state="NORMAL", linear_limit=0.2, angular_limit=0.3)
        ),
        _now=lambda: clock[0],
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(
                nanoseconds=int((1 + clock[0]) * 1e9),
                to_msg=lambda: Time(sec=int(1 + clock[0]), nanosec=int(clock[0] % 1 * 1e9)),
            )
        ),
        _state_pub=SimpleNamespace(publish=lambda m: safety.append(copy.deepcopy(m))),
        _response_pub=SimpleNamespace(publish=lambda m: results.append(copy.deepcopy(m))),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    for name in (
        "_publish_state",
        "_emit_stop_result",
        "_on_stop_odometry",
        "_on_execute_event_step",
        "_on_event_response",
        "_on_detections",
    ):
        setattr(node, name, MethodType(getattr(SafetySupervisor, name), node))
    node._detour_guard = DetourGuard(node, lease_sec=1.0, proof_timeout_sec=2.0)
    node._prepare_detour_release = lambda: None
    node._detour_health_problem = lambda: None
    return node, clock, safety, results


def liquid_frame(node, *, score=0.9, empty=False):
    stamp = node.get_clock().now().to_msg()
    box = SimpleNamespace(
        center=SimpleNamespace(position=SimpleNamespace(x=100.0, y=100.0)),
        size_x=40.0,
        size_y=30.0,
    )
    detection = SimpleNamespace(
        results=[SimpleNamespace(hypothesis=SimpleNamespace(class_id="liquid", score=score))],
        bbox=box,
    )
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="camera", stamp=stamp),
        detections=[] if empty else [detection],
    )


def request(cid="c1", eid="e1", rid="r1"):
    return ExecuteEventStep.Request(
        command_id=cid,
        event_id=eid,
        response_id=rid,
        scenario_id=1,
        actor="event_manager",
        step="STOP",
    )


def stopped_samples(node, clock):
    for t in (0.1, 0.3, 0.5, 0.7):
        clock[0] = t
        message = Odometry(child_frame_id="base_link")
        message.header.stamp = node.get_clock().now().to_msg()
        node._on_stop_odometry(message)


def test_immediate_gate_and_measured_completion():
    node, clock, safety, results = boundary()
    response = node._on_execute_event_step(request(), ExecuteEventStep.Response())
    assert response.accepted and response.current_state == "RUNNING"
    assert safety[-1].linear_speed_limit == 0.0
    assert safety[-1].angular_speed_limit == 0.0
    assert results[-1].response_id == "r1"
    stopped_samples(node, clock)
    assert results[-1].result_code == "ODOMETRY_STOP_CONFIRMED"
    assert node._hazard_active


def test_idempotent_retry_and_payload_conflict():
    node, clock, _, _ = boundary()
    first = request()
    node._on_execute_event_step(first, ExecuteEventStep.Response())
    stopped_samples(node, clock)
    retry = node._on_execute_event_step(first, ExecuteEventStep.Response())
    assert retry.current_state == "SUCCEEDED"
    assert len(node._stop_commands) == 1
    conflict = node._on_execute_event_step(request(eid="other"), ExecuteEventStep.Response())
    assert not conflict.accepted
    assert conflict.result_code == "COMMAND_ID_CONFLICT"


def test_unrelated_continue_cannot_release_hazards():
    node, clock, _, _ = boundary()
    node._on_execute_event_step(request(), ExecuteEventStep.Response())
    node._on_execute_event_step(request("c2", "e2", "r2"), ExecuteEventStep.Response())
    stopped_samples(node, clock)
    result = EventResponseState(
        event_id="e1",
        response_id="r1",
        command_id="d1",
        scenario_id=1,
        step="CONTINUE",
        component="unity_mission_manager",
        state="SUCCEEDED",
        result_code="NAV2_DETOUR_CONFIRMED",
    )
    node._on_event_response(result)
    assert len(node._event_holds) == 2
    result.step = "DETOUR"
    node._on_event_response(result)
    assert len(node._event_holds) == 2 and node._hazard_active


def test_unknown_state_is_not_replaced_with_normal_stop():
    node, _, safety, _ = boundary()
    node._model.decision = lambda **_: SafetyDecision("FAULT_LATCHED", latched=True)
    node._on_execute_event_step(request(), ExecuteEventStep.Response())
    assert safety[-1].state == "FAULT_LATCHED" and safety[-1].latched


def test_stop_result_matches_event_response_sequence():
    from unity_event.response_core import ResponseSequence

    sequence = ResponseSequence("e1", 1, 3.0)
    step = sequence.next_request(0.0)
    node, clock, _, results = boundary()
    node._on_execute_event_step(
        request(step.command_id, step.event_id, step.response_id), ExecuteEventStep.Response()
    )
    assert not sequence.complete(message_to_ordereddict(results[-1]), 0.01)
    stopped_samples(node, clock)
    assert sequence.complete(message_to_ordereddict(results[-1]), 0.7)
    assert sequence.next_request(0.7).step == "SAVE_EVIDENCE"


def test_liquid_first_frame_slows_second_frame_stops_without_arbiter_change():
    node, clock, safety, _ = boundary()
    clock[0] = 0.1
    node._on_detections(liquid_frame(node))
    assert safety[-1].state == "SLOW"
    assert safety[-1].linear_speed_limit == 0.12
    clock[0] = 0.3
    node._on_detections(liquid_frame(node))
    assert safety[-1].state == "STOPPED"
    assert safety[-1].reason_code == "LIQUID_CANDIDATE_STOP"
    assert safety[-1].linear_speed_limit == 0.0


def test_liquid_early_stop_hands_off_to_event_stop_hold():
    node, clock, safety, _ = boundary()
    clock[0] = 0.1
    node._on_detections(liquid_frame(node))
    clock[0] = 0.3
    node._on_detections(liquid_frame(node))
    node._on_execute_event_step(request(), ExecuteEventStep.Response())
    assert node._liquid_gate.state(now=clock[0]) == "CLEAR"
    assert node._event_holds == {("e1", "r1")}
    assert safety[-1].state == "STOPPED"
    clock[0] = 0.5
    node._on_detections(liquid_frame(node))
    assert node._liquid_gate.state(now=clock[0]) == "CLEAR"


def test_liquid_low_score_does_not_slow():
    node, clock, safety, _ = boundary()
    clock[0] = 0.1
    node._on_detections(liquid_frame(node, score=0.4))
    assert safety[-1].state == "NORMAL"


def test_stale_liquid_detection_fails_closed():
    node, clock, safety, _ = boundary()
    clock[0] = 3.0
    stale = liquid_frame(node)
    stale.header.stamp = Time(sec=1, nanosec=0)
    node._on_detections(stale)
    assert safety[-1].state == "STOPPED"
    assert safety[-1].linear_speed_limit == 0.0


def test_malformed_liquid_box_fails_closed():
    node, clock, safety, _ = boundary()
    clock[0] = 0.1
    message = liquid_frame(node)
    message.detections[0].bbox.size_x = float("nan")
    node._on_detections(message)
    assert safety[-1].state == "STOPPED"
    assert safety[-1].linear_speed_limit == 0.0
