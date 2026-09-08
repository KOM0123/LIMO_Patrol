"""Safety callbacks with real messages, but no Node/DDS/motion hardware."""

import copy
from types import MethodType, SimpleNamespace

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import EventResponseState
from unity_interfaces.srv import ExecuteEventStep
from unity_safety.safety_core import SafetyDecision
from unity_safety.safety_supervisor import SafetySupervisor
from unity_safety.detour_guard import DetourGuard


def boundary():
    clock = [0.]
    safety, results = [], []
    node = SimpleNamespace(
        _hazard_active=False, _stop_commands={}, _event_holds=set(),
        _stop_odom_frame='base_link',
        _stop_config=dict(linear_tolerance=.01, angular_tolerance=.02,
                          dwell_sec=.5, sample_timeout_sec=.3,
                          response_timeout_sec=2.),
        _model=SimpleNamespace(decision=lambda **_: SafetyDecision(
            state='NORMAL', linear_limit=.2, angular_limit=.3)),
        _now=lambda: clock[0],
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=int((1 + clock[0]) * 1e9),
            to_msg=lambda: Time(sec=int(1 + clock[0]),
                                nanosec=int(clock[0] % 1 * 1e9)))),
        _state_pub=SimpleNamespace(
            publish=lambda m: safety.append(copy.deepcopy(m))),
        _response_pub=SimpleNamespace(
            publish=lambda m: results.append(copy.deepcopy(m))))
    for name in ('_publish_state', '_emit_stop_result', '_on_stop_odometry',
                 '_on_execute_event_step', '_on_event_response'):
        setattr(node, name, MethodType(getattr(SafetySupervisor, name), node))
    node._detour_guard = DetourGuard(node, lease_sec=1., proof_timeout_sec=2.)
    node._prepare_detour_release = lambda: None
    node._detour_health_problem = lambda: None
    return node, clock, safety, results


def request(cid='c1', eid='e1', rid='r1'):
    return ExecuteEventStep.Request(
        command_id=cid, event_id=eid, response_id=rid,
        scenario_id=1, actor='event_manager', step='STOP')


def stopped_samples(node, clock):
    for t in (.1, .3, .5, .7):
        clock[0] = t
        message = Odometry(child_frame_id='base_link')
        message.header.stamp = node.get_clock().now().to_msg()
        node._on_stop_odometry(message)


def test_immediate_gate_and_measured_completion():
    node, clock, safety, results = boundary()
    response = node._on_execute_event_step(
        request(), ExecuteEventStep.Response())
    assert response.accepted and response.current_state == 'RUNNING'
    assert safety[-1].linear_speed_limit == 0.
    assert safety[-1].angular_speed_limit == 0.
    assert results[-1].response_id == 'r1'
    stopped_samples(node, clock)
    assert results[-1].result_code == 'ODOMETRY_STOP_CONFIRMED'
    assert node._hazard_active  # Completion of STOP does not release the hold.


def test_idempotent_retry_and_payload_conflict():
    node, clock, _, _ = boundary()
    first = request()
    node._on_execute_event_step(first, ExecuteEventStep.Response())
    stopped_samples(node, clock)
    retry = node._on_execute_event_step(first, ExecuteEventStep.Response())
    assert retry.current_state == 'SUCCEEDED'
    assert len(node._stop_commands) == 1
    conflict = node._on_execute_event_step(
        request(eid='other'), ExecuteEventStep.Response())
    assert not conflict.accepted
    assert conflict.result_code == 'COMMAND_ID_CONFLICT'


def test_unrelated_continue_cannot_release_hazards():
    node, clock, _, _ = boundary()
    node._on_execute_event_step(request(), ExecuteEventStep.Response())
    node._on_execute_event_step(
        request('c2', 'e2', 'r2'), ExecuteEventStep.Response())
    stopped_samples(node, clock)
    result = EventResponseState(
        event_id='e1', response_id='r1', command_id='d1',
        scenario_id=1, step='CONTINUE', component='unity_mission_manager',
        state='SUCCEEDED', result_code='NAV2_DETOUR_CONFIRMED')
    node._on_event_response(result)
    assert len(node._event_holds) == 2
    result.step = 'DETOUR'
    node._on_event_response(result)
    assert len(node._event_holds) == 2 and node._hazard_active


def test_unknown_state_is_not_replaced_with_normal_stop():
    node, _, safety, _ = boundary()
    node._model.decision = lambda **_: SafetyDecision(
        'FAULT_LATCHED', latched=True)
    node._on_execute_event_step(request(), ExecuteEventStep.Response())
    assert safety[-1].state == 'FAULT_LATCHED' and safety[-1].latched


def test_stop_result_matches_event_response_sequence():
    from unity_event.response_core import ResponseSequence
    sequence = ResponseSequence('e1', 1, 3.)
    step = sequence.next_request(0.)
    node, clock, _, results = boundary()
    node._on_execute_event_step(
        request(step.command_id, step.event_id, step.response_id),
        ExecuteEventStep.Response())
    assert not sequence.complete(message_to_ordereddict(results[-1]), .01)
    stopped_samples(node, clock)
    assert sequence.complete(message_to_ordereddict(results[-1]), .7)
    assert sequence.next_request(.7).step == 'SAVE_EVIDENCE'
