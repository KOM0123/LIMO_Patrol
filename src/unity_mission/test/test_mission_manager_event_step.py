"""Unit tests for mission_manager.decide_event_step_outcome.

Requires unity_interfaces (for EventResponseState.SUCCEEDED/FAILED) and
nav2_msgs (mission_manager.py imports it at module level) to be built and
sourced; does not exercise the Node class or a real ROS graph.
"""

from unity_interfaces.msg import EventResponseState

from unity_mission.mission_manager import decide_event_step_outcome


def test_healthy_navigation_alone_does_not_prove_detour():
    accepted, code, state = decide_event_step_outcome('DETOUR', 'PATROLLING')
    assert accepted is False
    assert code == 'DETOUR_EXECUTION_NOT_CONNECTED'
    assert state == EventResponseState.BLOCKED


def test_continue_accepted_when_navigation_is_healthy():
    accepted, code, state = decide_event_step_outcome(
        'CONTINUE', 'INSPECTING')
    assert accepted is True
    assert state == EventResponseState.SUCCEEDED


def test_rejected_when_mission_is_in_navigation_fault():
    accepted, code, state = decide_event_step_outcome(
        'DETOUR', 'FAULT_NAVIGATION')
    assert accepted is False
    assert code == 'MISSION_FAULT_NAVIGATION'
    assert state == EventResponseState.FAILED


def test_unsupported_step_is_rejected():
    accepted, code, state = decide_event_step_outcome('STOP', 'PATROLLING')
    assert accepted is False
    assert code == 'UNSUPPORTED_STEP'
    assert state == EventResponseState.FAILED
