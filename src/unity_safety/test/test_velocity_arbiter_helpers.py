from types import SimpleNamespace

from unity_safety.velocity_arbiter import classify_nav_source


def _mission_state(state, *, sec, nanosec=0):
    return SimpleNamespace(state=state, stamp=SimpleNamespace(sec=sec, nanosec=nanosec))


def test_missing_mission_state_is_unusable():
    assert classify_nav_source(None, now=10.0, mission_state_timeout_sec=1.0) is None


def test_returning_state_classifies_as_return():
    state = _mission_state("RETURNING", sec=10)
    assert classify_nav_source(state, now=10.2, mission_state_timeout_sec=1.0) == "RETURN"


def test_patrolling_state_classifies_as_nav2():
    state = _mission_state("PATROLLING", sec=10)
    assert classify_nav_source(state, now=10.2, mission_state_timeout_sec=1.0) == "NAV2"


def test_inspecting_state_classifies_as_nav2():
    state = _mission_state("INSPECTING", sec=10)
    assert classify_nav_source(state, now=10.2, mission_state_timeout_sec=1.0) == "NAV2"


def test_stale_mission_state_is_unusable():
    state = _mission_state("PATROLLING", sec=10)
    assert classify_nav_source(state, now=11.5, mission_state_timeout_sec=1.0) is None


def test_mission_state_from_the_future_is_unusable():
    state = _mission_state("PATROLLING", sec=10)
    assert classify_nav_source(state, now=9.0, mission_state_timeout_sec=1.0) is None


def test_exact_timeout_boundary_is_still_usable():
    state = _mission_state("PATROLLING", sec=10)
    assert classify_nav_source(state, now=11.0, mission_state_timeout_sec=1.0) == "NAV2"


def test_paused_ready_fault_and_unknown_states_reject_autonomous_motion():
    for name in ("PAUSED", "READY", "SELF_CHECK", "FAULT_NAVIGATION", "UNKNOWN"):
        assert (
            classify_nav_source(
                _mission_state(name, sec=10), now=10.2, mission_state_timeout_sec=1.0
            )
            is None
        )


def test_pause_immediately_invalidates_cached_navigation_commands():
    from unity_safety.velocity_arbiter import VelocityArbiter

    calls = []
    node = SimpleNamespace(
        _now=lambda: 10.0,
        _model=SimpleNamespace(invalidate=lambda *args, **kwargs: calls.append((args, kwargs))),
    )
    VelocityArbiter._on_mission_state(node, _mission_state("PAUSED", sec=10))
    assert {args[0] for args, _ in calls} == {"NAV2", "RETURN"}
    assert node._mission_received_at == 10.0
