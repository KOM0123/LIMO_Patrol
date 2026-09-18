from types import SimpleNamespace

from builtin_interfaces.msg import Time
from unity_interfaces.msg import EventResponseState
from unity_interfaces.srv import ExecuteEventStep
from unity_safety.detour_guard import DetourGuard


def fixture():
    clock, outputs = [10.0], []
    owner = SimpleNamespace(
        _now=lambda: clock[0],
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(
                nanoseconds=int(clock[0] * 1e9),
                to_msg=lambda: Time(sec=int(clock[0]), nanosec=int(clock[0] % 1 * 1e9)),
            )
        ),
        _stop_commands={
            "s": dict(
                request=ExecuteEventStep.Request(event_id="e", response_id="r", scenario_id=1),
                tracker=SimpleNamespace(state="SUCCEEDED"),
            )
        },
        _event_holds={("e", "r")},
        _hazard_active=True,
        _prepare_detour_release=lambda: None,
        _detour_health_problem=lambda: None,
        _response_pub=SimpleNamespace(publish=outputs.append),
    )
    return owner, DetourGuard(owner, lease_sec=1.0, proof_timeout_sec=3.0), clock, outputs


def message(owner, **changes):
    values = dict(
        event_id="e",
        response_id="r",
        scenario_id=1,
        command_id="d",
        step="DETOUR",
        state="RUNNING",
        component="unity_mission_manager",
        result_code="NAV2_DETOUR_READY",
        keepout_zone_id="z",
        stamp=owner.get_clock().now().to_msg(),
    )
    values.update(changes)
    return EventResponseState(**values)


def proof(owner, guard):
    guard.receive(
        message(
            owner,
            component="unity_navigation_adapter",
            step="REGISTER_KEEPOUT",
            state="SUCCEEDED",
            command_id="k",
            result_code="GLOBAL_COSTMAP_OBSERVED",
        )
    )


def test_prepared_detour_releases_only_after_all_checks():
    owner, guard, _, outputs = fixture()
    proof(owner, guard)
    guard.receive(message(owner))
    assert not owner._event_holds and not owner._hazard_active
    assert outputs[-1].result_code == "DETOUR_RELEASE_GRANTED"
    assert outputs[-1].state == "RUNNING"


def test_other_hold_prevents_grant():
    owner, guard, _, outputs = fixture()
    owner._event_holds.add(("other", "round"))
    proof(owner, guard)
    guard.receive(message(owner))
    assert len(owner._event_holds) == 2
    assert outputs[-1].state == "BLOCKED"


def test_missing_proof_cannot_release():
    owner, guard, _, outputs = fixture()
    guard.receive(message(owner))
    assert owner._hazard_active and outputs[-1].state == "BLOCKED"


def test_expired_lease_reholds_and_late_success_does_not_release():
    owner, guard, clock, _ = fixture()
    proof(owner, guard)
    guard.receive(message(owner))
    clock[0] = 11.0
    guard.tick()
    assert owner._event_holds == {("e", "r")}
    guard.receive(message(owner, state="SUCCEEDED", result_code="NAV2_DETOUR_CONFIRMED"))
    assert owner._hazard_active


def test_duplicate_heartbeat_does_not_extend_lease():
    owner, guard, clock, _ = fixture()
    proof(owner, guard)
    guard.receive(message(owner))
    clock[0] = 10.5
    beat = message(owner, result_code="NAV2_DETOUR_EXECUTING")
    guard.receive(beat)
    clock[0] = 11.2
    guard.receive(beat)
    clock[0] = 11.5
    guard.tick()
    assert owner._hazard_active


def test_failure_and_unhealthy_input_rehold():
    for reason in ("failure", "health"):
        owner, guard, _, _ = fixture()
        proof(owner, guard)
        guard.receive(message(owner))
        if reason == "failure":
            guard.receive(message(owner, state="BLOCKED", result_code="NAV2_ACTION_FAILED"))
        else:
            owner._detour_health_problem = lambda: "HEALTH_STALE"
            guard.tick()
        assert owner._hazard_active
