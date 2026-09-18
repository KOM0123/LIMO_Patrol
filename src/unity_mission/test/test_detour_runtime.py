from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import patch

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from unity_interfaces.msg import EventResponseState
from unity_interfaces.srv import ExecuteEventStep
from unity_mission.detour_runtime import DetourRuntime


class Client:
    def __init__(self):
        self.calls = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        future = Future()
        self.calls.append((goal, future))
        return future


class Handle:
    accepted = True

    def __init__(self):
        self.result = Future()
        self.canceled = False

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.canceled = True
        return Future()


def grid(stamp, obstacle=True):
    result = OccupancyGrid()
    result.header.frame_id = "map"
    result.header.stamp = Time(sec=stamp)
    result.info.width = result.info.height = 20
    result.info.resolution = 1.0
    result.info.origin.orientation.w = 1.0
    result.data = [0] * 400
    if obstacle:
        result.data[10 * 20 + 10] = 100
    return result


def fixture():
    planner, navigator = Client(), Client()
    outputs, arrivals = [], []
    target = SimpleNamespace(pose=dict(x=12.0, y=5.0, yaw=0.0), is_return=False)
    owner = SimpleNamespace(
        _model=SimpleNamespace(
            pending_goal=target,
            state=SimpleNamespace(state="PATROLLING"),
            goal_succeeded=lambda **_: arrivals.append(True),
        ),
        _nav_client=navigator,
        _nav_pending=False,
        _goal_handle=None,
        _retiring_goals={},
        _sent_goal=target,
        _now=lambda: 10.0,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=10000000000, to_msg=lambda: Time(sec=10))
        ),
        get_logger=lambda: SimpleNamespace(error=lambda *_: None),
        _response_pub=SimpleNamespace(publish=outputs.append),
    )
    with patch("unity_mission.detour_runtime.ActionClient", return_value=planner):
        runtime = DetourRuntime(
            owner, freshness_sec=5.0, timeout_sec=30.0, clearance_m=0.1, goal_tolerance_m=0.1
        )
    runtime.update_mask(grid(8))
    runtime.update_costmap(grid(9))
    runtime.response(
        EventResponseState(
            stamp=Time(sec=10),
            event_id="e",
            response_id="r",
            scenario_id=1,
            command_id="k",
            component="unity_navigation_adapter",
            step="REGISTER_KEEPOUT",
            state="SUCCEEDED",
            result_code="GLOBAL_COSTMAP_OBSERVED",
            keepout_zone_id="z",
        )
    )
    return runtime, owner, planner, navigator, outputs, arrivals


def request(runtime):
    req = ExecuteEventStep.Request(
        event_id="e",
        response_id="r",
        command_id="d",
        scenario_id=1,
        step="DETOUR",
        actor="event_manager",
    )
    return runtime.accept(req, ExecuteEventStep.Response())


def finish_plan(planner, points=((5.0, 5.0), (12.0, 5.0))):
    handle = Handle()
    planner.calls[-1][1].set_result(handle)
    path = Path()
    path.header.frame_id = "map"
    for x, y in points:
        point = PoseStamped()
        point.pose.position.x, point.pose.position.y = x, y
        path.poses.append(point)
    handle.result.set_result(SimpleNamespace(status=4, result=SimpleNamespace(path=path)))


def grant(runtime):
    runtime.response(
        EventResponseState(
            stamp=Time(sec=10),
            event_id="e",
            response_id="r",
            command_id="d",
            scenario_id=1,
            component="unity_safety_supervisor",
            step="DETOUR",
            state="RUNNING",
            result_code="DETOUR_RELEASE_GRANTED",
            keepout_zone_id="z",
        )
    )


def test_only_arrival_is_completion():
    runtime, _, planner, nav, outputs, arrivals = fixture()
    assert request(runtime).accepted
    finish_plan(planner)
    assert outputs[-1].result_code == "NAV2_DETOUR_READY" and not nav.calls
    grant(runtime)
    handle = Handle()
    nav.calls[-1][1].set_result(handle)
    assert not arrivals and outputs[-1].state == "RUNNING"
    handle.result.set_result(SimpleNamespace(status=4))
    assert arrivals == [True]
    assert outputs[-1].result_code == "NAV2_DETOUR_CONFIRMED"
    assert not runtime.busy


def test_cancel_acceptance_does_not_start_plan():
    runtime, owner, planner, _, _, _ = fixture()
    previous = Handle()
    owner._goal_handle = previous
    request(runtime)
    assert previous.canceled and not planner.calls
    previous.result.set_result(SimpleNamespace(status=5))
    assert len(planner.calls) == 1


def test_blocked_path_never_requests_release_or_navigation():
    runtime, _, planner, nav, outputs, _ = fixture()
    request(runtime)
    finish_plan(planner, ((5.0, 5.0), (10.0, 10.0), (12.0, 5.0)))
    assert outputs[-1].state == "BLOCKED"
    assert not nav.calls and runtime.busy


def test_duplicate_grant_cannot_send_second_goal():
    runtime, _, planner, nav, _, _ = fixture()
    request(runtime)
    finish_plan(planner)
    grant(runtime)
    grant(runtime)
    assert len(nav.calls) == 1


def test_timeout_cancels_and_late_arrival_is_not_success():
    runtime, _, planner, nav, outputs, arrivals = fixture()
    request(runtime)
    finish_plan(planner)
    grant(runtime)
    handle = Handle()
    nav.calls[-1][1].set_result(handle)
    runtime.active["started"] -= 31.0
    runtime.tick()
    assert handle.canceled and outputs[-1].state == "BLOCKED"
    handle.result.set_result(SimpleNamespace(status=4))
    assert not arrivals and outputs[-1].state == "BLOCKED"


def test_mask_change_and_client_abort_hold_execution():
    for abort in (False, True):
        runtime, _, planner, _, outputs, _ = fixture()
        request(runtime)
        finish_plan(planner)
        if abort:
            runtime.response(
                EventResponseState(
                    event_id="e",
                    response_id="r",
                    command_id="d",
                    scenario_id=1,
                    step="DETOUR",
                    component="unity_event_manager",
                    state="BLOCKED",
                )
            )
        else:
            runtime.update_mask(grid(9, obstacle=False))
        assert outputs[-1].state == "BLOCKED" and runtime.busy


def test_navigation_send_exception_blocks():
    runtime, _, planner, nav, outputs, _ = fixture()
    request(runtime)
    finish_plan(planner)
    with patch.object(nav, "send_goal_async", side_effect=RuntimeError("send failed")):
        grant(runtime)
    assert outputs[-1].state == "BLOCKED" and runtime.busy


def test_immediate_navigation_result_cannot_be_overwritten():
    runtime, _, planner, nav, outputs, arrivals = fixture()
    request(runtime)
    finish_plan(planner)
    handle = Handle()
    handle.result.set_result(SimpleNamespace(status=4))
    future = Future()
    future.set_result(handle)
    with patch.object(nav, "send_goal_async", return_value=future):
        grant(runtime)
    assert arrivals == [True] and not runtime.busy
    assert outputs[-1].state == "SUCCEEDED"


def test_stale_grant_cannot_start_navigation():
    runtime, _, planner, nav, outputs, _ = fixture()
    request(runtime)
    finish_plan(planner)
    runtime.response(
        EventResponseState(
            stamp=Time(sec=1),
            event_id="e",
            response_id="r",
            command_id="d",
            scenario_id=1,
            component="unity_safety_supervisor",
            step="DETOUR",
            state="RUNNING",
            result_code="DETOUR_RELEASE_GRANTED",
            keepout_zone_id="z",
        )
    )
    assert not nav.calls and outputs[-1].result_code == "SAFETY_GRANT_STALE"


def test_blocked_detour_can_retry_same_round_with_new_command():
    runtime, _, planner, _, outputs, _ = fixture()
    request(runtime)
    finish_plan(planner, ((5.0, 5.0), (10.0, 10.0), (12.0, 5.0)))
    assert runtime.active["phase"] == "BLOCKED"
    retry = ExecuteEventStep.Request(
        event_id="e",
        response_id="r",
        command_id="d2",
        scenario_id=1,
        step="DETOUR",
        actor="event_manager",
        location_valid=True,
    )
    retry.location.header.frame_id = "map"
    response = runtime.accept(retry, ExecuteEventStep.Response())
    assert response.accepted and len(planner.calls) == 2
    assert outputs[-1].result_code == "COMPUTING_DETOUR_PATH"


def test_other_event_cannot_replace_blocked_detour():
    runtime, _, planner, _, _, _ = fixture()
    request(runtime)
    finish_plan(planner, ((5.0, 5.0), (10.0, 10.0), (12.0, 5.0)))
    retry = ExecuteEventStep.Request(
        event_id="other",
        response_id="r",
        command_id="d2",
        scenario_id=1,
        step="DETOUR",
        actor="event_manager",
        location_valid=True,
    )
    retry.location.header.frame_id = "map"
    response = runtime.accept(retry, ExecuteEventStep.Response())
    assert not response.accepted
    assert response.result_code == "DETOUR_BUSY_OR_RECOVERY_REQUIRED"
