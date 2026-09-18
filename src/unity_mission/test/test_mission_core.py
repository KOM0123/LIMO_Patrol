import pytest

from unity_mission.mission_core import (
    Goal,
    MissionModel,
    load_catalog,
)


def _waypoints_doc(**overrides):
    doc = {
        "schema_version": 1,
        "kind": "waypoint_template",
        "runtime_enabled": False,
        "map_id": "m1",
        "map_version": "v1",
        "frame_id": "map",
        "home_waypoint": "wp_00",
        "waypoints": {
            "wp_00": {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "dwell_sec": 0.0},
            "wp_01": {"pose": {"x": 1.0, "y": 0.0, "yaw": 0.0}, "dwell_sec": 3.0},
            "wp_02": {"pose": {"x": 2.0, "y": 0.0, "yaw": 0.0}, "dwell_sec": 3.0},
        },
    }
    doc.update(overrides)
    return doc


def _trajectories_doc(**overrides):
    doc = {
        "schema_version": 1,
        "kind": "trajectory_template",
        "runtime_enabled": False,
        "map_id": "m1",
        "map_version": "v1",
        "frame_id": "map",
        "trajectories": {"loop_a": ["wp_01", "wp_02"]},
    }
    doc.update(overrides)
    return doc


@pytest.fixture
def catalog():
    return load_catalog(_waypoints_doc(), _trajectories_doc())


@pytest.fixture
def model(catalog):
    return MissionModel(
        catalog,
        retry_count=2,
        retry_interval_sec=2.0,
        loop_delay_sec=5.0,
        home_return_battery_percent=30.0,
        obstacle_block_timeout_sec=10.0,
    )


def test_load_catalog_valid():
    result = load_catalog(_waypoints_doc(), _trajectories_doc())
    assert (result.map_id, result.map_version) == ("m1", "v1")
    assert result.home_waypoint == "wp_00"
    assert set(result.waypoints) == {"wp_00", "wp_01", "wp_02"}
    assert result.trajectories == {"loop_a": ["wp_01", "wp_02"]}
    assert result.ready() is True


def test_load_catalog_rejects_schema_version_mismatch():
    with pytest.raises(ValueError):
        load_catalog(_waypoints_doc(schema_version=2), _trajectories_doc())


def test_load_catalog_rejects_wrong_frame():
    with pytest.raises(ValueError):
        load_catalog(_waypoints_doc(frame_id="odom"), _trajectories_doc())


def test_load_catalog_rejects_map_identity_mismatch():
    with pytest.raises(ValueError):
        load_catalog(_waypoints_doc(), _trajectories_doc(map_version="v2"))


def test_load_catalog_rejects_incomplete_pose():
    doc = _waypoints_doc()
    doc["waypoints"]["wp_01"]["pose"] = {"x": 1.0, "y": 0.0}
    with pytest.raises(ValueError):
        load_catalog(doc, _trajectories_doc())


def test_load_catalog_rejects_negative_dwell():
    doc = _waypoints_doc()
    doc["waypoints"]["wp_01"]["dwell_sec"] = -1.0
    with pytest.raises(ValueError):
        load_catalog(doc, _trajectories_doc())


def test_load_catalog_rejects_missing_home_waypoint():
    with pytest.raises(ValueError):
        load_catalog(_waypoints_doc(home_waypoint="ghost"), _trajectories_doc())


def test_load_catalog_rejects_unknown_trajectory_reference():
    with pytest.raises(ValueError):
        load_catalog(_waypoints_doc(), _trajectories_doc(trajectories={"x": ["ghost"]}))


def test_load_catalog_rejects_empty_trajectory():
    with pytest.raises(ValueError):
        load_catalog(_waypoints_doc(), _trajectories_doc(trajectories={"x": []}))


def test_empty_templates_are_not_ready():
    empty = load_catalog(
        _waypoints_doc(map_id=None, map_version=None, home_waypoint=None, waypoints={}),
        _trajectories_doc(map_id=None, map_version=None, trajectories={}),
    )
    assert empty.ready() is False


def test_model_requires_waypoint_catalog():
    with pytest.raises(ValueError):
        MissionModel(
            {},
            retry_count=2,
            retry_interval_sec=2.0,
            loop_delay_sec=5.0,
            home_return_battery_percent=30.0,
            obstacle_block_timeout_sec=10.0,
        )


def test_model_rejects_negative_retry_count(catalog):
    with pytest.raises(ValueError):
        MissionModel(
            catalog,
            retry_count=-1,
            retry_interval_sec=2.0,
            loop_delay_sec=5.0,
            home_return_battery_percent=30.0,
            obstacle_block_timeout_sec=10.0,
        )


def test_model_rejects_non_positive_threshold(catalog):
    with pytest.raises(ValueError):
        MissionModel(
            catalog,
            retry_count=2,
            retry_interval_sec=0.0,
            loop_delay_sec=5.0,
            home_return_battery_percent=30.0,
            obstacle_block_timeout_sec=10.0,
        )


def test_starts_idle_until_system_ready(model):
    assert model.state.state == "SELF_CHECK"
    result = model.accept_command("START", trajectory_id="loop_a", now=0.0)
    assert result.accepted is False
    assert result.result_code == "SYSTEM_NOT_READY"
    model.observe_system_ready(True, now=1.0)
    assert model.state.state == "READY"


def test_start_sends_first_waypoint_goal(model):
    model.observe_system_ready(True, now=0.0)
    result = model.accept_command("START", trajectory_id="loop_a", now=1.0)
    assert result.accepted and result.result_code == "STARTED"
    state = model.state
    assert state.state == "PATROLLING"
    assert state.trajectory_id == "loop_a"
    assert state.waypoint_index == 0
    assert state.waypoint_id == "wp_01"
    assert model.pending_goal == Goal("wp_01", {"x": 1.0, "y": 0.0, "yaw": 0.0})


def test_start_rejects_unknown_trajectory(model):
    model.observe_system_ready(True, now=0.0)
    result = model.accept_command("START", trajectory_id="ghost", now=1.0)
    assert not result.accepted and result.result_code == "UNKNOWN_TRAJECTORY"


def test_start_single_waypoint_sends_one_goal_and_returns_ready(model):
    model.observe_system_ready(True, now=0.0)
    result = model.accept_command("START", trajectory_id="waypoint:wp_02", now=1.0)
    assert result.accepted and result.result_code == "STARTED"
    assert model.state.trajectory_id == "waypoint:wp_02"
    assert model.pending_goal == Goal("wp_02", {"x": 2.0, "y": 0.0, "yaw": 0.0})
    model.goal_succeeded(now=2.0)
    assert model.state.state == "READY"
    assert model.state.trajectory_id == ""
    assert model.pending_goal is None


def test_start_rejects_unknown_single_waypoint(model):
    model.observe_system_ready(True, now=0.0)
    result = model.accept_command("START", trajectory_id="waypoint:ghost", now=1.0)
    assert not result.accepted and result.result_code == "UNKNOWN_WAYPOINT"


def test_start_rejects_low_battery(model):
    model.observe_system_ready(True, now=0.0)
    model.observe_battery(20.0, now=0.5)
    result = model.accept_command("START", trajectory_id="loop_a", now=1.0)
    assert not result.accepted and result.result_code == "BATTERY_LOW"


def test_inspection_only_completes_after_inspection_complete(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_succeeded(now=2.0)
    assert model.state.state == "INSPECTING"
    assert model.pending_goal is None
    model.inspection_complete(now=5.0)
    state = model.state
    assert state.state == "PATROLLING"
    assert state.waypoint_index == 1
    assert state.waypoint_id == "wp_02"
    assert model.pending_goal == Goal("wp_02", {"x": 2.0, "y": 0.0, "yaw": 0.0})


def test_completing_final_waypoint_waits_loop_delay_then_repeats(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_succeeded(now=2.0)
    model.inspection_complete(now=3.0)
    model.goal_succeeded(now=4.0)
    model.inspection_complete(now=5.0)
    state = model.state
    assert state.state == "PATROLLING"
    assert state.completed_loops == 1
    assert state.waypoint_index == 0
    assert model.pending_goal is None
    model.advance(now=7.0)
    assert model.pending_goal is None
    model.advance(now=10.0)
    assert model.pending_goal == Goal("wp_01", {"x": 1.0, "y": 0.0, "yaw": 0.0})


def test_pause_and_resume_mid_patrol(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    result = model.accept_command("PAUSE", now=2.0)
    assert result.accepted and result.result_code == "PAUSED"
    assert model.pending_goal is None
    result = model.accept_command("RESUME", now=3.0)
    assert result.accepted and result.result_code == "RESUMED"
    state = model.state
    assert state.state == "PATROLLING"
    assert state.waypoint_index == 0
    assert model.pending_goal == Goal("wp_01", {"x": 1.0, "y": 0.0, "yaw": 0.0})


def test_pause_during_inspection_resumes_same_waypoint(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_succeeded(now=2.0)
    model.accept_command("PAUSE", now=2.5)
    assert model.state.state == "PAUSED"
    model.accept_command("RESUME", now=3.0)
    state = model.state
    assert state.state == "PATROLLING"
    assert state.waypoint_id == "wp_01"


def test_start_new_trajectory_while_paused_cancels_old_progress():
    waypoints = _waypoints_doc()
    waypoints["waypoints"]["wp_03"] = {"pose": {"x": 3.0, "y": 0.0, "yaw": 0.0}, "dwell_sec": 1.0}
    trajectories = _trajectories_doc(
        trajectories={"loop_a": ["wp_01", "wp_02"], "loop_b": ["wp_03"]}
    )
    catalog = load_catalog(waypoints, trajectories)
    model = MissionModel(
        catalog,
        retry_count=2,
        retry_interval_sec=2.0,
        loop_delay_sec=5.0,
        home_return_battery_percent=30.0,
        obstacle_block_timeout_sec=10.0,
    )
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_succeeded(now=2.0)
    model.inspection_complete(now=3.0)
    model.accept_command("PAUSE", now=4.0)
    result = model.accept_command("START", trajectory_id="loop_b", now=5.0)
    assert result.accepted and result.result_code == "STARTED"
    state = model.state
    assert state.trajectory_id == "loop_b"
    assert state.waypoint_index == 0
    assert state.waypoint_id == "wp_03"


def test_goal_retry_then_fault_after_exhausting_retries(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_failed("NAV2_ABORTED", now=2.0)
    assert model.state.state == "PATROLLING"
    assert model.pending_goal is None
    model.advance(now=3.9)
    assert model.pending_goal is None
    model.advance(now=4.0)
    assert model.pending_goal == Goal("wp_01", {"x": 1.0, "y": 0.0, "yaw": 0.0})
    model.goal_failed("NAV2_ABORTED", now=4.5)
    assert model.pending_goal is None
    model.advance(now=6.5)
    assert model.pending_goal == Goal("wp_01", {"x": 1.0, "y": 0.0, "yaw": 0.0})
    model.goal_failed("NAV2_ABORTED", now=7.0)
    state = model.state
    assert state.state == "FAULT_NAVIGATION"
    assert state.error_code == "NAV2_ABORTED"
    assert model.pending_goal is None


def test_cancel_from_fault_navigation_returns_to_ready(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_failed("X", now=2.0)
    model.advance(now=4.0)
    model.goal_failed("X", now=4.0)
    model.advance(now=6.0)
    model.goal_failed("X", now=6.0)
    assert model.state.state == "FAULT_NAVIGATION"
    result = model.accept_command("CANCEL", now=7.0)
    assert result.accepted and model.state.state == "READY"


def test_return_command_from_fault_navigation(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_failed("X", now=2.0)
    model.advance(now=4.0)
    model.goal_failed("X", now=4.0)
    model.advance(now=6.0)
    model.goal_failed("X", now=6.0)
    assert model.state.state == "FAULT_NAVIGATION"
    result = model.accept_command("RETURN", now=7.0)
    assert result.accepted
    assert model.state.state == "RETURNING"
    assert model.pending_goal == Goal("wp_00", {"x": 0.0, "y": 0.0, "yaw": 0.0}, is_return=True)


def test_low_battery_triggers_return_and_arrival_resets_to_ready(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.observe_battery(25.0, now=2.0)
    state = model.state
    assert state.state == "RETURNING"
    assert model.pending_goal == Goal("wp_00", {"x": 0.0, "y": 0.0, "yaw": 0.0}, is_return=True)
    model.return_arrived(now=10.0)
    assert model.state.state == "READY"
    assert model.pending_goal is None


def test_resume_redirects_to_return_when_battery_low(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.accept_command("PAUSE", now=2.0)
    model.observe_battery(25.0, now=2.5)
    result = model.accept_command("RESUME", now=3.0)
    assert result.accepted and result.result_code == "RETURNING_INSTEAD"
    assert model.state.state == "RETURNING"


def test_return_command_from_paused(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.accept_command("PAUSE", now=2.0)
    result = model.accept_command("RETURN", now=3.0)
    assert result.accepted and model.state.state == "RETURNING"


def test_cancel_returns_to_ready_and_clears_progress(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    result = model.accept_command("CANCEL", now=2.0)
    assert result.accepted and result.result_code == "CANCELLED"
    state = model.state
    assert state.state == "READY"
    assert state.trajectory_id == ""
    assert state.waypoint_index == -1
    assert model.pending_goal is None


def test_cancel_rejected_when_nothing_to_cancel(model):
    model.observe_system_ready(True, now=0.0)
    result = model.accept_command("CANCEL", now=1.0)
    assert not result.accepted and result.result_code == "INVALID_STATE"


def test_safety_latch_preserves_waypoint_until_explicit_resume(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    assert model.pending_goal is not None
    model.observe_safety("ESTOP_LATCHED", latched=True, now=2.0)
    assert model.pending_goal is None
    model.observe_safety("NORMAL", latched=False, now=3.0)
    assert model.pending_goal is None
    model.accept_command("RESUME", now=4.0)
    assert model.pending_goal == Goal("wp_01", {"x": 1.0, "y": 0.0, "yaw": 0.0})


def test_persistent_obstacle_fails_goal_after_timeout(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.observe_safety("STOPPED", latched=False, now=2.0)
    model.observe_safety("STOPPED", latched=False, now=8.0)
    assert model.state.state == "PATROLLING"
    model.observe_safety("STOPPED", latched=False, now=12.0)
    assert model.state.state == "PATROLLING"
    assert model.pending_goal is None
    model.advance(now=14.0)
    assert model.pending_goal == Goal("wp_01", {"x": 1.0, "y": 0.0, "yaw": 0.0})


def test_start_resumes_patrol_from_fault_navigation(catalog):
    """관리자 확인 없이도 START를 다시 보내면 FAULT_NAVIGATION에서 순찰을 재개할 수 있다."""
    model = MissionModel(
        catalog,
        retry_count=0,
        retry_interval_sec=2.0,
        loop_delay_sec=5.0,
        home_return_battery_percent=30.0,
        obstacle_block_timeout_sec=10.0,
    )
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.observe_safety("STOPPED", latched=False, now=2.0)
    model.observe_safety("STOPPED", latched=False, now=13.0)
    assert model.state.state == "FAULT_NAVIGATION"
    assert model.state.error_code == "OBSTACLE_BLOCKED"

    result = model.accept_command("START", trajectory_id="loop_a", now=14.0)
    assert result.accepted
    assert result.result_code == "STARTED"
    assert model.state.state == "PATROLLING"


def test_persistent_obstacle_during_return_sets_error_without_fault(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.accept_command("RETURN", now=2.0)
    model.observe_safety("STOPPED", latched=False, now=3.0)
    model.observe_safety("STOPPED", latched=False, now=14.0)
    state = model.state
    assert state.state == "RETURNING"
    assert state.error_code == "RETURN_BLOCKED"
    assert model.pending_goal is None


def test_clock_cannot_move_backwards(model):
    model.observe_system_ready(True, now=5.0)
    with pytest.raises(ValueError):
        model.observe_system_ready(True, now=4.0)


def test_unknown_command_is_rejected(model):
    result = model.accept_command("EXPLODE", now=0.0)
    assert not result.accepted and result.current_state == "SELF_CHECK"


def test_shutdown_clears_pending_goal(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.shutdown(now=2.0)
    assert model.state.state == "SHUTDOWN"
    assert model.pending_goal is None


def test_readiness_loss_revokes_ready_and_blocks_start(model):
    model.observe_system_ready(True, now=0.0)
    model.observe_system_ready(False, now=1.0)
    assert model.state.state == "SELF_CHECK"
    assert not model.accept_command("START", trajectory_id="loop_a", now=2.0).accepted


def test_estop_release_requires_explicit_mission_resume(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.observe_safety("ESTOP_LATCHED", latched=True, now=2.0)
    assert model.state.state == "PAUSED" and model.pending_goal is None
    model.observe_safety("NORMAL", latched=False, now=3.0)
    assert model.pending_goal is None
    assert model.accept_command("RESUME", now=4.0).accepted
    assert model.pending_goal.waypoint_id == "wp_01"


def test_return_can_be_paused_resumed_and_cancelled(model):
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    assert model.accept_command("RETURN", now=2.0).accepted
    assert model.accept_command("PAUSE", now=3.0).accepted
    assert model.pending_goal is None
    assert model.accept_command("RESUME", now=4.0).accepted
    assert model.pending_goal.waypoint_id == "wp_00"
    assert model.accept_command("CANCEL", now=5.0).accepted
    assert model.pending_goal is None and model.state.state == "READY"


def test_missing_home_never_fabricates_return_destination(model):
    from dataclasses import replace

    model._catalog = replace(model._catalog, home_waypoint=None)
    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    assert model.accept_command("RETURN", now=2.0).result_code == "HOME_NOT_CONFIGURED"
    model.observe_battery(10.0, now=3.0)
    assert model.pending_goal is None and model.state.state == "FAULT_NAVIGATION"


@pytest.mark.parametrize("value", [float("nan"), float("inf")])
def test_nonfinite_dwell_is_rejected(value):
    doc = _waypoints_doc()
    doc["waypoints"]["wp_01"]["dwell_sec"] = value
    with pytest.raises(ValueError):
        load_catalog(doc, _trajectories_doc())


def test_missing_nav2_server_clears_sent_goal_and_schedules_retry(model):
    from types import SimpleNamespace
    from unity_mission.mission_manager import MissionManager

    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    goal = model.pending_goal
    node = SimpleNamespace(
        _nav_client=SimpleNamespace(server_is_ready=lambda: False),
        _sent_goal=goal,
        _model=model,
        _now=lambda: 2.0,
        get_logger=lambda: SimpleNamespace(error=lambda *args: None),
    )
    MissionManager._send_nav2_goal(node, goal)
    assert node._sent_goal is None and model.pending_goal is None
    model.advance(now=4.1)
    assert model.pending_goal == goal


def test_inspection_timer_advances_only_after_dwell(model):
    from types import MethodType, SimpleNamespace
    from unity_mission.mission_manager import MissionManager

    model.observe_system_ready(True, now=0.0)
    model.accept_command("START", trajectory_id="loop_a", now=1.0)
    model.goal_succeeded(now=2.0)
    clock = [2.0]
    node = SimpleNamespace(
        _now=lambda: clock[0],
        _model=model,
        _nav_pending=False,
        _nav_pending_since=None,
        _readiness_seen=2.0,
        _readiness_timeout=10.0,
        _battery_required=False,
        _inspection_started=None,
        _detour=SimpleNamespace(tick=lambda: None),
        _sync_goal=lambda: None,
        _publish_state=lambda: None,
    )
    node.notify_inspection_complete = MethodType(MissionManager.notify_inspection_complete, node)
    MissionManager._on_timer(node)
    clock[0] = 4.9
    MissionManager._on_timer(node)
    assert model.state.state == "INSPECTING"
    clock[0] = 5.1
    MissionManager._on_timer(node)
    assert model.pending_goal.waypoint_id == "wp_02"
