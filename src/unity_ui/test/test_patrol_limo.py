"""Unit tests for patrol_limo.py - fake self, no real rclpy Node/executor,
matching the pattern used throughout this repo (e.g. unity_navigation's
test_keepout_adapter.py)."""

import threading
from types import SimpleNamespace

import pytest
from builtin_interfaces.msg import Time

import patrol_limo
from patrol_limo import MissionConfigError, PatrolLimo, resolve_catalog_path


class FakeFuture:
    """Simulates rclpy's Future: add_done_callback fires immediately,
    result() returns whatever the test configured."""

    def __init__(self, result=None):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


def make_node(service_ready=True, response=None):
    client = SimpleNamespace(
        wait_for_service=lambda timeout_sec: service_ready,
        call_async=lambda request: FakeFuture(response),
    )
    node = SimpleNamespace(
        client=client, lock=threading.Lock(), _sequence=0,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: Time())),
        get_logger=lambda: SimpleNamespace(warning=lambda *_: None),
    )
    return node


def accepted_response(**overrides):
    fields = dict(accepted=True, message='', result_code='OK',
                 current_state='PATROLLING')
    fields.update(overrides)
    return SimpleNamespace(**fields)


def test_call_rejects_when_service_unavailable():
    node = make_node(service_ready=False)
    with pytest.raises(MissionConfigError, match='연결할 수 없습니다'):
        PatrolLimo._call(node, 'START', 'loop-1')


def test_call_raises_when_response_not_accepted():
    node = make_node(response=accepted_response(accepted=False, message='NOPE'))
    with pytest.raises(MissionConfigError, match='NOPE'):
        PatrolLimo._call(node, 'START', 'loop-1')


def test_call_raises_when_response_is_none():
    node = make_node(response=None)
    with pytest.raises(MissionConfigError, match='응답을 받지 못했습니다'):
        PatrolLimo._call(node, 'START', 'loop-1')


def test_call_returns_response_on_success():
    response = accepted_response()
    node = make_node(response=response)
    assert PatrolLimo._call(node, 'START', 'loop-1') is response


def test_start_trajectory_calls_start_with_string_id():
    calls = []
    node = make_node(response=accepted_response())
    node._call = lambda command, trajectory_id='': calls.append(
        (command, trajectory_id)) or accepted_response()
    PatrolLimo.start_trajectory(node, 42)
    assert calls == [('START', '42')]


def test_cancel_swallows_mission_config_error():
    node = make_node()
    logged = []
    node.get_logger = lambda: SimpleNamespace(
        warning=lambda message: logged.append(message))
    node._call = lambda *a, **k: (_ for _ in ()).throw(
        MissionConfigError('mission_manager 서비스에 연결할 수 없습니다.'))
    PatrolLimo.cancel(node)  # must not raise
    assert logged and 'CANCEL 요청 실패' in logged[0]


def test_status_returns_a_copy_of_internal_state():
    node = SimpleNamespace(lock=threading.Lock(),
                           _state={'state': 'READY', 'trajectory_id': ''})
    status = PatrolLimo.status(node)
    assert status == node._state
    status['state'] = 'MUTATED'
    assert node._state['state'] == 'READY'  # copy, not a live reference


def test_on_state_stores_all_fields():
    node = SimpleNamespace(lock=threading.Lock(), _state={})
    message = SimpleNamespace(
        state='PATROLLING', trajectory_id='loop-1', waypoint_index=2,
        waypoint_id='wp-3', completed_loops=1, error_code='', message='')
    PatrolLimo._on_state(node, message)
    assert node._state == {
        'state': 'PATROLLING', 'trajectory_id': 'loop-1', 'waypoint_index': 2,
        'waypoint_id': 'wp-3', 'completed_loops': 1, 'error_code': '',
        'message': '',
    }


def test_catalog_reports_error_when_not_loaded():
    node = SimpleNamespace(_catalog=None, _catalog_error='waypoint_file/trajectory_file not configured')
    assert PatrolLimo.catalog(node) == {
        'map_id': '', 'map_version': '', 'trajectories': [],
        'waypoints': {}, 'routes': {},
        'error': 'waypoint_file/trajectory_file not configured'}


def test_catalog_includes_waypoint_poses_and_ordered_routes_when_loaded():
    fake_catalog = SimpleNamespace(
        map_id='map-a', map_version='2',
        waypoints={
            'wp-1': {'pose': {'x': 1.0, 'y': 2.0, 'yaw': 0.5}},
            'wp-2': {'pose': {'x': 3.0, 'y': 4.0, 'yaw': -0.5}},
        },
        trajectories={'inside': ['wp-1', 'wp-2'], 'outside': ['wp-2']})
    node = SimpleNamespace(_catalog=fake_catalog, _catalog_error='')
    assert PatrolLimo.catalog(node) == {
        'map_id': 'map-a', 'map_version': '2',
        'trajectories': ['inside', 'outside'],
        'waypoints': {
            'wp-1': {'x': 1.0, 'y': 2.0, 'yaw': 0.5},
            'wp-2': {'x': 3.0, 'y': 4.0, 'yaw': -0.5},
        },
        'routes': {'inside': ['wp-1', 'wp-2'], 'outside': ['wp-2']},
        'error': '',
    }


def test_resolve_catalog_path_supports_package_uri(monkeypatch):
    monkeypatch.setattr(
        patrol_limo, 'get_package_share_directory',
        lambda package_name: f'/opt/ros/share/{package_name}')
    assert resolve_catalog_path(
        'package://unity_navigation/waypoints/waypoints.filled.yaml') == (
            '/opt/ros/share/unity_navigation/waypoints/waypoints.filled.yaml')


def test_resolve_catalog_path_rejects_incomplete_package_uri():
    with pytest.raises(MissionConfigError, match='invalid package URI'):
        resolve_catalog_path('package://unity_navigation')


def test_load_catalog_records_error_for_missing_files(tmp_path):
    node = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=''),
        _catalog=None, _catalog_error='')
    PatrolLimo._load_catalog(node)
    assert node._catalog is None
    assert 'not configured' in node._catalog_error


def test_load_catalog_loads_a_real_matching_pair(tmp_path):
    waypoints = tmp_path / 'waypoints.yaml'
    trajectories = tmp_path / 'trajectories.yaml'
    waypoints.write_text(
        'schema_version: 1\nkind: waypoint_template\nmap_id: "m"\n'
        'map_version: "1"\nframe_id: map\nhome_waypoint: null\n'
        'waypoints:\n  wp1: {pose: {x: 0.0, y: 0.0, yaw: 0.0}}\n')
    trajectories.write_text(
        'schema_version: 1\nkind: trajectory_template\nmap_id: "m"\n'
        'map_version: "1"\nframe_id: map\ntrajectories:\n  loop: [wp1]\n')
    params = {'waypoint_file': str(waypoints), 'trajectory_file': str(trajectories)}
    node = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=params[name]),
        _catalog=None, _catalog_error='')
    PatrolLimo._load_catalog(node)
    assert node._catalog is not None
    assert PatrolLimo.catalog(node) == {
        'map_id': 'm', 'map_version': '1', 'trajectories': ['loop'],
        'waypoints': {'wp1': {'x': 0.0, 'y': 0.0, 'yaw': 0.0}},
        'routes': {'loop': ['wp1']}, 'error': ''}
