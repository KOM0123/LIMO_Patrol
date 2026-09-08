"""Check UI bindings against generated types without widgets or ROS nodes."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
from rosidl_runtime_py.utilities import get_message, get_service
import yaml


@pytest.fixture
def contract():
    share = Path(get_package_share_directory('unity_ui'))
    path = share / 'config' / 'ui_contract.yaml'
    source = Path(__file__).resolve().parents[1] / 'config' / path.name
    assert path.read_bytes() == source.read_bytes()
    return yaml.safe_load(path.read_text())


def action(contract, name):
    return next(item for item in contract['actions'] if item['id'] == name)


@pytest.mark.parametrize('name,command', [
    ('start', 'START'), ('pause', 'PAUSE'), ('resume', 'RESUME'),
    ('return', 'RETURN'), ('cancel', 'CANCEL'),
])
def test_mission_buttons_use_existing_service(contract, name, command):
    button = action(contract, name)
    assert button['endpoint'] == '/unity/mission/command'
    assert button['type'] == 'unity_interfaces/srv/MissionCommand'
    assert button['fixed'] == {'command': command}


def test_request_fields_match_generated_services(contract):
    for button in contract['actions']:
        if button['kind'] != 'service_request':
            continue
        service = get_service(button['type'])
        fields = set(service.Request.get_fields_and_field_types())
        bound = (set(button['fixed']) | set(button['user_fields'])
                 | set(button['bridge_fields']))
        assert bound <= fields
        assert {'command_id', 'actor', 'stamp'} <= bound
        # trajectory_id is unused except START; its wire default is empty.
        assert fields - bound <= {'trajectory_id'}
        response = service.Response.get_fields_and_field_types()
        assert set(response) == {
            'accepted', 'command_id', 'result_code', 'message',
            'current_state', 'stamp',
        }


def test_panel_fields_exist_in_installed_message_types(contract):
    for panel in contract['panels']:
        if panel['type'] is None:
            assert panel['binding_status'] == 'pending'
            continue
        message = get_message(panel['type'])()
        for field_path in panel['fields']:
            value = message
            for field in field_path.split('.'):
                assert field in value.get_fields_and_field_types()
                value = getattr(value, field)


def test_estop_has_no_confirmation_and_release_is_separate(contract):
    stop = action(contract, 'estop')
    release = action(contract, 'release')
    assert stop['screens'] == ['robot', 'admin']
    assert stop['confirmation'] is False
    assert stop['fixed'] == {'activate': True}
    assert release['endpoint'] == '/unity/safety/release'
    assert release['role'] == 'administrator'
    assert release['confirmation'] is True
    assert 'acknowledgement' in release['user_fields']


def test_no_ui_action_commands_base_or_event_response_executor(contract):
    for button in contract['actions']:
        assert button['endpoint'] != '/cmd_vel'
        assert 'execute_event_step' not in (button['endpoint'] or '')
        assert '/cmd_vel_final' not in (button['endpoint'] or '')
    assert contract['bridge_host'] == 'limo'
    assert not contract['screens']['admin']['owns_robot_control']
    assert not contract['screens']['robot']['admin_network_required']


def test_manual_is_deferred_deadman_and_differential_only(contract):
    manual = action(contract, 'manual')
    assert manual['kind'] == 'planned_bridge_stream'
    assert manual['type'] == 'geometry_msgs/msg/TwistStamped'
    assert manual['allowed_axes'] == ['linear.x', 'angular.z']
    assert manual['deadman'] is True
    assert manual['speed_values'] is None
    assert manual['timeout_policy'] == 'valid_autonomous_else_stop'


def test_unknown_data_and_accepted_response_are_not_success(contract):
    assert contract['runtime_enabled'] is False
    assert contract['kind'] == 'ui_contract_not_runtime_config'
    rules = contract['result_rules']
    assert rules['accepted_is_completion'] is False
    assert rules['retry_same_payload_same_command_id'] is True
    assert rules['replay_requests_after_reconnect'] is False
    assert rules['raw_actor_is_authentication'] is False
    assert 'UNCONFIRMED' in contract['command_display_states']
    assert all(panel['missing'] for panel in contract['panels'])
    battery = next(p for p in contract['panels']
                   if p['id'] == 'battery_and_base')
    assert battery['battery_percent'] is None


def test_local_actions_and_unbound_calls_do_not_send_ros_commands(contract):
    for button in contract['actions']:
        if button['kind'] in ('local_view_action', 'unbound'):
            assert button['endpoint'] is None
            assert button['type'] is None


def test_call_admin_publishes_audio_event(contract):
    # 2026-09-04: call_admin reuses AudioEvent instead of a new service (C-06).
    call_admin = action(contract, 'call_admin')
    assert call_admin['kind'] == 'topic_publish'
    assert call_admin['endpoint'] == '/unity/audio/event'
    assert call_admin['type'] == 'unity_interfaces/msg/AudioEvent'
    assert call_admin['fixed']['event_code'] == 'ADMIN_CALL'
    message = get_message(call_admin['type'])()
    fields = message.get_fields_and_field_types()
    assert set(call_admin['fixed']) <= set(fields)


def test_event_statuses_and_active_map_filter(contract):
    assert set(contract['event_statuses']) == {
        'ACTIVE', 'ACKNOWLEDGED', 'IN_PROGRESS', 'CLEARED', 'FALSE_POSITIVE',
    }
    assert contract['hidden_from_active_map'] == ['CLEARED', 'FALSE_POSITIVE']
    assert action(contract, 'event_status')['user_fields'] == [
        'event_id', 'target_status', 'note',
    ]
