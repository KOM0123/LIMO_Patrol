"""Validate static file-log contracts, not a writer or GUI replay engine."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml


def read_contract(package, relative):
    path = Path(get_package_share_directory(package)) / relative
    return yaml.safe_load(path.read_text())


@pytest.fixture
def contract():
    path = (Path(get_package_share_directory('unity_event')) /
            'config/file_log_contract.yaml')
    source = Path(__file__).resolve().parents[1] / 'config' / path.name
    assert source.read_bytes() == path.read_bytes()
    return yaml.safe_load(path.read_text())


def test_file_storage_is_declared_but_not_runtime_ready(contract):
    assert contract['storage_backend'] == 'jsonl_files'
    assert not contract['runtime_enabled']
    assert contract['encoding'] == 'utf-8'
    assert contract['write_mode'] == 'append_only_single_writer'
    assert contract['writer'] == 'unity_event_manager'
    assert contract['framing'].endswith('with_trailing_newline')


def test_record_identity_does_not_depend_on_clock(contract):
    assert set(contract['record_required_fields']) == {
        'schema_version', 'log_id', 'sequence', 'record_id', 'record_type',
        'recorded_at_utc', 'ros_time_ns', 'payload',
    }
    ordering = contract['ordering']
    assert ordering['key'] == ['log_id', 'sequence']
    assert not ordering['clock_is_ordering_key']
    assert ordering['sequence'].endswith('across_restarts')
    assert ordering['conflicting_duplicate'] == 'report_error_do_not_overwrite'


@pytest.mark.parametrize('record_type,file_key', [
    ('event_snapshot', 'events'), ('response_snapshot', 'responses'),
    ('sync_update', 'sync'), ('system_message', 'system'),
])
def test_records_map_to_distinct_jsonl_files(contract, record_type, file_key):
    record = contract['record_types'][record_type]
    assert record['file'] == file_key
    assert record['payload_required_fields']
    assert contract['files'][file_key] == f'logs/{file_key}.jsonl'
    assert len(set(contract['files'].values())) == 4


def test_event_snapshots_preserve_evidence_and_history(contract):
    event = contract['record_types']['event_snapshot']
    assert event['snapshot'] == 'complete_event_not_patch'
    assert event['event_fields'] == 'all_fields_of_unity_interfaces/msg/Event'
    assert event['evidence_states'] == ['PENDING', 'COMMITTED', 'FAILED']
    assert contract['gui_loading']['historical_records_preserved']
    assert contract['gui_loading']['latest_event_key'] == 'event.event_id'


def test_durability_does_not_block_safety_or_repair_source(contract):
    value = contract['durability']
    assert not value['stop_waits_for_storage']
    assert value['success_after'] == (
        'images_finalized_then_record_append_flush_fsync')
    assert not value['automatic_repair_or_truncate']
    assert value['recovery_required_before_append_to_damaged_log']
    assert not contract['automatic_delete']
    assert not contract['rotation']['enabled']


def test_gui_history_is_not_live_health_or_replayed_commands(contract):
    gui = contract['gui_loading']
    assert not gui['loaded_history_is_live_health']
    assert not gui['loaded_history_replays_commands']
    assert not gui['reader_writes_source']
    assert gui['inactive_marker_statuses'] == ['CLEARED', 'FALSE_POSITIVE']


def test_gui_reports_missing_or_damaged_history(contract):
    gui = contract['gui_loading']
    assert gui['missing_file'] == 'display_not_loaded_not_confirmed_empty'
    assert gui['incomplete_last_line'] == 'defer_and_warn_never_modify_source'
    assert gui['invalid_record_or_version'] == (
        'report_error_mark_history_incomplete')
    assert gui['missing_image'] == 'show_missing_image_keep_event'


def test_deployment_and_inventory_reference_file_logs(contract):
    config = read_contract('unity_bringup', 'config/deployment.template.yaml')
    assert 'database' not in config['runtime_layout']
    for key, name in [('event_log', 'events'), ('response_log', 'responses'),
                      ('sync_log', 'sync'), ('system_log', 'system')]:
        assert config['runtime_layout'][key] == contract['files'][name]
    inventory = read_contract('unity_bringup', 'config/system_skeleton.yaml')
    storage = inventory['storage_contract']
    assert 'new_database_schema' not in storage
    assert storage['file_log_contract'] == (
        'unity_event/config/file_log_contract.yaml')


def test_ui_contract_agrees_with_startup_log_replay(contract):
    ui = read_contract('unity_ui', 'config/ui_contract.yaml')
    loading = ui['history_loading']
    assert loading['implementation'] == 'planned'
    assert not loading['replay_control_commands']
    assert loading['contract'] == 'unity_event/config/file_log_contract.yaml'
    for key in ['on_start', 'robot_source', 'admin_source']:
        assert loading[key] == contract['gui_loading'][key]
    assert loading['on_start'] == (
        'replay_saved_logs_then_follow_new_complete_records')
