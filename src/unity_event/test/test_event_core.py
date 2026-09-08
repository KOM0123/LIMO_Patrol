"""Event processing with message-shaped inputs and temporary files."""

import copy
import json

import pytest
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import LocalizedDetection
from unity_interfaces.srv import SetEventStatus

from unity_event.event_core import EventProcessor, LOCALIZED
from unity_event.file_log import read_log, STATUS_COMMAND


@pytest.fixture
def detection():
    value = LocalizedDetection(class_id='liquid', confidence=0.9,
                               location_valid=True, location_quality='DEPTH')
    value.header.frame_id = 'map'
    value.header.stamp.sec = 1
    value.detection.source_header.frame_id = 'camera_color_optical_frame'
    value.detection.source_header.stamp.sec = 1
    value.map_position.x = 2.0
    return message_to_ordereddict(value)


def processor(root):
    # Explicit fixture values, not operational thresholds or trained classes.
    return EventProcessor(root, class_scenarios={'liquid': 1, 'tool': 2},
                          dedup_radius_m=0.5, dedup_window_ns=1000)


def register(core, detection, **changes):
    args = dict(confirmed=True, source_stream='camera', source_session_id='s1',
                image_header=detection['detection']['source_header'],
                original_jpeg=b'original', annotated_jpeg=b'annotated',
                clock_epoch='boot1', received_at_ns=100,
                ros_time_ns=2000000000,
                map_id='floor', map_version='v1')
    args.update(changes)
    return core.register(detection, **args)


def next_frame(detection, number=1):
    value = copy.deepcopy(detection)
    value['header']['stamp']['nanosec'] = number
    value['detection']['source_header']['stamp']['nanosec'] = number
    return value


def command(eid, status='CLEARED', cid='command-1'):
    value = SetEventStatus.Request(
        command_id=cid, event_id=eid, target_status=status,
        actor='verified-admin', note='확인 완료')
    return message_to_ordereddict(value)


def test_schemas_match_generated_interfaces():
    assert set(LOCALIZED) == set(
        LocalizedDetection.get_fields_and_field_types())
    assert set(STATUS_COMMAND) == set(
        SetEventStatus.Request.get_fields_and_field_types())


def test_identity_reservation_does_not_save_before_stop(tmp_path, detection):
    with processor(tmp_path) as core:
        eid = core.reserve_event_id(
            detection, map_id='floor', map_version='v1',
            clock_epoch='boot1', received_at_ns=100)
        assert not core.events
        assert not read_log(tmp_path).loaded
        saved = register(core, detection, reserved_event_id=eid)
        assert saved.accepted and saved.event['event_id'] == eid
        next_detection = next_frame(detection)
        same = core.reserve_event_id(
            next_detection, map_id='floor', map_version='v1',
            clock_epoch='boot1', received_at_ns=101)
        assert same == eid


def test_reservation_conflict_cannot_switch_stop_event(tmp_path, detection):
    with processor(tmp_path) as core:
        register(core, detection)
        result = register(core, next_frame(detection), reserved_event_id='other')
        assert not result.accepted and result.code == 'RESERVATION_CONFLICT'
        assert len(read_log(tmp_path).records) == 1


def test_confirmed_event_stores_photos_and_full_snapshot(tmp_path, detection):
    with processor(tmp_path) as core:
        result = register(core, detection,
                          trajectory_id='route', waypoint_id='wp')
        assert result.accepted and result.code == 'CREATED'
        event = result.event
        assert event['scenario_id'] == 1 and event['status'] == 'ACTIVE'
        assert event['trajectory_id'] == 'route'
        assert event['waypoint_id'] == 'wp'
        assert not event['robot_pose_valid']
        image = tmp_path / event['original_image_path']
        assert image.read_bytes() == b'original'
        result.event['status'] = 'FALSE_POSITIVE'
        assert core.events[event['event_id']]['event']['status'] == 'ACTIVE'
    replay = read_log(tmp_path)
    assert replay.complete and len(replay.records) == 1


def test_unconfirmed_and_unknown_classes_do_not_register(tmp_path, detection):
    with processor(tmp_path) as core:
        assert register(core, detection, confirmed=False).code == (
            'AWAITING_CONFIRMATION')
        detection['class_id'] = 'person'
        assert register(core, detection).code == 'INVALID_INPUT'
        assert not core.events
    assert not read_log(tmp_path).loaded


def test_duplicate_observation_is_not_counted_twice(tmp_path, detection):
    with processor(tmp_path) as core:
        first = register(core, detection)
        retry = register(core, detection, received_at_ns=101)
        assert retry.code == 'ALREADY_RECORDED'
        assert retry.event['event_id'] == first.event['event_id']
        assert len(retry.event['observations']) == 1
        changed = copy.deepcopy(detection)
        changed['confidence'] = 0.1
        assert register(core, changed).code == 'INVALID_INPUT'
    assert len(read_log(tmp_path).records) == 1


def test_spatial_repeat_does_not_resave_photos(tmp_path, detection):
    with processor(tmp_path) as core:
        first = register(core, detection)
        core.set_status(command(first.event['event_id'], 'ACKNOWLEDGED'),
                        authorized=True, ros_time_ns=2100000000)
        second = register(core, next_frame(detection), received_at_ns=200)
        assert second.code == 'MERGED'
        assert second.event['event_id'] == first.event['event_id']
        assert second.event['status'] == 'ACKNOWLEDGED'
        assert len(second.event['observations']) == 2
        assert second.event['first_seen'] == first.event['first_seen']
        assert second.event['last_seen']['nanosec'] == 1
        assert second.event['original_image_path'] == (
            first.event['original_image_path'])
    assert len(list(tmp_path.rglob('original.jpg'))) == 1


@pytest.mark.parametrize('change', [
    'far', 'expired', 'class', 'map', 'version',
    'unknown_position', 'unknown_map', 'epoch'])
def test_unrelated_observations_do_not_merge(tmp_path, detection, change):
    with processor(tmp_path) as core:
        first = register(core, detection)
        other = next_frame(detection)
        options = {'received_at_ns': 200}
        if change == 'far':
            other['map_position']['x'] = 10.0
        elif change == 'expired':
            options['received_at_ns'] = 1101
        elif change == 'class':
            other['class_id'] = 'tool'
        elif change == 'map':
            options['map_id'] = 'other-floor'
        elif change == 'version':
            options['map_version'] = 'v2'
        elif change == 'unknown_position':
            other['location_valid'] = False
        elif change == 'unknown_map':
            options['map_id'] = None
        else:
            options['clock_epoch'] = 'boot2'
        result = register(core, other, **options)
        assert result.code == 'CREATED'
        assert result.event['event_id'] != first.event['event_id']


def test_missing_location_is_recorded_not_dropped(tmp_path, detection):
    detection['location_valid'] = False
    detection['location_quality'] = 'UNAVAILABLE'
    detection['reason_code'] = 'DEPTH_MISSING'
    with processor(tmp_path) as core:
        result = register(core, detection)
        assert result.accepted and not result.event['location_valid']
    metadata = read_log(tmp_path).records[0]['payload']['source_sessions'][0]
    assert 'DEPTH_MISSING' in metadata['signature']


@pytest.mark.parametrize('status', ['CLEARED', 'FALSE_POSITIVE'])
def test_closed_event_reuses_id_with_new_photos(tmp_path, detection, status):
    with processor(tmp_path) as core:
        first = register(core, detection)
        request = command(first.event['event_id'], status)
        assert core.set_status(request, authorized=True,
                               ros_time_ns=3000000000).accepted
    # Reactivation is not limited by the short repeated-observation window.
    with processor(tmp_path) as core:
        repeated = register(core, next_frame(detection), received_at_ns=5000,
                            clock_epoch='boot2', original_jpeg=b'new evidence')
        assert repeated.code == 'REACTIVATED'
        assert repeated.event['event_id'] == first.event['event_id']
        assert repeated.event['status'] == 'ACTIVE'
        assert repeated.event['cleared_at'] == {'sec': 0, 'nanosec': 0}
        assert repeated.event['first_seen'] == first.event['first_seen']
        assert repeated.event['original_image_path'] != (
            first.event['original_image_path'])
        assert (tmp_path / first.event['original_image_path']).exists()
        retry = core.set_status(request, authorized=True,
                                ros_time_ns=4000000000)
        assert retry.code == 'ALREADY_APPLIED'
        current = core.events[first.event['event_id']]['event']
        assert current['status'] == 'ACTIVE'
    assert len(read_log(tmp_path).records) == 3


@pytest.mark.parametrize('status', [
    'ACTIVE', 'ACKNOWLEDGED', 'IN_PROGRESS', 'CLEARED', 'FALSE_POSITIVE'])
def test_status_change_is_atomic_and_persistent(tmp_path, detection, status):
    with processor(tmp_path) as core:
        eid = register(core, detection).event['event_id']
        request = command(eid, status)
        changed = core.set_status(request, authorized=True,
                                  ros_time_ns=3000000000)
        assert changed.accepted and changed.event['status'] == status
    replay = read_log(tmp_path)
    assert [record['schema_version'] for record in replay.records] == [1, 2]
    assert replay.records[-1]['payload']['status_command'] == request
    with processor(tmp_path) as core:
        retry = core.set_status(request, authorized=True,
                                ros_time_ns=4000000000)
        assert retry.code == 'ALREADY_APPLIED'
        altered = dict(request, target_status='IN_PROGRESS', note='different')
        conflict = core.set_status(altered, authorized=True,
                                   ros_time_ns=4000000000)
        assert conflict.code == 'INVALID_COMMAND'
    assert len(read_log(tmp_path).records) == 2


def test_unauthorized_unknown_and_invalid_status_requests(tmp_path, detection):
    with processor(tmp_path) as core:
        eid = register(core, detection).event['event_id']
        request = command(eid)
        assert core.set_status(request, authorized=False,
                               ros_time_ns=2).code == 'NOT_AUTHORIZED'
        assert core.set_status(command('missing'), authorized=True,
                               ros_time_ns=2).code == 'EVENT_NOT_FOUND'
        assert core.set_status(command(eid, 'INVALID'), authorized=True,
                               ros_time_ns=2).code == 'INVALID_COMMAND'
    assert len(read_log(tmp_path).records) == 1


def test_clock_rewind_and_image_mismatch_are_rejected(tmp_path, detection):
    with processor(tmp_path) as core:
        register(core, detection)
        assert register(core, next_frame(detection),
                        received_at_ns=99).code == 'INVALID_INPUT'
        header = copy.deepcopy(detection['detection']['source_header'])
        header['stamp']['sec'] = 999
        assert register(core, next_frame(detection),
                        image_header=header).code == 'INVALID_INPUT'
    assert len(read_log(tmp_path).records) == 1


def test_observation_session_identity_survives_restart(tmp_path, detection):
    with processor(tmp_path) as core:
        first = register(core, detection)
    with processor(tmp_path) as core:
        assert register(core, detection).code == 'ALREADY_RECORDED'
        new_session = register(core, detection, source_session_id='s2',
                               received_at_ns=200)
        assert new_session.code == 'MERGED'
        assert new_session.event['event_id'] == first.event['event_id']
        assert len(new_session.event['observations']) == 2


def test_ambiguous_spatial_matches_require_resolution(tmp_path, detection):
    with processor(tmp_path) as core:
        register(core, detection)
        second = next_frame(detection)
        second['map_position']['x'] = 2.8
        register(core, second, received_at_ns=200)
        middle = next_frame(detection, 2)
        middle['map_position']['x'] = 2.4
        result = register(core, middle, received_at_ns=300)
        assert result.code == 'AMBIGUOUS_MATCH'
    assert len(read_log(tmp_path).records) == 2


def test_store_failure_preserves_memory(tmp_path, detection, monkeypatch):
    with processor(tmp_path) as core:
        def fail(*args, **kwargs):
            raise OSError('disk full')

        monkeypatch.setattr(core.store, 'save_event', fail)
        result = register(core, detection)
        assert result.storage_fault and not result.accepted
        assert result.event is None and not core.events
        assert register(core, detection).code == 'UNAVAILABLE'
    assert not read_log(tmp_path).loaded
    diagnostic = read_log(tmp_path, 'system_message')
    assert diagnostic.records[0]['payload']['code'] == 'EVENT_STORAGE_FAILED'


def test_failed_status_write_preserves_state(tmp_path, detection, monkeypatch):
    with processor(tmp_path) as core:
        eid = register(core, detection).event['event_id']

        def fail(*args, **kwargs):
            raise OSError('both event and diagnostic writes fail')

        monkeypatch.setattr(core.store, 'append', fail)
        result = core.set_status(command(eid), authorized=True, ros_time_ns=2)
        assert result.storage_fault and not result.accepted
        assert 'diagnostic file unavailable' in result.message
        assert core.events[eid]['event']['status'] == 'ACTIVE'
    assert len(read_log(tmp_path).records) == 1


def test_corrupt_history_is_not_silently_ignored(tmp_path, detection):
    with processor(tmp_path) as core:
        register(core, detection)
    path = tmp_path / 'logs/events.jsonl'
    with path.open('ab') as stream:
        stream.write(b'broken\n')
    before = path.read_bytes()
    with pytest.raises(ValueError, match='recovery'):
        processor(tmp_path)
    assert path.read_bytes() == before


def test_v2_command_mismatch_is_invalid_history(tmp_path, detection):
    with processor(tmp_path) as core:
        eid = register(core, detection).event['event_id']
        core.set_status(command(eid), authorized=True, ros_time_ns=2)
    path = tmp_path / 'logs/events.jsonl'
    records = [json.loads(line) for line in path.read_text().splitlines()]
    records[-1]['payload']['status_command']['event_id'] = 'another-event'
    path.write_text(''.join(json.dumps(record) + '\n' for record in records))
    assert not read_log(tmp_path).complete
