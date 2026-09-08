"""Exercise actual isolated files; never use a robot or operational root."""

import copy
from concurrent.futures import ThreadPoolExecutor
import json
import os

import pytest
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import Event, EventResponseState

from unity_event import file_log
from unity_event.file_log import (
    EVENT, FileLogStore, LogError, read_image, read_log, RESPONSE,
    validate_record,
)


@pytest.fixture
def event():
    return message_to_ordereddict(Event(
        event_id='event-1', event_type='liquid', status='ACTIVE',
        confidence=1.0))


def pending(event):
    return dict(event=event, evidence_state='PENDING', map_id=None,
                map_version=None, actor='', note='', source_sessions=[])


def system_payload():
    return dict(component='test', severity='INFO', code='TEST', message='시험')


def test_message_shapes_match_generated_interfaces():
    assert set(EVENT) == set(Event.get_fields_and_field_types())
    assert set(RESPONSE) == set(
        EventResponseState.get_fields_and_field_types())


def test_save_images_and_log_then_reload_after_restart(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        first = writer.save_event(
            event, b'encoded original', b'encoded result',
            ros_time_ns=50, actor='tester')
    restored = read_log(tmp_path)
    assert restored.complete
    assert restored.records == [first]
    saved = first['payload']['event']
    assert first['payload']['evidence_state'] == 'COMMITTED'
    assert (read_image(tmp_path, saved['original_image_path']) ==
            b'encoded original')
    assert (read_image(tmp_path, saved['annotated_image_path']) ==
            b'encoded result')
    assert not list(tmp_path.rglob('.pending-*'))
    with FileLogStore(tmp_path) as writer:
        payload = copy.deepcopy(first['payload'])
        payload['event']['status'] = 'CLEARED'
        second = writer.append('event_snapshot', payload, ros_time_ns=1)
    assert first['log_id'] == second['log_id']
    assert second['sequence'] == 2
    assert len(read_log(tmp_path).records) == 2


def test_idempotent_retry_and_conflicting_record_id(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        record = writer.append('event_snapshot', pending(event),
                               record_id='same')
        assert writer.append('event_snapshot', pending(event),
                             record_id='same') == record
        changed = pending(event)
        changed['note'] = 'different'
        with pytest.raises(LogError, match='reused'):
            writer.append('event_snapshot', changed, record_id='same')
    assert len(read_log(tmp_path).records) == 1


def test_only_one_cooperating_writer_and_close_releases_lock(tmp_path):
    with FileLogStore(tmp_path):
        with pytest.raises(BlockingIOError):
            FileLogStore(tmp_path)
    with FileLogStore(tmp_path) as writer:
        writer.append('system_message', system_payload())
    with pytest.raises(LogError, match='unavailable'):
        writer.append('system_message', system_payload())


def test_same_writer_serializes_threads(tmp_path):
    with FileLogStore(tmp_path) as writer:
        with ThreadPoolExecutor(max_workers=4) as pool:
            records = list(pool.map(
                lambda _: writer.append('system_message', system_payload()),
                range(20)))
    assert sorted(item['sequence'] for item in records) == list(range(1, 21))
    replay = read_log(tmp_path, 'system_message')
    assert replay.complete and len(replay.records) == 20


def test_missing_root_and_logs_are_not_created_by_reader(tmp_path):
    missing = tmp_path / 'not-configured'
    assert not read_log(missing).loaded
    assert not missing.exists()
    assert not read_log(tmp_path).complete
    assert list(tmp_path.iterdir()) == []
    with pytest.raises(FileNotFoundError):
        FileLogStore(missing)
    with pytest.raises(LogError):
        FileLogStore('relative-root')


def test_empty_existing_log_is_distinct_from_missing_log(tmp_path):
    (tmp_path / 'logs').mkdir()
    (tmp_path / 'logs/events.jsonl').touch()
    result = read_log(tmp_path)
    assert result.complete and result.records == []


def test_incomplete_tail_retains_prefix_and_refuses_append(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        writer.append('event_snapshot', pending(event))
    path = tmp_path / 'logs/events.jsonl'
    with path.open('ab') as stream:
        stream.write(b'{"interrupted":')
    before = path.read_bytes()
    result = read_log(tmp_path)
    assert len(result.records) == 1 and not result.complete
    assert 'incomplete last line' in result.issues[0]
    with FileLogStore(tmp_path) as writer:
        with pytest.raises(LogError, match='recovery'):
            writer.append('event_snapshot', pending(event))
    assert path.read_bytes() == before


@pytest.mark.parametrize('mutation', [
    'version', 'sequence', 'identity', 'duplicate', 'json_key', 'utf8'])
def test_damaged_records_retain_valid_prefix(tmp_path, event, mutation):
    with FileLogStore(tmp_path) as writer:
        first = writer.append('event_snapshot', pending(event))
    second = copy.deepcopy(first)
    second.update(sequence=2, record_id='new')
    if mutation == 'version':
        second['schema_version'] = 99
    elif mutation == 'sequence':
        second['sequence'] = 4
    elif mutation == 'identity':
        second['log_id'] = 'other-log'
    elif mutation == 'duplicate':
        second['record_id'] = first['record_id']
    encoded = json.dumps(second).encode() + b'\n'
    if mutation == 'json_key':
        encoded = b'{"schema_version":1,' + encoded[1:]
    elif mutation == 'utf8':
        encoded = b'\xff\n'
    path = tmp_path / 'logs/events.jsonl'
    with path.open('ab') as stream:
        stream.write(encoded)
    before = path.read_bytes()
    result = read_log(tmp_path)
    assert not result.complete and result.records == [first]
    assert path.read_bytes() == before


def test_identical_duplicate_record_is_read_only_deduplicated(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        first = writer.append('event_snapshot', pending(event))
    path = tmp_path / 'logs/events.jsonl'
    with path.open('ab') as stream:
        stream.write(json.dumps(first).encode() + b'\n')
    assert read_log(tmp_path).complete
    assert read_log(tmp_path).records == [first]
    with FileLogStore(tmp_path) as writer:
        assert writer.append('event_snapshot', pending(event))['sequence'] == 2


@pytest.mark.parametrize('path', [
    '/etc/passwd', '../escape.jpg', 'events/../../escape', 'a//b', 'a/./b',
    'a\\b', 'nul\x00file'])
def test_image_paths_cannot_escape_root(tmp_path, path):
    with pytest.raises(LogError):
        read_image(tmp_path, path)


def test_symlink_parents_and_leaf_and_hardlinks_are_rejected(tmp_path):
    outside = tmp_path / 'outside'
    outside.mkdir()
    secret = outside / 'private'
    secret.write_bytes(b'unchanged')
    root = tmp_path / 'root'
    root.mkdir()
    (root / 'logs').symlink_to(outside, target_is_directory=True)
    (root / 'leaf').symlink_to(secret)
    os.link(secret, root / 'hardlink')
    for reference in ('leaf', 'hardlink', 'logs/private'):
        with pytest.raises((OSError, LogError)):
            read_image(root, reference)
    with FileLogStore(root) as writer:
        with pytest.raises(LogError):
            writer.append('system_message', system_payload())
    assert secret.read_bytes() == b'unchanged'
    assert sorted(item.name for item in outside.iterdir()) == ['private']


def test_evidence_cannot_be_committed_without_both_files(tmp_path, event):
    payload = pending(event)
    payload['evidence_state'] = 'COMMITTED'
    with FileLogStore(tmp_path) as writer:
        with pytest.raises(LogError):
            writer.append('event_snapshot', payload)
        event['original_image_path'] = 'events/missing.jpg'
        event['annotated_image_path'] = 'events/missing-result.jpg'
        with pytest.raises(FileNotFoundError):
            writer.append('event_snapshot', payload)
    assert not read_log(tmp_path).loaded


@pytest.mark.parametrize('field,value', [
    ('status', 'UNKNOWN'), ('scenario_id', 7), ('confidence', float('nan')),
    ('confidence', 2.0), ('location_valid', 1),
])
def test_invalid_events_create_no_files(tmp_path, event, field, value):
    event[field] = value
    with FileLogStore(tmp_path) as writer:
        with pytest.raises(ValueError):
            writer.save_event(event, b'image', b'result')
    assert sorted(path.name for path in tmp_path.iterdir()) == ['.writer.lock']


def test_save_failure_leaves_no_success_record(tmp_path, event, monkeypatch):
    original = file_log._Root.write_new

    def fail_second(root, relative, data):
        if relative.endswith('annotated.jpg'):
            raise OSError('simulated disk full')
        return original(root, relative, data)

    monkeypatch.setattr(file_log._Root, 'write_new', fail_second)
    with FileLogStore(tmp_path) as writer:
        with pytest.raises(OSError):
            writer.save_event(event, b'image', b'result')
    assert not read_log(tmp_path).loaded
    assert len(list(tmp_path.rglob('original.jpg'))) == 1  # Recovery pending.


def test_fsync_failure_is_uncertain_and_latches_writer(tmp_path, monkeypatch):
    original = file_log.os.fsync

    def fail_log(fd):
        if os.readlink(f'/proc/self/fd/{fd}').endswith('system.jsonl'):
            raise OSError('simulated fsync failure')
        return original(fd)

    with FileLogStore(tmp_path) as writer:
        monkeypatch.setattr(file_log.os, 'fsync', fail_log)
        with pytest.raises(OSError):
            writer.append('system_message', system_payload())
        assert writer.failed
        with pytest.raises(LogError, match='unavailable'):
            writer.append('system_message', system_payload())


def test_new_image_write_never_overwrites_existing_file(tmp_path):
    root = file_log._Root(tmp_path)
    try:
        root.write_new('events/original.jpg', b'first')
        with pytest.raises(FileExistsError):
            root.write_new('events/original.jpg', b'second')
    finally:
        root.close()
    assert read_image(tmp_path, 'events/original.jpg') == b'first'
    assert not list(tmp_path.rglob('.pending-*'))


def test_size_limits_and_nonfinite_metadata_are_rejected(tmp_path, event):
    with FileLogStore(tmp_path, max_line_bytes=64) as writer:
        with pytest.raises(LogError, match='size'):
            writer.append('event_snapshot', pending(event))
    assert not read_log(tmp_path).loaded
    with FileLogStore(tmp_path) as writer:
        record = writer.append('event_snapshot', pending(event))
    record['payload']['source_sessions'] = [{'invalid': float('inf')}]
    with pytest.raises(LogError):
        validate_record(record)
    assert not read_log(tmp_path, max_line_bytes=64).complete


def test_response_and_sync_records_remain_separate_from_events(tmp_path):
    state = message_to_ordereddict(EventResponseState(
        command_id='command-1', event_id='event-1', scenario_id=1))
    with FileLogStore(tmp_path) as writer:
        writer.append('response_snapshot',
                      dict(request={'command_id': 'command-1'}, state=state))
        writer.append('sync_update', dict(message_id='message-1',
                      source_log_id='source-1', source_sequence=1,
                      sync_state='ACKNOWLEDGED'))
    assert not read_log(tmp_path).loaded
    assert read_log(tmp_path, 'response_snapshot').complete
    assert read_log(tmp_path, 'sync_update').complete
