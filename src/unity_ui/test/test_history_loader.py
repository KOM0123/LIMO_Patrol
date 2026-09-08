"""File-backed history loading without Qt, ROS nodes, or control messages."""

import copy
import json

import pytest
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import Event

from unity_event.file_log import FileLogStore, LogError
from unity_event.event_core import EventProcessor
from unity_ui.history_loader import HistoryLoader


@pytest.fixture
def event():
    value = Event(event_id='event-1', event_type='liquid', status='ACTIVE')
    value.header.frame_id = 'map'
    value.location_valid = True
    return message_to_ordereddict(value)


def test_gui_restart_restores_history_and_photos(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        first = writer.save_event(event, b'original', b'annotated')
        changed = copy.deepcopy(first['payload'])
        changed['event']['status'] = 'CLEARED'
        writer.append('event_snapshot', changed)
    loader = HistoryLoader(tmp_path)
    view = loader.refresh()
    assert view.complete
    assert len(view.history['event-1']) == 2
    assert view.latest['event-1']['event']['status'] == 'CLEARED'
    assert view.active_markers == {}
    path = view.latest['event-1']['event']['original_image_path']
    assert loader.image_bytes(path) == b'original'
    assert HistoryLoader(tmp_path).refresh().latest == view.latest


def test_refresh_adds_new_records_without_duplicate_history(tmp_path, event):
    loader = HistoryLoader(tmp_path)
    assert not loader.refresh().loaded
    with FileLogStore(tmp_path) as writer:
        first = writer.save_event(event, b'original', b'annotated')
        assert 'event-1' in loader.refresh().active_markers
        payload = copy.deepcopy(first['payload'])
        payload['event']['status'] = 'ACKNOWLEDGED'
        writer.append('event_snapshot', payload)
    assert len(loader.refresh().history['event-1']) == 2
    assert len(loader.refresh().history['event-1']) == 2


def test_missing_image_keeps_event_without_modifying_files(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        record = writer.save_event(event, b'original', b'annotated')
    path = record['payload']['event']['original_image_path']
    (tmp_path / path).unlink()  # Only the test's own temporary fixture.
    log = tmp_path / 'logs/events.jsonl'
    before = log.read_bytes()
    view = HistoryLoader(tmp_path).refresh()
    assert 'event-1' in view.latest
    assert not view.complete
    assert any('IMAGE_UNAVAILABLE' in issue for issue in view.issues)
    assert log.read_bytes() == before
    assert not (tmp_path / path).exists()


def test_partial_line_is_deferred_then_loaded_when_complete(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        first = writer.save_event(event, b'original', b'annotated')
    second = copy.deepcopy(first)
    second.update(sequence=2, record_id='record-2')
    second['payload']['event']['status'] = 'CLEARED'
    encoded = (json.dumps(second) + '\n').encode()
    log = tmp_path / 'logs/events.jsonl'
    with log.open('ab') as stream:
        stream.write(encoded[:-1])
    loader = HistoryLoader(tmp_path)
    partial = loader.refresh()
    assert not partial.complete
    assert partial.latest['event-1']['event']['status'] == 'ACTIVE'
    with log.open('ab') as stream:
        stream.write(encoded[-1:])
    completed = loader.refresh()
    assert completed.complete and completed.active_markers == {}


def test_unknown_location_is_not_a_marker_at_origin(tmp_path, event):
    event['location_valid'] = False
    with FileLogStore(tmp_path) as writer:
        writer.save_event(event, b'original', b'annotated')
    view = HistoryLoader(tmp_path).refresh()
    assert view.complete and 'event-1' in view.latest
    assert view.active_markers == {}


def test_reader_warns_on_log_replacement_and_truncation(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        first = writer.save_event(event, b'original', b'annotated')
        writer.append('event_snapshot', first['payload'])
    loader = HistoryLoader(tmp_path)
    assert loader.refresh().complete
    log = tmp_path / 'logs/events.jsonl'
    log.write_text(json.dumps(first) + '\n')  # Inject fixture truncation.
    assert 'LOG_REPLACED_OR_TRUNCATED' in loader.refresh().issues
    first['log_id'] = 'replacement'
    log.write_text(json.dumps(first) + '\n')
    assert 'LOG_REPLACED_OR_TRUNCATED' in loader.refresh().issues
    assert 'LOG_REPLACED_OR_TRUNCATED' in loader.refresh().issues


def test_photo_selection_rejects_symlinks_and_oversized_files(tmp_path):
    (tmp_path / 'image.jpg').write_bytes(b'1234')
    (tmp_path / 'link.jpg').symlink_to(tmp_path / 'image.jpg')
    loader = HistoryLoader(tmp_path)
    with pytest.raises(LogError):
        loader.image_bytes('image.jpg', max_bytes=3)
    with pytest.raises(OSError):
        loader.image_bytes('link.jpg')


def test_history_never_loads_commands_or_modifies_logs(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        writer.save_event(event, b'original', b'annotated')
    # Even an invalid command file is outside the event history reader.
    (tmp_path / 'logs/responses.jsonl').write_text('{"command":"START"}\n')
    before = {str(path): path.read_bytes() for path in tmp_path.rglob('*')
              if path.is_file()}
    view = HistoryLoader(tmp_path).refresh()
    assert view.complete
    assert set(vars(view)) == {'latest', 'history', 'issues', 'loaded'}
    after = {str(path): path.read_bytes() for path in tmp_path.rglob('*')
             if path.is_file()}
    assert after == before


def test_mixed_versions_are_read_without_command_replay(tmp_path, event):
    with FileLogStore(tmp_path) as writer:
        record = writer.save_event(event, b'original', b'annotated')
    request = dict(command_id='change-1', event_id='event-1',
                   target_status='CLEARED', actor='verified-admin', note='',
                   stamp={'sec': 1, 'nanosec': 0})
    with EventProcessor(tmp_path, class_scenarios={'liquid': 1},
                        dedup_radius_m=0.5, dedup_window_ns=1000) as core:
        assert core.set_status(request, authorized=True,
                               ros_time_ns=2000000000).accepted
    view = HistoryLoader(tmp_path).refresh()
    assert view.complete and view.active_markers == {}
    versions = [item['schema_version'] for item in view.history['event-1']]
    assert versions == [1, 2]
    assert view.history['event-1'][0] == record
