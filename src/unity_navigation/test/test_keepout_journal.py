"""JSONL keepout persistence tests; no ROS graph."""

import json

import pytest

from unity_navigation.keepout_core import KeepoutRegistry
from unity_navigation.keepout_journal import KeepoutJournal, KeepoutJournalError


def test_register_release_and_restart_replay(tmp_path):
    registry = KeepoutRegistry(default_radius_m=.5)
    first = registry.register(event_id='e1', map_position={'x': 1., 'y': 2.})
    second = registry.register(event_id='e2', map_position={'x': 3., 'y': 4.})
    journal = KeepoutJournal(tmp_path, map_id='map', map_version='v1')
    journal.append('REGISTER', first)
    journal.append('REGISTER', second)
    journal.append('RELEASE', first)
    journal.close()

    replay = KeepoutJournal(tmp_path, map_id='map', map_version='v1')
    assert list(replay.active) == [second.zone_id]
    restored = KeepoutRegistry(default_radius_m=.5)
    for zone in replay.active.values():
        restored.restore(zone)
    assert restored.zone(second.zone_id) == second
    replay.close()


def test_wrong_map_version_and_incomplete_tail_fail_closed(tmp_path):
    journal = KeepoutJournal(tmp_path, map_id='map', map_version='v1')
    zone = KeepoutRegistry(default_radius_m=.5).register(
        event_id='e1', map_position={'x': 0., 'y': 0.})
    journal.append('REGISTER', zone)
    journal.close()
    with pytest.raises(KeepoutJournalError, match='map mismatch'):
        KeepoutJournal(tmp_path, map_id='map', map_version='v2')
    path = tmp_path / 'logs' / 'keepouts.jsonl'
    with path.open('ab') as stream:
        stream.write(json.dumps({'partial': True}).encode())
    with pytest.raises(KeepoutJournalError, match='line 2'):
        KeepoutJournal(tmp_path, map_id='map', map_version='v1')


def test_release_unknown_or_changed_zone_is_rejected(tmp_path):
    journal = KeepoutJournal(tmp_path, map_id='map', map_version='v1')
    zone = KeepoutRegistry(default_radius_m=.5).register(
        event_id='e1', map_position={'x': 0., 'y': 0.})
    with pytest.raises(KeepoutJournalError, match='not active'):
        journal.append('RELEASE', zone)
    journal.close()
