"""Callback-level tests for TTS/catalog branching and cleanup.

No real ROS graph, no real piper/paplay - subprocess is monkeypatched so
these run anywhere pytest does.
"""
from pathlib import Path
import subprocess
import time
from types import MethodType, SimpleNamespace

import pytest

from unity_audio.audio_notifier import AudioNotifier, AudioQueue
from unity_interfaces.msg import AudioEvent

FAKE_MODEL = '/fake/ko_KR-kss-medium.onnx'


def make_node(cache_dir, sounds=None):
    node = SimpleNamespace(
        sounds=sounds or {}, cache_dir=cache_dir, tts_model_path=FAKE_MODEL,
        tts_piper_path='piper', tts_timeout=5.0, timeout=30.0,
        queue=AudioQueue(32, 5., 30.),
        process=None, playing_path=None, started=0., logged=[])
    node.get_logger = lambda: SimpleNamespace(
        warning=lambda msg: node.logged.append(('WARN', msg)),
        error=lambda msg: node.logged.append(('ERROR', msg)))
    for name in ('synthesize', 'on_event', '_cleanup_generated', 'tick'):
        setattr(node, name, MethodType(getattr(AudioNotifier, name), node))
    return node


def event(**overrides):
    fields = dict(priority=AudioEvent.DANGER, text='spill detected',
                 sound_key='', dedup_key='e1')
    fields.update(overrides)
    return AudioEvent(**fields)


def fake_run_writes_file(cmd, **kwargs):
    Path(cmd[cmd.index('--output_file') + 1]).write_bytes(b'RIFF')
    return SimpleNamespace(returncode=0)


def test_empty_sound_key_synthesizes_via_tts_and_queues(tmp_path, monkeypatch):
    cache = tmp_path / 'cache'
    cache.mkdir()
    node = make_node(cache)
    calls = []
    monkeypatch.setattr(subprocess, 'run', lambda cmd, **kw: (
        calls.append((cmd, kw)), fake_run_writes_file(cmd, **kw))[1])
    node.on_event(event(text='spill detected'))
    cmd, kwargs = calls[0]
    assert cmd == ['piper', '--model', FAKE_MODEL, '--output_file',
                   cmd[cmd.index('--output_file') + 1]]
    assert kwargs['input'] == b'spill detected'
    assert node.queue.pending
    _, _, key, sound = node.queue.pending[0]
    assert key == 'e1'
    assert Path(sound).parent == cache
    assert Path(sound).is_file()


def test_blank_text_is_dropped_without_calling_tts(tmp_path, monkeypatch):
    node = make_node(tmp_path)
    monkeypatch.setattr(subprocess, 'run',
                        lambda *a, **k: pytest.fail('must not synthesize'))
    node.on_event(event(text='   '))
    assert not node.queue.pending
    assert node.logged == [('WARN', 'EMPTY_AUDIO_TEXT')]


def test_tts_failure_is_logged_and_not_queued(tmp_path, monkeypatch):
    node = make_node(tmp_path)

    def fail(cmd, **kwargs):
        raise subprocess.CalledProcessError(1, cmd)
    monkeypatch.setattr(subprocess, 'run', fail)
    node.on_event(event())
    assert not node.queue.pending
    assert node.logged[0][0] == 'ERROR'


def test_nonempty_sound_key_uses_catalog_not_tts(tmp_path, monkeypatch):
    assets = tmp_path / 'assets'
    assets.mkdir()
    wav = assets / 'siren.wav'
    wav.write_bytes(b'RIFF')
    node = make_node(tmp_path / 'cache', sounds={'SIREN': str(wav)})
    monkeypatch.setattr(subprocess, 'run',
                        lambda *a, **k: pytest.fail('must not synthesize'))
    node.on_event(event(sound_key='SIREN', dedup_key='e2'))
    _, _, _, sound = node.queue.pending[0]
    assert sound == str(wav)


def test_unknown_sound_key_is_dropped(tmp_path, monkeypatch):
    node = make_node(tmp_path)
    monkeypatch.setattr(subprocess, 'run',
                        lambda *a, **k: pytest.fail('must not synthesize'))
    node.on_event(event(sound_key='NOPE'))
    assert not node.queue.pending
    assert node.logged == [('WARN', 'UNKNOWN_SOUND_KEY: NOPE')]


def test_generated_file_is_deleted_after_playback_finishes(tmp_path, monkeypatch):
    cache = tmp_path / 'cache'
    cache.mkdir()
    node = make_node(cache)
    monkeypatch.setattr(subprocess, 'run', fake_run_writes_file)
    node.on_event(event())
    _, _, _, sound = node.queue.pop(time.monotonic())
    node.playing_path = sound
    node.process = SimpleNamespace(poll=lambda: 0)
    node.tick()
    assert not Path(sound).exists()
    assert node.process is None


def test_catalog_file_outside_cache_dir_is_never_deleted(tmp_path):
    assets = tmp_path / 'assets'
    assets.mkdir()
    cache = tmp_path / 'cache'
    cache.mkdir()
    wav = assets / 'siren.wav'
    wav.write_bytes(b'RIFF')
    node = make_node(cache)
    node.playing_path = str(wav)
    node.process = SimpleNamespace(poll=lambda: 0)
    node.tick()
    assert wav.exists()


def test_synthesized_file_dropped_by_dedup_is_still_cleaned_up(tmp_path, monkeypatch):
    cache = tmp_path / 'cache'
    cache.mkdir()
    node = make_node(cache)
    monkeypatch.setattr(subprocess, 'run', fake_run_writes_file)
    node.on_event(event(dedup_key='same'))
    first_sound = node.queue.pending[0][3]
    node.on_event(event(dedup_key='same'))  # rejected by AudioQueue dedup
    assert len(node.queue.pending) == 1
    assert node.queue.pending[0][3] == first_sound
    assert Path(first_sound).exists()  # the queued one is untouched
    # Only one file should remain in the cache dir - the rejected/duplicate
    # synthesis result must have been cleaned up, not leaked.
    assert list(cache.iterdir()) == [Path(first_sound)]
