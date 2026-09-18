"""음성 합성의 비동기 처리, 중복 차단, 임시 파일 수명을 검증한다."""

from concurrent.futures import Future
from pathlib import Path
import subprocess
import time
from types import MethodType, SimpleNamespace

import pytest
from unity_audio.audio_notifier import AudioNotifier, AudioQueue
from unity_interfaces.msg import AudioEvent


class DeferredWorker:
    def __init__(self):
        self.calls = []

    def submit(self, function, text):
        future = Future()
        self.calls.append((function, text, future))
        return future

    def finish(self):
        function, text, future = self.calls[-1]
        try:
            future.set_result(function(text))
        except Exception as error:
            future.set_exception(error)


def make_node(cache, sounds=None):
    node = SimpleNamespace(
        sounds=sounds or {},
        cache_dir=cache,
        tts_model_path="/fake/model.onnx",
        tts_piper_path="piper",
        tts_timeout=5.0,
        timeout=30.0,
        queue=AudioQueue(32, 5.0, 30.0),
        process=None,
        playing_path=None,
        started=0.0,
        logged=[],
        worker=DeferredWorker(),
        synthesis=None,
        synthesis_started=None,
        generated=set(),
    )
    node.get_logger = lambda: SimpleNamespace(
        warning=lambda msg: node.logged.append(msg), error=lambda msg: node.logged.append(msg)
    )
    for name in ("synthesize", "on_event", "_cleanup_generated", "_play", "tick"):
        setattr(node, name, MethodType(getattr(AudioNotifier, name), node))
    return node


def event(**changes):
    values = dict(priority=AudioEvent.DANGER, text="위험 감지", sound_key="", dedup_key="e1")
    return AudioEvent(**{**values, **changes})


def write_wave(command, **kwargs):
    Path(command[command.index("--output_file") + 1]).write_bytes(b"RIFF")


def test_callback_deduplicates_before_synthesis(tmp_path, monkeypatch):
    node = make_node(tmp_path)
    monkeypatch.setattr(
        subprocess, "run", lambda *a, **k: pytest.fail("콜백에서 합성하면 안 됩니다.")
    )
    node.on_event(event())
    node.on_event(event())
    assert len(node.queue.pending) == 1
    assert list(tmp_path.iterdir()) == []
    node.tick()
    assert len(node.worker.calls) == 1
    assert not node.queue.pending
    assert not node.synthesis.done()
    node.tick()
    assert len(node.worker.calls) == 1


def test_synthesis_result_is_played_then_deleted(tmp_path, monkeypatch):
    node = make_node(tmp_path)
    played = []
    monkeypatch.setattr(subprocess, "run", write_wave)
    monkeypatch.setattr(
        subprocess,
        "Popen",
        lambda cmd, **kw: (played.append(cmd), SimpleNamespace(poll=lambda: 0))[1],
    )
    node.on_event(event())
    node.tick()
    node.worker.finish()
    node.tick()
    path = Path(played[0][1])
    assert played[0][0] == "paplay" and path.is_file()
    node.tick()
    assert not path.exists() and not node.generated


def test_failed_synthesis_cleans_partial_file(tmp_path, monkeypatch):
    node = make_node(tmp_path)

    def fail(command, **kwargs):
        write_wave(command)
        raise subprocess.CalledProcessError(1, command)

    monkeypatch.setattr(subprocess, "run", fail)
    node.on_event(event())
    node.tick()
    node.worker.finish()
    node.tick()
    assert list(tmp_path.iterdir()) == []
    assert node.logged and "TTS_SYNTHESIS_FAILED" in node.logged[-1]


def test_catalog_wave_in_cache_directory_is_preserved(tmp_path, monkeypatch):
    wave = tmp_path / "catalog.wav"
    wave.write_bytes(b"RIFF")
    node = make_node(tmp_path, {"SIREN": str(wave)})
    monkeypatch.setattr(subprocess, "Popen", lambda *a, **k: SimpleNamespace(poll=lambda: 0))
    node.on_event(event(sound_key="SIREN"))
    node.tick()
    node.tick()
    assert wave.is_file() and not node.worker.calls


def test_expired_queue_never_synthesizes(tmp_path, monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node = make_node(tmp_path)
    node.on_event(event())
    clock[0] = 131.0
    node.tick()
    assert not node.worker.calls and not node.queue.pending


def test_expired_synthesis_is_deleted_without_playback(tmp_path, monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(subprocess, "run", write_wave)
    monkeypatch.setattr(
        subprocess, "Popen", lambda *a, **k: pytest.fail("만료 음성은 재생하면 안 됩니다.")
    )
    node = make_node(tmp_path)
    node.on_event(event())
    node.tick()
    node.worker.finish()
    clock[0] = 131.0
    node.tick()
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize(
    "message,reason",
    [(event(text=" "), "EMPTY_AUDIO_TEXT"), (event(sound_key="unknown"), "UNKNOWN_SOUND_KEY")],
)
def test_invalid_event_is_rejected(tmp_path, message, reason):
    node = make_node(tmp_path)
    node.on_event(message)
    assert not node.queue.pending and reason in node.logged[-1]
