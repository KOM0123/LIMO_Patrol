"""Bounded nonblocking audio playback; no safety or motion side effects."""

import json
import math
from pathlib import Path
import subprocess
import time
from uuid import uuid4

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from unity_interfaces.msg import AudioEvent

IMPLEMENTATION_STATUS = 'implemented_build_verified'


class AudioQueue:
    """Priority queue with bounded dedup history and expiration."""

    def __init__(self, limit, cooldown, ttl):
        if (type(limit) is not int or limit <= 0 or not all(
                math.isfinite(v) and v > 0 for v in (cooldown, ttl))):
            raise ValueError('positive finite queue limits required')
        self.limit, self.cooldown, self.ttl = limit, cooldown, ttl
        self.pending, self.seen = [], {}
        self.last_now = None

    def expire(self, now):
        if not math.isfinite(now):
            raise ValueError('finite clock required')
        if self.last_now is not None and now < self.last_now:
            self.pending.clear()
            self.seen.clear()
        self.last_now = now
        self.pending = [v for v in self.pending if now - v[1] < self.ttl]
        self.seen = {k: t for k, t in self.seen.items()
                     if now - t < self.cooldown}

    def add(self, priority, key, sound, now):
        self.expire(now)
        if priority not in (1, 2, 3, 4) or not key or key in self.seen:
            return False
        item = (priority, now, key, sound)
        if len(self.pending) >= self.limit:
            worst = max(self.pending, key=lambda value: value[:2])
            if priority >= worst[0]:
                return False
            self.pending.remove(worst)
        self.pending.append(item)
        self.seen[key] = now
        if len(self.seen) > self.limit * 4:
            del self.seen[min(self.seen, key=self.seen.get)]
        return True

    def pop(self, now):
        self.expire(now)
        if not self.pending:
            return None
        item = min(self.pending, key=lambda value: value[:2])
        self.pending.remove(item)
        return item


class AudioNotifier(Node):
    """Play allowlisted WAV assets or spoken TTS through PulseAudio/PipeWire.

    Uses `paplay`, not raw ALSA `aplay` - the real LIMO runs PipeWire/
    PulseAudio, which hold the ALSA devices exclusively, so `aplay` either
    silently plays into a disconnected path or fails with "device busy"
    (confirmed 2026-09-08). Never executes event text as anything but TTS
    input. A non-empty sound_key plays a pre-recorded catalog WAV (e.g. a
    siren); an empty sound_key speaks `text` instead via a local, offline
    TTS engine (Piper) - no cloud TTS, so this still works with Wi-Fi off.
    """

    def __init__(self):
        super().__init__('unity_audio_notifier')
        self.declare_parameter('sound_catalog', '')
        raw = self.get_parameter('sound_catalog').value
        self.sounds = {}
        if raw:
            self.sounds = json.loads(Path(raw).read_text())
            if not isinstance(self.sounds, dict) or not self.sounds:
                raise ValueError('sound_catalog, if set, must be a nonempty object')
            for key, value in self.sounds.items():
                path = Path(value)
                if (not key or not path.is_absolute() or not path.is_file()
                        or path.is_symlink() or path.suffix.lower() != '.wav'):
                    raise ValueError('catalog requires absolute regular WAV paths')
        self.declare_parameter('tts_cache_dir', rclpy.Parameter.Type.STRING)
        cache_dir = self.get_parameter('tts_cache_dir').value
        if not cache_dir or not Path(cache_dir).is_absolute() or not Path(cache_dir).is_dir():
            raise ValueError('existing absolute tts_cache_dir required')
        self.cache_dir = Path(cache_dir)
        self.declare_parameter('tts_model_path', rclpy.Parameter.Type.STRING)
        model_path = self.get_parameter('tts_model_path').value
        if (not model_path or not Path(model_path).is_file()
                or Path(model_path).suffix != '.onnx'):
            raise ValueError('existing tts_model_path (a Piper .onnx voice) required')
        self.tts_model_path = model_path
        # 'piper' alone relies on $PATH, which a pip --user install does
        # NOT add for non-interactive launchers (systemd, ROS launch) -
        # override with an absolute path (e.g. ~/.local/bin/piper) if the
        # node fails to find it (confirmed gotcha, 2026-09-08).
        self.declare_parameter('tts_piper_path', 'piper')
        self.tts_piper_path = self.get_parameter('tts_piper_path').value
        if not self.tts_piper_path:
            raise ValueError('nonempty tts_piper_path required')
        self.declare_parameter('tts_timeout_sec', 5.0)
        self.tts_timeout = self.get_parameter('tts_timeout_sec').value
        if not math.isfinite(self.tts_timeout) or self.tts_timeout <= 0:
            raise ValueError('positive tts_timeout_sec required')
        self.declare_parameter('cooldown_sec', 5.0)
        self.declare_parameter('queue_ttl_sec', 30.0)
        self.declare_parameter('playback_timeout_sec', 30.0)
        self.timeout = self.get_parameter('playback_timeout_sec').value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('positive playback timeout required')
        self.queue = AudioQueue(32, self.get_parameter('cooldown_sec').value,
                                self.get_parameter('queue_ttl_sec').value)
        self.process = None
        self.playing_path = None
        self.started = 0.
        self.create_subscription(AudioEvent, '/unity/audio/event', self.on_event, 10)
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def synthesize(self, text):
        """Render `text` to a fresh WAV file in tts_cache_dir; caller owns
        cleanup. Piper reads text from stdin, not argv - never build a
        shell command string from event text."""
        path = self.cache_dir / f'tts_{uuid4().hex}.wav'
        subprocess.run(
            [self.tts_piper_path, '--model', self.tts_model_path,
             '--output_file', str(path)],
            input=text.encode('utf-8'), check=True, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, timeout=self.tts_timeout)
        return str(path)

    def on_event(self, message):
        if message.sound_key:
            if message.sound_key not in self.sounds:
                self.get_logger().warning('UNKNOWN_SOUND_KEY: ' + message.sound_key)
                return
            sound_path = self.sounds[message.sound_key]
        else:
            text = message.text.strip()
            if not text:
                self.get_logger().warning('EMPTY_AUDIO_TEXT')
                return
            try:
                sound_path = self.synthesize(text)
            except (OSError, subprocess.CalledProcessError,
                    subprocess.TimeoutExpired) as exc:
                self.get_logger().error(f'TTS_SYNTHESIS_FAILED: {exc}')
                return
        if not self.queue.add(message.priority, message.dedup_key,
                              sound_path, time.monotonic()):
            self._cleanup_generated(sound_path)

    def _cleanup_generated(self, path):
        # Only ever deletes files this node generated in its own cache dir -
        # catalog WAV assets live elsewhere and are never touched.
        if path and Path(path).parent == self.cache_dir:
            Path(path).unlink(missing_ok=True)

    def tick(self):
        now = time.monotonic()
        if self.process is not None:
            code = self.process.poll()
            if code is None:
                if now - self.started >= self.timeout:
                    self.process.kill()
                return
            if code != 0:
                self.get_logger().error(f'AUDIO_PLAYBACK_FAILED: exit {code}')
            self._cleanup_generated(self.playing_path)
            self.process = None
            self.playing_path = None
        item = self.queue.pop(now)
        if item is not None:
            try:
                self.process = subprocess.Popen(
                    ['paplay', item[3]], stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.started = now
                self.playing_path = item[3]
            except OSError as exc:
                self.get_logger().error(f'AUDIO_DEVICE_UNAVAILABLE: {exc}')
                self._cleanup_generated(item[3])

    def destroy_node(self):
        if self.process is not None and self.process.poll() is None:
            self.process.kill()
            self.process.wait(timeout=2.)
        self._cleanup_generated(self.playing_path)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AudioNotifier()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
