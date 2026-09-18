"""중복·만료를 먼저 검사하고 작업 스레드에서 음성을 합성한다. 음성 재생 성공 여부는 주행 허가 조건이 아니다."""

from concurrent.futures import ThreadPoolExecutor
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

IMPLEMENTATION_STATUS = "implemented_offline_tested"


class AudioQueue:
    def __init__(self, limit, cooldown, ttl):
        if (
            type(limit) is not int
            or limit <= 0
            or not all(math.isfinite(v) and v > 0 for v in (cooldown, ttl))
        ):
            raise ValueError("positive finite queue limits required")
        self.limit, self.cooldown, self.ttl = limit, cooldown, ttl
        self.pending, self.seen = [], {}
        self.last_now = None

    def expire(self, now):
        if not math.isfinite(now):
            raise ValueError("finite clock required")
        if self.last_now is not None and now < self.last_now:
            self.pending.clear()
            self.seen.clear()
        self.last_now = now
        self.pending = [v for v in self.pending if now - v[1] < self.ttl]
        self.seen = {k: t for k, t in self.seen.items() if now - t < self.cooldown}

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
    def __init__(self):
        super().__init__("unity_audio_notifier")
        self.declare_parameter("sound_catalog", "")
        raw = self.get_parameter("sound_catalog").value
        self.sounds = {}
        if raw:
            self.sounds = json.loads(Path(raw).read_text())
            if not isinstance(self.sounds, dict) or not self.sounds:
                raise ValueError("sound_catalog, if set, must be a nonempty object")
            for key, value in self.sounds.items():
                path = Path(value)
                if (
                    not key
                    or not path.is_absolute()
                    or not path.is_file()
                    or path.is_symlink()
                    or path.suffix.lower() != ".wav"
                ):
                    raise ValueError("catalog requires absolute regular WAV paths")
        self.declare_parameter("tts_cache_dir", rclpy.Parameter.Type.STRING)
        cache_dir = self.get_parameter("tts_cache_dir").value
        if not cache_dir or not Path(cache_dir).is_absolute() or not Path(cache_dir).is_dir():
            raise ValueError("existing absolute tts_cache_dir required")
        self.cache_dir = Path(cache_dir)
        self.declare_parameter("tts_model_path", rclpy.Parameter.Type.STRING)
        model_path = self.get_parameter("tts_model_path").value
        if not model_path or not Path(model_path).is_file() or Path(model_path).suffix != ".onnx":
            raise ValueError("existing tts_model_path (a Piper .onnx voice) required")
        self.tts_model_path = model_path

        self.declare_parameter("tts_piper_path", "piper")
        self.tts_piper_path = self.get_parameter("tts_piper_path").value
        if not self.tts_piper_path:
            raise ValueError("nonempty tts_piper_path required")
        self.declare_parameter("tts_timeout_sec", 5.0)
        self.tts_timeout = self.get_parameter("tts_timeout_sec").value
        if not math.isfinite(self.tts_timeout) or self.tts_timeout <= 0:
            raise ValueError("positive tts_timeout_sec required")
        self.declare_parameter("cooldown_sec", 5.0)
        self.declare_parameter("queue_ttl_sec", 30.0)
        self.declare_parameter("playback_timeout_sec", 30.0)
        self.timeout = self.get_parameter("playback_timeout_sec").value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("positive playback timeout required")
        self.queue = AudioQueue(
            32, self.get_parameter("cooldown_sec").value, self.get_parameter("queue_ttl_sec").value
        )
        self.process = None
        self.playing_path = None
        self.started = 0.0
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.synthesis = None
        self.synthesis_started = None
        self.generated = set()
        self.create_subscription(AudioEvent, "/unity/audio/event", self.on_event, 10)
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def synthesize(self, text):
        """작업 스레드에서 합성하며 실패하면 부분 생성 파일도 삭제한다."""
        path = self.cache_dir / f"tts_{uuid4().hex}.wav"
        try:
            subprocess.run(
                [self.tts_piper_path, "--model", self.tts_model_path, "--output_file", str(path)],
                input=text.encode("utf-8"),
                check=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=self.tts_timeout,
            )
            if not path.is_file():
                raise RuntimeError("TTS_OUTPUT_MISSING")
            return str(path)
        except Exception:
            path.unlink(missing_ok=True)
            raise

    def on_event(self, message):
        """합성 전 입장·중복 검사를 수행하므로 콜백에서 외부 프로그램을 기다리지 않는다."""
        if message.sound_key:
            if message.sound_key not in self.sounds:
                self.get_logger().warning("UNKNOWN_SOUND_KEY: " + message.sound_key)
                return
            payload = ("file", self.sounds[message.sound_key])
        else:
            text = message.text.strip()
            if not text:
                self.get_logger().warning("EMPTY_AUDIO_TEXT")
                return
            payload = ("tts", text)
        self.queue.add(message.priority, message.dedup_key, payload, time.monotonic())

    def _cleanup_generated(self, path):
        # 생성한 파일만 삭제한다. 같은 디렉터리의 카탈로그 WAV도 보존한다.
        if path in self.generated:
            Path(path).unlink(missing_ok=True)
            self.generated.discard(path)

    def _play(self, path, now):
        try:
            self.process = subprocess.Popen(
                ["paplay", path],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self.started, self.playing_path = now, path
        except OSError as exc:
            self.get_logger().error(f"AUDIO_DEVICE_UNAVAILABLE: {exc}")
            self._cleanup_generated(path)

    def tick(self):
        now = time.monotonic()
        self.queue.expire(now)
        if self.process is not None:
            code = self.process.poll()
            if code is None:
                if now - self.started >= self.timeout:
                    self.process.kill()
                return
            if code != 0:
                self.get_logger().error(f"AUDIO_PLAYBACK_FAILED: exit {code}")
            self._cleanup_generated(self.playing_path)
            self.process = None
            self.playing_path = None
        if self.synthesis is not None:
            if not self.synthesis.done():
                return
            try:
                path = self.synthesis.result()
                self.generated.add(path)
                if now - self.synthesis_started < self.queue.ttl:
                    self._play(path, now)
                else:
                    self._cleanup_generated(path)
            except Exception as exc:
                self.get_logger().error(f"TTS_SYNTHESIS_FAILED: {exc}")
            self.synthesis = None
            return
        item = self.queue.pop(now)
        if item is None:
            return
        kind, content = item[3]
        if kind == "tts":
            self.synthesis_started = item[1]
            self.synthesis = self.worker.submit(self.synthesize, content)
        else:
            self._play(content, now)

    def destroy_node(self):
        self.worker.shutdown(wait=True, cancel_futures=True)
        if self.synthesis is not None and not self.synthesis.cancelled():
            try:
                self.generated.add(self.synthesis.result())
            except Exception:
                pass
        if self.process is not None and self.process.poll() is None:
            self.process.kill()
            self.process.wait(timeout=2.0)
        for path in list(self.generated):
            self._cleanup_generated(path)
        self.queue.pending.clear()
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
        if rclpy.ok():
            rclpy.shutdown()
