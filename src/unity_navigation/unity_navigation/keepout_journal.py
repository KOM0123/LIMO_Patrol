"""접근 금지 구역 변경을 기록하고 재시작 시 복원한다."""

from dataclasses import asdict
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path

from unity_navigation.keepout_core import KeepoutZone


class KeepoutJournalError(ValueError):
    pass


def _valid_zone(value):
    if not isinstance(value, dict) or set(value) != {
        "zone_id",
        "event_id",
        "map_position",
        "radius_m",
    }:
        raise KeepoutJournalError("invalid zone fields")
    if not all(
        isinstance(value[key], str) and value[key].strip() for key in ("zone_id", "event_id")
    ):
        raise KeepoutJournalError("invalid zone identity")
    point = value["map_position"]
    if not isinstance(point, dict) or set(point) != {"x", "y", "z"}:
        raise KeepoutJournalError("invalid zone position")
    numbers = (point["x"], point["y"], point["z"], value["radius_m"])
    if (
        not all(type(item) in (int, float) and math.isfinite(item) for item in numbers)
        or value["radius_m"] <= 0
    ):
        raise KeepoutJournalError("invalid zone geometry")


class KeepoutJournal:
    def __init__(self, root, *, map_id, map_version, max_line_bytes=65536):
        root = Path(root)
        if (
            not root.is_absolute()
            or not map_id.strip()
            or not map_version.strip()
            or type(max_line_bytes) is not int
            or max_line_bytes <= 0
        ):
            raise KeepoutJournalError("explicit root, map identity and limit required")
        root.mkdir(parents=True, exist_ok=True)
        if root.is_symlink():
            raise KeepoutJournalError("journal root cannot be a symlink")
        self.path = root / "logs" / "keepouts.jsonl"
        self.path.parent.mkdir(mode=0o700, exist_ok=True)
        self.map_id, self.map_version = map_id, map_version
        self.max_line_bytes = max_line_bytes
        self.failed = False
        self.lock = os.open(
            root / ".keepout-writer.lock", os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600
        )
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except Exception:
            os.close(self.lock)
            raise
        try:
            self.records, self.active = self._read()
        except Exception:
            os.close(self.lock)
            self.lock = None
            raise

    def _read(self):
        records, active = [], {}
        try:
            fd = os.open(self.path, os.O_RDONLY | os.O_NOFOLLOW)
        except FileNotFoundError:
            return records, active
        with os.fdopen(fd, "rb") as stream:
            for number, line in enumerate(stream, 1):
                try:
                    if len(line) > self.max_line_bytes or not line.endswith(b"\n"):
                        raise KeepoutJournalError("incomplete or oversized record")
                    value = json.loads(line.decode("utf-8"))
                    expected = {
                        "schema_version",
                        "sequence",
                        "operation",
                        "map_id",
                        "map_version",
                        "recorded_at_utc",
                        "zone",
                    }
                    if not isinstance(value, dict) or set(value) != expected:
                        raise KeepoutJournalError("invalid record fields")
                    if (
                        value["schema_version"] != 1
                        or value["sequence"] != len(records) + 1
                        or value["operation"] not in ("REGISTER", "RELEASE")
                        or value["map_id"] != self.map_id
                        or value["map_version"] != self.map_version
                    ):
                        raise KeepoutJournalError("sequence, operation or map mismatch")
                    recorded = datetime.fromisoformat(value["recorded_at_utc"])
                    if recorded.utcoffset() != timezone.utc.utcoffset(recorded):
                        raise KeepoutJournalError("record time must be UTC")
                    _valid_zone(value["zone"])
                    zone = KeepoutZone(**value["zone"])
                    if value["operation"] == "REGISTER":
                        if zone.zone_id in active:
                            raise KeepoutJournalError("duplicate active zone")
                        active[zone.zone_id] = zone
                    elif active.pop(zone.zone_id, None) != zone:
                        raise KeepoutJournalError("release does not match active zone")
                    records.append(value)
                except (KeyError, TypeError, ValueError, UnicodeError) as exc:
                    raise KeepoutJournalError(f"invalid keepout log line {number}: {exc}") from exc
        return records, active

    def append(self, operation, zone):
        if self.failed or self.lock is None:
            raise KeepoutJournalError("journal writer unavailable")
        if operation not in ("REGISTER", "RELEASE") or not isinstance(zone, KeepoutZone):
            raise KeepoutJournalError("invalid keepout operation")
        if operation == "REGISTER" and zone.zone_id in self.active:
            return
        if operation == "RELEASE" and self.active.get(zone.zone_id) != zone:
            raise KeepoutJournalError("zone is not active")
        record = {
            "schema_version": 1,
            "sequence": len(self.records) + 1,
            "operation": operation,
            "map_id": self.map_id,
            "map_version": self.map_version,
            "recorded_at_utc": datetime.now(timezone.utc).isoformat(),
            "zone": asdict(zone),
        }
        encoded = (
            json.dumps(record, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n"
        ).encode("utf-8")
        if len(encoded) > self.max_line_bytes:
            raise KeepoutJournalError("record too large")
        try:
            fd = os.open(self.path, os.O_WRONLY | os.O_APPEND | os.O_CREAT | os.O_NOFOLLOW, 0o600)
            with os.fdopen(fd, "ab") as stream:
                stream.write(encoded)
                stream.flush()
                os.fsync(stream.fileno())
        except OSError:
            self.failed = True
            raise
        self.records.append(record)
        if operation == "REGISTER":
            self.active[zone.zone_id] = zone
        else:
            self.active.pop(zone.zone_id)

    def close(self):
        if self.lock is not None:
            os.close(self.lock)
            self.lock = None
