"""Bounded acquisition-time cache; never substitute later evidence frames."""

from collections import OrderedDict
import math


class FrameCache:
    """Expire frames independently of subsequent arrivals."""

    def __init__(self, capacity, ttl_sec):
        if (type(capacity) is not int or capacity <= 0
                or not math.isfinite(ttl_sec) or ttl_sec <= 0):
            raise ValueError('positive capacity and finite TTL required')
        self.capacity = capacity
        self.ttl = ttl_sec
        self._entries = OrderedDict()
        self._last_now = None

    def clear(self):
        self._entries.clear()

    def _expire(self, now):
        if not math.isfinite(now):
            raise ValueError('finite steady time required')
        if self._last_now is not None and now < self._last_now:
            self.clear()
        self._last_now = now
        for key, (received, _) in list(self._entries.items()):
            if now - received >= self.ttl:
                del self._entries[key]

    def put(self, key, value, now):
        self._expire(now)
        if key not in self._entries:
            self._entries[key] = (now, value)
        while len(self._entries) > self.capacity:
            self._entries.popitem(last=False)

    def get(self, key, now):
        self._expire(now)
        entry = self._entries.get(key)
        return None if entry is None else entry[1]

    def nearest(self, frame, stamp_ns, tolerance_ns, now):
        self._expire(now)
        candidates = [(abs(key[1] - stamp_ns), key[1], value)
                      for key, (_, value) in self._entries.items()
                      if key[0] == frame
                      and abs(key[1] - stamp_ns) <= tolerance_ns]
        return min(candidates, key=lambda item: item[:2])[2] if candidates else None


def header_key(header):
    return (header.frame_id,
            header.stamp.sec * 1000000000 + header.stamp.nanosec)
