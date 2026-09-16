"""ROS-free keepout zone registry; persistence and ROS live elsewhere."""

from dataclasses import dataclass
import math
from uuid import uuid4

# Hard cap on any per-zone radius override, independent of whatever the
# vision side estimated - a single bad detection can't create an unbounded
# keepout zone. A per-zone radius is also never allowed below the
# configured default (default_radius_m): the general safety minimum always
# applies, a specific estimate can only make a zone larger.
MAX_RADIUS_M = 3.0


def _text(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('expected non-empty string')
    return value


def _finite_number(value):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise ValueError('expected a finite number')
    return value


@dataclass(frozen=True)
class KeepoutZone:
    zone_id: str
    event_id: str
    map_position: dict
    radius_m: float


class KeepoutRegistry:
    """In-memory registry only; no persistence across a node restart."""

    def __init__(self, *, default_radius_m):
        if (isinstance(default_radius_m, bool)
                or not isinstance(default_radius_m, (int, float))
                or not math.isfinite(default_radius_m)
                or default_radius_m <= 0):
            raise ValueError('default_radius_m must be a positive number')
        self._radius = default_radius_m
        self._zones = {}
        self._latest_by_event = {}

    def register(self, *, event_id, map_position, zone_id=None, radius_m=None):
        """Register a new zone; returns the KeepoutZone with its new ID.

        Re-registering the same event_id creates a new, distinct zone
        (e.g. the anomaly reappeared at a slightly different point) rather
        than silently reusing the previous zone_id.

        radius_m: optional per-zone override (e.g. a detection's own
        estimated ground-plane extent). None uses the configured default.
        A given value is floored to the configured default and capped at
        MAX_RADIUS_M - see the module docstring above.
        """
        _text(event_id)
        if not isinstance(map_position, dict) or not all(
                key in map_position for key in ('x', 'y')):
            raise ValueError('map_position needs at least x and y')
        x, y = _finite_number(map_position['x']), _finite_number(
            map_position['y'])
        if radius_m is None:
            radius = self._radius
        else:
            radius = _finite_number(radius_m)
            if radius <= 0:
                raise ValueError('radius_m must be positive')
            radius = min(max(radius, self._radius), MAX_RADIUS_M)
        zone = KeepoutZone(str(uuid4()) if zone_id is None else _text(zone_id), event_id,
                          {'x': x, 'y': y,
                           'z': _finite_number(map_position.get('z', 0.0))},
                          radius)
        self._zones[zone.zone_id] = zone
        self._latest_by_event[event_id] = zone.zone_id
        return zone

    def restore(self, zone):
        """Restore one validated journal zone without changing its identity."""
        if not isinstance(zone, KeepoutZone) or zone.zone_id in self._zones:
            raise ValueError('invalid or duplicate restored zone')
        if not self._radius <= zone.radius_m <= MAX_RADIUS_M:
            raise ValueError('restored keepout radius outside configured bounds')
        restored = self.register(event_id=zone.event_id,
                                 radius_m=zone.radius_m,
                                 map_position=zone.map_position,
                                 zone_id=zone.zone_id)
        return restored

    def release(self, zone_id):
        """True if a zone was found and removed; False if unknown/gone."""
        _text(zone_id)
        return self._zones.pop(zone_id, None) is not None

    def zone(self, zone_id):
        return self._zones.get(zone_id)

    def latest_zone_for_event(self, event_id):
        zone_id = self._latest_by_event.get(event_id)
        return self._zones.get(zone_id) if zone_id else None

    def zones_for_event(self, event_id):
        _text(event_id)
        return tuple(zone for zone in self._zones.values()
                     if zone.event_id == event_id)

    @property
    def active_count(self):
        return len(self._zones)
