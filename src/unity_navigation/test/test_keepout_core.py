"""Unit tests for the ROS-free unity_navigation.keepout_core module."""

import pytest

from unity_navigation.keepout_core import KeepoutRegistry, KeepoutZone, MAX_RADIUS_M


def test_register_returns_a_new_zone_with_configured_radius():
    registry = KeepoutRegistry(default_radius_m=0.5)
    zone = registry.register(event_id='e1', map_position={'x': 1.0, 'y': 2.0})
    assert zone.event_id == 'e1'
    assert zone.radius_m == 0.5
    assert zone.map_position == {'x': 1.0, 'y': 2.0, 'z': 0.0}
    assert registry.zone(zone.zone_id) == zone
    assert registry.active_count == 1


def test_register_defaults_missing_z_to_zero():
    registry = KeepoutRegistry(default_radius_m=0.5)
    zone = registry.register(event_id='e1', map_position={'x': 1.0, 'y': 2.0,
                                                           'z': 0.3})
    assert zone.map_position['z'] == 0.3


def test_release_removes_a_known_zone():
    registry = KeepoutRegistry(default_radius_m=0.5)
    zone = registry.register(event_id='e1', map_position={'x': 0.0, 'y': 0.0})
    assert registry.release(zone.zone_id) is True
    assert registry.zone(zone.zone_id) is None
    assert registry.active_count == 0


def test_release_of_unknown_zone_returns_false():
    registry = KeepoutRegistry(default_radius_m=0.5)
    assert registry.release('ghost') is False


def test_re_registering_same_event_creates_a_distinct_zone():
    registry = KeepoutRegistry(default_radius_m=0.5)
    first = registry.register(event_id='e1', map_position={'x': 0.0, 'y': 0.0})
    second = registry.register(event_id='e1', map_position={'x': 1.0, 'y': 1.0})
    assert first.zone_id != second.zone_id
    assert registry.active_count == 2
    assert registry.latest_zone_for_event('e1') == second


def test_latest_zone_for_unknown_event_is_none():
    registry = KeepoutRegistry(default_radius_m=0.5)
    assert registry.latest_zone_for_event('ghost') is None


def test_rejects_non_positive_radius():
    with pytest.raises(ValueError):
        KeepoutRegistry(default_radius_m=0.0)


def test_rejects_missing_position_fields():
    registry = KeepoutRegistry(default_radius_m=0.5)
    with pytest.raises(ValueError):
        registry.register(event_id='e1', map_position={'x': 1.0})


def test_rejects_non_finite_position():
    registry = KeepoutRegistry(default_radius_m=0.5)
    with pytest.raises(ValueError):
        registry.register(event_id='e1',
                          map_position={'x': float('nan'), 'y': 0.0})


def test_rejects_empty_event_id():
    registry = KeepoutRegistry(default_radius_m=0.5)
    with pytest.raises(ValueError):
        registry.register(event_id='', map_position={'x': 0.0, 'y': 0.0})


def test_register_with_radius_override_larger_than_default_is_used():
    registry = KeepoutRegistry(default_radius_m=0.46)
    zone = registry.register(event_id='e1', map_position={'x': 0.0, 'y': 0.0},
                             radius_m=1.2)
    assert zone.radius_m == 1.2


def test_register_radius_override_is_floored_to_the_default():
    """A detection's own estimate must never shrink a zone below the
    general safety minimum - it can only make it larger."""
    registry = KeepoutRegistry(default_radius_m=0.46)
    zone = registry.register(event_id='e1', map_position={'x': 0.0, 'y': 0.0},
                             radius_m=0.1)
    assert zone.radius_m == 0.46


def test_register_radius_override_is_capped_at_max_radius():
    registry = KeepoutRegistry(default_radius_m=0.46)
    zone = registry.register(event_id='e1', map_position={'x': 0.0, 'y': 0.0},
                             radius_m=999.0)
    assert zone.radius_m == MAX_RADIUS_M


def test_register_rejects_non_positive_radius_override():
    registry = KeepoutRegistry(default_radius_m=0.46)
    with pytest.raises(ValueError):
        registry.register(event_id='e1', map_position={'x': 0.0, 'y': 0.0},
                          radius_m=0.0)


def test_restore_accepts_a_zone_with_a_larger_than_default_radius():
    registry = KeepoutRegistry(default_radius_m=0.46)
    zone = KeepoutZone('z1', 'e1', {'x': 0.0, 'y': 0.0, 'z': 0.0}, 1.0)
    restored = registry.restore(zone)
    assert restored.radius_m == 1.0
    assert registry.zone('z1') == restored


def test_restore_rejects_a_zone_with_radius_below_the_configured_default():
    registry = KeepoutRegistry(default_radius_m=0.46)
    zone = KeepoutZone('z1', 'e1', {'x': 0.0, 'y': 0.0, 'z': 0.0}, 0.2)
    with pytest.raises(ValueError):
        registry.restore(zone)


def test_restore_rejects_a_zone_with_radius_above_max_radius():
    registry = KeepoutRegistry(default_radius_m=0.46)
    zone = KeepoutZone('z1', 'e1', {'x': 0.0, 'y': 0.0, 'z': 0.0}, MAX_RADIUS_M + 1)
    with pytest.raises(ValueError):
        registry.restore(zone)
