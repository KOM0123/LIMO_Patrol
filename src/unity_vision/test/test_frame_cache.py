"""Frame join limits and lifetime regressions without DDS."""

import pytest

from unity_vision.frame_cache import FrameCache


def test_duplicate_does_not_renew_or_overwrite():
    cache = FrameCache(2, 1.)
    cache.put(('rgb', 1), 'original', 0.)
    cache.put(('rgb', 1), 'other', .8)
    assert cache.get(('rgb', 1), .9) == 'original'
    assert cache.get(('rgb', 1), 1.) is None


def test_bounded_and_frame_scoped():
    cache = FrameCache(2, 10.)
    for i in range(3):
        cache.put(('rgb', i), i, float(i))
    assert cache.get(('rgb', 0), 3.) is None
    assert cache.nearest('other', 2, 100, 3.) is None
    assert cache.nearest('rgb', 3, 1, 3.) == 2
    assert cache.nearest('rgb', 4, 1, 3.) is None


def test_clock_rollback_clears_cache():
    cache = FrameCache(2, 10.)
    cache.put(('rgb', 1), 'frame', 4.)
    assert cache.get(('rgb', 1), 3.) is None


@pytest.mark.parametrize('capacity,ttl', [(0, 1), (True, 1), (1, float('nan'))])
def test_invalid_bounds(capacity, ttl):
    with pytest.raises(ValueError):
        FrameCache(capacity, ttl)
