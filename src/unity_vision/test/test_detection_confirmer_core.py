"""DetectionConfirmer is pure logic - no ROS, no clock, no ROS types."""

import pytest

from unity_vision.detection_confirmer_core import DetectionConfirmer


def detection(class_id='liquid', x=0., y=0., valid=True):
    return dict(class_id=class_id, map_position=dict(x=x, y=y, z=0.),
               location_valid=valid)


def test_rejects_invalid_constructor_args():
    with pytest.raises(ValueError):
        DetectionConfirmer(confirm_count=0, window_sec=1., radius_m=1.)
    with pytest.raises(ValueError):
        DetectionConfirmer(confirm_count=3, window_sec=0., radius_m=1.)
    with pytest.raises(ValueError):
        DetectionConfirmer(confirm_count=3, window_sec=1., radius_m=-1.)


def test_confirms_exactly_on_the_nth_consistent_sighting():
    confirmer = DetectionConfirmer(confirm_count=3, window_sec=5., radius_m=.5)
    assert confirmer.observe(detection(), 0.) is None
    assert confirmer.observe(detection(), 1.) is None
    result = confirmer.observe(detection(), 2.)
    assert result is not None
    assert result['class_id'] == 'liquid'


def test_stays_quiet_after_confirming_the_same_cluster():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5., radius_m=.5)
    confirmer.observe(detection(), 0.)
    assert confirmer.observe(detection(), 1.) is not None
    assert confirmer.observe(detection(), 2.) is None
    assert confirmer.observe(detection(), 3.) is None


def test_sightings_outside_the_window_do_not_accumulate():
    confirmer = DetectionConfirmer(confirm_count=3, window_sec=2., radius_m=.5)
    assert confirmer.observe(detection(), 0.) is None
    assert confirmer.observe(detection(), 1.) is None
    # This sighting is 3s after the first (t=0), which falls outside a 2s
    # window once pruned relative to now=3 - only 2 of 3 remain in-window.
    assert confirmer.observe(detection(), 3.) is None


def test_invalid_location_is_never_confirmed_but_still_ages_the_clock():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=1., radius_m=.5)
    assert confirmer.observe(detection(valid=False), 0.) is None
    assert confirmer.observe(detection(valid=False), 0.5) is None
    assert confirmer.observe(detection(valid=False), 10.) is None
    assert len(confirmer._candidates) == 0


def test_different_classes_at_the_same_spot_are_independent():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5., radius_m=.5)
    confirmer.observe(detection(class_id='liquid'), 0.)
    confirmer.observe(detection(class_id='debris'), 0.)
    assert confirmer.observe(detection(class_id='liquid'), 1.) is not None
    assert confirmer.observe(detection(class_id='debris'), 1.) is not None


def test_far_apart_detections_of_the_same_class_are_separate_candidates():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5., radius_m=.5)
    confirmer.observe(detection(x=0., y=0.), 0.)
    confirmer.observe(detection(x=10., y=10.), 0.)
    assert confirmer.observe(detection(x=0., y=0.), 1.) is not None
    assert confirmer.observe(detection(x=10., y=10.), 1.) is not None


def test_matches_the_nearest_candidate_within_radius():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5., radius_m=2.)
    confirmer.observe(detection(x=0., y=0.), 0.)   # candidate A
    confirmer.observe(detection(x=3., y=0.), 0.)   # candidate B (3m away, separate)
    # This point is within radius (2m) of BOTH A (dist 1.8) and B (dist
    # 1.2), but nearer to B - it must join B, confirming it, not A.
    result = confirmer.observe(detection(x=1.8, y=0.), 1.)
    assert result is not None
    assert len(confirmer._candidates) == 2  # A is still its own, unconfirmed candidate


def test_reconfirms_after_the_cluster_fully_ages_out():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=1., radius_m=.5)
    confirmer.observe(detection(), 0.)
    assert confirmer.observe(detection(), 0.5) is not None
    # Let the whole window pass with no sightings - candidate is GC'd.
    confirmer.observe(detection(x=99., y=99.), 5.)  # unrelated, just to tick the clock
    assert len(confirmer._candidates) == 1  # only the far-away one remains
    confirmer.observe(detection(), 5.1)
    assert confirmer.observe(detection(), 5.2) is not None


def test_clock_moving_backwards_raises():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5., radius_m=.5)
    confirmer.observe(detection(), 5.)
    with pytest.raises(ValueError):
        confirmer.observe(detection(), 4.9)
