import pytest

from unity_vision.detection_confirmer_core import DetectionConfirmer


def detection(class_id="liquid", x=0.0, y=0.0, valid=True):
    return dict(class_id=class_id, map_position=dict(x=x, y=y, z=0.0), location_valid=valid)


def test_rejects_invalid_constructor_args():
    with pytest.raises(ValueError):
        DetectionConfirmer(confirm_count=0, window_sec=1.0, radius_m=1.0)
    with pytest.raises(ValueError):
        DetectionConfirmer(confirm_count=3, window_sec=0.0, radius_m=1.0)
    with pytest.raises(ValueError):
        DetectionConfirmer(confirm_count=3, window_sec=1.0, radius_m=-1.0)


def test_confirms_exactly_on_the_nth_consistent_sighting():
    confirmer = DetectionConfirmer(confirm_count=3, window_sec=5.0, radius_m=0.5)
    assert confirmer.observe(detection(), 0.0) is None
    assert confirmer.observe(detection(), 1.0) is None
    result = confirmer.observe(detection(), 2.0)
    assert result is not None
    assert result["class_id"] == "liquid"


def test_stays_quiet_after_confirming_the_same_cluster():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5.0, radius_m=0.5)
    confirmer.observe(detection(), 0.0)
    assert confirmer.observe(detection(), 1.0) is not None
    assert confirmer.observe(detection(), 2.0) is None
    assert confirmer.observe(detection(), 3.0) is None


def test_sightings_outside_the_window_do_not_accumulate():
    confirmer = DetectionConfirmer(confirm_count=3, window_sec=2.0, radius_m=0.5)
    assert confirmer.observe(detection(), 0.0) is None
    assert confirmer.observe(detection(), 1.0) is None

    assert confirmer.observe(detection(), 3.0) is None


def test_invalid_location_is_never_confirmed_but_still_ages_the_clock():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=1.0, radius_m=0.5)
    assert confirmer.observe(detection(valid=False), 0.0) is None
    assert confirmer.observe(detection(valid=False), 0.5) is None
    assert confirmer.observe(detection(valid=False), 10.0) is None
    assert len(confirmer._candidates) == 0


def test_different_classes_at_the_same_spot_are_independent():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5.0, radius_m=0.5)
    confirmer.observe(detection(class_id="liquid"), 0.0)
    confirmer.observe(detection(class_id="debris"), 0.0)
    assert confirmer.observe(detection(class_id="liquid"), 1.0) is not None
    assert confirmer.observe(detection(class_id="debris"), 1.0) is not None


def test_far_apart_detections_of_the_same_class_are_separate_candidates():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5.0, radius_m=0.5)
    confirmer.observe(detection(x=0.0, y=0.0), 0.0)
    confirmer.observe(detection(x=10.0, y=10.0), 0.0)
    assert confirmer.observe(detection(x=0.0, y=0.0), 1.0) is not None
    assert confirmer.observe(detection(x=10.0, y=10.0), 1.0) is not None


def test_matches_the_nearest_candidate_within_radius():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5.0, radius_m=2.0)
    confirmer.observe(detection(x=0.0, y=0.0), 0.0)
    confirmer.observe(detection(x=3.0, y=0.0), 0.0)

    result = confirmer.observe(detection(x=1.8, y=0.0), 1.0)
    assert result is not None
    assert len(confirmer._candidates) == 2


def test_reconfirms_after_the_cluster_fully_ages_out():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=1.0, radius_m=0.5)
    confirmer.observe(detection(), 0.0)
    assert confirmer.observe(detection(), 0.5) is not None

    confirmer.observe(detection(x=99.0, y=99.0), 5.0)
    assert len(confirmer._candidates) == 1
    confirmer.observe(detection(), 5.1)
    assert confirmer.observe(detection(), 5.2) is not None


def test_clock_moving_backwards_raises():
    confirmer = DetectionConfirmer(confirm_count=2, window_sec=5.0, radius_m=0.5)
    confirmer.observe(detection(), 5.0)
    with pytest.raises(ValueError):
        confirmer.observe(detection(), 4.9)
