import pytest

from unity_safety.safety_core import LiquidCandidateGate


BOX = (100.0, 100.0, 40.0, 30.0)
OTHER = (400.0, 400.0, 40.0, 30.0)


def gate():
    return LiquidCandidateGate(pair_window_sec=2.0, clear_seconds=1.0, stream_timeout_sec=1.0)


def observe(model, t, frame, boxes):
    return model.observe(now=t, frame=("camera", frame, 1), boxes=boxes)


def test_first_frame_slows_and_distinct_second_frame_stops_immediately():
    model = gate()
    assert observe(model, 0.1, 1, (BOX,)) == "SLOW"
    assert observe(model, 0.2, 1, (BOX,)) == "SLOW"  # 중복 발행은 두 번째 프레임이 아님
    assert observe(model, 0.3, 2, (BOX,)) == "STOP"


def test_two_seconds_is_pair_window_not_stop_delay():
    model = gate()
    assert observe(model, 0.1, 1, (BOX,)) == "SLOW"
    assert observe(model, 2.0, 2, (BOX,)) == "STOP"
    other = gate()
    observe(other, 0.1, 1, (BOX,))
    # 시간창을 넘긴 탐지는 새로운 첫 프레임이다.
    assert observe(other, 2.2, 2, (BOX,)) == "SLOW"


def test_second_liquid_frame_stops_even_if_image_region_moved():
    model = gate()
    assert observe(model, 0.1, 1, (BOX,)) == "SLOW"
    assert observe(model, 0.3, 2, (OTHER,)) == "STOP"


def test_negative_frames_clear_only_after_dwell():
    model = gate()
    observe(model, 0.1, 1, (BOX,))
    assert observe(model, 0.2, 2, ()) == "SLOW"
    assert observe(model, 1.3, 3, ()) == "CLEAR"


def test_stale_stream_after_candidate_fails_closed():
    model = gate()
    observe(model, 0.1, 1, (BOX,))
    assert model.state(now=1.1) == "STOP"
    assert observe(model, 1.2, 2, ()) == "SLOW"
    assert observe(model, 2.3, 3, ()) == "CLEAR"


def test_invalid_input_can_force_stop_until_fresh_negative_frames():
    model = gate()
    model.force_stop(now=0.1)
    assert model.state(now=0.1) == "STOP"
    assert observe(model, 0.2, 1, ()) == "STOP"
    assert observe(model, 1.3, 2, ()) == "CLEAR"


def test_event_handoff_suppresses_only_original_image_region():
    model = gate()
    observe(model, 0.1, 1, (BOX,))
    observe(model, 0.2, 2, (BOX,))
    model.handoff_to_event()
    assert model.state(now=0.3) == "CLEAR"
    assert observe(model, 0.3, 3, (BOX,)) == "CLEAR"
    assert observe(model, 0.4, 4, (BOX, OTHER)) == "SLOW"
    assert observe(model, 0.5, 5, (BOX, OTHER)) == "STOP"


def test_handoff_keeps_the_stopped_region_when_other_box_appears():
    model = gate()
    observe(model, 0.1, 1, (BOX,))
    observe(model, 0.2, 2, (BOX,))
    observe(model, 0.3, 3, (OTHER,))
    model.handoff_to_event()
    assert observe(model, 0.4, 4, (BOX, OTHER)) == "SLOW"


def test_invalid_parameters_and_clock_are_rejected():
    with pytest.raises(ValueError):
        LiquidCandidateGate(pair_window_sec=0, clear_seconds=1, stream_timeout_sec=1)
    model = gate()
    observe(model, 1.0, 1, (BOX,))
    with pytest.raises(ValueError):
        observe(model, 0.5, 2, (BOX,))
