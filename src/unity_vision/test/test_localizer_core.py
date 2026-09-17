import math

import pytest

from unity_vision.localizer_core import (
    REASON_DEPTH_MISSING,
    REASON_DEPTH_OUT_OF_RANGE,
    REASON_TF_UNAVAILABLE,
    Transform,
    localize,
)


IDENTITY = Transform(translation=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, 0.0, 1.0))


@pytest.mark.parametrize(
    "kwargs",
    [
        {"cx": float("nan")},
        {"transform": Transform((float("inf"), 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))},
        {"transform": Transform((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))},
    ],
)
def test_invalid_geometry_cannot_create_valid_position(kwargs):
    with pytest.raises(ValueError):
        _localize([(0, 0, 1.0)], **kwargs)


def test_nonfinite_pixel_rejected():
    with pytest.raises(ValueError):
        _localize([(float("nan"), 0, 1.0)])


def _localize(depth_samples, **overrides):
    kwargs = dict(
        depth_samples=depth_samples,
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=IDENTITY,
        roi_pixel_count=len(list(depth_samples)) or 1,
        min_valid_depth_ratio=0.5,
        min_depth=0.1,
        max_depth=10.0,
    )
    kwargs.update(overrides)
    return localize(**kwargs)


def test_identity_transform_backprojects_center_pixel():
    transform = Transform(translation=(1.0, 2.0, 0.5), rotation=(0.0, 0.0, 0.0, 1.0))
    result = localize(
        [(0, 0, 4.0)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=transform,
        roi_pixel_count=1,
        min_valid_depth_ratio=1.0,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.location_valid is True
    assert result.location_quality == "OK"
    assert result.reason_code == ""
    assert result.map_position == {"x": 1.0, "y": 2.0, "z": 4.5}


def test_quaternion_rotation_matches_90_degrees_about_z():
    transform = Transform(
        translation=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))
    )
    result = localize(
        [(1, 0, 2.0)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=transform,
        roi_pixel_count=1,
        min_valid_depth_ratio=1.0,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.map_position["x"] == pytest.approx(0.0, abs=1e-9)
    assert result.map_position["y"] == pytest.approx(2.0)
    assert result.map_position["z"] == pytest.approx(2.0)


def test_missing_transform_is_tf_unavailable():
    result = _localize([(0, 0, 1.0)], transform=None)
    assert result.location_valid is False
    assert result.location_quality == "UNAVAILABLE"
    assert result.reason_code == REASON_TF_UNAVAILABLE
    assert result.map_position is None


def test_mostly_unsampled_roi_is_depth_missing():
    result = localize(
        [(0, 0, None)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=IDENTITY,
        roi_pixel_count=4,
        min_valid_depth_ratio=0.5,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.location_valid is False
    assert result.reason_code == REASON_DEPTH_MISSING


def test_out_of_range_depth_is_distinguished_from_missing():
    result = localize(
        [(0, 0, 50.0), (1, 0, 60.0)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=IDENTITY,
        roi_pixel_count=2,
        min_valid_depth_ratio=0.5,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.location_valid is False
    assert result.reason_code == REASON_DEPTH_OUT_OF_RANGE


def test_ratio_at_threshold_passes():
    result = localize(
        [(0, 0, 1.0), (1, 0, 1.0)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=IDENTITY,
        roi_pixel_count=4,
        min_valid_depth_ratio=0.5,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.location_valid is True


def test_ratio_just_below_threshold_fails():
    result = localize(
        [(0, 0, 1.0), (1, 0, 1.0)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=IDENTITY,
        roi_pixel_count=4,
        min_valid_depth_ratio=0.6,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.location_valid is False
    assert result.reason_code == REASON_DEPTH_MISSING


def test_median_selects_closest_actual_pixel():
    result = localize(
        [(0, 0, 1.0), (1, 0, 2.0), (2, 0, 3.0)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=IDENTITY,
        roi_pixel_count=3,
        min_valid_depth_ratio=1.0,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.map_position == {"x": 2.0, "y": 0.0, "z": 2.0}


def test_even_sample_count_averages_the_two_middle_depths():
    result = localize(
        [(0, 0, 1.0), (0, 0, 3.0)],
        fx=1.0,
        fy=1.0,
        cx=0.0,
        cy=0.0,
        transform=IDENTITY,
        roi_pixel_count=2,
        min_valid_depth_ratio=1.0,
        min_depth=0.1,
        max_depth=10.0,
    )
    assert result.map_position["z"] == pytest.approx(2.0)


@pytest.mark.parametrize(
    "overrides",
    [
        dict(min_valid_depth_ratio=0.0),
        dict(min_valid_depth_ratio=1.5),
        dict(roi_pixel_count=0),
        dict(roi_pixel_count=-1),
        dict(max_depth=0.05),
        dict(depth_statistic="mean"),
        dict(fx=0.0),
        dict(transform=(0, 0, 0)),
    ],
)
def test_rejects_invalid_arguments(overrides):
    with pytest.raises(ValueError):
        _localize([(0, 0, 1.0)], **overrides)


def test_rejects_more_samples_than_roi_pixel_count():
    with pytest.raises(ValueError):
        localize(
            [(0, 0, 1.0), (1, 0, 1.0)],
            fx=1.0,
            fy=1.0,
            cx=0.0,
            cy=0.0,
            transform=IDENTITY,
            roi_pixel_count=1,
            min_valid_depth_ratio=0.5,
            min_depth=0.1,
            max_depth=10.0,
        )
