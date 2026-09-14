"""Unit tests for DetectionLocalizer.project()'s undistortion behavior.

No Node, DDS or real ROS messages - bridge and tf are fakes, matching the
approach in test_localizer_adapter.py. Exercises the code path
test_localizer_adapter.py's mocked-project tests deliberately skip.
"""

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest
from std_msgs.msg import Header


@pytest.fixture
def adapter():
    path = Path(__file__).parents[1] / 'unity_vision/detection_localizer.py'
    spec = importlib.util.spec_from_file_location('localizer_project_under_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {
            'vision_msgs.msg': SimpleNamespace(Detection2DArray=object)}):
        spec.loader.exec_module(module)
    return module


WIDTH, HEIGHT = 64, 48
FX, FY, CX, CY = 500.0, 500.0, 32.0, 24.0
DEPTH_M = 2.0


def make_node(adapter, depth_array):
    identity_tf = SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=0., y=0., z=0.),
            rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    return SimpleNamespace(
        bridge=SimpleNamespace(imgmsg_to_cv2=lambda msg, enc: depth_array),
        stride=1,
        tf=SimpleNamespace(lookup_transform=lambda *a, **k: identity_tf),
        values={'min_valid_depth_ratio': 0.5, 'min_depth_m': 0.1,
               'max_depth_m': 10.0})


def make_detection(cx, cy, size=4.0):
    return SimpleNamespace(bbox=SimpleNamespace(
        center=SimpleNamespace(position=SimpleNamespace(x=cx, y=cy), theta=0.0),
        size_x=size, size_y=size))


def single_pixel_detection(u, v):
    """A box guaranteed to sample exactly integer pixel (u, v) - avoids
    depending on localize()'s tie-break order among several equal-depth
    samples, which a wider box would otherwise leave ambiguous here."""
    return make_detection(u + 0.5, v + 0.5, size=0.5)


def make_info(distortion_model, d):
    return SimpleNamespace(
        width=WIDTH, height=HEIGHT, distortion_model=distortion_model, d=d,
        k=[FX, 0., CX, 0., FY, CY, 0., 0., 1.])


def make_depth_image():
    return SimpleNamespace(width=WIDTH, height=HEIGHT, encoding='32FC1')


def make_header():
    header = Header(frame_id='camera_optical')
    header.stamp.sec = 5
    return header


def test_zero_distortion_matches_hand_computed_pinhole_point(adapter):
    depth_array = np.full((HEIGHT, WIDTH), DEPTH_M, dtype=np.float32)
    node = make_node(adapter, depth_array)
    info = make_info('plumb_bob', [0., 0., 0., 0., 0.])
    detection = single_pixel_detection(int(CX), int(CY))
    result = adapter.DetectionLocalizer.project(
        node, detection, make_depth_image(), info, make_header())
    assert result.location_valid
    # a pixel at the principal point backprojects straight ahead
    assert result.map_position['x'] == pytest.approx(0.0, abs=1e-9)
    assert result.map_position['y'] == pytest.approx(0.0, abs=1e-9)
    assert result.map_position['z'] == pytest.approx(DEPTH_M, abs=1e-9)


def test_radial_distortion_still_resolves_principal_point(adapter):
    """Pure radial (no tangential) distortion leaves the center pixel fixed,
    so an ROI centered on it must still backproject to the same ray after
    undistortion - this is the behavior the earlier RECTIFIED_CALIBRATION_
    REQUIRED check made impossible to exercise at all."""
    depth_array = np.full((HEIGHT, WIDTH), DEPTH_M, dtype=np.float32)
    node = make_node(adapter, depth_array)
    info = make_info('rational_polynomial',
                     [0.07, -0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    detection = single_pixel_detection(int(CX), int(CY))
    result = adapter.DetectionLocalizer.project(
        node, detection, make_depth_image(), info, make_header())
    assert result.location_valid
    assert result.map_position['x'] == pytest.approx(0.0, abs=1e-6)
    assert result.map_position['y'] == pytest.approx(0.0, abs=1e-6)
    assert result.map_position['z'] == pytest.approx(DEPTH_M, abs=1e-9)


def test_off_center_radial_distortion_shifts_the_backprojected_point(adapter):
    """An off-center ROI under real distortion must differ from the naive
    (undistorted-as-if-ideal) pinhole answer - proof the undistort step is
    actually being applied, not silently skipped."""
    depth_array = np.full((HEIGHT, WIDTH), DEPTH_M, dtype=np.float32)
    node = make_node(adapter, depth_array)
    off_u, off_v = int(CX) + 15, int(CY) + 10
    naive_x = (off_u - CX) * DEPTH_M / FX
    naive_y = (off_v - CY) * DEPTH_M / FY

    distorted = make_info('rational_polynomial',
                          [0.15, -0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    result = adapter.DetectionLocalizer.project(
        node, single_pixel_detection(off_u, off_v), make_depth_image(),
        distorted, make_header())
    assert result.location_valid
    assert result.map_position['x'] != pytest.approx(naive_x, abs=1e-6)
    assert result.map_position['y'] != pytest.approx(naive_y, abs=1e-6)

    rectified = make_info('plumb_bob', [0., 0., 0., 0., 0.])
    baseline = adapter.DetectionLocalizer.project(
        node, single_pixel_detection(off_u, off_v), make_depth_image(),
        rectified, make_header())
    assert baseline.map_position['x'] == pytest.approx(naive_x, abs=1e-9)
    assert baseline.map_position['y'] == pytest.approx(naive_y, abs=1e-9)


def test_unsupported_distortion_model_rejected(adapter):
    node = make_node(adapter, np.zeros((HEIGHT, WIDTH), dtype=np.float32))
    info = make_info('equidistant', [0., 0., 0., 0.])
    with pytest.raises(ValueError, match='UNSUPPORTED_DISTORTION_MODEL'):
        adapter.DetectionLocalizer.project(
            node, make_detection(CX, CY), make_depth_image(), info,
            make_header())


def test_distortion_coefficient_count_mismatch_rejected(adapter):
    node = make_node(adapter, np.zeros((HEIGHT, WIDTH), dtype=np.float32))
    info = make_info('plumb_bob', [0., 0., 0.])  # plumb_bob needs 5
    with pytest.raises(ValueError, match='DISTORTION_COEFFICIENT_COUNT_MISMATCH'):
        adapter.DetectionLocalizer.project(
            node, make_detection(CX, CY), make_depth_image(), info,
            make_header())


def test_depth_calibration_size_mismatch_rejected(adapter):
    node = make_node(adapter, np.zeros((HEIGHT, WIDTH), dtype=np.float32))
    info = make_info('plumb_bob', [0., 0., 0., 0., 0.])
    info.width = WIDTH + 1
    with pytest.raises(ValueError, match='DEPTH_CALIBRATION_SIZE_MISMATCH'):
        adapter.DetectionLocalizer.project(
            node, make_detection(CX, CY), make_depth_image(), info,
            make_header())
