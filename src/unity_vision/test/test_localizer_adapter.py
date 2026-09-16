"""Exercise the callback with real Unity messages, no Node or DDS creation.

vision_msgs is absent on this PC; only its imported array type is substituted.
This is a callback contract test, not standard-message serialization coverage.
"""

import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from std_msgs.msg import Header

from unity_vision.frame_cache import FrameCache
from unity_vision.localizer_core import LocalizationResult


@pytest.fixture
def adapter():
    path = Path(__file__).parents[1] / 'unity_vision/detection_localizer.py'
    spec = importlib.util.spec_from_file_location('localizer_under_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {
            'vision_msgs.msg': SimpleNamespace(Detection2DArray=object)}):
        spec.loader.exec_module(module)
    return module


def test_callback_retains_failed_index_and_source_header(adapter):
    sent = []
    node = SimpleNamespace(
        values={'sync_tolerance_sec': .01}, depth=FrameCache(2, 1.),
        info=FrameCache(2, 1.), pub=SimpleNamespace(publish=sent.append))
    header = Header(frame_id='camera_optical')
    header.stamp.sec = 10
    candidate = SimpleNamespace(results=[SimpleNamespace(hypothesis=
        SimpleNamespace(class_id='liquid', score=.9))])
    message = SimpleNamespace(header=header, detections=[candidate, candidate])
    adapter.DetectionLocalizer.on_detections(node, message)
    assert sent[0].header.frame_id == 'map'
    assert len(sent[0].detections) == 2
    for index, item in enumerate(sent[0].detections):
        assert item.detection.detection_index == index
        assert item.detection.source_header == header
        assert item.header.stamp == header.stamp
        assert not item.location_valid
        assert item.reason_code == 'SYNCHRONIZED_DEPTH_UNAVAILABLE'


def test_callback_valid_position_and_empty_batch(adapter):
    sent = []
    cache = FrameCache(2, 10.)
    cache.put(('camera', 10000000000), object(), adapter.time.monotonic())
    node = SimpleNamespace(
        values={'sync_tolerance_sec': .01}, depth=cache, info=cache,
        pub=SimpleNamespace(publish=sent.append),
        project=lambda *args: (
            LocalizationResult(dict(x=1., y=2., z=3.), True, 'OK'), 0.2))
    header = Header(frame_id='camera')
    header.stamp.sec = 10
    candidate = SimpleNamespace(results=[SimpleNamespace(hypothesis=
        SimpleNamespace(class_id='liquid', score=.9))])
    message = SimpleNamespace(header=header, detections=[candidate])
    adapter.DetectionLocalizer.on_detections(node, message)
    assert sent[0].detections[0].map_position.y == 2.
    assert sent[0].detections[0].extent_radius_m == pytest.approx(0.2)
    message.detections = []
    adapter.DetectionLocalizer.on_detections(node, message)
    assert sent[1].detections == []
