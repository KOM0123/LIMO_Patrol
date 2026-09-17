"""생산자 충돌, 지연 이미지, 프레임 중복의 병합 동작을 검증한다."""

from collections import OrderedDict
from types import MethodType, SimpleNamespace
import time
import numpy as np
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from unity_vision.detection_merger import DetectionMerger
from unity_vision.frame_cache import FrameCache


def node_fixture(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    arrays, images = [], []
    node = SimpleNamespace(
        frames=FrameCache(90, 3.0),
        pending=OrderedDict(),
        finished=OrderedDict(),
        output=SimpleNamespace(publish=arrays.append),
        images=SimpleNamespace(publish=images.append),
        bridge=SimpleNamespace(
            imgmsg_to_cv2=lambda *a: np.zeros((8, 8, 3), np.uint8), cv2_to_imgmsg=lambda *a: Image()
        ),
        get_logger=lambda: SimpleNamespace(warning=lambda *a: None, error=lambda *a: None),
    )
    for name in ("on_image", "on_detection", "tick"):
        setattr(node, name, MethodType(getattr(DetectionMerger, name), node))
    return node, clock, arrays, images


def source(label):
    frame = Image()
    frame.header.frame_id = "camera"
    frame.header.stamp.sec = 1
    item = Detection2D(header=frame.header)
    item.bbox.center.position.x = 3.0
    item.bbox.center.position.y = 3.0
    item.bbox.size_x = item.bbox.size_y = 2.0
    hypothesis = ObjectHypothesisWithPose()
    hypothesis.hypothesis.class_id = label
    hypothesis.hypothesis.score = 0.9
    item.results = [hypothesis]
    return frame, Detection2DArray(header=frame.header, detections=[item])


def test_two_sources_become_one_index_space(monkeypatch):
    node, _, arrays, images = node_fixture(monkeypatch)
    frame, liquid = source("liquid")
    _, yolo = source("box")
    node.on_image(frame)
    node.on_detection("yolo", yolo)
    node.on_detection("liquid", liquid)
    node.tick()
    assert len(arrays) == len(images) == 1
    assert [d.results[0].hypothesis.class_id for d in arrays[0].detections] == ["liquid", "box"]
    assert arrays[0].header == images[0].header == frame.header
    node.on_detection("liquid", liquid)
    node.tick()
    assert len(arrays) == 1


def test_delayed_image_is_waited_for_without_substitution(monkeypatch):
    node, clock, arrays, _ = node_fixture(monkeypatch)
    frame, liquid = source("liquid")
    node.on_detection("liquid", liquid)
    clock[0] += 0.6
    node.tick()
    assert not arrays
    node.on_image(frame)
    node.tick()
    assert len(arrays) == 1


def test_missing_frame_is_dropped_at_deadline(monkeypatch):
    node, clock, arrays, _ = node_fixture(monkeypatch)
    _, liquid = source("liquid")
    node.on_detection("liquid", liquid)
    clock[0] += 2.1
    node.tick()
    assert not arrays and not node.pending
