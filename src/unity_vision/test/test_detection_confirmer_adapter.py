from types import MethodType, SimpleNamespace

from unity_interfaces.msg import LocalizedDetection, LocalizedDetectionArray

from unity_vision.detection_confirmer import DetectionConfirmerAdapter
from unity_vision.detection_confirmer_core import DetectionConfirmer


def make_node(confirm_count=2, window_sec=5.0, radius_m=1.0):
    published = []
    node = SimpleNamespace(
        _confirmer=DetectionConfirmer(
            confirm_count=confirm_count, window_sec=window_sec, radius_m=radius_m
        ),
        _pub=SimpleNamespace(publish=published.append),
    )
    node.on_detections = MethodType(DetectionConfirmerAdapter.on_detections, node)
    return node, published


def make_detection(class_id="liquid", x=0.0, frame=1):
    detection = LocalizedDetection(
        class_id=class_id, confidence=0.9, location_valid=True, location_quality="OK"
    )
    detection.header.frame_id = "map"
    detection.detection.source_header.frame_id = "camera"
    detection.detection.source_header.stamp.sec = frame
    detection.map_position.x = x
    return detection


def batch(*detections):
    message = LocalizedDetectionArray()
    message.header.frame_id = "map"
    message.detections = list(detections)
    return message


def test_forwards_nothing_before_confirm_count_is_reached():
    node, published = make_node(confirm_count=2)
    node.on_detections(batch(make_detection()))
    assert len(published) == 1 and published[0].detections == []


def test_forwards_only_once_confirmed():
    node, published = make_node(confirm_count=2)
    node.on_detections(batch(make_detection()))
    node.on_detections(batch(make_detection(frame=2)))
    assert len(published) == 2
    assert published[0].detections == []
    assert len(published[1].detections) == 1
    assert published[1].header.frame_id == "map"


def test_mixed_batch_forwards_only_the_confirmed_ones():
    node, published = make_node(confirm_count=1)
    node.on_detections(
        batch(make_detection(class_id="liquid"), make_detection(class_id="debris", x=50.0))
    )
    assert len(published) == 1
    assert len(published[0].detections) == 2

    node.on_detections(
        batch(make_detection(class_id="liquid"), make_detection(class_id="debris", x=50.0))
    )
    assert len(published) == 2
    assert published[-1].detections == []


def test_duplicate_boxes_from_one_frame_do_not_confirm():
    node, published = make_node(confirm_count=2)
    node.on_detections(batch(make_detection(), make_detection(x=0.01)))
    node.on_detections(batch(make_detection()))
    assert len(published) == 2 and all(not message.detections for message in published)
    node.on_detections(batch(make_detection(frame=2)))
    assert len(published) == 3 and len(published[-1].detections) == 1
