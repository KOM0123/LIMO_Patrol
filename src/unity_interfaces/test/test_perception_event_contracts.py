from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PointStamped
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from unity_interfaces.msg import (
    DetectionReference,
    Event,
    EventResponseState,
    LiquidMask,
    LiquidMaskArray,
    LocalizedDetection,
    LocalizedDetectionArray,
)
from unity_interfaces.srv import ExecuteEventStep


def roundtrip(value):
    return deserialize_message(serialize_message(value), type(value))


def reference(index=0):
    return DetectionReference(
        source_header=Header(
            stamp=Time(sec=100, nanosec=25), frame_id="camera_color_optical_frame"
        ),
        detection_index=index,
    )


def test_mask_preserves_source_index_and_image_dimensions():
    ref = reference(2)
    image = Image(
        header=ref.source_header,
        height=2,
        width=3,
        encoding="mono8",
        is_bigendian=0,
        step=3,
        data=[0, 255, 255, 0, 0, 255],
    )
    mask = LiquidMask(
        detection=ref,
        valid=True,
        mask=image,
        area_px=3,
        confidence=0.75,
    )
    batch = LiquidMaskArray(header=ref.source_header, masks=[mask])
    restored = roundtrip(batch)
    assert restored == batch
    assert restored.masks[0].area_px == sum(v != 0 for v in image.data)
    assert restored.masks[0].detection.detection_index == 2


def test_missing_mask_is_not_a_negative_detection():
    missing = LiquidMask(detection=reference(), reason_code="VISION_MASK_UNAVAILABLE")
    assert not missing.valid
    assert roundtrip(missing) == missing


def test_localized_batch_keeps_camera_reference_and_map_frame():
    ref = reference(1)
    map_header = Header(stamp=ref.source_header.stamp, frame_id="map")
    located = LocalizedDetection(
        header=map_header,
        detection=ref,
        class_id="test_liquid",
        confidence=0.75,
        map_position=Point(x=1.0, y=2.0, z=0.0),
        location_valid=True,
        location_quality="DEPTH_TF_VALID",
    )
    unavailable = LocalizedDetection(
        header=map_header,
        detection=reference(2),
        class_id="test_tool",
        confidence=0.5,
        reason_code="LOCALIZATION_DEPTH_UNAVAILABLE",
    )
    batch = LocalizedDetectionArray(header=map_header, detections=[located, unavailable])
    assert roundtrip(batch) == batch
    assert not unavailable.location_valid
    assert unavailable.location_quality == "UNAVAILABLE"
    assert located.header.frame_id != located.detection.source_header.frame_id


def test_event_links_multiple_observations_and_mission_context():
    event = Event(
        event_id="event-test-1",
        scenario_id=1,
        status=Event.ACTIVE,
        event_type="test_liquid",
        observations=[reference(0), reference(1)],
        trajectory_id="test_trajectory",
        waypoint_id="test_wp",
    )
    assert roundtrip(event) == event
    assert event.scenario_id != event.observations[0].detection_index


@pytest.mark.parametrize(
    "step",
    [
        "STOP",
        "SAVE_EVIDENCE",
        "MAP_MARKER",
        "ALERT",
        "REGISTER_KEEPOUT",
        "DETOUR",
        "CONTINUE",
    ],
)
def test_step_request_has_distinct_event_workflow_and_command_ids(step):
    assert getattr(ExecuteEventStep.Request, step) == step
    request = ExecuteEventStep.Request(
        command_id="command-test-" + step,
        response_id="response-test-1",
        event_id="event-test-1",
        scenario_id=1,
        step=step,
        actor="unity_event_manager",
        stamp=Time(sec=101),
        observations=[reference()],
        location=PointStamped(
            header=Header(stamp=Time(sec=100, nanosec=25), frame_id="map"),
            point=Point(x=1.0, y=2.0, z=0.0),
        ),
        location_valid=True,
    )
    assert roundtrip(request) == request
    assert request.stamp != request.observations[0].source_header.stamp
    assert not ExecuteEventStep.Response().accepted


def test_stop_can_refer_to_an_event_without_a_map_location():
    request = ExecuteEventStep.Request(
        command_id="command-stop",
        response_id="response-1",
        event_id="event-1",
        scenario_id=1,
        step=ExecuteEventStep.Request.STOP,
        observations=[reference()],
    )
    assert not request.location_valid
    assert roundtrip(request) == request


def test_progress_defaults_never_imply_saved_evidence_or_step_success():
    progress = EventResponseState()
    assert progress.state == EventResponseState.UNKNOWN
    assert not progress.evidence_committed
    assert progress.keepout_zone_id == ""
    assert progress.original_image_path == ""
    assert progress.annotated_image_path == ""


def test_saved_evidence_progress_keeps_command_correlation():
    progress = EventResponseState(
        stamp=Time(sec=102),
        response_id="response-1",
        event_id="event-1",
        command_id="command-save",
        scenario_id=1,
        step="SAVE_EVIDENCE",
        state=EventResponseState.SUCCEEDED,
        component="unity_event_manager",
        evidence_committed=True,
        original_image_path="events/event-1/original.jpg",
        annotated_image_path="events/event-1/annotated.jpg",
    )
    assert roundtrip(progress) == progress
