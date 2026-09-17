from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import Point, Pose
from limo_msgs.msg import LimoStatus as VendorStatus
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message, get_service
from std_msgs.msg import Header
from unity_interfaces.msg import (
    ComponentReadiness,
    Event,
    EventArray,
    LimoStatusSnapshot,
    MissionState,
    Readiness,
    SafetyState,
    DetectionReference,
    LiquidMask,
    LiquidMaskArray,
    LocalizedDetection,
    LocalizedDetectionArray,
    EventResponseState,
)
from unity_interfaces.srv import (
    MissionCommand,
    ReleaseSafety,
    SetEstop,
    SetEventStatus,
    ExecuteEventStep,
)


MESSAGES = (
    ComponentReadiness,
    Readiness,
    MissionState,
    SafetyState,
    LimoStatusSnapshot,
    Event,
    EventArray,
    DetectionReference,
    LiquidMask,
    LiquidMaskArray,
    LocalizedDetection,
    LocalizedDetectionArray,
    EventResponseState,
)
SERVICES = (
    MissionCommand,
    SetEstop,
    ReleaseSafety,
    SetEventStatus,
    ExecuteEventStep,
)
WIRE_TYPES = MESSAGES + tuple(
    part for service in SERVICES for part in (service.Request, service.Response)
)


def roundtrip(value):
    return deserialize_message(serialize_message(value), type(value))


@pytest.mark.parametrize("message_type", WIRE_TYPES)
def test_generated_type_support_and_default_roundtrip(message_type):
    value = message_type()
    assert roundtrip(value) == value


@pytest.mark.parametrize("interface_type", MESSAGES + SERVICES)
def test_installed_definition_and_runtime_lookup(interface_type):
    kind = "msg" if interface_type in MESSAGES else "srv"
    name = interface_type.__name__
    share = Path(get_package_share_directory("unity_interfaces"))
    installed = share / kind / (name + "." + kind)
    source = Path(__file__).resolve().parents[1] / kind / installed.name
    assert installed.read_bytes() == source.read_bytes()
    lookup = get_message if kind == "msg" else get_service
    assert lookup("unity_interfaces/" + kind + "/" + name) is interface_type


@pytest.mark.parametrize("service", SERVICES)
def test_common_command_response_contract(service):
    assert service.Response.get_fields_and_field_types() == {
        "accepted": "boolean",
        "command_id": "string",
        "result_code": "string",
        "message": "string",
        "current_state": "string",
        "stamp": "builtin_interfaces/Time",
    }
    request_fields = service.Request.get_fields_and_field_types()
    assert request_fields["command_id"] == "string"
    assert request_fields["actor"] == "string"
    assert request_fields["stamp"] == "builtin_interfaces/Time"
    assert service.Response().accepted is False
    response = service.Response(
        accepted=False,
        command_id="request-001",
        result_code="MISSION_READINESS_NOT_READY",
        message="Required check is not ready",
        current_state="SELF_CHECK",
        stamp=Time(sec=13, nanosec=25),
    )
    assert roundtrip(response) == response


def test_initial_status_does_not_imply_readiness_or_motion():
    assert not ComponentReadiness().ready
    assert not Readiness().ready
    assert Readiness().components == []
    assert MissionState().state == MissionState.BOOT
    assert MissionState().waypoint_index == -1
    assert MissionState().completed_loops == 0
    assert SafetyState().state == SafetyState.UNKNOWN
    assert SafetyState().linear_speed_limit == 0.0
    assert SafetyState().angular_speed_limit == 0.0
    assert LimoStatusSnapshot().stale
    assert not LimoStatusSnapshot().has_received
    assert not LimoStatusSnapshot().source_stamp_valid
    assert not ReleaseSafety.Request().acknowledgement


def test_vendor_stamp_is_preserved_separately_from_receipt_time():
    raw = VendorStatus(
        header=Header(stamp=Time(sec=7, nanosec=123), frame_id="base_link"),
        vehicle_state=1,
        control_mode=1,
        battery_voltage=25.1,
        error_code=65535,
        motion_mode=0,
    )
    value = LimoStatusSnapshot(
        stamp=Time(sec=103),
        raw=raw,
        received_at=Time(sec=100),
        age=Duration(sec=3),
        has_received=True,
        stale=True,
        source_stamp_valid=False,
    )
    restored = roundtrip(value)
    assert restored == value
    assert restored.raw.header.stamp != restored.received_at
    assert restored.raw.error_code == 65535
    assert restored.raw.motion_mode == 0


def test_readiness_components_preserve_failure_reason():
    value = Readiness(
        stamp=Time(sec=10),
        ready=False,
        components=[
            ComponentReadiness(component="lidar", ready=True, stamp=Time(sec=10)),
            ComponentReadiness(
                component="localization",
                ready=False,
                reason_code="LOCALIZATION_TF_UNAVAILABLE",
                message="No map to base_link transform",
                stamp=Time(sec=10),
            ),
        ],
    )
    assert roundtrip(value) == value


def test_mission_progress_and_safety_limits_roundtrip():
    mission = MissionState(
        stamp=Time(sec=12),
        state=MissionState.PAUSED,
        trajectory_id="test_route",
        waypoint_index=2,
        waypoint_id="test_wp",
        completed_loops=3,
    )
    safety = SafetyState(
        stamp=Time(sec=12),
        state=SafetyState.ESTOP_LATCHED,
        latched=True,
        reason_code="SAFETY_ESTOP_OPERATOR",
        message="Operator stop",
        linear_speed_limit=0.0,
        angular_speed_limit=0.0,
    )
    assert roundtrip(mission) == mission
    assert roundtrip(safety) == safety


def test_event_batch_preserves_valid_and_unavailable_locations():
    pose = Pose()
    pose.orientation.w = 1.0
    located = Event(
        header=Header(stamp=Time(sec=20), frame_id="map"),
        event_id="event-test-1",
        event_type="test_liquid",
        confidence=0.75,
        status=Event.ACTIVE,
        first_seen=Time(sec=10),
        last_seen=Time(sec=20),
        map_position=Point(x=1.0, y=2.0, z=0.0),
        location_valid=True,
        location_quality="test_valid",
        robot_pose=pose,
        robot_pose_valid=True,
        original_image_path="events/test-1/original.jpg",
        annotated_image_path="events/test-1/annotated.jpg",
    )
    unavailable = Event(
        header=Header(stamp=Time(sec=20), frame_id="map"),
        event_id="event-test-2",
        event_type="test_cabinet",
        status=Event.ACKNOWLEDGED,
    )
    assert not unavailable.location_valid
    assert not unavailable.robot_pose_valid
    assert unavailable.location_quality == Event.LOCATION_UNAVAILABLE
    value = EventArray(
        header=Header(stamp=Time(sec=20), frame_id="map"),
        events=[located, unavailable],
    )
    assert roundtrip(value) == value
    assert {
        Event.ACTIVE,
        Event.ACKNOWLEDGED,
        Event.IN_PROGRESS,
        Event.CLEARED,
        Event.FALSE_POSITIVE,
    } == {
        "ACTIVE",
        "ACKNOWLEDGED",
        "IN_PROGRESS",
        "CLEARED",
        "FALSE_POSITIVE",
    }


@pytest.mark.parametrize(
    "command",
    [
        MissionCommand.Request.START,
        MissionCommand.Request.PAUSE,
        MissionCommand.Request.RESUME,
        MissionCommand.Request.CANCEL,
        MissionCommand.Request.RETURN,
    ],
)
def test_mission_command_values_roundtrip(command):
    assert command in {"START", "PAUSE", "RESUME", "CANCEL", "RETURN"}
    value = MissionCommand.Request(
        command_id="request-test",
        command=command,
        trajectory_id="test_route",
        actor="test_operator",
        stamp=Time(sec=21),
    )
    assert roundtrip(value) == value


@pytest.mark.parametrize(
    "payload",
    [
        SetEstop.Request(
            command_id="stop-1", activate=True, actor="test_operator", stamp=Time(sec=22)
        ),
        ReleaseSafety.Request(
            command_id="release-1", actor="test_admin", acknowledgement=True, stamp=Time(sec=23)
        ),
        SetEventStatus.Request(
            command_id="event-1",
            event_id="event-test-1",
            target_status=Event.IN_PROGRESS,
            actor="test_admin",
            note="점검 시작",
            stamp=Time(sec=24),
        ),
    ],
)
def test_other_command_payloads_roundtrip(payload):
    assert roundtrip(payload) == payload
