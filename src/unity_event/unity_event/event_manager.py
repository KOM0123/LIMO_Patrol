"""확정 탐지에 정지·증거 저장·구역·우회 절차를 적용한다. 원본 촬영 시각이 다른 이미지는 대체 증거로 쓰지 않는다."""

from collections import defaultdict
import copy
import json
import math
import time
from uuid import uuid4

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import Image
from unity_event.event_core import EventProcessor, TERMINAL
from unity_event.file_log import read_log
from unity_event.response_core import ResponseSequence
from unity_interfaces.msg import (
    AudioEvent,
    DetectionReference,
    Event,
    EventArray,
    EventResponseState,
    LocalizedDetectionArray,
)
from unity_interfaces.srv import ExecuteEventStep, SetEventStatus, RetryEventResponse
from unity_utils.authorization import authorized, token_path
from unity_vision.frame_cache import FrameCache, header_key

IMPLEMENTATION_STATUS = "implemented_offline_tested"


class EventManager(Node):
    def __init__(self):
        super().__init__("unity_event_manager")
        self._admin_token_file = self.declare_parameter("admin_token_file", token_path()).value
        self.config = {}
        for name in (
            "runtime_root",
            "class_scenarios_json",
            "map_id",
            "map_version",
            "source_stream",
            "source_session_id",
            "confirmed_input_topic",
        ):
            self.declare_parameter(name, rclpy.Parameter.Type.STRING)
            value = self.get_parameter(name).value
            if not value:
                raise ValueError(f"explicit {name} required")
            self.config[name] = value
        if self.config["confirmed_input_topic"] == "/unity/localized_detections":
            raise ValueError("raw localized detections are not confirmed events")
        self.classes = json.loads(self.config["class_scenarios_json"])
        for name in ("dedup_radius_m", "dedup_window_sec", "frame_ttl_sec", "response_timeout_sec"):
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
            value = self.get_parameter(name).value
            if value is None or not math.isfinite(value) or value <= 0:
                raise ValueError(f"positive finite {name} required")
            self.config[name] = value
        self.core = EventProcessor(
            self.config["runtime_root"],
            class_scenarios=self.classes,
            dedup_radius_m=self.config["dedup_radius_m"],
            dedup_window_ns=int(self.config["dedup_window_sec"] * 1e9),
        )
        self.epoch = str(uuid4())
        self.bridge = CvBridge()
        self.original = FrameCache(90, self.config["frame_ttl_sec"])
        self.annotated = FrameCache(90, self.config["frame_ttl_sec"])
        self.flows = {}
        self.events_pub = self.create_publisher(EventArray, "/unity/events", 10)
        self.result_pub = self.create_publisher(
            EventResponseState, "/unity/event_response/state", 10
        )
        self.audio_pub = self.create_publisher(AudioEvent, "/unity/audio/event", 10)
        self.restore_flows()
        self._event_clients = {
            owner: self.create_client(ExecuteEventStep, endpoint)
            for owner, endpoint in (
                ("unity_safety_supervisor", "/unity/safety/execute_event_step"),
                ("unity_navigation_adapter", "/unity/navigation/execute_event_step"),
                ("unity_mission_manager", "/unity/mission/execute_event_step"),
            )
        }
        for topic, cache in (
            ("/camera/color/image_raw", self.original),
            ("/unity/detection_image", self.annotated),
        ):
            self.create_subscription(
                Image,
                topic,
                lambda msg, target=cache: target.put(header_key(msg.header), msg, time.monotonic()),
                qos_profile_sensor_data,
            )
        self.create_subscription(
            LocalizedDetectionArray, self.config["confirmed_input_topic"], self.on_confirmed, 10
        )
        self.create_subscription(
            EventResponseState, "/unity/event_response/state", self.on_result, 10
        )
        self.create_service(SetEventStatus, "/unity/events/set_status", self.set_status)
        self.create_service(RetryEventResponse, "/unity/events/retry", self.on_retry)
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def restore_flows(self):
        replay = read_log(self.config["runtime_root"], kind="response_snapshot")
        if not (
            replay.complete
            or (not replay.loaded and replay.issues == ["NOT_LOADED: log file missing"])
        ):
            raise ValueError("response history requires recovery: " + "; ".join(replay.issues))
        by_response = defaultdict(list)
        latest_response_for_event = {}
        for record in replay.records:
            request = record["payload"]["request"]
            by_response[request["response_id"]].append(record["payload"])
            latest_response_for_event[request["event_id"]] = request["response_id"]
        for event_id, response_id in latest_response_for_event.items():
            existing = self.core.events.get(event_id)
            if existing is not None and existing["event"]["status"] in TERMINAL:
                continue
            group = by_response[response_id]
            sequence = ResponseSequence.reconstruct(self.config["response_timeout_sec"], group)
            if sequence is None:
                continue
            observation = group[-1]["request"]["observations"][0]
            detection = dict(
                detection=dict(
                    source_header=observation["source_header"],
                    detection_index=observation["detection_index"],
                ),
                map_position=group[-1]["request"]["location"]["point"],
                location_valid=group[-1]["request"]["location_valid"],
            )
            self.flows[event_id] = dict(
                sequence=sequence,
                detection=detection,
                original=None,
                annotated=None,
                received_ns=0,
                request=None,
                event=existing["event"] if existing else None,
                abort_reported=True,
            )
            self.result_pub.publish(
                EventResponseState(
                    stamp=self.get_clock().now().to_msg(),
                    event_id=event_id,
                    response_id=sequence.response_id,
                    command_id="",
                    scenario_id=sequence.scenario_id,
                    step=sequence.steps[sequence.index],
                    state="BLOCKED",
                    result_code=sequence.reason,
                    component="unity_event_manager",
                )
            )

    def set_status(self, request, response):
        response.command_id = request.command_id
        response.stamp = self.get_clock().now().to_msg()
        if not authorized(getattr(self, "_admin_token_file", ""), request.auth_token):
            response.result_code = "AUTHENTICATION_NOT_CONFIGURED"
            return response
        flow = self.flows.get(request.event_id)
        if flow and flow["sequence"].state != "SUCCEEDED":
            response.result_code = "RESPONSE_NOT_COMPLETE"
            response.message = "정지·우회 흐름을 먼저 복구해야 합니다."
            return response
        command = message_to_ordereddict(request)
        command.pop("auth_token", None)
        result = self.core.set_status(
            command, authorized=True, ros_time_ns=self.get_clock().now().nanoseconds
        )
        response.accepted, response.result_code = result.accepted, result.code
        response.message = result.message or ""
        if result.accepted:
            response.current_state = result.event["status"]
            self.publish_events()
        return response

    def on_retry(self, request, response):
        allowed = authorized(self._admin_token_file, request.auth_token)
        response.accepted = self.retry_detour(request.event_id, authorized=allowed)
        response.result_code = (
            "RETRY_STARTED" if response.accepted else "NOT_AUTHORIZED_OR_NOT_RETRYABLE"
        )
        return response

    def on_confirmed(self, message):
        for detection in message.detections:
            value = message_to_ordereddict(detection)
            if any(
                flow["detection"]["detection"] == value["detection"] for flow in self.flows.values()
            ):
                continue
            if len(self.flows) >= 8:
                self.get_logger().error("EVENT_FLOW_CAPACITY: confirmation intake blocked")
                return
            if detection.class_id not in self.classes:
                self.get_logger().error("UNMAPPED_CONFIRMED_CLASS")
                continue
            now = time.monotonic()
            received_ns = int(now * 1e9)
            try:
                eid = self.core.reserve_event_id(
                    value,
                    map_id=self.config["map_id"],
                    map_version=self.config["map_version"],
                    clock_epoch=self.epoch,
                    received_at_ns=received_ns,
                )
                if eid in self.flows:
                    continue
                existing = self.core.events.get(eid)
                if existing and existing["event"]["status"] not in ("CLEARED", "FALSE_POSITIVE"):
                    continue
                sequence = ResponseSequence(
                    eid, self.classes[detection.class_id], self.config["response_timeout_sec"]
                )
                key = header_key(detection.detection.source_header)

                self.flows[eid] = dict(
                    sequence=sequence,
                    detection=value,
                    original=self.original.get(key, now),
                    annotated=self.annotated.get(key, now),
                    received_ns=received_ns,
                    request=None,
                    event=None,
                )
                self.advance(self.flows[eid])
            except (ValueError, TypeError, KeyError) as exc:
                self.get_logger().error("CONFIRMED_INPUT_REJECTED: " + str(exc))

    def advance(self, flow):
        sequence = flow["sequence"]
        step = sequence.next_request(time.monotonic())
        if step is None:
            return
        request = ExecuteEventStep.Request(
            event_id=step.event_id,
            response_id=step.response_id,
            command_id=step.command_id,
            scenario_id=step.scenario_id,
            step=step.step,
            actor="unity_event_manager",
            stamp=self.get_clock().now().to_msg(),
        )
        source = flow["detection"]
        reference = request.observations
        observation = DetectionReference()
        set_message_fields(observation, source["detection"])
        reference.append(observation)
        request.observations = reference
        request.location.header.frame_id = "map"
        set_message_fields(request.location.point, source["map_position"])
        request.location_valid = source["location_valid"]

        request.zone_radius_m = float(source.get("extent_radius_m", 0.0))
        flow["request"] = request
        if step.owner == "unity_event_manager":
            self.local_step(flow)
        else:
            client = self._event_clients[step.owner]
            if not client.service_is_ready():
                sequence.state, sequence.reason = "BLOCKED", "OWNER_UNAVAILABLE"
                return
            future = client.call_async(request)

            def accepted(done):
                if (
                    sequence.request is None
                    or sequence.request.command_id != request.command_id
                    or sequence.state != "RUNNING"
                ):
                    return
                try:
                    response = done.result()
                    if not response.accepted:
                        sequence.state, sequence.reason = "BLOCKED", response.result_code
                except Exception as exc:  # noqa: B902
                    sequence.state, sequence.reason = "BLOCKED", str(exc)

            future.add_done_callback(accepted)

    def local_step(self, flow):
        request = flow["request"]
        result = EventResponseState(
            event_id=request.event_id,
            response_id=request.response_id,
            command_id=request.command_id,
            scenario_id=request.scenario_id,
            step=request.step,
            component="unity_event_manager",
            state="SUCCEEDED",
            result_code="OK",
            stamp=self.get_clock().now().to_msg(),
        )
        try:
            if request.step == "SAVE_EVIDENCE":
                # DDS의 토픽 간 전달 순서는 보장되지 않으므로 정확한 프레임을 한 번 더 찾는다.
                key = header_key(request.observations[0].source_header)
                now = time.monotonic()
                if flow["original"] is None:
                    flow["original"] = self.original.get(key, now)
                if flow["annotated"] is None:
                    flow["annotated"] = self.annotated.get(key, now)
                if (flow["original"] is None or flow["annotated"] is None) and (
                    now - flow["received_ns"] / 1e9 < self.config["frame_ttl_sec"]
                ):
                    flow["waiting_evidence"] = True
                    return
                flow["waiting_evidence"] = False
                encoded = []
                for image in (flow["original"], flow["annotated"]):
                    if image is None:
                        raise ValueError("EXACT_EVIDENCE_FRAME_UNAVAILABLE")
                    pixels = self.bridge.imgmsg_to_cv2(image, "bgr8")
                    ok, jpeg = cv2.imencode(".jpg", pixels)
                    if not ok:
                        raise ValueError("JPEG_ENCODING_FAILED")
                    encoded.append(jpeg.tobytes())
                registered = self.core.register(
                    flow["detection"],
                    confirmed=True,
                    source_stream=self.config["source_stream"],
                    source_session_id=self.config["source_session_id"],
                    image_header=flow["detection"]["detection"]["source_header"],
                    original_jpeg=encoded[0],
                    annotated_jpeg=encoded[1],
                    clock_epoch=self.epoch,
                    received_at_ns=flow["received_ns"],
                    ros_time_ns=self.get_clock().now().nanoseconds,
                    map_id=self.config["map_id"],
                    map_version=self.config["map_version"],
                    reserved_event_id=request.event_id,
                )
                if not registered.accepted:
                    raise ValueError(registered.code)
                flow["event"] = registered.event
                result.evidence_committed = True
                result.original_image_path = registered.event["original_image_path"]
                result.annotated_image_path = registered.event["annotated_image_path"]
                flow["original"] = flow["annotated"] = None
                self.publish_events()
            elif request.step == "MAP_MARKER":
                if not flow["event"] or not flow["event"]["location_valid"]:
                    raise ValueError("LOCATION_UNAVAILABLE")
                self.publish_events()
            elif request.step != "ALERT":
                raise ValueError("UNSUPPORTED_LOCAL_STEP")
            if request.step == "ALERT":
                pending = copy.deepcopy(result)
                pending.state = "RUNNING"
                pending.result_code = "QUEUING_ALERT"
                record = self.core.store.append(
                    "response_snapshot",
                    dict(
                        request=message_to_ordereddict(request),
                        state=message_to_ordereddict(pending),
                    ),
                    ros_time_ns=self.get_clock().now().nanoseconds,
                )
                self.core.store.append(
                    "sync_update",
                    dict(
                        message_id=request.command_id,
                        source_log_id=record["log_id"],
                        source_sequence=record["sequence"],
                        sync_state="PENDING",
                    ),
                    ros_time_ns=self.get_clock().now().nanoseconds,
                )

                self.audio_pub.publish(
                    AudioEvent(
                        stamp=self.get_clock().now().to_msg(),
                        source="unity_event_manager",
                        event_code="EVENT_ACTIVE",
                        priority=(
                            AudioEvent.INFO if request.scenario_id == 6 else AudioEvent.DANGER
                        ),
                        text=f"{flow['event']['event_type']} event at {request.event_id}",
                        dedup_key=request.event_id,
                    )
                )
        except (OSError, ValueError, RuntimeError, cv2.error) as exc:
            result.state, result.result_code = "BLOCKED", str(exc)
        self.on_result(result)

    def on_result(self, result):
        flow = self.flows.get(result.event_id)
        if flow is None:
            return
        sequence = flow["sequence"]
        request = sequence.request
        if request is None or sequence.state != "RUNNING":
            return
        for field in ("event_id", "response_id", "command_id", "scenario_id", "step"):
            if getattr(result, field) != getattr(request, field):
                return
        if result.component != request.owner:
            return
        try:
            self.core.store.append(
                "response_snapshot",
                dict(
                    request=message_to_ordereddict(flow["request"]),
                    state=message_to_ordereddict(result),
                ),
                ros_time_ns=self.get_clock().now().nanoseconds,
            )
        except (OSError, ValueError) as exc:
            sequence.state, sequence.reason = "BLOCKED", "RESPONSE_LOG_FAILED"
            self.get_logger().error(str(exc))
            return
        if result.component == "unity_event_manager":
            self.result_pub.publish(result)
        if flow["sequence"].complete(message_to_ordereddict(result), time.monotonic()):
            self.advance(flow)

    def publish_events(self):
        batch = EventArray()
        batch.header.frame_id = "map"
        batch.header.stamp = self.get_clock().now().to_msg()
        for payload in self.core.events.values():
            event = Event()
            set_message_fields(event, copy.deepcopy(payload["event"]))
            batch.events.append(event)
        self.events_pub.publish(batch)

    def tick(self):
        for flow in self.flows.values():
            flow["sequence"].tick(time.monotonic())
            sequence = flow["sequence"]
            request = flow["request"]
            if sequence.state == "RUNNING" and flow.get("waiting_evidence"):
                self.local_step(flow)
            if (
                sequence.state == "BLOCKED"
                and request is not None
                and not flow.get("abort_reported")
            ):
                flow["abort_reported"] = True

                self.result_pub.publish(
                    EventResponseState(
                        stamp=self.get_clock().now().to_msg(),
                        event_id=request.event_id,
                        response_id=request.response_id,
                        command_id=request.command_id,
                        scenario_id=request.scenario_id,
                        step=request.step,
                        state="BLOCKED",
                        result_code=sequence.reason,
                        component="unity_event_manager",
                    )
                )
        # 완료 이력은 JSONL에 보존하고 진행 중 흐름 용량에서는 제외한다.
        for event_id, flow in list(self.flows.items()):
            if flow["sequence"].state == "SUCCEEDED":
                del self.flows[event_id]

    def retry_detour(self, event_id, *, authorized=False):
        flow = self.flows.get(event_id)
        if not authorized or flow is None:
            return False
        if not flow["sequence"].retry_detour(time.monotonic()):
            return False
        flow["abort_reported"] = False
        self.advance(flow)
        return True

    def destroy_node(self):
        self.core.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = EventManager()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
