"""센서·준비 상태를 감시하고 정지·관리자 해제를 중재한다. 정지 명령 수락과 실측 정지 완료는 구분한다."""

"""unity_safety_supervisor: ROS 2 node wrapping safety_core.SafetyModel.

2026-09-04 decisions (confirmed by user, not invented here):
  - healthy = limo_status-based simplification (stale/error_code/motion_mode
    only); /diagnostics is logged but does not feed the health determination.
  - self_check continuously mirrors /unity/system/readiness.ready, not a
    one-time boot check.
  - The front LiDAR safety zone is a forward angular cone (per SR-020,
    "전방 안전 구역"), not the full 360 degree scan.

All distance/time/velocity thresholds are required launch parameters with
no built-in numeric default (docs/16_INTEGRATION_AUDIT.md section 5:
these are TBD-TEST, confirmed only by real stop-distance trials).

2026-09-08: STOP callbacks now require fresh odometry dwell evidence, retain
per-response holds and publish zero safety limits immediately. Callback tests
do not instantiate ROS nodes. Full ROS graph and physical-stop validation
remain outstanding; see docs/20_STOP_CONFIRMATION.md.
"""

import copy
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import Odometry
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import LaserScan
from unity_interfaces.msg import (
    EventResponseState,
    LimoStatusSnapshot,
    Readiness,
    SafetyState,
)
from unity_interfaces.srv import ExecuteEventStep, ReleaseSafety, SetEstop

from unity_safety.safety_core import LiquidCandidateGate, SafetyModel
from unity_safety.stop_confirmation import StopConfirmation
from unity_safety.detour_guard import DetourGuard
from unity_utils.authorization import authorized, token_path

IMPLEMENTATION_STATUS = "implemented_offline_tested"


def front_min_range(ranges, *, angle_min, angle_increment, range_min, range_max, half_angle_rad):
    if half_angle_rad <= 0 or not math.isfinite(half_angle_rad):
        raise ValueError("half_angle_rad must be a positive finite number")
    best = math.inf
    for index, reading in enumerate(ranges):
        angle = angle_min + index * angle_increment
        if angle < -half_angle_rad or angle > half_angle_rad:
            continue
        if not math.isfinite(reading):
            continue
        if reading < range_min or reading > range_max:
            continue
        if reading < best:
            best = reading
    return best


def determine_healthy(limo_status):
    if limo_status is None:
        return False
    return bool(
        limo_status.has_received
        and not limo_status.stale
        and limo_status.raw.error_code == 0
        and limo_status.raw.motion_mode == 0
    )


def _required_double(node, name):
    node.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(
            f'{node.get_name()}: required parameter "{name}" was not set; '
            "this threshold has no code default (TBD-TEST)."
        )
    return value


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__("unity_safety_supervisor")
        self._admin_token_file = self.declare_parameter("admin_token_file", token_path()).value
        self._model = SafetyModel(
            stop_distance=_required_double(self, "stop_distance_m"),
            slow_distance=_required_double(self, "slow_distance_m"),
            clear_distance=_required_double(self, "clear_distance_m"),
            clear_seconds=_required_double(self, "clear_seconds"),
            observation_timeout=_required_double(self, "observation_timeout_sec"),
            replan_timeout=_required_double(self, "replan_timeout_sec"),
            linear_limit=_required_double(self, "linear_limit_mps"),
            angular_limit=_required_double(self, "angular_limit_radps"),
            slow_linear=_required_double(self, "slow_linear_mps"),
            slow_angular=_required_double(self, "slow_angular_radps"),
        )
        self._front_half_angle = _required_double(self, "front_half_angle_rad")
        publish_rate_hz = _required_double(self, "publish_rate_hz")

        self._latest_limo_status = None
        self._readiness_seen = None
        self._health_timeout = self._model.observation_timeout
        self._self_check_ready = False
        self._hazard_active = False
        self._liquid_score_threshold = _required_double(self, "liquid_score_threshold")
        if not 0 <= self._liquid_score_threshold <= 1:
            raise ValueError("liquid_score_threshold must be between zero and one")
        self.declare_parameter("liquid_scenario_id", rclpy.Parameter.Type.INTEGER)
        self._liquid_scenario_id = self.get_parameter("liquid_scenario_id").value
        if self._liquid_scenario_id not in range(1, 6):
            raise ValueError("liquid_scenario_id must identify a STOP-capable scenario")
        self._liquid_gate = LiquidCandidateGate(
            pair_window_sec=_required_double(self, "liquid_pair_window_sec"),
            clear_seconds=_required_double(self, "liquid_clear_seconds"),
            stream_timeout_sec=_required_double(self, "liquid_stream_timeout_sec"),
        )
        self._scan_seen = self._limo_seen = None
        self._last_distance = None
        self._detour_health_timeout = _required_double(self, "detour_health_timeout_sec")
        if not math.isfinite(self._detour_health_timeout) or self._detour_health_timeout <= 0:
            raise ValueError("positive detour_health_timeout_sec required")
        self._detour_guard = DetourGuard(
            self,
            lease_sec=_required_double(self, "detour_lease_sec"),
            proof_timeout_sec=_required_double(self, "detour_proof_timeout_sec"),
        )
        self._stop_commands = {}
        self._event_holds = set()
        self._stop_config = {
            key: _required_double(self, parameter)
            for key, parameter in (
                ("linear_tolerance", "standstill_linear_tolerance_mps"),
                ("angular_tolerance", "standstill_angular_tolerance_radps"),
                ("dwell_sec", "standstill_duration_sec"),
                ("sample_timeout_sec", "stop_odom_timeout_sec"),
                ("response_timeout_sec", "stop_response_timeout_sec"),
            )
        }
        StopConfirmation(**self._stop_config)
        self.declare_parameter("stop_odom_child_frame", rclpy.Parameter.Type.STRING)
        self._stop_odom_frame = self.get_parameter("stop_odom_child_frame").value
        if not self._stop_odom_frame:
            raise ValueError("stop_odom_child_frame is required")
        if not math.isfinite(publish_rate_hz) or publish_rate_hz <= 0:
            raise ValueError("positive finite publish_rate_hz required")
        self.create_subscription(
            Odometry, "/odometry/filtered", self._on_stop_odometry, qos_profile_sensor_data
        )

        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        # ROS 의존 타입은 노드 생성 시 불러와 순수 안전 로직의 오프라인 테스트를 유지한다.
        from vision_msgs.msg import Detection2DArray

        self.create_subscription(
            Detection2DArray, "/unity/liquid_detections", self._on_detections, 10
        )
        self.create_subscription(LimoStatusSnapshot, "/unity/limo_status", self._on_limo_status, 10)
        self.create_subscription(Readiness, "/unity/system/readiness", self._on_readiness, 10)

        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        self.create_subscription(
            EventResponseState, "/unity/event_response/state", self._on_event_response, 10
        )

        self._state_pub = self.create_publisher(SafetyState, "/unity/safety/state", 10)
        self._response_pub = self.create_publisher(
            EventResponseState, "/unity/event_response/state", 10
        )

        self.create_service(SetEstop, "/unity/safety/estop", self._on_estop)
        self.create_service(ReleaseSafety, "/unity/safety/release", self._on_release)
        self.create_service(
            ExecuteEventStep, "/unity/safety/execute_event_step", self._on_execute_event_step
        )

        self.create_timer(
            1.0 / publish_rate_hz,
            self._publish_state,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _now(self):
        return time.monotonic()

    def _on_scan(self, msg):
        distance = front_min_range(
            msg.ranges,
            angle_min=msg.angle_min,
            angle_increment=msg.angle_increment,
            range_min=msg.range_min,
            range_max=msg.range_max,
            half_angle_rad=self._front_half_angle,
        )
        if not math.isfinite(distance):
            self._scan_seen = self._last_distance = None
            return
        self._scan_seen, self._last_distance = self._now(), distance
        if self._latest_limo_status is None:
            # 최초 장비 상태를 받기 전에는 관측을 만들지 않는다.
            return
        motion_mode = self._latest_limo_status.raw.motion_mode
        self._model.observe(
            now=self._now(),
            healthy=self._base_is_fresh(),
            distance=distance,
            motion_mode=motion_mode,
            self_check=self._self_check_ready,
            hazard_stop=self._hazard_active,
        )

    def _on_detections(self, msg):
        """액체 첫 프레임은 감속, 다른 프레임의 재탐지는 사건 확정 전이라도 정지."""
        stamp = msg.header.stamp
        source_ns = stamp.sec * 1000000000 + stamp.nanosec
        ros_age = (self.get_clock().now().nanoseconds - source_ns) / 1e9
        if source_ns <= 0 or not 0 <= ros_age < self._liquid_gate.stream_timeout_sec:
            self.get_logger().warning("stale or unstamped liquid detection frame")
            if msg.detections or self._liquid_gate.state(now=self._now()) != "CLEAR":
                self._liquid_gate.force_stop(now=self._now())
                self._publish_state()
            return
        boxes = []
        malformed_liquid = False
        for detection in msg.detections:
            liquid_results = [
                result for result in detection.results if result.hypothesis.class_id == "liquid"
            ]
            if not liquid_results:
                continue
            if any(not math.isfinite(result.hypothesis.score) for result in liquid_results):
                malformed_liquid = True
                continue
            if not any(
                result.hypothesis.score >= self._liquid_score_threshold
                for result in liquid_results
            ):
                continue
            box = detection.bbox
            candidate = (box.center.position.x, box.center.position.y, box.size_x, box.size_y)
            if (
                all(math.isfinite(value) for value in candidate)
                and candidate[2] > 0
                and candidate[3] > 0
            ):
                boxes.append(candidate)
            else:
                malformed_liquid = True
        if malformed_liquid:
            self.get_logger().warning("malformed liquid detection frame")
            self._liquid_gate.force_stop(now=self._now())
            self._publish_state()
            return
        frame = (msg.header.frame_id, stamp.sec, stamp.nanosec)
        self._liquid_gate.observe(now=self._now(), frame=frame, boxes=boxes)
        self._publish_state()

    def _base_is_fresh(self):
        """어댑터가 멈춰도 마지막 정상 메시지를 계속 신뢰하지 않는다."""
        now = self._now()
        return (
            self._limo_seen is not None
            and 0 <= now - self._limo_seen < self._health_timeout
            and determine_healthy(self._latest_limo_status)
        )

    def _on_limo_status(self, msg):
        self._latest_limo_status = msg
        self._limo_seen = self._now()

    def _on_readiness(self, msg):
        # 안전 래치 자체를 제외한 진단으로 해제 가능 여부를 판단한다.
        required = {
            "base",
            "lidar",
            "camera",
            "odometry",
            "tf",
            "assets",
            "navigation",
            "perception",
            "storage",
            "velocity_arbiter",
        }
        checks = {item.component: item.ready for item in msg.components}
        self._self_check_ready = all(checks.get(name, False) for name in required)
        self._readiness_seen = self._now()

    def _on_diagnostics(self, msg):
        for status in msg.status:
            if status.level >= DiagnosticStatus.WARN:
                self.get_logger().warning(
                    f"diagnostics (not used for health): " f"{status.name} {status.message}"
                )

    def _on_event_response(self, msg):
        self._detour_guard.receive(msg)
        self._publish_state()

    def _detour_health_problem(self):
        now = self._now()
        if any(
            seen is None or not 0 <= now - seen < self._detour_health_timeout
            for seen in (self._scan_seen, self._limo_seen)
        ):
            return "DETOUR_HEALTH_STALE"
        status = self._latest_limo_status
        if not determine_healthy(status):
            return "DETOUR_BASE_UNHEALTHY"
        received = status.received_at.sec * 1000000000 + status.received_at.nanosec
        age = (self.get_clock().now().nanoseconds - received) / 1e9
        if not 0 <= age < self._detour_health_timeout:
            return "DETOUR_BASE_SOURCE_STALE"
        decision = self._model.decision(now=now)
        if decision.latched or decision.state == "UNKNOWN":
            return "DETOUR_SAFETY_LATCHED_OR_UNKNOWN"
        return None

    def _prepare_detour_release(self):
        reason = self._detour_health_problem()
        if reason is not None:
            return reason
        if self._liquid_gate.state(now=self._now()) != "CLEAR":
            return "LIQUID_CANDIDATE_ACTIVE"
        now = self._now()
        if self._last_distance is None or self._last_distance < self._model.clear_distance:
            return "DETOUR_LIDAR_BLOCKED"
        decision = self._model.decision(now=now)
        if decision.latched or decision.state == "UNKNOWN":
            return "DETOUR_SAFETY_LATCHED_OR_UNKNOWN"

        decision = self._model.observe(
            now=now,
            healthy=True,
            distance=self._last_distance,
            motion_mode=0,
            self_check=self._self_check_ready,
            hazard_stop=False,
        )
        if decision.state not in ("NORMAL", "SLOW", "RETURN_REQUIRED"):
            return "DETOUR_CLEARANCE_NOT_READY"
        return None

    def _on_estop(self, request, response):
        if not request.activate:
            response.command_id = request.command_id
            response.result_code = "USE_AUTHENTICATED_RELEASE"
            response.stamp = self.get_clock().now().to_msg()
            return response
        decision = self._model.activate_estop(now=self._now())
        self._publish_state()
        response.accepted = True
        response.command_id = request.command_id
        response.result_code = decision.state
        response.message = decision.reason
        response.current_state = decision.state
        response.stamp = self.get_clock().now().to_msg()
        return response

    def _on_release(self, request, response):
        allowed = authorized(getattr(self, "_admin_token_file", ""), request.auth_token)
        if (
            not self._self_check_ready
            or not self._base_is_fresh()
            or self._readiness_seen is None
            or self._now() - self._readiness_seen >= self._health_timeout
        ):
            allowed = False
        released = self._model.release(
            now=self._now(), authorized=allowed, acknowledgement=request.acknowledgement
        )
        decision = self._model.decision(now=self._now())
        response.accepted = released
        response.command_id = request.command_id
        self._publish_state()
        response.result_code = "RELEASED" if released else "RELEASE_REJECTED"
        response.current_state = decision.state
        response.stamp = self.get_clock().now().to_msg()
        return response

    def _on_execute_event_step(self, request, response):
        response.stamp = self.get_clock().now().to_msg()
        response.command_id = request.command_id
        if request.step != ExecuteEventStep.Request.STOP:
            response.accepted = False
            response.result_code = "UNSUPPORTED_STEP"
            return response
        if request.scenario_id not in range(1, 6) or not all(
            value.strip()
            for value in (request.event_id, request.response_id, request.command_id, request.actor)
        ):
            response.result_code = "INVALID_STOP_REQUEST"
            return response
        payload = message_to_ordereddict(request)
        old = self._stop_commands.get(request.command_id)
        if old is not None:
            if old["payload"] != payload:
                response.result_code = "COMMAND_ID_CONFLICT"
                return response
            response.accepted = True
            response.result_code = old["tracker"].reason
            response.current_state = old["tracker"].state
            self._emit_stop_result(old)
            return response
        if len(self._stop_commands) >= 1024:
            self._hazard_active = True
            self._event_holds.add(("CAPACITY_FAULT", "CAPACITY_FAULT"))
            response.result_code = "STOP_COMMAND_CAPACITY"
            self._publish_state()
            return response
        tracker = StopConfirmation(**self._stop_config)
        tracker.tick(self._now(), self.get_clock().now().nanoseconds)
        entry = dict(
            request=copy.deepcopy(request), payload=payload, tracker=tracker, published=None
        )
        self._stop_commands[request.command_id] = entry
        self._event_holds.add((request.event_id, request.response_id))
        self._hazard_active = True
        if request.scenario_id == getattr(self, "_liquid_scenario_id", None) and getattr(
            self, "_liquid_gate", None
        ) is not None:
            self._liquid_gate.handoff_to_event()

        self._publish_state()
        response.accepted = True
        response.result_code = tracker.reason
        response.current_state = tracker.state
        return response

    def _emit_stop_result(self, entry):
        request, tracker = entry["request"], entry["tracker"]
        self._response_pub.publish(
            EventResponseState(
                stamp=self.get_clock().now().to_msg(),
                event_id=request.event_id,
                response_id=request.response_id,
                command_id=request.command_id,
                scenario_id=request.scenario_id,
                step=request.step,
                state=tracker.state,
                result_code=tracker.reason,
                component="unity_safety_supervisor",
            )
        )
        entry["published"] = (tracker.state, tracker.reason)

    def _on_stop_odometry(self, msg):
        twist = msg.twist.twist
        linear = math.hypot(twist.linear.x, twist.linear.y, twist.linear.z)
        angular = math.hypot(twist.angular.x, twist.angular.y, twist.angular.z)
        covariance = msg.twist.covariance
        valid = (
            msg.child_frame_id == self._stop_odom_frame
            and all(math.isfinite(v) for v in covariance)
            and all(covariance[i] >= 0 for i in (0, 7, 14, 21, 28, 35))
        )
        now, ros_ns = self._now(), self.get_clock().now().nanoseconds
        stamp_ns = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        for entry in self._stop_commands.values():
            entry["tracker"].observe(
                now=now,
                ros_ns=ros_ns,
                stamp_ns=stamp_ns,
                linear=linear,
                angular=angular,
                valid=valid,
            )
        self._publish_state()

    def _publish_state(self):
        now = self._now()
        # 센서 콜백이 중단돼도 타이머가 만료와 장애를 판정한다.
        if self._latest_limo_status is not None and not self._base_is_fresh():
            self._model.observe(
                now=now,
                healthy=False,
                distance=0.0,
                motion_mode=0,
                self_check=False,
                hazard_stop=self._hazard_active,
            )
        if self._readiness_seen is None or now - self._readiness_seen >= self._health_timeout:
            self._self_check_ready = False
        self._detour_guard.tick()
        decision = self._model.decision(now=self._now())
        message = SafetyState(
            state=decision.state,
            latched=decision.latched,
            reason_code=decision.reason,
            linear_speed_limit=decision.linear_limit,
            angular_speed_limit=decision.angular_limit,
            stamp=self.get_clock().now().to_msg(),
        )
        # 의도된 중복: 모델(self._model)도 hazard_stop을 관측해 같은 STOPPED/HAZARD_STOP을
        # 내지만, 그건 다음 /scan 콜백이 들어와야 반영된다. 여기서는 라이다 콜백 타이밍과
        # 무관하게 publish 주기마다 즉시 강제한다 - 해제 시의 clear_seconds 디바운스는
        # 모델 쪽(_obstacle/_clear_since)에만 있고 여기엔 없다.
        if self._hazard_active:
            message.linear_speed_limit = message.angular_speed_limit = 0.0
            if message.state not in ("ESTOP_LATCHED", "FAULT_LATCHED", "UNKNOWN"):
                message.state, message.reason_code = "STOPPED", "HAZARD_STOP"
        liquid_gate = getattr(self, "_liquid_gate", None)
        liquid_state = liquid_gate.state(now=now) if liquid_gate is not None else "CLEAR"
        if liquid_state == "STOP":
            message.linear_speed_limit = message.angular_speed_limit = 0.0
            if message.state not in ("ESTOP_LATCHED", "FAULT_LATCHED", "UNKNOWN"):
                message.state, message.reason_code = "STOPPED", "LIQUID_CANDIDATE_STOP"
        elif liquid_state == "SLOW" and message.state in ("NORMAL", "SLOW", "RETURN_REQUIRED"):
            message.linear_speed_limit = min(message.linear_speed_limit, self._model.slow_linear)
            message.angular_speed_limit = min(message.angular_speed_limit, self._model.slow_angular)
            if message.state == "NORMAL":
                message.state = "SLOW"
            message.reason_code = "LIQUID_CANDIDATE_SLOW"
        self._state_pub.publish(message)
        now, ros_ns = self._now(), self.get_clock().now().nanoseconds
        for entry in self._stop_commands.values():
            tracker = entry["tracker"]
            tracker.gate_applied(now, ros_ns)
            if entry["published"] != (tracker.state, tracker.reason):
                self._emit_stop_result(entry)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SafetySupervisor()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
