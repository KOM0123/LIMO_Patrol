"""Nav2 목표와 임무 상태를 연결한다. 검사 체류 시간이 지나면 다음 지점으로 진행하며 배터리 입력은 검증된 백분율만 사용한다."""

import copy
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy

from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import BatteryState
import math
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import (
    EventArray,
    EventResponseState,
    MissionState,
    Readiness,
    SafetyState,
)
from unity_interfaces.srv import ExecuteEventStep, MissionCommand

from unity_mission.geometry_utils import yaw_to_quaternion
from unity_mission.mission_core import MissionModel, load_catalog
from unity_mission.detour_runtime import DetourRuntime

IMPLEMENTATION_STATUS = "implemented_offline_tested"


def resolve_catalog_path(value):
    prefix = "package://"
    if not value.startswith(prefix):
        return value
    package_and_path = value[len(prefix) :].split("/", 1)
    if len(package_and_path) != 2 or not all(package_and_path):
        raise RuntimeError(f"invalid package URI: {value}")
    package_name, relative_path = package_and_path
    candidate = Path(get_package_share_directory(package_name), relative_path)
    return str(candidate)


def decide_event_step_outcome(step, mission_state):
    if step not in ("DETOUR", "CONTINUE"):
        return False, "UNSUPPORTED_STEP", EventResponseState.FAILED
    if mission_state == "FAULT_NAVIGATION":
        return False, "MISSION_FAULT_NAVIGATION", EventResponseState.FAILED
    if mission_state not in ("PATROLLING", "INSPECTING", "RETURNING"):
        return False, "MISSION_NOT_ACTIVE", EventResponseState.BLOCKED
    if step == "DETOUR":
        return False, "DETOUR_EXECUTION_NOT_CONNECTED", EventResponseState.BLOCKED
    return True, "MISSION_UNCHANGED", EventResponseState.SUCCEEDED


def _required_double(node, name, default=None):
    if default is None:
        node.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
    else:
        node.declare_parameter(name, default)
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(
            f'{node.get_name()}: required parameter "{name}" was not set; '
            "this threshold has no code default (TBD-TEST)."
        )
    return value


class MissionManager(Node):
    def __init__(self):
        super().__init__("unity_mission_manager")
        waypoint_file = self._required_path("waypoint_file")
        trajectory_file = self._required_path("trajectory_file")
        catalog = self._load_catalog(waypoint_file, trajectory_file)

        self._model = MissionModel(
            catalog,
            retry_count=self.declare_parameter("retry_count", 2).value,
            retry_interval_sec=_required_double(self, "retry_interval_sec", 2.0),
            loop_delay_sec=_required_double(self, "loop_delay_sec", 5.0),
            home_return_battery_percent=_required_double(self, "home_return_battery_percent", 30.0),
            obstacle_block_timeout_sec=_required_double(self, "obstacle_block_timeout_sec"),
        )
        self._readiness_seen = None
        self._readiness_timeout = self.declare_parameter("readiness_timeout_sec", 3.0).value
        if not math.isfinite(self._readiness_timeout) or self._readiness_timeout <= 0:
            raise ValueError("readiness_timeout_sec must be finite and positive")
        self._inspection_started = None
        self._sent_goal = None
        self._goal_handle = None
        self._nav_generation = 0
        self._nav_pending = False
        self._nav_pending_since = None
        self._nav_fault = False
        self._nav_response_timeout = 10.0
        self._retiring_goals = {}
        self._continue_commands = {}
        self._latest_events = {}

        battery_topic = self.declare_parameter("battery_topic", "").value
        self._battery_required = bool(battery_topic)
        self._battery_seen = None
        if battery_topic:
            self.create_subscription(BatteryState, battery_topic, self._on_battery, 10)
        self._nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self._detour = DetourRuntime(
            self,
            freshness_sec=_required_double(self, "detour_freshness_sec"),
            timeout_sec=_required_double(self, "detour_timeout_sec"),
            clearance_m=_required_double(self, "detour_clearance_m"),
            goal_tolerance_m=_required_double(self, "detour_goal_tolerance_m"),
        )
        grid_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            OccupancyGrid, "/unity/keepout/mask", self._detour.update_mask, grid_qos
        )
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._detour.update_costmap, grid_qos
        )
        self.create_subscription(
            EventResponseState, "/unity/event_response/state", self._detour.response, 10
        )
        self.create_subscription(Readiness, "/unity/system/readiness", self._on_readiness, 10)
        self.create_subscription(SafetyState, "/unity/safety/state", self._on_safety_state, 10)
        self.create_subscription(EventArray, "/unity/events", self._on_events, 10)
        self._state_pub = self.create_publisher(MissionState, "/unity/mission/state", 10)
        self._response_pub = self.create_publisher(
            EventResponseState, "/unity/event_response/state", 10
        )
        self.create_service(MissionCommand, "/unity/mission/command", self._on_command)
        self.create_service(
            ExecuteEventStep, "/unity/mission/execute_event_step", self._on_execute_event_step
        )

        publish_rate_hz = _required_double(self, "publish_rate_hz", 2.0)
        if not math.isfinite(publish_rate_hz) or publish_rate_hz <= 0:
            raise ValueError("publish_rate_hz must be finite and positive")
        self.create_timer(
            1.0 / publish_rate_hz, self._on_timer, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def _required_path(self, name):
        self.declare_parameter(name, rclpy.Parameter.Type.STRING)
        value = self.get_parameter(name).value
        if not value:
            raise RuntimeError(f'{self.get_name()}: required parameter "{name}" was not ' "set.")
        return resolve_catalog_path(value)

    def _load_catalog(self, waypoint_file, trajectory_file):
        with open(waypoint_file, encoding="utf-8") as handle:
            waypoints_doc = yaml.safe_load(handle)
        with open(trajectory_file, encoding="utf-8") as handle:
            trajectories_doc = yaml.safe_load(handle)
        catalog = load_catalog(waypoints_doc, trajectories_doc)
        if not catalog.ready():
            self.get_logger().warning(
                "waypoint/trajectory catalog is not ready (no map, no "
                "waypoints or no trajectories); START will be rejected "
                "until a real team map is deployed."
            )
        return catalog

    def _now(self):
        return time.monotonic()

    def _on_battery(self, msg):
        if not math.isfinite(msg.percentage) or not 0 <= msg.percentage <= 1:
            return
        self._battery_seen = self._now()
        self._model.observe_battery(float(msg.percentage) * 100.0, now=self._now())
        self._sync_goal()

    def _on_readiness(self, msg):
        self._readiness_seen = self._now()
        self._model.observe_system_ready(bool(msg.ready), now=self._now())
        # 예상된 Safety STOP은 우회 목표를 보존한다. 기타 필수 입력 상실은 일시 정지한다.
        if any(not c.ready for c in msg.components if c.component != "safety"):
            self._pause_for_readiness()
        self._sync_goal()

    def _on_safety_state(self, msg):
        if self._detour.busy and (msg.latched or msg.state == "UNKNOWN"):
            self._detour.fail(self._detour.active, "SAFETY_INTERRUPTED_DETOUR")
        self._model.observe_safety(msg.state, latched=msg.latched, now=self._now())
        self._sync_goal()

    def _on_events(self, msg):
        self._latest_events = {event.event_id: event for event in msg.events}

    def _on_execute_event_step(self, request, response):
        response.command_id = request.command_id
        response.stamp = self.get_clock().now().to_msg()
        if (
            not all(
                value.strip()
                for value in (
                    request.command_id,
                    request.event_id,
                    request.response_id,
                    request.actor,
                )
            )
            or (request.step == "DETOUR" and request.scenario_id not in range(1, 6))
            or (request.step == "CONTINUE" and request.scenario_id != 6)
        ):
            response.result_code = "INVALID_EVENT_STEP_REQUEST"
            return response
        if request.step == "DETOUR":
            if not request.location_valid or request.location.header.frame_id != "map":
                response.result_code = "LOCATION_UNAVAILABLE"
                return response
            return self._detour.accept(request, response)
        payload = message_to_ordereddict(request)
        previous = self._continue_commands.get(request.command_id)
        if previous is not None:
            if previous[0] != payload:
                response.result_code = "COMMAND_ID_CONFLICT"
                return response
            self._response_pub.publish(previous[2])
            return copy.deepcopy(previous[1])
        if len(self._continue_commands) >= 1024:
            response.result_code = "COMMAND_CAPACITY_REACHED"
            return response
        mission_state = self._model.state.state
        accepted, result_code, step_state = decide_event_step_outcome(request.step, mission_state)
        stamp = self.get_clock().now().to_msg()
        response.accepted = accepted
        response.command_id = request.command_id
        response.result_code = result_code
        response.current_state = mission_state
        response.stamp = stamp
        result = EventResponseState(
            stamp=stamp,
            event_id=request.event_id,
            response_id=request.response_id,
            command_id=request.command_id,
            scenario_id=request.scenario_id,
            step=request.step,
            state=step_state,
            result_code=result_code,
            component="unity_mission_manager",
        )
        self._continue_commands[request.command_id] = (payload, copy.deepcopy(response), result)
        self._response_pub.publish(result)
        return response

    def _on_command(self, request, response):
        if getattr(self, "_nav_fault", False) and request.command in ("START", "RESUME", "RETURN"):
            response.command_id = request.command_id
            response.result_code = "NAV2_TRANSPORT_RECOVERY_REQUIRED"
            response.stamp = self.get_clock().now().to_msg()
            return response
        if self._detour.busy:
            if request.command not in ("PAUSE", "CANCEL"):
                response.command_id = request.command_id
                response.result_code = "DETOUR_BUSY_OR_RECOVERY_REQUIRED"
                response.stamp = self.get_clock().now().to_msg()
                return response
            self._detour.fail(self._detour.active, "ADMINISTRATOR_INTERRUPTED_DETOUR")
        if request.command in ("START", "RESUME", "RETURN") and (
            self._readiness_seen is None
            or self._now() - self._readiness_seen >= self._readiness_timeout
        ):
            response.command_id = request.command_id
            response.result_code = "READINESS_STALE"
            response.stamp = self.get_clock().now().to_msg()
            return response
        if (
            request.command in ("START", "RESUME", "RETURN")
            and self._battery_required
            and (
                self._battery_seen is None
                or self._now() - self._battery_seen >= self._readiness_timeout
            )
        ):
            response.command_id = request.command_id
            response.result_code = "BATTERY_STATUS_STALE"
            response.stamp = self.get_clock().now().to_msg()
            return response
        result = self._model.accept_command(
            request.command, trajectory_id=request.trajectory_id, now=self._now()
        )
        response.accepted = result.accepted
        response.command_id = request.command_id
        response.result_code = result.result_code
        response.message = result.message
        response.current_state = result.current_state
        response.stamp = self.get_clock().now().to_msg()
        self._sync_goal()
        return response

    def _pause_for_readiness(self):
        if self._detour.busy:
            self._detour.fail(self._detour.active, "SYSTEM_NOT_READY")
        self._model.accept_command("PAUSE", now=self._now())

    def _on_timer(self):
        now = self._now()
        pending_since = getattr(self, "_nav_pending_since", None)
        if (
            self._nav_pending
            and pending_since is not None
            and now - pending_since >= self._nav_response_timeout
        ):
            self._navigation_transport_failed("NAV2_GOAL_RESPONSE_TIMEOUT")
        if (
            self._readiness_seen is None
            or now - self._readiness_seen >= self._readiness_timeout
            or (
                self._battery_required
                and (
                    self._battery_seen is None
                    or now - self._battery_seen >= self._readiness_timeout
                )
            )
        ):
            self._model.observe_system_ready(False, now=now)
            self._pause_for_readiness()
        if self._model.state.state == "INSPECTING":
            if self._inspection_started is None:
                self._inspection_started = now
            wp = self._model._catalog.waypoints[self._model.state.waypoint_id]
            if (
                self._model._system_ready
                and not self._model._safety_latched
                and now - self._inspection_started >= wp.get("dwell_sec", 0.0)
            ):
                self.notify_inspection_complete()
                self._inspection_started = None
        else:
            self._inspection_started = None
        self._detour.tick()
        self._model.advance(now=self._now())
        self._sync_goal()
        self._publish_state()

    def _sync_goal(self):
        if self._detour.busy:
            return
        goal = self._model.pending_goal
        if goal is None:
            self._sent_goal = None
            self._nav_generation += 1
            if self._goal_handle is not None:
                self._retire_goal(self._goal_handle)
                self._goal_handle = None
            return
        if goal == self._sent_goal:
            return
        if self._nav_pending or self._retiring_goals:
            return
        self._sent_goal = goal
        self._send_nav2_goal(goal)

    def _send_nav2_goal(self, goal):
        if not self._nav_client.server_is_ready():
            self.get_logger().error(
                "/navigate_to_pose action server not available; cannot "
                f"send goal for {goal.waypoint_id}"
            )
            self._sent_goal = None
            self._model.goal_failed("NAV2_SERVER_UNAVAILABLE", now=self._now())
            return
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose.header.frame_id = "map"
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
        nav_goal.pose.pose.position.x = float(goal.pose["x"])
        nav_goal.pose.pose.position.y = float(goal.pose["y"])
        qx, qy, qz, qw = yaw_to_quaternion(float(goal.pose["yaw"]))
        (
            nav_goal.pose.pose.orientation.x,
            nav_goal.pose.pose.orientation.y,
            nav_goal.pose.pose.orientation.z,
            nav_goal.pose.pose.orientation.w,
        ) = (qx, qy, qz, qw)
        self._nav_generation += 1
        generation = self._nav_generation
        self._nav_pending = True
        self._nav_pending_since = self._now()
        try:
            future = self._nav_client.send_goal_async(nav_goal)
            future.add_done_callback(
                lambda f, sent=goal: self._on_goal_response(f, sent, generation)
            )
        except Exception as exc:  # noqa: B902
            self._navigation_transport_failed(f"NAV2_SEND_FAILED: {exc}")

    def _on_goal_response(self, future, sent_goal, generation):
        self._nav_pending = False
        self._nav_pending_since = None
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: B902
            self._navigation_transport_failed(f"NAV2_RESPONSE_FAILED: {exc}")
            return
        if (
            generation != self._nav_generation
            or self._detour.busy
            or self._sent_goal != sent_goal
            or self._model.pending_goal != sent_goal
        ):
            if goal_handle is not None and goal_handle.accepted:
                self._retire_goal(goal_handle)
            return
        if goal_handle is None or not goal_handle.accepted:
            self._goal_handle = None
            self._model.goal_failed("NAV2_GOAL_REJECTED", now=self._now())
            self._sync_goal()
            return
        self._goal_handle = goal_handle
        try:
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda f, sent=sent_goal: self._on_goal_result(f, sent, generation)
            )
        except Exception as exc:  # noqa: B902
            self._navigation_transport_failed(f"NAV2_RESULT_REQUEST_FAILED: {exc}")

    def _navigation_transport_failed(self, reason):
        # 서버가 목표를 받았는지 불명확하면 중복 전송하지 않고 재개를 잠근다.
        self._nav_fault = True
        self._nav_pending_since = None
        self._nav_generation += 1
        self._model.accept_command("PAUSE", now=self._now())
        self.get_logger().error(reason)
        if self._goal_handle is not None:
            self._retire_goal(self._goal_handle)
            self._goal_handle = None

    def _retire_goal(self, handle):
        key = id(handle)
        self._retiring_goals[key] = handle

        def terminal(future):
            try:
                if future.result().status in (4, 5, 6):
                    self._retiring_goals.pop(key, None)
            except Exception:  # noqa: B902
                self.get_logger().error("PREVIOUS_GOAL_TERMINAL_UNCONFIRMED")

        try:
            handle.get_result_async().add_done_callback(terminal)
            handle.cancel_goal_async()
        except Exception as exc:  # noqa: B902
            self._nav_fault = True
            self._model.accept_command("PAUSE", now=self._now())
            self.get_logger().error(f"PREVIOUS_GOAL_TERMINAL_UNCONFIRMED: {exc}")

    def _on_goal_result(self, future, sent_goal, generation):
        if self._sent_goal != sent_goal or generation != self._nav_generation:
            return
        try:
            status = future.result().status
        except Exception as exc:  # noqa: B902
            self._navigation_transport_failed(f"NAV2_RESULT_FAILED: {exc}")
            return
        self._goal_handle = None

        if status == 4:
            if sent_goal.is_return:
                self._model.return_arrived(now=self._now())
            else:
                self._model.goal_succeeded(now=self._now())
        elif status == 5:
            self._model.goal_canceled(now=self._now())
        else:
            self._model.goal_failed(f"NAV2_STATUS_{status}", now=self._now())
        self._sync_goal()

    def notify_inspection_complete(self):
        self._model.inspection_complete(now=self._now())
        self._sync_goal()

    def _publish_state(self):
        state = self._model.state
        msg = MissionState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.state = state.state
        msg.trajectory_id = state.trajectory_id
        msg.waypoint_index = state.waypoint_index
        msg.waypoint_id = state.waypoint_id
        msg.completed_loops = state.completed_loops
        msg.error_code = state.error_code
        msg.message = state.message
        self._state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MissionManager()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
