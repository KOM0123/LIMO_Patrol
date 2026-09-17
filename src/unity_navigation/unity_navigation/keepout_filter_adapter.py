"""접근 금지 구역을 Nav2에 전달하고 실제 비용지도 적용 응답을 확인한다."""

import copy
import math
import time

from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import EventArray, EventResponseState
from unity_interfaces.srv import ExecuteEventStep, ReleaseManualKeepout
from unity_utils.authorization import authorized, token_path
from unity_navigation.keepout_core import KeepoutRegistry
from unity_navigation.keepout_journal import KeepoutJournal
from unity_navigation.mask_core import circle_cells, costmap_covers, Grid, rasterize


MANUAL_EVENT_PREFIX = "manual-"


def grid_from_message(message):
    info = message.info
    q = info.origin.orientation
    if (
        not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
        or message.header.frame_id != "map"
        or abs(q.x) > 1e-8
        or abs(q.y) > 1e-8
        or abs(q.z) > 1e-8
        or abs(q.w - 1.0) > 1e-8
    ):
        raise ValueError("axis-aligned map-frame grid required")
    grid = Grid(
        info.width,
        info.height,
        float(info.resolution),
        info.origin.position.x,
        info.origin.position.y,
    )
    grid.validate()
    if len(message.data) != grid.width * grid.height:
        raise ValueError("grid data length mismatch")
    return grid


class KeepoutFilterAdapter(Node):
    def __init__(self):
        super().__init__("unity_navigation_adapter")
        self._admin_token_file = self.declare_parameter("admin_token_file", token_path()).value
        self.declare_parameter("completed_map_confirmed", False)
        if not self.get_parameter("completed_map_confirmed").value:
            raise ValueError("completed map must be explicitly confirmed")
        self.declare_parameter("keepout_radius_m", rclpy.Parameter.Type.DOUBLE)
        self.registry = KeepoutRegistry(
            default_radius_m=self.get_parameter("keepout_radius_m").value
        )
        for name in ("runtime_root", "map_id", "map_version"):
            self.declare_parameter(name, rclpy.Parameter.Type.STRING)
            if not self.get_parameter(name).value:
                raise ValueError(f"explicit {name} required")
        self.journal = KeepoutJournal(
            self.get_parameter("runtime_root").value,
            map_id=self.get_parameter("map_id").value,
            map_version=self.get_parameter("map_version").value,
        )
        for zone in self.journal.active.values():
            self.registry.restore(zone)
        self.declare_parameter("application_timeout_sec", 5.0)
        self.timeout = self.get_parameter("application_timeout_sec").value
        if not 0 < self.timeout < 60:
            raise ValueError("application timeout must be in (0,60)")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_pub = self.create_publisher(OccupancyGrid, "/unity/keepout/mask", qos)
        self.info_pub = self.create_publisher(CostmapFilterInfo, "/unity/keepout/filter_info", qos)
        self.result_pub = self.create_publisher(
            EventResponseState, "/unity/event_response/state", 10
        )
        self.map = None
        self.grid = None
        self.map_changed = False
        self.commands = {}
        self.event_updates = {}
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.on_costmap, qos)
        self.create_subscription(EventArray, "/unity/events", self.on_events, 10)
        self.create_service(
            ExecuteEventStep, "/unity/navigation/execute_event_step", self.on_request
        )
        self.create_service(
            ReleaseManualKeepout, "/unity/navigation/release_manual_keepout", self.on_release_manual
        )
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_map(self, message):
        try:
            grid = grid_from_message(message)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            self.map_changed = True
            return
        if self.map is not None:
            if grid != self.grid or message.data != self.map.data:
                self.map_changed = True
            return
        self.map, self.grid = copy.deepcopy(message), grid
        # 구역이 0개여도 항상 발행한다. Nav2 KeepoutFilter는 mask를 받을 때까지
        # costmap을 준비 안 됨으로 유지해 planner가 경로 생성을 거부하므로,
        # 빈(전부 통과) mask라도 반드시 한 번 내보내야 한다(2026-09-17 실측).
        self.publish_mask()

    def publish_mask(self):
        stamp = self.get_clock().now().to_msg()
        mask = OccupancyGrid(
            header=copy.deepcopy(self.map.header), info=copy.deepcopy(self.map.info)
        )
        mask.header.stamp = stamp
        mask.data = rasterize(self.grid, list(self.registry._zones.values()))
        self.info_pub.publish(
            CostmapFilterInfo(
                header=copy.deepcopy(mask.header),
                type=0,
                filter_mask_topic="/unity/keepout/mask",
                base=0.0,
                multiplier=1.0,
            )
        )
        self.mask_pub.publish(mask)
        return stamp.sec * 1000000000 + stamp.nanosec

    def on_request(self, request, response):
        response.command_id = request.command_id
        response.stamp = self.get_clock().now().to_msg()
        payload = message_to_ordereddict(request)
        existing = self.commands.get(request.command_id)
        if existing is not None:
            if existing["payload"] != payload:
                response.result_code = "COMMAND_ID_CONFLICT"
                return response
            response.accepted = True
            response.result_code = existing["result"].result_code
            response.current_state = existing["result"].state
            self.result_pub.publish(existing["result"])
            return response
        if (
            request.step != "REGISTER_KEEPOUT"
            or request.scenario_id not in range(1, 6)
            or not all((request.command_id, request.response_id, request.event_id, request.actor))
        ):
            response.result_code = "INVALID_REQUEST"
            return response
        if self.grid is None or self.map_changed:
            response.result_code = "MAP_UNAVAILABLE_OR_CHANGED"
            return response
        if not request.location_valid or request.location.header.frame_id != "map":
            response.result_code = "LOCATION_UNAVAILABLE"
            return response
        if len(self.commands) >= 1024:
            response.result_code = "COMMAND_CAPACITY_REACHED"
            return response
        try:
            point = request.location.point
            position = dict(x=point.x, y=point.y, z=point.z)
            zone = self.registry.latest_zone_for_event(request.event_id)
            if zone is not None and zone.map_position != position:
                raise ValueError("ACTIVE_EVENT_KEEPOUT_LOCATION_CHANGED")
            if zone is None:
                radius_m = request.zone_radius_m if request.zone_radius_m > 0 else None
                zone = self.registry.register(
                    event_id=request.event_id, map_position=position, radius_m=radius_m
                )
                try:
                    self.journal.append("REGISTER", zone)
                except Exception:
                    self.registry.release(zone.zone_id)
                    raise
            cells = circle_cells(self.grid, point.x, point.y, zone.radius_m)
            stamp_ns = self.publish_mask()
        except (OSError, RuntimeError, ValueError, TypeError) as exc:
            response.result_code, response.message = "MASK_REJECTED", str(exc)
            return response
        result = EventResponseState(
            stamp=response.stamp,
            event_id=request.event_id,
            response_id=request.response_id,
            command_id=request.command_id,
            scenario_id=request.scenario_id,
            step=request.step,
            component="unity_navigation_adapter",
            state="RUNNING",
            result_code="AWAITING_COSTMAP",
        )
        self.commands[request.command_id] = dict(
            payload=payload,
            cells=cells,
            zone=zone,
            stamp_ns=stamp_ns,
            started=time.monotonic(),
            result=result,
        )
        response.accepted = True
        response.result_code = "AWAITING_COSTMAP"
        response.current_state = "RUNNING"
        self.result_pub.publish(result)
        return response

    def on_events(self, message):
        changed = False
        for event in message.events:
            stamp = event.header.stamp.sec * 1000000000 + event.header.stamp.nanosec
            if stamp <= self.event_updates.get(event.event_id, -1):
                continue
            self.event_updates[event.event_id] = stamp
            if event.status != "CLEARED" or event.scenario_id not in range(1, 5):
                continue
            for zone in self.registry.zones_for_event(event.event_id):
                try:
                    self.journal.append("RELEASE", zone)
                    self.registry.release(zone.zone_id)
                    changed = True
                except Exception as exc:  # noqa: B902
                    self.get_logger().error("KEEPOUT_RELEASE_FAILED: " + str(exc))
                    return
        if changed and self.map is not None and not self.map_changed:
            self.publish_mask()

    def on_release_manual(self, request, response):
        if not authorized(getattr(self, "_admin_token_file", ""), request.auth_token):
            response.message = "NOT_AUTHORIZED"
            return response
        if not request.zone_id or not request.actor:
            response.message = "INVALID_REQUEST"
            return response
        zone = self.registry.zone(request.zone_id)
        if zone is None:
            response.message = "ZONE_NOT_FOUND"
            return response
        if not zone.event_id.startswith(MANUAL_EVENT_PREFIX):
            response.message = "NOT_A_MANUAL_ZONE"
            return response
        try:
            self.journal.append("RELEASE", zone)
            self.registry.release(zone.zone_id)
        except Exception as exc:  # noqa: B902
            response.message = "KEEPOUT_RELEASE_FAILED: " + str(exc)
            return response
        if self.map is not None and not self.map_changed:
            self.publish_mask()
        response.released = True
        response.message = f"released by {request.actor}"
        return response

    def on_costmap(self, message):
        try:
            grid = grid_from_message(message)
        except ValueError:
            return
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        current = self.get_clock().now().to_msg()
        if stamp > current.sec * 1000000000 + current.nanosec:
            return
        self.tick()
        for command in self.commands.values():
            result = command["result"]
            if result.state != "RUNNING" or self.map_changed or stamp <= command["stamp_ns"]:
                continue
            if costmap_covers(self.grid, command["cells"], grid, message.data):
                result.state = "SUCCEEDED"
                result.result_code = "GLOBAL_COSTMAP_OBSERVED"
                result.keepout_zone_id = command["zone"].zone_id
                result.stamp = self.get_clock().now().to_msg()
                self.result_pub.publish(result)

    def tick(self):
        now = time.monotonic()
        for command in self.commands.values():
            result = command["result"]
            if result.state == "RUNNING" and (
                self.map_changed or now - command["started"] >= self.timeout
            ):
                result.state = "BLOCKED"
                result.result_code = (
                    "MAP_CHANGED" if self.map_changed else "COSTMAP_APPLICATION_TIMEOUT"
                )
                result.stamp = self.get_clock().now().to_msg()
                self.result_pub.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = KeepoutFilterAdapter()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
    finally:
        if node is not None:
            node.journal.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
