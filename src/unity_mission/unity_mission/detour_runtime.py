"""Cancel -> plan -> checked Safety permit -> navigate -> arrival.

This adapter never publishes cmd_vel. A terminal failure remains busy/held
until a future explicit recovery workflow; it never falls back to old goals.
"""

import copy
import math
import time

from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rosidl_runtime_py.convert import message_to_ordereddict
from unity_interfaces.msg import EventResponseState
from unity_mission.detour_core import validate_path
from unity_mission.geometry_utils import yaw_to_quaternion


def ns(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


def grid_key(grid):
    q = grid.info.origin.orientation
    values = (q.x, q.y, q.z, q.w, grid.info.origin.position.x,
              grid.info.origin.position.y, grid.info.resolution)
    if (grid.header.frame_id != 'map' or not all(math.isfinite(v) for v in values)
            or max(abs(q.x), abs(q.y), abs(q.z), abs(q.w - 1.)) > 1e-8):
        raise ValueError('INVALID_COSTMAP_FRAME')
    return (grid.info.width, grid.info.height, grid.info.resolution,
            grid.info.origin.position.x, grid.info.origin.position.y)


class DetourRuntime:
    """Single active detour. Retain correlated results for idempotent retries."""

    def __init__(self, owner, *, freshness_sec, timeout_sec,
                 clearance_m, goal_tolerance_m):
        for value in (freshness_sec, timeout_sec, clearance_m, goal_tolerance_m):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('positive finite detour parameters required')
        self.owner = owner
        self.freshness = freshness_sec
        self.timeout = timeout_sec
        self.clearance = clearance_m
        self.tolerance = goal_tolerance_m
        self.planner = ActionClient(owner, ComputePathToPose, '/compute_path_to_pose')
        self.active = None
        self.history = {}
        self.keepouts = {}
        self.mask = self.costmap = None
        self.mask_seen = self.costmap_seen = None
        self.clock_last = None
        self.ros_last = None

    @property
    def busy(self):
        return self.active is not None

    def emit(self, flow, state, code):
        request = flow['request']
        result = EventResponseState(
            stamp=self.owner.get_clock().now().to_msg(),
            command_id=request.command_id, response_id=request.response_id,
            event_id=request.event_id, scenario_id=request.scenario_id,
            step='DETOUR', component='unity_mission_manager',
            state=state, result_code=code, keepout_zone_id=flow['zone'])
        flow['result'] = result
        self.owner._response_pub.publish(result)

    def fail(self, flow, reason):
        if flow is not self.active or flow['phase'] in ('BLOCKED', 'DONE'):
            return
        flow['phase'] = 'BLOCKED'
        self.emit(flow, 'BLOCKED', reason)
        handle = flow.get('handle')
        if handle is not None:
            try:
                terminal = handle.get_result_async()
                terminal.add_done_callback(
                    lambda done: self.blocked_terminal(flow, handle, done))
                handle.cancel_goal_async()
            except Exception:  # noqa: B902
                self.owner.get_logger().error('DETOUR_CANCEL_UNCONFIRMED')

    def blocked_terminal(self, flow, handle, future):
        try:
            if (future.result().status in (4, 5, 6)
                    and flow.get('handle') is handle):
                flow['handle'] = None
        except Exception:  # noqa: B902
            self.owner.get_logger().error('DETOUR_TERMINAL_UNCONFIRMED')

    def update_mask(self, message):
        self.mask, self.mask_seen = copy.deepcopy(message), time.monotonic()
        if self.active and self.active.get('mask') is not None:
            previous = self.active['mask']
            if message.info != previous.info or message.data != previous.data:
                self.fail(self.active, 'KEEPOUT_MASK_CHANGED')

    def update_costmap(self, message):
        self.costmap, self.costmap_seen = copy.deepcopy(message), time.monotonic()

    def response(self, message):
        key = (message.event_id, message.response_id, message.scenario_id)
        if (message.component == 'unity_navigation_adapter'
                and message.step == 'REGISTER_KEEPOUT'
                and message.state == 'SUCCEEDED'
                and message.result_code == 'GLOBAL_COSTMAP_OBSERVED'
                and message.keepout_zone_id and message.command_id):
            age = (self.owner.get_clock().now().nanoseconds - ns(message.stamp)) / 1e9
            if not 0 <= age < self.freshness:
                return
            if len(self.keepouts) < 1024 or key in self.keepouts:
                self.keepouts[key] = (copy.deepcopy(message), time.monotonic())
        flow = self.active
        if flow is None:
            return
        req = flow['request']
        if (message.component == 'unity_event_manager'
                and message.state in ('FAILED', 'BLOCKED')
                and message.step == 'DETOUR'
                and message.command_id == req.command_id
                and key == (req.event_id, req.response_id, req.scenario_id)):
            self.fail(flow, 'EVENT_RESPONSE_ABORTED')
            return
        if (message.component != 'unity_safety_supervisor'
                or message.step != 'DETOUR'
                or key != (req.event_id, req.response_id, req.scenario_id)
                or message.command_id != req.command_id):
            return
        if message.state in ('FAILED', 'BLOCKED'):
            self.fail(flow, 'SAFETY_' + message.result_code)
        elif (flow['phase'] == 'WAIT_RELEASE' and message.state == 'RUNNING'
              and message.result_code == 'DETOUR_RELEASE_GRANTED'
              and message.keepout_zone_id == flow['zone']):
            try:
                age = (self.owner.get_clock().now().nanoseconds - ns(message.stamp)) / 1e9
                if not 0 <= age < self.freshness:
                    raise ValueError('SAFETY_GRANT_STALE')
                self.check_path(flow)
                self.navigate(flow)
            except Exception as exc:  # noqa: B902
                self.fail(flow, str(exc))

    def accept(self, request, response):
        payload = message_to_ordereddict(request)
        old = self.history.get(request.command_id)
        if old is not None:
            if old['payload'] != payload:
                response.result_code = 'COMMAND_ID_CONFLICT'
                return response
            response.accepted = True
            response.current_state = old['result'].state
            response.result_code = old['result'].result_code
            self.owner._response_pub.publish(old['result'])
            return response
        key = (request.event_id, request.response_id, request.scenario_id)
        recovering = False
        if self.active is not None and self.active['phase'] == 'BLOCKED':
            previous = self.active['request']
            previous_key = (previous.event_id, previous.response_id,
                            previous.scenario_id)
            if key == previous_key and request.command_id != previous.command_id:
                recovering = True
        if ((self.busy and not recovering) or len(self.history) >= 1024):
            response.result_code = 'DETOUR_BUSY_OR_RECOVERY_REQUIRED'
            return response
        target = self.owner._model.pending_goal
        proof = self.keepouts.get(key)
        now = time.monotonic()
        if (target is None or self.owner._nav_pending or self.owner._retiring_goals
                or self.owner._model.state.state not in ('PATROLLING', 'RETURNING')):
            response.result_code = 'NO_STABLE_DETOUR_TARGET'
            return response
        if proof is None or now - proof[1] >= self.freshness:
            response.result_code = 'KEEPOUT_PROOF_UNAVAILABLE'
            return response
        if recovering:
            if self.active.get('handle') is not None:
                response.result_code = 'PREVIOUS_DETOUR_NOT_TERMINAL'
                return response
            if target != self.active['target']:
                response.result_code = 'MISSION_TARGET_CHANGED'
                return response
            self.active = None
        flow = dict(request=copy.deepcopy(request), payload=payload,
                    target=copy.deepcopy(target), zone=proof[0].keepout_zone_id,
                    started=now, phase='CANCELING', handle=None,
                    points=None, mask=None)
        self.active = flow
        self.history[request.command_id] = flow
        self.emit(flow, 'RUNNING', 'CANCELING_PREVIOUS_GOAL')
        response.accepted, response.current_state = True, 'RUNNING'
        response.result_code = 'CANCELING_PREVIOUS_GOAL'
        previous = self.owner._goal_handle
        self.owner._sent_goal = None  # Old action results cannot advance mission.
        self.owner._goal_handle = None
        if previous is None:
            self.plan(flow)
        else:
            try:
                # Cancellation acceptance is not terminal cancellation.
                terminal = previous.get_result_async()
                terminal.add_done_callback(lambda future: self.canceled(flow, future))
                previous.cancel_goal_async()
            except Exception as exc:  # noqa: B902
                self.fail(flow, 'PREVIOUS_GOAL_CANCEL_FAILED: ' + str(exc))
        return response

    def canceled(self, flow, future):
        if flow is not self.active or flow['phase'] != 'CANCELING':
            return
        try:
            if future.result().status not in (4, 5, 6):
                raise ValueError('PREVIOUS_GOAL_NOT_TERMINAL')
            self.plan(flow)
        except Exception as exc:  # noqa: B902
            self.fail(flow, str(exc))

    def target_pose(self, flow):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.owner.get_clock().now().to_msg()
        pose = flow['target'].pose
        goal.pose.pose.position.x = float(pose['x'])
        goal.pose.pose.position.y = float(pose['y'])
        q = yaw_to_quaternion(float(pose['yaw']))
        orientation = goal.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = q
        return goal.pose

    def plan(self, flow):
        if flow is not self.active or flow['phase'] != 'CANCELING':
            return
        try:
            if self.mask is None or self.costmap is None:
                raise ValueError('COSTMAP_OR_MASK_UNAVAILABLE')
            flow['mask'] = copy.deepcopy(self.mask)
            if not self.planner.server_is_ready():
                raise ValueError('PLANNER_UNAVAILABLE')
            flow['phase'] = 'PLANNING'
            goal = ComputePathToPose.Goal(goal=self.target_pose(flow), use_start=False)
            self.emit(flow, 'RUNNING', 'COMPUTING_DETOUR_PATH')
            future = self.planner.send_goal_async(goal)
            future.add_done_callback(lambda done: self.action_accepted(flow, done, 'PLANNING'))
        except Exception as exc:  # noqa: B902
            self.fail(flow, str(exc))

    def action_accepted(self, flow, future, phase):
        try:
            handle = future.result()
            if flow is not self.active or flow['phase'] != phase:
                if handle is not None and handle.accepted:
                    handle.cancel_goal_async()
                return
            if handle is None or not handle.accepted:
                raise ValueError('NAV2_ACTION_REJECTED')
            flow['handle'] = handle
            handle.get_result_async().add_done_callback(
                lambda done: self.action_result(flow, done, phase))
        except Exception as exc:  # noqa: B902
            self.fail(flow, str(exc))

    def check_path(self, flow):
        now = time.monotonic()
        grid = self.costmap
        if (grid is None or self.costmap_seen is None
                or now - self.costmap_seen >= self.freshness):
            raise ValueError('COSTMAP_STALE')
        age = (self.owner.get_clock().now().nanoseconds - ns(grid.header.stamp)) / 1e9
        if not 0 <= age < self.freshness:
            raise ValueError('COSTMAP_TIMESTAMP_INVALID')
        mask = flow['mask']
        shape = grid_key(grid)
        if (shape != grid_key(mask) or len(grid.data) != len(mask.data)
                or ns(grid.header.stamp) <= ns(mask.header.stamp)):
            raise ValueError('MASK_COSTMAP_MISMATCH')
        if not any(value == 100 for value in mask.data):
            raise ValueError('EMPTY_KEEPOUT_MASK')
        if any(value == 100 and grid.data[i] != 100
               for i, value in enumerate(mask.data)):
            raise ValueError('KEEPOUT_NO_LONGER_APPLIED')
        pose = flow['target'].pose
        return validate_path(
            flow['points'], goal=(pose['x'], pose['y']),
            width=shape[0], height=shape[1], resolution=shape[2],
            origin=shape[3:], costs=grid.data,
            clearance_m=self.clearance, goal_tolerance_m=self.tolerance)

    def action_result(self, flow, future, phase):
        if flow is not self.active or flow['phase'] != phase:
            return
        try:
            response = future.result()
            flow['handle'] = None
            if self.owner._model.pending_goal != flow['target']:
                raise ValueError('MISSION_TARGET_CHANGED')
            if response.status != 4:
                raise ValueError('NAV2_ACTION_FAILED')
            if phase == 'PLANNING':
                path = response.result.path
                if path.header.frame_id != 'map':
                    raise ValueError('INVALID_PATH_FRAME')
                flow['points'] = [(p.pose.position.x, p.pose.position.y)
                                  for p in path.poses]
                self.check_path(flow)
                flow['phase'] = 'WAIT_RELEASE'
                self.emit(flow, 'RUNNING', 'NAV2_DETOUR_READY')
            else:
                if flow['target'].is_return:
                    self.owner._model.return_arrived(now=self.owner._now())
                else:
                    self.owner._model.goal_succeeded(now=self.owner._now())
                flow['phase'] = 'DONE'
                self.emit(flow, 'SUCCEEDED', 'NAV2_DETOUR_CONFIRMED')
                self.active = None
        except Exception as exc:  # noqa: B902
            self.fail(flow, str(exc))

    def navigate(self, flow):
        if not self.owner._nav_client.server_is_ready():
            raise ValueError('NAVIGATOR_UNAVAILABLE')
        flow['phase'] = 'EXECUTING'
        self.emit(flow, 'RUNNING', 'NAV2_DETOUR_EXECUTING')
        future = self.owner._nav_client.send_goal_async(
            NavigateToPose.Goal(pose=self.target_pose(flow)))
        future.add_done_callback(lambda done: self.action_accepted(flow, done, 'EXECUTING'))

    def tick(self):
        now = time.monotonic()
        ros_now = self.owner.get_clock().now().nanoseconds
        flow = self.active
        if flow is not None:
            if ((self.clock_last is not None and now < self.clock_last)
                    or (self.ros_last is not None and ros_now < self.ros_last)):
                self.fail(flow, 'DETOUR_CLOCK_ROLLBACK')
            if self.owner._model.pending_goal != flow['target']:
                self.fail(flow, 'MISSION_TARGET_CHANGED')
            if now - flow['started'] >= self.timeout:
                self.fail(flow, 'DETOUR_TIMEOUT')
            if flow['phase'] == 'EXECUTING':
                self.emit(flow, 'RUNNING', 'NAV2_DETOUR_EXECUTING')
        self.clock_last = now
        self.ros_last = ros_now
