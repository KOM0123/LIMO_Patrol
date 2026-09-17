"""순찰·검사·복귀 상태를 관리한다. 준비 상태와 안전 잠금이 충족돼야 임무를 시작하거나 재개한다."""

from dataclasses import dataclass
import math


def _number(value, *, positive=False):
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value < 0
        or (positive and value == 0)
    ):
        raise ValueError("expected finite nonnegative number")
    return value


def _text(value, *, allow_empty=False):
    if not isinstance(value, str) or (not allow_empty and not value.strip()):
        raise ValueError("expected non-empty string")
    return value


COMMANDS = ("START", "PAUSE", "RESUME", "CANCEL", "RETURN")
WAYPOINT_COMMAND_PREFIX = "waypoint:"


OBSTACLE_SAFETY_STATE = "STOPPED"
LATCHED_SAFETY_STATES = ("ESTOP_LATCHED", "FAULT_LATCHED")


@dataclass(frozen=True)
class WaypointCatalog:
    map_id: object
    map_version: object
    home_waypoint: object
    waypoints: dict
    trajectories: dict

    def ready(self):
        return bool(self.map_id and self.map_version and self.waypoints and self.trajectories)


def load_catalog(waypoints_doc, trajectories_doc):
    for doc, kind in (
        (waypoints_doc, "waypoint_template"),
        (trajectories_doc, "trajectory_template"),
    ):
        if not isinstance(doc, dict):
            raise ValueError(f"{kind} document must be a mapping")
        if doc.get("schema_version") != 1 or doc.get("kind") != kind:
            raise ValueError(f"unexpected {kind} schema")
        if doc.get("frame_id") != "map":
            raise ValueError(f"{kind} frame_id must be map")
    map_id, map_version = waypoints_doc.get("map_id"), waypoints_doc.get("map_version")
    if (map_id, map_version) != (
        trajectories_doc.get("map_id"),
        trajectories_doc.get("map_version"),
    ):
        raise ValueError("waypoint and trajectory map identity mismatch")

    waypoints = waypoints_doc.get("waypoints") or {}
    if not isinstance(waypoints, dict):
        raise ValueError("waypoints must be a mapping")
    for wp_id, wp in waypoints.items():
        _text(wp_id)
        if not isinstance(wp, dict):
            raise ValueError(f"waypoint {wp_id} must be a mapping")
        pose = wp.get("pose")
        if (
            not isinstance(pose, dict)
            or set(pose) < {"x", "y", "yaw"}
            or not all(
                isinstance(pose.get(axis), (int, float))
                and not isinstance(pose.get(axis), bool)
                and math.isfinite(pose[axis])
                for axis in ("x", "y", "yaw")
            )
        ):
            raise ValueError(f"waypoint {wp_id} pose needs finite x/y/yaw")
        dwell = wp.get("dwell_sec", 0.0)
        if (
            isinstance(dwell, bool)
            or not isinstance(dwell, (int, float))
            or not math.isfinite(dwell)
            or dwell < 0
        ):
            raise ValueError(f"waypoint {wp_id} dwell_sec must be >= 0")

    home = waypoints_doc.get("home_waypoint")
    if home is not None and home not in waypoints:
        raise ValueError("home_waypoint not found in waypoints")

    trajectories = trajectories_doc.get("trajectories") or {}
    if not isinstance(trajectories, dict):
        raise ValueError("trajectories must be a mapping")
    for name, sequence in trajectories.items():
        _text(name)
        if not isinstance(sequence, list) or not sequence:
            raise ValueError(f"trajectory {name} must be a non-empty list")
        for wp_id in sequence:
            if wp_id not in waypoints:
                raise ValueError(f"trajectory {name} references unknown waypoint {wp_id}")

    return WaypointCatalog(
        map_id=map_id,
        map_version=map_version,
        home_waypoint=home,
        waypoints=waypoints,
        trajectories=trajectories,
    )


@dataclass(frozen=True)
class Goal:
    waypoint_id: str
    pose: dict

    is_return: bool = False


@dataclass(frozen=True)
class MissionState:
    state: str = "SELF_CHECK"
    trajectory_id: str = ""
    waypoint_index: int = -1
    waypoint_id: str = ""
    completed_loops: int = 0
    error_code: str = ""
    message: str = ""


@dataclass(frozen=True)
class CommandResult:
    accepted: bool = False
    result_code: str = "REJECTED"
    message: str = ""
    current_state: str = "SELF_CHECK"


class MissionModel:
    def __init__(
        self,
        catalog,
        *,
        retry_count,
        retry_interval_sec,
        loop_delay_sec,
        home_return_battery_percent,
        obstacle_block_timeout_sec,
    ):
        if not isinstance(catalog, WaypointCatalog):
            raise ValueError("expected WaypointCatalog")
        if isinstance(retry_count, bool) or not isinstance(retry_count, int) or retry_count < 0:
            raise ValueError("retry_count must be a non-negative integer")
        for value in (
            retry_interval_sec,
            loop_delay_sec,
            obstacle_block_timeout_sec,
            home_return_battery_percent,
        ):
            _number(value, positive=True)
        self._catalog = catalog
        self._retry_count = retry_count
        self._retry_interval = retry_interval_sec
        self._loop_delay = loop_delay_sec
        self._return_percent = home_return_battery_percent
        self._obstacle_timeout = obstacle_block_timeout_sec

        self._now = None
        self._system_ready = False
        self._safety_state = "UNKNOWN"
        self._safety_latched = False
        self._battery_percent = None

        self._state = "SELF_CHECK"
        self._trajectory_id = ""
        self._sequence = []
        self._one_shot = False
        self._index = -1
        self._loops = 0
        self._error_code = ""
        self._message = ""
        self._pending_goal = None
        self._awaiting_result = False
        self._return_reason = ""
        self._paused_return = False

        self._retries = 0
        self._retry_at = None
        self._loop_ready_at = None
        self._obstacle_since = None

    def _clock(self, now):
        _number(now)
        if self._now is not None and now < self._now:
            raise ValueError("clock moved backwards")
        self._now = now

    def advance(self, *, now):
        self._clock(now)
        self._check_obstacle_timeout()
        self._check_retry_due()
        self._check_loop_delay()
        return self.state

    def observe_system_ready(self, ready, *, now):
        self._clock(now)
        if type(ready) is not bool:
            raise ValueError("ready must be a boolean")
        self._system_ready = ready
        if self._state == "SELF_CHECK" and ready:
            self._state = "READY"
        elif self._state == "READY" and not ready:
            self._state = "SELF_CHECK"

    def observe_safety(self, state, *, latched, now):
        self._clock(now)
        self._safety_state = _text(state)
        if type(latched) is not bool:
            raise ValueError("latched must be a boolean")
        self._safety_latched = latched
        # 비상 정지 해제만으로 기존 목표가 다시 움직이지 않도록 명시적 재개를 요구한다.
        if latched or state == "UNKNOWN":
            self._cmd_pause("")
        if state == OBSTACLE_SAFETY_STATE and not latched:
            if self._obstacle_since is None:
                self._obstacle_since = now
        else:
            self._obstacle_since = None
        self._check_obstacle_timeout()

    def observe_battery(self, percent, *, now):
        self._clock(now)
        _number(percent)
        self._battery_percent = percent
        if percent <= self._return_percent and self._state in ("PATROLLING", "INSPECTING"):
            self._begin_return("BATTERY_LOW")

    def accept_command(self, command, *, trajectory_id="", now):
        self._clock(now)
        if command not in COMMANDS:
            return CommandResult(message="unknown command", current_state=self._state)
        handler = getattr(self, f"_cmd_{command.lower()}")
        return handler(trajectory_id)

    def _cmd_start(self, trajectory_id):
        _text(trajectory_id)
        if not self._system_ready or not self._catalog.ready():
            return CommandResult(result_code="SYSTEM_NOT_READY", current_state=self._state)
        if self._safety_latched:
            return CommandResult(result_code="SAFETY_LATCHED", current_state=self._state)
        if self._state not in ("READY", "PAUSED", "FAULT_NAVIGATION"):
            return CommandResult(
                result_code="INVALID_STATE",
                current_state=self._state,
                message="START requires READY, PAUSED, or FAULT_NAVIGATION",
            )
        one_shot = trajectory_id.startswith(WAYPOINT_COMMAND_PREFIX)
        if one_shot:
            waypoint_id = trajectory_id[len(WAYPOINT_COMMAND_PREFIX) :]
            if waypoint_id not in self._catalog.waypoints:
                return CommandResult(
                    result_code="UNKNOWN_WAYPOINT",
                    current_state=self._state,
                    message=f"no waypoint {waypoint_id}",
                )
            sequence = [waypoint_id]
        elif trajectory_id in self._catalog.trajectories:
            sequence = list(self._catalog.trajectories[trajectory_id])
        else:
            return CommandResult(
                result_code="UNKNOWN_TRAJECTORY",
                current_state=self._state,
                message=f"no trajectory {trajectory_id}",
            )
        if self._battery_percent is not None and self._battery_percent <= self._return_percent:
            return CommandResult(
                result_code="BATTERY_LOW",
                current_state=self._state,
                message="battery at or below return threshold",
            )

        self._trajectory_id = trajectory_id
        self._sequence = sequence
        self._one_shot = one_shot
        self._index = -1
        self._retries = 0
        self._retry_at = None
        self._loop_ready_at = None
        self._state = "PATROLLING"
        self._error_code = self._message = ""
        self._advance_to_next_waypoint()
        return CommandResult(True, "STARTED", current_state=self._state)

    def _cmd_pause(self, _trajectory_id):
        if self._state not in ("PATROLLING", "INSPECTING", "RETURNING"):
            return CommandResult(
                result_code="INVALID_STATE",
                current_state=self._state,
                message="PAUSE requires an active patrol",
            )
        self._pending_goal = None
        self._awaiting_result = False
        self._retry_at = None
        self._loop_ready_at = None

        self._obstacle_since = None
        self._paused_return = self._state == "RETURNING"
        self._state = "PAUSED"
        return CommandResult(True, "PAUSED", current_state=self._state)

    def _cmd_resume(self, _trajectory_id):
        if not self._system_ready or self._safety_latched:
            return CommandResult(result_code="SYSTEM_NOT_READY", current_state=self._state)
        if self._state != "PAUSED":
            return CommandResult(
                result_code="INVALID_STATE",
                current_state=self._state,
                message="RESUME requires PAUSED",
            )
        if self._paused_return:
            self._paused_return = False
            self._begin_return(self._return_reason)
            return CommandResult(True, "RETURNING", current_state=self._state)
        if self._battery_percent is not None and self._battery_percent <= self._return_percent:
            self._begin_return("BATTERY_LOW")
            return CommandResult(True, "RETURNING_INSTEAD", current_state=self._state)
        self._state = "PATROLLING"
        wp_id, wp = self._current_waypoint()
        self._pending_goal = Goal(wp_id, wp["pose"])
        self._awaiting_result = True
        return CommandResult(True, "RESUMED", current_state=self._state)

    def _cmd_cancel(self, _trajectory_id):
        if self._state in ("SELF_CHECK", "READY", "SHUTDOWN"):
            return CommandResult(
                result_code="INVALID_STATE", current_state=self._state, message="nothing to cancel"
            )
        self._reset_to_ready()
        return CommandResult(True, "CANCELLED", current_state=self._state)

    def _cmd_return(self, _trajectory_id):
        if self._catalog.home_waypoint is None:
            return CommandResult(result_code="HOME_NOT_CONFIGURED", current_state=self._state)
        if not self._system_ready or self._safety_latched:
            return CommandResult(result_code="SYSTEM_NOT_READY", current_state=self._state)
        if self._state not in ("PATROLLING", "INSPECTING", "PAUSED", "FAULT_NAVIGATION"):
            return CommandResult(
                result_code="INVALID_STATE",
                current_state=self._state,
                message="RETURN not available from this state",
            )
        self._begin_return("ADMINISTRATOR_COMMAND")
        return CommandResult(True, "RETURNING", current_state=self._state)

    def _current_waypoint(self):
        wp_id = self._sequence[self._index]
        return wp_id, self._catalog.waypoints[wp_id]

    def _advance_to_next_waypoint(self):
        self._state = "PATROLLING"
        self._index += 1
        if self._index >= len(self._sequence):
            self._loops += 1
            self._index = 0
            self._loop_ready_at = self._now + self._loop_delay
            self._pending_goal = None
            self._awaiting_result = False
            return
        wp_id, wp = self._current_waypoint()
        self._retries = 0
        self._retry_at = None
        self._pending_goal = Goal(wp_id, wp["pose"])
        self._awaiting_result = True

    def _check_loop_delay(self):
        if (
            self._loop_ready_at is not None
            and self._state == "PATROLLING"
            and not self._awaiting_result
            and self._now >= self._loop_ready_at
        ):
            self._loop_ready_at = None
            wp_id, wp = self._current_waypoint()
            self._pending_goal = Goal(wp_id, wp["pose"])
            self._awaiting_result = True

    def goal_succeeded(self, *, now):
        self._clock(now)
        if not self._awaiting_result or self._state != "PATROLLING":
            return
        self._pending_goal = None
        self._awaiting_result = False
        if self._one_shot:
            self._reset_to_ready()
            return
        self._state = "INSPECTING"

    def inspection_complete(self, *, now):
        self._clock(now)
        if self._state != "INSPECTING":
            return
        self._advance_to_next_waypoint()

    def goal_failed(self, reason_code, *, now):
        self._clock(now)
        if not self._awaiting_result:
            return
        self._fail_current_goal(reason_code, f"Nav2 goal failed: {reason_code}")

    def goal_canceled(self, *, now):
        self._clock(now)
        self._pending_goal = None
        self._awaiting_result = False

    def _fail_current_goal(self, error_code, message):
        self._pending_goal = None
        self._awaiting_result = False
        if self._retries < self._retry_count:
            self._retries += 1
            self._retry_at = self._now + self._retry_interval
            return
        self._state = "FAULT_NAVIGATION"
        self._error_code = error_code
        self._message = message
        self._retry_at = None

    def _goal_for_current_state(self):
        if self._state == "RETURNING":
            pose = self._catalog.waypoints[self._catalog.home_waypoint]["pose"]
            return Goal(self._catalog.home_waypoint, pose, is_return=True)
        wp_id, wp = self._current_waypoint()
        return Goal(wp_id, wp["pose"])

    def _check_retry_due(self):
        if (
            self._retry_at is not None
            and self._state in ("PATROLLING", "RETURNING")
            and not self._awaiting_result
            and self._now >= self._retry_at
        ):
            self._retry_at = None
            self._pending_goal = self._goal_for_current_state()
            self._awaiting_result = True

    def _check_obstacle_timeout(self):
        if (
            self._obstacle_since is not None
            and self._state in ("PATROLLING", "RETURNING")
            and self._now - self._obstacle_since >= self._obstacle_timeout
        ):
            self._obstacle_since = None
            if self._state == "RETURNING":
                self._error_code = "RETURN_BLOCKED"
                self._message = "return path blocked beyond timeout; " "alerting administrator"
                self._pending_goal = None
                self._awaiting_result = False
                return
            self._fail_current_goal(
                "OBSTACLE_BLOCKED",
                "obstacle blocked path beyond timeout; alerting "
                "administrator and requesting alternate route",
            )

    def _begin_return(self, reason):
        self._retry_at = self._loop_ready_at = None
        if self._catalog.home_waypoint is None:
            self._state = "FAULT_NAVIGATION"
            self._error_code = "HOME_NOT_CONFIGURED"
            self._message = "복귀 지점이 없어 이동하지 않습니다."
            self._pending_goal = None
            self._awaiting_result = False
            return
        self._state = "RETURNING"
        self._return_reason = reason
        self._pending_goal = None
        self._awaiting_result = False
        if self._catalog.home_waypoint is not None:
            pose = self._catalog.waypoints[self._catalog.home_waypoint]["pose"]
            self._pending_goal = Goal(self._catalog.home_waypoint, pose, is_return=True)
            self._awaiting_result = True

    def return_arrived(self, *, now):
        self._clock(now)
        if self._state != "RETURNING":
            return
        self._pending_goal = None
        self._awaiting_result = False
        self._reset_to_ready()

    def _reset_to_ready(self):
        self._paused_return = False
        self._trajectory_id = ""
        self._sequence = []
        self._one_shot = False
        self._index = -1
        self._pending_goal = None
        self._awaiting_result = False
        self._retries = 0
        self._retry_at = None
        self._loop_ready_at = None
        self._obstacle_since = None
        self._error_code = self._message = ""
        self._state = "READY" if self._system_ready else "SELF_CHECK"

    def shutdown(self, *, now):
        self._clock(now)
        self._pending_goal = None
        self._awaiting_result = False
        self._state = "SHUTDOWN"

    @property
    def state(self):
        wp_id = ""
        if 0 <= self._index < len(self._sequence):
            wp_id = self._sequence[self._index]
        return MissionState(
            self._state,
            self._trajectory_id,
            self._index,
            wp_id,
            self._loops,
            self._error_code,
            self._message,
        )

    @property
    def pending_goal(self):
        """전송할 목표를 반환하되 안전 잠금·일시 정지 중에는 반환하지 않는다."""
        if self._safety_latched:
            return None
        return self._pending_goal
