"""안전 상태와 속도 제한을 판정한다. 시각 만료나 불명확한 상태에서는 주행을 허용하지 않는다."""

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


def _boolean(value):
    if type(value) is not bool:
        raise ValueError("expected boolean")
    return value


@dataclass(frozen=True)
class SafetyDecision:
    state: str = "UNKNOWN"
    linear_limit: float = 0.0
    angular_limit: float = 0.0
    reason: str = "NO_OBSERVATION"
    latched: bool = False


class SafetyModel:
    # stop_distance/clear_distance/replan_timeout은 라이다 정지 로직이 하자드 기반으로 바뀌면서
    # 더 이상 정지/해제 판정에 쓰이지 않는다(재계획 확인 없이 clear_seconds만으로 자동 해제).
    # 기존 설정 파일과의 파라미터 호환을 위해 인자로만 남긴다.
    def __init__(
        self,
        *,
        stop_distance,
        slow_distance,
        clear_distance,
        clear_seconds,
        observation_timeout,
        replan_timeout,
        linear_limit,
        angular_limit,
        slow_linear,
        slow_angular,
    ):
        values = locals().copy()
        values.pop("self")
        for name, value in values.items():
            _number(value, positive=True)
            setattr(self, name, value)
        if not stop_distance <= clear_distance <= slow_distance:
            raise ValueError("require stop <= clear <= slow distance")
        if slow_linear > linear_limit or slow_angular > angular_limit:
            raise ValueError("slow limits exceed normal limits")
        self._now = None
        self._observation = None
        self._estop = False
        self._fault = False
        self._generation = 0
        self._check_generation = -1
        self._obstacle = False
        self.obstacle_episode = 0
        self._clear_since = None

    def _latch_fault(self):
        if not self._fault:
            self._generation += 1
        self._fault = True
        self._clear_since = None

    def _clock(self, now):
        _number(now)
        if self._now is not None and now < self._now:
            self._observation = None
            self._latch_fault()
        self._now = now
        if self._observation is not None and now - self._observation[0] >= self.observation_timeout:
            self._observation = None
            self._latch_fault()

    def activate_estop(self, *, now):
        self._clock(now)
        if not self._estop:
            self._generation += 1
        self._estop = True
        return self.decision(now=now)

    def observe(
        self,
        *,
        now,
        healthy,
        distance,
        motion_mode,
        self_check,
        hazard_stop=False,
        return_required=False,
    ):
        for value in (healthy, self_check, hazard_stop, return_required):
            _boolean(value)
        _number(distance)
        if type(motion_mode) is not int:
            raise ValueError("motion_mode must be an integer")
        self._clock(now)
        healthy = healthy and motion_mode == 0
        if not healthy:
            self._latch_fault()
        self._observation = (now, healthy, distance, self_check, hazard_stop, return_required)
        self._check_generation = self._generation if self_check else -1
        # 정지는 비전(YOLO/liquid) 위험 신호에서만 걸린다. 라이다 거리는 감속(SLOW)에만
        # 쓰고 정지를 걸지 않는다 — 회피/우회는 Nav2 로컬 플래너가 담당한다.
        # safety_supervisor._publish_state()도 같은 hazard_stop을 보고 STOPPED를 강제하는데,
        # 그건 /scan 콜백 타이밍과 무관하게 즉시 반영하기 위한 의도된 중복이다(여긴 clear_seconds
        # 디바운스가 있는 "진짜" 해제 판정, 거긴 디바운스 없는 즉시 강제).
        if hazard_stop:
            if not self._obstacle:
                self.obstacle_episode += 1
            self._obstacle = True
        if self._obstacle:
            if healthy and not hazard_stop:
                if self._clear_since is None:
                    self._clear_since = now
            else:
                self._clear_since = None
        return self.decision(now=now)

    def release(self, *, now, authorized, acknowledgement):
        _boolean(authorized)
        _boolean(acknowledgement)
        self._clock(now)
        obs = self._observation
        if (
            not authorized
            or not acknowledgement
            or obs is None
            or not obs[1]
            or not obs[3]
            or self._check_generation != self._generation
        ):
            return False
        self._estop = self._fault = False
        return True

    def decision(self, *, now):
        self._clock(now)
        if self._estop:
            return SafetyDecision("ESTOP_LATCHED", reason="ESTOP", latched=True)
        if self._fault:
            return SafetyDecision("FAULT_LATCHED", reason="HEALTH_OR_CLOCK", latched=True)
        if self._observation is None:
            return SafetyDecision()
        if (
            self._obstacle
            and self._clear_since is not None
            and now - self._clear_since >= self.clear_seconds
        ):
            self._obstacle = False
            self._clear_since = None
        if self._obstacle:
            return SafetyDecision("STOPPED", reason="HAZARD_STOP")
        _, _, distance, _, _, returning = self._observation
        slow = distance <= self.slow_distance
        state = "RETURN_REQUIRED" if returning else ("SLOW" if slow else "NORMAL")
        return SafetyDecision(
            state,
            self.slow_linear if slow else self.linear_limit,
            self.slow_angular if slow else self.angular_limit,
            "RETURN_REQUIRED" if returning else state,
        )


@dataclass(frozen=True)
class VelocityDecision:
    linear_x: float = 0.0
    angular_z: float = 0.0
    source: str = "NONE"
    reason: str = "NO_VALID_INPUT"


class VelocityModel:
    SOURCES = ("RETURN", "MANUAL", "NAV2")

    def __init__(
        self,
        *,
        source_timeouts,
        safety_timeout,
        linear_acceleration,
        angular_acceleration,
        max_ramp_seconds,
    ):
        if set(source_timeouts) != set(self.SOURCES):
            raise ValueError("explicit timeout required for every source")
        self._timeouts = dict(source_timeouts)
        for value in [
            *self._timeouts.values(),
            safety_timeout,
            linear_acceleration,
            angular_acceleration,
            max_ramp_seconds,
        ]:
            _number(value, positive=True)
        self._safety_timeout = safety_timeout
        self._acceleration = (linear_acceleration, angular_acceleration)
        self._max_ramp_seconds = max_ramp_seconds
        self._now = self._output_at = None
        self._safety = None
        self._commands = {}
        self._output = VelocityDecision()

    def _clock(self, now):
        _number(now)
        if self._now is not None and now < self._now:
            self._commands.clear()
            self._safety = None
            self._output = VelocityDecision(reason="CLOCK_ROLLBACK")
            self._output_at = None
        self._now = now
        self._commands = {
            key: value
            for key, value in self._commands.items()
            if now - value[0] < self._timeouts[key]
        }
        if self._safety is not None and now - self._safety[0] >= self._safety_timeout:
            self._safety = None

    def receive_safety(self, safety, *, now):
        self._clock(now)
        self._safety = None
        if not isinstance(safety, SafetyDecision):
            raise ValueError("expected SafetyDecision")
        for value in (safety.linear_limit, safety.angular_limit):
            _number(value)
        _boolean(safety.latched)
        self._safety = (now, safety)

    def receive_command(self, source, *, now, linear_x, angular_z):
        self._clock(now)
        if source not in self.SOURCES:
            raise ValueError("unknown velocity source")
        self._commands.pop(source, None)
        for value in (linear_x, angular_z):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError("velocity must be finite")
        self._commands[source] = (now, linear_x, angular_z)

    def invalidate(self, source, *, now):
        self._clock(now)
        if source not in self.SOURCES:
            raise ValueError("unknown velocity source")
        self._commands.pop(source, None)

    def select(self, *, now):
        self._clock(now)
        safety = self._safety[1] if self._safety else SafetyDecision()
        allowed = safety.state in ("NORMAL", "SLOW", "RETURN_REQUIRED")
        source = next((s for s in self.SOURCES if s in self._commands), None)
        if not allowed or safety.latched:
            result = VelocityDecision(reason=safety.state)
        elif source is None:
            result = VelocityDecision()
        else:
            dt = (
                0 if self._output_at is None else min(now - self._output_at, self._max_ramp_seconds)
            )
            limits = (safety.linear_limit, safety.angular_limit)
            previous = (self._output.linear_x, self._output.angular_z)
            requested = self._commands[source][1:]
            output = []
            for target, old, limit, accel in zip(requested, previous, limits, self._acceleration):
                target = max(-limit, min(limit, target))
                ramped = max(old - accel * dt, min(old + accel * dt, target))

                output.append(max(-limit, min(limit, ramped)))
            result = VelocityDecision(*output, source, "SELECTED")
        self._output, self._output_at = result, now
        return result
