"""Receipt-time status snapshots, independent of ROS nodes and hardware."""

from copy import deepcopy
import math

from builtin_interfaces.msg import Duration, Time
from limo_msgs.msg import LimoStatus
from unity_interfaces.msg import LimoStatusSnapshot


NANOSECONDS = 1_000_000_000
MAX_DURATION_NS = (2**31 - 1) * NANOSECONDS + NANOSECONDS - 1


def positive_seconds_ns(value):
    """Validate a finite duration representable in at least one nanosecond."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError('duration must be a finite positive number')
    if not math.isfinite(value) or not 0 < value <= 2**31 - 1:
        raise ValueError('duration must be finite and in (0, 2**31 - 1]')
    result = int(value * NANOSECONDS)
    if result < 1:
        raise ValueError('duration must be at least one nanosecond')
    return result


def ros_time(nanoseconds):
    """Convert signed ROS nanoseconds to the normalized wire representation."""
    sec, nanosec = divmod(nanoseconds, NANOSECONDS)
    return Time(sec=sec, nanosec=nanosec)


class LimoStatusModel:
    """Track sample freshness without authorizing motion."""

    def __init__(self, stale_timeout_sec):
        self.timeout_ns = positive_seconds_ns(stale_timeout_sec)
        self._raw = None
        self._received_ros_ns = None
        self._received_steady_ns = None
        self._last_ros_ns = None
        self._last_steady_ns = None
        self._invalidated = False

    def receive(self, raw, received_ros_ns, received_steady_ns):
        """Establish a receipt-time origin and preserve the entire sample."""
        if not isinstance(raw, LimoStatus):
            raise TypeError('raw must be limo_msgs.msg.LimoStatus')
        self._raw = deepcopy(raw)
        self._received_ros_ns = received_ros_ns
        self._received_steady_ns = received_steady_ns
        self._last_ros_ns = received_ros_ns
        self._last_steady_ns = received_steady_ns
        self._invalidated = False

    def snapshot(self, now_ros_ns, now_steady_ns):
        """Return an independent snapshot; expired samples stay invalid."""
        result = LimoStatusSnapshot(stamp=ros_time(now_ros_ns))
        if self._raw is None:
            return result

        ros_age = now_ros_ns - self._received_ros_ns
        steady_age = now_steady_ns - self._received_steady_ns
        backwards = (now_ros_ns < self._last_ros_ns
                     or now_steady_ns < self._last_steady_ns)
        expired = (ros_age >= self.timeout_ns
                   or steady_age >= self.timeout_ns)
        # A clock correction must not make an expired sample fresh again.
        self._invalidated |= backwards or expired
        self._last_ros_ns = now_ros_ns
        self._last_steady_ns = now_steady_ns

        # Negative/unrepresentable durations are not valid wire ages.
        age_ns = min(max(0, ros_age), MAX_DURATION_NS)
        seconds, nanoseconds = divmod(age_ns, NANOSECONDS)
        result.raw = deepcopy(self._raw)
        result.received_at = ros_time(self._received_ros_ns)
        result.age = Duration(sec=seconds, nanosec=nanoseconds)
        result.has_received = True
        result.stale = self._invalidated
        # The deployed vendor timestamp is known defective. Never infer trust
        # merely because its numeric representation happens to be plausible.
        result.source_stamp_valid = False
        return result
