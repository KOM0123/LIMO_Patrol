"""Odometry-backed STOP evidence; no braking or command publication here."""

import math


class StopConfirmation:
    """Require fresh post-gate samples throughout a dwell period."""

    def __init__(self, *, linear_tolerance, angular_tolerance, dwell_sec,
                 sample_timeout_sec, response_timeout_sec):
        values = (linear_tolerance, angular_tolerance, dwell_sec,
                  sample_timeout_sec, response_timeout_sec)
        if any(isinstance(v, bool) or not isinstance(v, (int, float))
               or not math.isfinite(v) or v < 0 for v in values):
            raise ValueError('finite nonnegative STOP parameters required')
        if (min(dwell_sec, sample_timeout_sec) <= 0
                or response_timeout_sec <= dwell_sec):
            raise ValueError(
                'positive dwell/sample timeout and longer response timeout '
                'required')
        self.linear = linear_tolerance
        self.angular = angular_tolerance
        self.dwell = dwell_sec
        self.sample_timeout = sample_timeout_sec
        self.timeout = response_timeout_sec
        self.state = 'RUNNING'
        self.reason = 'AWAITING_STOP_GATE'
        self.applied = None
        self.applied_ros_ns = None
        self.started = None
        self.last_now = None
        self.last_ros_ns = None
        self.last_sample = None
        self.last_stamp = None
        self.zero_since = None

    def tick(self, now, ros_ns):
        if not math.isfinite(now) or type(ros_ns) is not int or ros_ns < 0:
            raise ValueError('valid local clocks required')
        if self.state != 'RUNNING':
            return
        if ((self.last_now is not None and now < self.last_now)
                or (self.last_ros_ns is not None
                    and ros_ns < self.last_ros_ns)):
            self.state, self.reason = 'BLOCKED', 'CLOCK_ROLLBACK'
        self.last_now, self.last_ros_ns = now, ros_ns
        if self.started is None:
            self.started = now
        if now - self.started >= self.timeout:
            self.state, self.reason = 'BLOCKED', 'STOP_CONFIRMATION_TIMEOUT'
        if (self.last_sample is not None
                and now - self.last_sample >= self.sample_timeout):
            self.zero_since = None
            if self.state == 'RUNNING':
                self.reason = 'ODOMETRY_STALE'

    def gate_applied(self, now, ros_ns):
        self.tick(now, ros_ns)
        if self.state == 'RUNNING' and self.applied is None:
            self.applied, self.applied_ros_ns = now, ros_ns
            self.reason = 'AWAITING_ODOMETRY'

    def observe(self, *, now, ros_ns, stamp_ns, linear, angular, valid=True):
        self.tick(now, ros_ns)
        if self.state != 'RUNNING' or self.applied is None:
            return
        age = (ros_ns - stamp_ns) / 1e9
        if (not valid or stamp_ns <= self.applied_ros_ns
                or not 0 <= age < self.sample_timeout
                or (self.last_stamp is not None
                    and stamp_ns <= self.last_stamp)
                or not all(math.isfinite(v) and v >= 0
                           for v in (linear, angular))):
            self.zero_since = None
            self.reason = 'ODOMETRY_INVALID_OR_OLD'
            return
        self.last_stamp, self.last_sample = stamp_ns, now
        if linear > self.linear or angular > self.angular:
            self.zero_since = None
            self.reason = 'ROBOT_STILL_MOVING'
            return
        if self.zero_since is None:
            self.zero_since = (now, stamp_ns)
        # Both receipt time and acquisition time must cover the dwell period.
        # Delayed bursts cannot create a stationary interval retroactively.
        if (now - self.zero_since[0] >= self.dwell
                and (stamp_ns - self.zero_since[1]) / 1e9 >= self.dwell):
            self.state, self.reason = 'SUCCEEDED', 'ODOMETRY_STOP_CONFIRMED'
        else:
            self.reason = 'VERIFYING_STANDSTILL'
