"""ROS-free startup readiness state with monotonic freshness rules."""

import math
from dataclasses import dataclass


NANOSECONDS = 1_000_000_000


@dataclass(frozen=True)
class CheckResult:
    """Result of one required startup check."""

    component: str
    ready: bool
    reason_code: str
    message: str
    observed_ns: int | None


class StartupReadinessModel:
    """Keep all checks false until a fresh explicit observation arrives."""

    def __init__(self, required_components, stale_timeout_sec):
        """Configure the complete required set and one freshness timeout."""
        components = tuple(required_components)
        if (not components or len(set(components)) != len(components)
                or any(not isinstance(name, str) or not name.strip()
                       for name in components)):
            raise ValueError(
                'required components must be unique nonempty names')
        if (isinstance(stale_timeout_sec, bool)
                or not isinstance(stale_timeout_sec, (int, float))
                or not math.isfinite(stale_timeout_sec)
                or stale_timeout_sec <= 0):
            raise ValueError('stale timeout must be finite and positive')
        self.components = components
        self.timeout_ns = int(stale_timeout_sec * NANOSECONDS)
        if self.timeout_ns < 1:
            raise ValueError('stale timeout is below one nanosecond')
        self._checks = {}
        self._last_now_ns = None

    def observe(self, component, *, ready, reason_code, message, now_ns,
                observed_ns=None):
        """Replace one check using a local monotonic receipt time."""
        if component not in self.components:
            raise ValueError(f'unknown component: {component}')
        if type(ready) is not bool or type(now_ns) is not int or now_ns < 0:
            raise ValueError('ready must be bool and now_ns nonnegative int')
        if not isinstance(reason_code, str) or not reason_code:
            raise ValueError('reason_code must be nonempty')
        if not isinstance(message, str):
            raise ValueError('message must be text')
        self._clock(now_ns)
        if observed_ns is None:
            observed_ns = now_ns
        if (type(observed_ns) is not int or observed_ns < 0
                or observed_ns > now_ns):
            raise ValueError('observed_ns must be between zero and now_ns')
        self._checks[component] = CheckResult(
            component, ready, reason_code, message, observed_ns)

    def _clock(self, now_ns):
        if type(now_ns) is not int or now_ns < 0:
            raise ValueError('now_ns must be a nonnegative integer')
        if self._last_now_ns is not None and now_ns < self._last_now_ns:
            self._checks.clear()
        self._last_now_ns = now_ns

    def evaluate(self, now_ns):
        """Return checks; absent or expired observations fail closed."""
        self._clock(now_ns)
        results = []
        for component in self.components:
            result = self._checks.get(component)
            if result is None:
                result = CheckResult(
                    component, False, 'NOT_OBSERVED',
                    'required check has not reported', None)
            elif now_ns - result.observed_ns >= self.timeout_ns:
                result = CheckResult(
                    component, False, 'STALE',
                    'required check exceeded freshness timeout',
                    result.observed_ns)
            results.append(result)
        return tuple(results)

    def ready(self, now_ns):
        """Return true only when every required check is fresh and ready."""
        return all(item.ready for item in self.evaluate(now_ns))
