import math


def yaw_to_quaternion(yaw):
    if not isinstance(yaw, (int, float)) or isinstance(yaw, bool) or not math.isfinite(yaw):
        raise ValueError("yaw must be a finite number")
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
