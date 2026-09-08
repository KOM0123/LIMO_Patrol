"""ROS-free geometry helpers; no rclpy or generated message imports here so
these stay testable without nav2_msgs (not installed on this machine) or
any other ROS package.
"""

import math


def yaw_to_quaternion(yaw):
    """geometry_msgs/Quaternion (x, y, z, w) tuple for a Z-axis-only yaw."""
    if not isinstance(yaw, (int, float)) or isinstance(yaw, bool) \
            or not math.isfinite(yaw):
        raise ValueError('yaw must be a finite number')
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
