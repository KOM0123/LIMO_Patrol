"""Fail-closed checks for a proposed detour, independent of ROS execution."""

import math


def validate_path(points, *, goal, resolution, width, height, origin,
                  costs, clearance_m, goal_tolerance_m, work_limit=200000):
    """Check the full polyline, not only its sparse waypoints.

    Any nonzero/unknown cell is rejected. clearance_m is a configured robot
    margin, not an inferred LIMO footprint. Sampling adds a conservative cell
    margin so cells between samples are covered. No movement is authorized.
    """
    if (type(width) is not int or type(height) is not int
            or width <= 0 or height <= 0 or width * height > 4000000
            or len(costs) != width * height
            or not all(math.isfinite(v) and v > 0
                       for v in (resolution, clearance_m, goal_tolerance_m))
            or type(work_limit) is not int or work_limit <= 0):
        raise ValueError('INVALID_PATH_CHECK_CONFIGURATION')
    if (len(points) < 2 or len(points) > 10000
            or len(goal) != 2 or len(origin) != 2
            or not all(math.isfinite(v) for v in (*goal, *origin))
            or any(len(p) != 2 or not all(math.isfinite(v) for v in p)
                   for p in points)):
        raise ValueError('INVALID_PATH')
    if math.dist(points[-1], goal) > goal_tolerance_m:
        raise ValueError('PATH_DOES_NOT_REACH_GOAL')
    radius = clearance_m + resolution
    checked = set()
    work = 0
    for start, end in zip(points, points[1:]):
        length = math.dist(start, end)
        if not math.isfinite(length) or length / resolution > work_limit:
            raise ValueError('PATH_COMPLEXITY_LIMIT')
        count = max(1, math.ceil(length / (resolution / 2)))
        if work + count + 1 > work_limit:
            raise ValueError('PATH_COMPLEXITY_LIMIT')
        for index in range(count + 1):
            work += 1
            fraction = index / count
            x = start[0] + (end[0] - start[0]) * fraction
            y = start[1] + (end[1] - start[1]) * fraction
            left = math.floor((x - radius - origin[0]) / resolution)
            right = math.floor((x + radius - origin[0]) / resolution)
            bottom = math.floor((y - radius - origin[1]) / resolution)
            top = math.floor((y + radius - origin[1]) / resolution)
            if left < 0 or bottom < 0 or right >= width or top >= height:
                raise ValueError('PATH_CLEARANCE_OUTSIDE_MAP')
            for row in range(bottom, top + 1):
                for col in range(left, right + 1):
                    work += 1
                    if work > work_limit:
                        raise ValueError('PATH_COMPLEXITY_LIMIT')
                    cell = row * width + col
                    if cell not in checked:
                        checked.add(cell)
                        if costs[cell] != 0:
                            raise ValueError('PATH_NOT_CLEAR')
    return len(checked)
