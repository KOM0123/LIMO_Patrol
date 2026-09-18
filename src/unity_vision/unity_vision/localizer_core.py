"""유효 깊이와 보정 좌표를 지도 좌표로 변환한다. 위치 불명을 지도 원점으로 대체하지 않는다."""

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


REASON_TF_UNAVAILABLE = "TF_UNAVAILABLE"
REASON_DEPTH_MISSING = "DEPTH_MISSING"
REASON_DEPTH_OUT_OF_RANGE = "DEPTH_OUT_OF_RANGE"


@dataclass(frozen=True)
class Transform:
    translation: tuple
    rotation: tuple


@dataclass(frozen=True)
class LocalizationResult:
    map_position: object = None
    location_valid: bool = False
    location_quality: str = "UNAVAILABLE"
    reason_code: str = ""


def _quaternion_rotate(q, v):
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2 * (qy * vz - qz * vy)
    ty = 2 * (qz * vx - qx * vz)
    tz = 2 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def localize(
    depth_samples,
    *,
    fx,
    fy,
    cx,
    cy,
    transform,
    roi_pixel_count,
    min_valid_depth_ratio,
    min_depth,
    max_depth,
    depth_statistic="median",
):
    if depth_statistic != "median":
        raise ValueError("only the median depth statistic is implemented")
    for value in (fx, fy, min_depth):
        _number(value, positive=True)
    _number(max_depth, positive=True)
    if max_depth <= min_depth:
        raise ValueError("max_depth must exceed min_depth")
    if (
        not isinstance(min_valid_depth_ratio, (int, float))
        or isinstance(min_valid_depth_ratio, bool)
        or not 0 < min_valid_depth_ratio <= 1
    ):
        raise ValueError("min_valid_depth_ratio must be in (0, 1]")
    if (
        not isinstance(roi_pixel_count, int)
        or isinstance(roi_pixel_count, bool)
        or roi_pixel_count <= 0
    ):
        raise ValueError("roi_pixel_count must be a positive integer")
    if transform is not None and not isinstance(transform, Transform):
        raise ValueError("transform must be a Transform or None")
    if not all(math.isfinite(value) for value in (cx, cy)):
        raise ValueError("camera principal point must be finite")
    if transform is not None:
        if (
            len(transform.translation) != 3
            or len(transform.rotation) != 4
            or not all(
                math.isfinite(value) for value in (*transform.translation, *transform.rotation)
            )
            or not math.isclose(sum(q * q for q in transform.rotation), 1.0, abs_tol=1e-5)
        ):
            raise ValueError("invalid rigid transform")

    samples = list(depth_samples)
    if len(samples) > roi_pixel_count:
        raise ValueError("depth_samples cannot exceed roi_pixel_count")

    if transform is None:
        return LocalizationResult(reason_code=REASON_TF_UNAVAILABLE)

    missing = roi_pixel_count - len(samples)
    valid = []
    for u, v, depth in samples:
        if not all(math.isfinite(value) for value in (u, v)):
            raise ValueError("pixel coordinates must be finite")
        if depth is None or not math.isfinite(depth):
            missing += 1
        elif min_depth <= depth <= max_depth:
            valid.append((u, v, depth))

    out_of_range = roi_pixel_count - missing - len(valid)

    ratio = len(valid) / roi_pixel_count
    if ratio < min_valid_depth_ratio:
        reason = REASON_DEPTH_MISSING if missing >= out_of_range else REASON_DEPTH_OUT_OF_RANGE
        return LocalizationResult(reason_code=reason)

    depths = sorted(depth for _, _, depth in valid)
    mid = len(depths) // 2
    median_depth = depths[mid] if len(depths) % 2 else (depths[mid - 1] + depths[mid]) / 2

    u, v, _ = min(valid, key=lambda item: abs(item[2] - median_depth))
    camera_point = ((u - cx) * median_depth / fx, (v - cy) * median_depth / fy, median_depth)
    rx, ry, rz = _quaternion_rotate(transform.rotation, camera_point)
    tx, ty, tz = transform.translation
    map_position = {"x": rx + tx, "y": ry + ty, "z": rz + tz}
    return LocalizationResult(map_position, True, "OK", "")
