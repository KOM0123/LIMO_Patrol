"""ROS-free 2D->map localization geometry; no TF2, cv2, numpy or ROS message
types here. Depth samples and the camera->map transform are caller-supplied
plain data. Extracting ROI/mask pixels from a real depth Image, looking up
the live TF and building unity_interfaces/msg/LocalizedDetection belong to
the future unity_detection_localizer node (docs/05_DS.md section 5).

Matches the documented algorithm: backproject the valid-depth median inside
a detection box or liquid mask, transform optical frame -> map, and
distinguish TF unavailability, missing depth and out-of-range depth as
separate reason codes. A location failure never deletes the detection.
"""

from dataclasses import dataclass
import math


def _number(value, *, positive=False):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or value < 0
            or (positive and value == 0)):
        raise ValueError('expected finite nonnegative number')
    return value


REASON_TF_UNAVAILABLE = 'TF_UNAVAILABLE'
REASON_DEPTH_MISSING = 'DEPTH_MISSING'
REASON_DEPTH_OUT_OF_RANGE = 'DEPTH_OUT_OF_RANGE'


@dataclass(frozen=True)
class Transform:
    """Camera optical frame -> map frame.

    translation is (x, y, z) meters; rotation is a unit quaternion
    (x, y, z, w). Building this from a live TF lookup, including
    `tf_timeout_sec` extrapolation handling, belongs to the future node.
    """
    translation: tuple
    rotation: tuple


@dataclass(frozen=True)
class LocalizationResult:
    map_position: object = None
    location_valid: bool = False
    location_quality: str = 'UNAVAILABLE'
    reason_code: str = ''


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


def localize(depth_samples, *, fx, fy, cx, cy, transform, roi_pixel_count,
             min_valid_depth_ratio, min_depth, max_depth,
             depth_statistic='median'):
    """Backproject a detection/mask ROI's valid depth into the map frame.

    depth_samples: iterable of (u, v, depth_or_none) already restricted to
      the ROI/mask pixels; `depth_or_none` is None (or non-finite) where the
      depth image had no reading at that pixel. Missing pixels this ROI
      never sampled at all still count via `roi_pixel_count`.
    roi_pixel_count: total pixel count of the ROI/mask, including any pixel
      not present in `depth_samples` at all; must be >= len(depth_samples).
    transform: Transform, or None if TF lookup failed/timed out.
    depth_statistic: only 'median' is implemented (matches 05_DS.md).
    """
    if depth_statistic != 'median':
        raise ValueError('only the median depth statistic is implemented')
    for value in (fx, fy, min_depth):
        _number(value, positive=True)
    _number(max_depth, positive=True)
    if max_depth <= min_depth:
        raise ValueError('max_depth must exceed min_depth')
    if not isinstance(min_valid_depth_ratio, (int, float)) or isinstance(
            min_valid_depth_ratio, bool) or not 0 < min_valid_depth_ratio <= 1:
        raise ValueError('min_valid_depth_ratio must be in (0, 1]')
    if not isinstance(roi_pixel_count, int) or isinstance(
            roi_pixel_count, bool) or roi_pixel_count <= 0:
        raise ValueError('roi_pixel_count must be a positive integer')
    if transform is not None and not isinstance(transform, Transform):
        raise ValueError('transform must be a Transform or None')
    if not all(math.isfinite(value) for value in (cx, cy)):
        raise ValueError('camera principal point must be finite')
    if transform is not None:
        if (len(transform.translation) != 3 or len(transform.rotation) != 4
                or not all(math.isfinite(value) for value in
                           (*transform.translation, *transform.rotation))
                or not math.isclose(sum(q * q for q in transform.rotation),
                                    1.0, abs_tol=1e-5)):
            raise ValueError('invalid rigid transform')

    samples = list(depth_samples)
    if len(samples) > roi_pixel_count:
        raise ValueError('depth_samples cannot exceed roi_pixel_count')

    if transform is None:
        return LocalizationResult(reason_code=REASON_TF_UNAVAILABLE)

    missing = roi_pixel_count - len(samples)
    valid = []
    for u, v, depth in samples:
        if not all(math.isfinite(value) for value in (u, v)):
            raise ValueError('pixel coordinates must be finite')
        if depth is None or not math.isfinite(depth):
            missing += 1
        elif min_depth <= depth <= max_depth:
            valid.append((u, v, depth))
        # else: sampled but out of [min_depth, max_depth]; counted below.
    out_of_range = roi_pixel_count - missing - len(valid)

    ratio = len(valid) / roi_pixel_count
    if ratio < min_valid_depth_ratio:
        reason = (REASON_DEPTH_MISSING if missing >= out_of_range
                  else REASON_DEPTH_OUT_OF_RANGE)
        return LocalizationResult(reason_code=reason)

    depths = sorted(depth for _, _, depth in valid)
    mid = len(depths) // 2
    median_depth = (depths[mid] if len(depths) % 2
                    else (depths[mid - 1] + depths[mid]) / 2)
    # Backproject the sampled pixel closest to the median depth rather than
    # an averaged (u, v) that no single sample actually is.
    u, v, _ = min(valid, key=lambda item: abs(item[2] - median_depth))
    camera_point = ((u - cx) * median_depth / fx,
                    (v - cy) * median_depth / fy,
                    median_depth)
    rx, ry, rz = _quaternion_rotate(transform.rotation, camera_point)
    tx, ty, tz = transform.translation
    map_position = {'x': rx + tx, 'y': ry + ty, 'z': rz + tz}
    return LocalizationResult(map_position, True, 'OK', '')
