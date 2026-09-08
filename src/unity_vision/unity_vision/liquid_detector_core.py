"""ROS-free decoding and validation for the 2026-09-07 liquid model."""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class LiquidBox:
    """One clipped, normalized liquid detection."""

    xmin: float
    ymin: float
    xmax: float
    ymax: float
    score: float


def _unit_interval(value, name):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not 0 <= value <= 1):
        raise ValueError(f'{name} must be a finite number from 0 to 1')
    return float(value)


def _iou(box, boxes):
    x1 = np.maximum(box[0], boxes[:, 0])
    y1 = np.maximum(box[1], boxes[:, 1])
    x2 = np.minimum(box[2], boxes[:, 2])
    y2 = np.minimum(box[3], boxes[:, 3])
    intersection = np.maximum(0, x2 - x1) * np.maximum(0, y2 - y1)
    area = max(0, box[2] - box[0]) * max(0, box[3] - box[1])
    other = (np.maximum(0, boxes[:, 2] - boxes[:, 0])
             * np.maximum(0, boxes[:, 3] - boxes[:, 1]))
    union = area + other - intersection
    return np.divide(intersection, union, out=np.zeros_like(intersection),
                     where=union > 0)


def decode_grid(output, *, score_threshold, nms_iou):
    """Decode one 7x7x5 model output into clipped normalized boxes.

    Channel 0 is an objectness logit. Remaining channels are tx, ty,
    sqrt(width), sqrt(height), as used during rev02 training.
    """
    threshold = _unit_interval(score_threshold, 'score_threshold')
    overlap = _unit_interval(nms_iou, 'nms_iou')
    output = np.asarray(output, dtype=np.float32)
    if output.shape != (7, 7, 5):
        raise ValueError('model output must have shape (7, 7, 5)')
    if not np.isfinite(output).all():
        raise ValueError('model output contains a nonfinite value')
    probability = 1 / (1 + np.exp(-output[..., 0]))
    rows, columns = np.where(probability >= threshold)
    candidates = []
    scores = []
    for row, column in zip(rows, columns):
        tx, ty, sqrt_width, sqrt_height = output[row, column, 1:]
        center_x = (column + tx) / 7
        center_y = (row + ty) / 7
        width, height = sqrt_width ** 2, sqrt_height ** 2
        candidates.append((center_x - width / 2, center_y - height / 2,
                           center_x + width / 2, center_y + height / 2))
        scores.append(float(probability[row, column]))
    if not candidates:
        return ()
    candidates = np.asarray(candidates, dtype=np.float32)
    scores = np.asarray(scores, dtype=np.float32)
    order = np.argsort(-scores)
    keep = []
    while order.size:
        current = int(order[0])
        keep.append(current)
        if order.size == 1:
            break
        rest = order[1:]
        order = rest[_iou(candidates[current], candidates[rest]) <= overlap]
    result = []
    for index in keep:
        box = np.clip(candidates[index], 0, 1)
        if box[2] > box[0] and box[3] > box[1]:
            result.append(LiquidBox(*map(float, box), float(scores[index])))
    return tuple(result)


def pixel_box(box, *, width, height):
    """Convert a normalized LiquidBox to center and size in pixels."""
    if (not isinstance(box, LiquidBox) or isinstance(width, bool)
            or isinstance(height, bool) or not isinstance(width, int)
            or not isinstance(height, int) or width <= 0 or height <= 0):
        raise ValueError('valid LiquidBox and positive image size required')
    xmin, xmax = box.xmin * width, box.xmax * width
    ymin, ymax = box.ymin * height, box.ymax * height
    return ((xmin + xmax) / 2, (ymin + ymax) / 2,
            xmax - xmin, ymax - ymin)
