import numpy as np


def encode_targets(boxes_xyxy, grid_size):
    if not isinstance(grid_size, int) or grid_size <= 0:
        raise ValueError("grid_size must be a positive integer")
    objectness = np.zeros((grid_size, grid_size), dtype=np.float32)
    box_targets = np.zeros((grid_size, grid_size, 4), dtype=np.float32)
    for xmin, ymin, xmax, ymax in boxes_xyxy:
        for value in (xmin, ymin, xmax, ymax):
            if not np.isfinite(value):
                raise ValueError("box coordinates must be finite")
        if xmax <= xmin or ymax <= ymin:
            raise ValueError("box must have positive width and height")
        cx, cy = (xmin + xmax) / 2.0, (ymin + ymax) / 2.0
        width, height = xmax - xmin, ymax - ymin
        col = min(int(cx * grid_size), grid_size - 1)
        row = min(int(cy * grid_size), grid_size - 1)
        tx = cx * grid_size - col
        ty = cy * grid_size - row
        objectness[row, col] = 1.0
        box_targets[row, col] = (tx, ty, np.sqrt(width), np.sqrt(height))
    return objectness, box_targets


def _iou_xyxy(box, boxes):
    x1 = np.maximum(box[0], boxes[:, 0])
    y1 = np.maximum(box[1], boxes[:, 1])
    x2 = np.minimum(box[2], boxes[:, 2])
    y2 = np.minimum(box[3], boxes[:, 3])
    inter = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    area_box = max(0.0, box[2] - box[0]) * max(0.0, box[3] - box[1])
    area_boxes = np.maximum(0.0, boxes[:, 2] - boxes[:, 0]) * np.maximum(
        0.0, boxes[:, 3] - boxes[:, 1]
    )
    union = area_box + area_boxes - inter
    return np.where(union > 0, inter / union, 0.0)


def greedy_nms(boxes_xyxy, scores, iou_threshold):
    boxes_xyxy = np.asarray(boxes_xyxy, dtype=np.float32).reshape(-1, 4)
    scores = np.asarray(scores, dtype=np.float32).reshape(-1)
    if len(boxes_xyxy) != len(scores):
        raise ValueError("boxes and scores must have the same length")
    order = np.argsort(-scores)
    keep = []
    while order.size > 0:
        current = order[0]
        keep.append(int(current))
        if order.size == 1:
            break
        rest = order[1:]
        ious = _iou_xyxy(boxes_xyxy[current], boxes_xyxy[rest])
        order = rest[ious <= iou_threshold]
    return keep


def decode_predictions(objectness, box_preds, *, grid_size, score_threshold, iou_threshold):
    if objectness.shape != (grid_size, grid_size):
        raise ValueError("objectness shape must be (grid_size, grid_size)")
    if box_preds.shape != (grid_size, grid_size, 4):
        raise ValueError("box_preds shape must be (grid_size, grid_size, 4)")
    rows, cols = np.where(objectness >= score_threshold)
    boxes, scores = [], []
    for row, col in zip(rows, cols):
        score = float(objectness[row, col])
        tx, ty, sqrt_w, sqrt_h = box_preds[row, col]
        cx = (col + tx) / grid_size
        cy = (row + ty) / grid_size
        width, height = sqrt_w**2, sqrt_h**2
        boxes.append((cx - width / 2, cy - height / 2, cx + width / 2, cy + height / 2))
        scores.append(score)
    if not boxes:
        return (np.zeros((0, 4), dtype=np.float32), np.zeros((0,), dtype=np.float32))
    boxes = np.array(boxes, dtype=np.float32)
    scores = np.array(scores, dtype=np.float32)
    keep = greedy_nms(boxes, scores, iou_threshold)
    return boxes[keep], scores[keep]
