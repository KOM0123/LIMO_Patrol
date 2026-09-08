"""Meaningful decoding tests for the rev02 liquid model contract."""

import numpy as np

import pytest

from unity_vision.liquid_detector_core import decode_grid, pixel_box


def output_with_box(row=3, column=2, score_logit=5.0):
    """Build one valid synthetic prediction in the training layout."""
    output = np.full((7, 7, 5), -20, dtype=np.float32)
    output[row, column] = (score_logit, 0.5, 0.5,
                           np.sqrt(0.2), np.sqrt(0.4))
    return output


def test_decodes_training_layout_and_pixel_coordinates():
    """The grid layout must map back to the source pixel coordinates."""
    boxes = decode_grid(output_with_box(), score_threshold=0.5, nms_iou=0.4)
    assert len(boxes) == 1
    box = boxes[0]
    assert box.score == pytest.approx(0.993307, rel=1e-5)
    assert pixel_box(box, width=640, height=480) == pytest.approx(
        (320 * 5 / 7, 240, 128, 192), rel=1e-5)


def test_nms_keeps_higher_score_for_overlapping_predictions():
    """The NMS step retains the more confident overlapping prediction."""
    output = output_with_box(column=2, score_logit=3)
    output[3, 3] = (6, -0.5, 0.5, np.sqrt(0.2), np.sqrt(0.4))
    boxes = decode_grid(output, score_threshold=0.5, nms_iou=0.4)
    assert len(boxes) == 1
    assert boxes[0].score == pytest.approx(0.997527, rel=1e-5)


@pytest.mark.parametrize('bad', [np.nan, np.inf])
def test_rejects_nonfinite_model_output(bad):
    """Nonfinite values must never become ROS detection coordinates."""
    output = output_with_box()
    output[0, 0, 0] = bad
    with pytest.raises(ValueError, match='nonfinite'):
        decode_grid(output, score_threshold=0.5, nms_iou=0.4)


def test_rejects_wrong_model_shape_and_thresholds():
    """Reject incompatible models and invalid runtime thresholds."""
    with pytest.raises(ValueError, match='shape'):
        decode_grid(np.zeros((1, 7, 5)), score_threshold=0.5, nms_iou=0.4)
    with pytest.raises(ValueError, match='score_threshold'):
        decode_grid(output_with_box(), score_threshold=2, nms_iou=0.4)
