"""Pre- and post-processing of object_detector.py (no ONNX Runtime, no ROS)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import object_detector as od  # noqa: E402, I100


def test_letterbox_pads_without_stretching():
    img = np.zeros((240, 320, 3), np.uint8)
    out, scale, px, py = od.letterbox(img, 320)
    assert out.shape == (320, 320, 3) and scale == 1.0 and (px, py) == (0, 40)
    assert out[0, 0, 0] == 114 and out[100, 100, 0] == 0      # padding grey, image black


def test_nms_keeps_the_best_of_overlapping_boxes():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [50, 50, 60, 60]], float)
    scores = np.array([0.6, 0.9, 0.8])
    assert od.nms(boxes, scores, 0.5) == [1, 2]


def raw_output(rows, classes=2, anchors=50):
    """Build a (1, 4+C, N) YOLO output with the given (cx, cy, w, h, scores...) rows."""
    out = np.zeros((1, 4 + classes, anchors), np.float32)
    for i, r in enumerate(rows):
        out[0, :, i] = r
    return out


def test_decode_undoes_letterbox_and_filters():
    # A pallet (class 1) at the centre of the padded 320x320 input; one low-score anchor.
    out = raw_output([(160, 160, 40, 20, 0.1, 0.9), (50, 50, 10, 10, 0.2, 0.1)])
    dets = od.decode(out, conf=0.4, iou_thresh=0.5, scale=1.0, pad_x=0, pad_y=40,
                     width=320, height=240)
    assert len(dets) == 1
    c, s, x0, y0, x1, y1 = dets[0]
    assert c == 1 and s == pytest.approx(0.9)
    assert (x0, y0, x1, y1) == pytest.approx((140, 110, 180, 130))   # 40 px pad removed


def test_box_to_3d_back_projects_through_the_intrinsics():
    f = 160 / math.tan(0.6)
    k = np.array([[f, 0, 160.0], [0, f, 120.0], [0, 0, 1]])
    depth = np.full((240, 320), 2.0, np.float32)
    x, y, z = od.box_to_3d((150, 110, 170, 130), depth, k)    # centred box, 2 m away
    assert (x, y, z) == pytest.approx((0.0, 0.0, 2.0))
    x, _, _ = od.box_to_3d((240, 110, 260, 130), depth, k)    # 90 px right of centre
    assert x == pytest.approx(90 * 2.0 / f)
    assert od.box_to_3d((150, 110, 170, 130), np.full((240, 320), np.nan, np.float32), k) is None
