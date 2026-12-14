"""Scoring helpers of tag_check.py (no ROS needed)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import tag_check as tc  # noqa: E402


def test_score_median_and_rate():
    truth = (1.0, 2.0, 0.0)
    samples = [(0.1 * i, 1.0 + d, 2.0, 0.01) for i, d in enumerate([0.01, 0.02, 0.5, 0.03])]
    rate, pos, yaw = tc.score(samples, lambda t: truth, 10)
    assert math.isclose(rate, 0.4)
    assert math.isclose(pos, 0.025)          # median ignores the 0.5 m outlier
    assert math.isclose(yaw, 0.01)


def test_score_empty_fails():
    rate, pos, yaw = tc.score([], lambda t: (0, 0, 0), 10)
    assert rate == 0.0 and math.isinf(pos) and math.isinf(yaw)


def test_tolerance_by_distance_and_viewpoints_face_their_tags():
    assert tc.max_pos_err(1.5) == 0.05 and tc.max_pos_err(2.5) == 0.08
    assert len({v[0] for v in tc.VIEWPOINTS}) == len(tc.VIEWPOINTS)
    for _, tag, _, _, yaw, _ in tc.VIEWPOINTS:
        assert (abs(yaw) > 3.0) == (tag == 0)      # only the dock tag is looked at facing west


def test_one_viewpoint_is_out_of_range():
    assert [v[0] for v in tc.VIEWPOINTS if not v[5]] == ['B1 2.7m far']
