import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))
from run_recorder import scan_points, summarize, thin_path, yaw_of  # noqa: E402, I100


class Q:
    def __init__(self, yaw):
        self.x = self.y = 0.0
        self.z, self.w = math.sin(yaw / 2), math.cos(yaw / 2)


def test_yaw_of_round_trips():
    for yaw in (-3.0, -1.2, 0.0, 0.7, 3.0):
        assert abs(yaw_of(Q(yaw)) - yaw) < 1e-9


def test_scan_points_skips_invalid_and_rotates():
    ranges = [1.0, float('inf'), 2.0, 0.01]
    pts = scan_points(ranges, 0.0, math.pi / 2, (1.0, 1.0, math.pi / 2), step=1)
    assert pts == [[1.0, 2.0], [1.0, -1.0]]


def test_thin_path_keeps_ends_and_limit():
    path = [(i * 0.1, 0.0) for i in range(500)]
    out = thin_path(path, max_points=80)
    assert len(out) <= 80
    assert out[0] == [0.0, 0.0] and out[-1] == [49.9, 0.0]
    assert thin_path([(0.123, 0.456)]) == [[0.12, 0.46]]


def test_summarize_distance_and_rtf():
    frames = [{'t': 0.0, 'gt': [0, 0, 0]}, {'t': 1.0, 'gt': [3, 4, 0], 'rtf': 0.5},
              {'t': 2.0, 'gt': [3, 4, 0], 'rtf': 0.0}]
    s = summarize(frames)
    assert s == {'distance_m': 5.0, 'sim_s': 2.0, 'min_rtf': 0.0, 'mean_rtf': 0.25}
