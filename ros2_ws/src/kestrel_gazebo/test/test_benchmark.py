import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))
from benchmark import in_rect, is_free, percentile, sample_goals, summarize  # noqa: E402, I100

LAYOUT = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'kestrel_warehouse.layout.json')


def layout():
    with open(LAYOUT) as f:
        return json.load(f)


def test_in_rect_rotated():
    assert in_rect(0.0, 0.9, 0, 0, 2.0, 0.4, yaw=math.pi / 2)
    assert not in_rect(0.9, 0.0, 0, 0, 2.0, 0.4, yaw=math.pi / 2)
    assert in_rect(1.1, 0.0, 0, 0, 2.0, 0.4, grow=0.2)


def test_is_free_rejects_obstacles_and_keepout():
    lay = layout()
    r = lay['racks'][0]
    assert not is_free(r['x'], r['y'], lay)
    w = lay['wet_patch']
    assert not is_free(w['x'] + w['sx'] / 2 + 0.5, w['y'], lay)   # inside the keepout band
    assert not is_free(10.8, 0.0, lay)                             # against the wall
    s = next(st for st in lay['stations'] if st['id'] == 'A1-N')
    assert is_free(s['x'], s['y'], lay, clearance=0.5)             # stations: 0.55 m off the rack


def test_sample_goals_repeatable_free_and_spread():
    lay = layout()
    g1 = sample_goals(lay, 30, seed=14, start=(-8.0, 0.0))
    g2 = sample_goals(lay, 30, seed=14, start=(-8.0, 0.0))
    assert g1 == g2 and len(g1) == 30
    assert g1 != sample_goals(lay, 30, seed=15, start=(-8.0, 0.0))
    prev = (-8.0, 0.0)
    for x, y, yaw in g1:
        assert is_free(x, y, lay)
        assert math.hypot(x - prev[0], y - prev[1]) >= 3.0 - 0.02
        assert -math.pi <= yaw <= math.pi
        prev = (x, y)


def test_percentile_and_summary():
    assert percentile([1, 2, 3, 4], 50) == 2.5
    assert math.isnan(percentile([], 50))
    rows = [{'leg': i, 'goal': [0, 0, 0], 'result': 'SUCCEEDED', 'sim_s': 10.0, 'dist_m': 2.0,
             'pos_m': 0.01 * i, 'yaw_deg': 1.0, 'loc_m': 0.02, 'closest_m': 0.4,
             'contact': False, 'pass': True} for i in range(1, 5)]
    rows[3].update(result='FAILED', **{'pass': False})
    s = summarize(rows)
    assert s['legs'] == 4 and s['passed'] == 3 and s['success_rate'] == 0.75
    assert s['pos_m']['max'] == 0.03 and s['mean_speed_mps'] == 0.2
    assert s['failures'][0]['leg'] == 4 and s['collisions'] == 0
