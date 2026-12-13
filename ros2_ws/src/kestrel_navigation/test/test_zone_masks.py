"""Tests for tools/make_zone_masks.py, including that the committed masks are up to date."""
import importlib.util
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    'make_zone_masks', os.path.join(HERE, '..', 'tools', 'make_zone_masks.py'))
zm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(zm)

LAYOUT = {'wet_patch': {'x': 1.0, 'y': 1.0, 'sx': 1.0, 'sy': 1.0}}


def small_grid():
    return zm.Grid(60, 40, 0.1, -1.0, -1.0)   # x -1..5, y -1..3


def test_rect_distance():
    assert zm.rect_distance(0.5, 0.5, 0, 0, 1, 1) == 0.0
    assert zm.rect_distance(2.0, 0.5, 0, 0, 1, 1) == pytest.approx(1.0)
    assert zm.rect_distance(4.0, 5.0, 0, 0, 1, 1) == pytest.approx(5.0)   # 3-4-5 from the corner


def test_keepout_profile():
    assert zm.keepout_value(0.0, 0.15, 0.6, 70, 10) == 100
    assert zm.keepout_value(0.15, 0.15, 0.6, 70, 10) == 100
    assert zm.keepout_value(0.16, 0.15, 0.6, 70, 10) == 69
    assert zm.keepout_value(0.75, 0.15, 0.6, 70, 10) == 10
    assert zm.keepout_value(0.8, 0.15, 0.6, 70, 10) == 0
    vals = [zm.keepout_value(0.15 + d / 100, 0.15, 0.6, 70, 10) for d in range(1, 60)]
    assert vals == sorted(vals, reverse=True)       # falls off monotonically


def test_masks_place_zones_in_the_right_cells():
    zones = {'keepout': [{'name': 'k', 'from_layout': 'wet_patch', 'core_margin': 0.1,
                          'band': 0.5}],
             'speed': [{'name': 's', 'rect': [3.0, 0.0, 4.0, 2.0], 'percent': 60}]}
    g = small_grid()
    keepout, speed = zm.build_masks(g, zones, LAYOUT)

    def cell(x, y):
        return int((x - g.origin_x) / g.resolution), int((y - g.origin_y) / g.resolution)

    i, j = cell(1.0, 1.0)
    assert keepout[j][i] == 100                     # patch centre: lethal
    i, j = cell(1.85, 1.0)                          # 0.35 m outside the patch: in the band
    assert 0 < keepout[j][i] < 100
    i, j = cell(-0.8, -0.8)
    assert keepout[j][i] == 0
    i, j = cell(3.5, 1.0)
    assert speed[j][i] == 40                        # 60 % -> mask 40
    i, j = cell(2.5, 1.0)
    assert speed[j][i] == 0


def test_overlapping_speed_zones_slowest_wins():
    zones = {'speed': [{'name': 'a', 'rect': [0, 0, 2, 2], 'percent': 60},
                       {'name': 'b', 'rect': [1, 1, 3, 2], 'percent': 30}]}
    _, speed = zm.build_masks(small_grid(), zones, {})
    assert max(v for row in speed for v in row) == 70


def test_bad_percent_rejected():
    with pytest.raises(ValueError):
        zm.build_masks(small_grid(), {'speed': [{'name': 'x', 'rect': [0, 0, 1, 1],
                                                 'percent': 100}]}, {})


def test_pgm_round_trip_and_orientation(tmp_path):
    rows = [[7, 0, 0], [0, 0, 0]]                   # 7 in the bottom-left cell
    p = tmp_path / 'm.pgm'
    zm.write_pgm(str(p), rows)
    assert zm.read_pgm_size(str(p)) == (3, 2)
    data = p.read_bytes()
    pixels = data[data.index(b'255\n') + 4:]
    assert list(pixels) == [0, 0, 0, 7, 0, 0]       # image top row first, so bottom-left is 4th


def test_committed_masks_are_up_to_date(tmp_path):
    """Regenerate from the source tree and compare with the masks in the repository."""
    zm.generate(zm.DEFAULTS['zones'], zm.DEFAULTS['layout'], zm.DEFAULTS['map'], str(tmp_path))
    for name in ('keepout_mask.pgm', 'keepout_mask.yaml', 'speed_mask.pgm', 'speed_mask.yaml'):
        committed = os.path.join(zm.DEFAULTS['out'], name)
        with open(committed, 'rb') as a, open(tmp_path / name, 'rb') as b:
            assert a.read() == b.read(), f'{name} is stale: rerun tools/make_zone_masks.py'
