"""The warehouse generator is deterministic and produces a world a robot can actually work in."""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'scripts'))
import generate_warehouse as gw  # noqa: E402, I100

ROBOT_RADIUS = 0.30     # Kestrel footprint circle (0.45 x 0.39 m body)


def _box(d):
    return gw.Box(**d)


@pytest.mark.parametrize('seed', [1, 7, 42, 2026])
def test_same_seed_gives_same_world(seed):
    a, b = gw.build_layout(seed=seed), gw.build_layout(seed=seed)
    assert gw.to_sdf(a, 'w') == gw.to_sdf(b, 'w')


def test_different_seeds_give_different_worlds():
    assert gw.to_sdf(gw.build_layout(seed=1), 'w') != gw.to_sdf(gw.build_layout(seed=2), 'w')


@pytest.mark.parametrize('seed', range(20))
def test_robot_fits_at_every_pick_station_spawn_and_dock(seed):
    lay = gw.build_layout(seed=seed)
    obstacles = [_box(o) for o in lay.racks + lay.pillars + lay.clutter]
    points = lay.stations + [lay.spawn, lay.dock]
    for p in points:
        robot = gw.Box('robot', p['x'], p['y'], 2 * ROBOT_RADIUS, 2 * ROBOT_RADIUS, 0)
        hits = [o.name for o in obstacles if robot.overlaps(o)]
        assert not hits, f'seed {seed}: {p} collides with {hits}'


@pytest.mark.parametrize('seed', range(20))
def test_clutter_never_overlaps_racks_or_each_other(seed):
    lay = gw.build_layout(seed=seed)
    fixed = [_box(o) for o in lay.racks + lay.pillars]
    clutter = [_box(c) for c in lay.clutter]
    for i, c in enumerate(clutter):
        assert not any(c.overlaps(f) for f in fixed), c.name
        assert not any(c.overlaps(o) for o in clutter[i + 1:]), c.name


def test_counts_and_station_ids():
    lay = gw.build_layout(seed=7, rows=4, racks_per_row=2)
    assert len(lay.racks) == 8
    assert len(lay.stations) == 16            # every rack has a north and a south face
    assert len({s['id'] for s in lay.stations}) == 16


def test_too_many_racks_is_rejected():
    with pytest.raises(ValueError):
        gw.build_layout(rows=9)


def test_sdf_is_valid_xml_with_required_systems(tmp_path):
    out = tmp_path / 'wh'
    assert gw.main(['--out', str(out), '--seed', '3']) == 0
    world = ET.parse(str(out) + '.sdf').getroot().find('world')
    plugins = {p.get('name') for p in world.findall('plugin')}
    for system in ('Physics', 'Sensors', 'Imu', 'SceneBroadcaster', 'UserCommands'):
        assert f'gz::sim::systems::{system}' in plugins
    names = {m.get('name') for m in world.findall('model')}
    assert {'floor', 'wet_floor', 'dock'} <= names
    layout = json.load(open(str(out) + '.layout.json'))
    assert layout['seed'] == 3 and layout['stations']


sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'tools'))
from map_tour import tour_waypoints  # noqa: E402, I100


@pytest.mark.parametrize('seed', range(20))
def test_mapping_tour_route_is_clear(seed):
    # Day 6 regression: clutter in a driving lane was pushed by the robot and wrecked the map.
    lay = gw.build_layout(seed=seed)
    obstacles = [_box(o) for o in lay.racks + lay.pillars + lay.clutter]
    route = [(lay.spawn['x'], lay.spawn['y'])] + tour_waypoints(lay.__dict__)
    for (x0, y0), (x1, y1) in zip(route, route[1:]):
        steps = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.1))
        for i in range(steps + 1):
            x, y = x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps
            robot = gw.Box('robot', x, y, 2 * ROBOT_RADIUS, 2 * ROBOT_RADIUS, 0)
            hits = [o.name for o in obstacles if robot.overlaps(o)]
            assert not hits, f'seed {seed}: route blocked at ({x:.2f}, {y:.2f}) by {hits}'


@pytest.mark.parametrize('seed', range(20))
def test_clutter_stays_in_the_staging_area(seed):
    # Racks, aisles, cross aisles and lanes are all kept clear: clutter lives west of the racks.
    lay = gw.build_layout(seed=seed)
    west_of_racks = min(r['x'] - r['sx'] / 2 for r in lay.racks) - 3.2
    for c in lay.clutter:
        assert c['x'] < west_of_racks, f"seed {seed}: {c['name']} at x={c['x']}"
