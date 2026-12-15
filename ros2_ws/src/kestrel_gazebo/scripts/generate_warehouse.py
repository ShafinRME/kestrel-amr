#!/usr/bin/env python3
"""
Generate a Gazebo Harmonic warehouse world from a seed.

Writes two files:
  <name>.sdf          the world: walls, rack rows, pillars, clutter, wet floor, dock, markings
  <name>.layout.json  machine-readable layout (pick stations on rack faces, dock, spawn,
                      wet patch) used later by the mission planner and the benchmarks.

The same seed always gives the same world, so every benchmark run is reproducible.

Usage:
  generate_warehouse.py --out worlds/warehouse --seed 7
  generate_warehouse.py --out /tmp/w --seed 3 --rows 3 --racks-per-row 3 --clutter 12
"""
import argparse
from dataclasses import asdict, dataclass, field
import json
import math
import random
import sys

ROBOT_CLEARANCE = 0.9      # free space kept around racks, dock and spawn for clutter placement (m)


@dataclass
class Box:
    name: str
    x: float
    y: float
    sx: float
    sy: float
    sz: float
    yaw: float = 0.0

    def overlaps(self, other, margin=0.0):
        # Conservative check using each box's bounding circle radius projected on the axes.
        ra = 0.5 * math.hypot(self.sx, self.sy) if self.yaw else 0.0
        rb = 0.5 * math.hypot(other.sx, other.sy) if other.yaw else 0.0
        ax, ay = (ra, ra) if ra else (self.sx / 2, self.sy / 2)
        bx, by = (rb, rb) if rb else (other.sx / 2, other.sy / 2)
        return (abs(self.x - other.x) < ax + bx + margin and
                abs(self.y - other.y) < ay + by + margin)


@dataclass
class Layout:
    seed: int
    size: tuple
    spawn: dict
    dock: dict
    wet_patch: dict
    racks: list = field(default_factory=list)
    stations: list = field(default_factory=list)
    pillars: list = field(default_factory=list)
    clutter: list = field(default_factory=list)
    tags: list = field(default_factory=list)


def build_layout(seed=7, length=22.0, width=16.0, rows=4, racks_per_row=2, rack_length=4.5,
                 rack_depth=1.0, aisle=2.2, cross_aisle=2.4, clutter=8):
    """Place everything in 2D. Pure function of its arguments (and the seed)."""
    rng = random.Random(seed)
    half_l, half_w = length / 2, width / 2

    # Rack block: rows stacked in y, centred; columns in x, pushed towards the east wall.
    block_w = rows * rack_depth + (rows - 1) * aisle
    block_l = racks_per_row * rack_length + (racks_per_row - 1) * cross_aisle
    if block_w > width - 3.0 or block_l > length - 8.0:
        raise ValueError('racks do not fit: enlarge the building or reduce rows / racks per row')
    x0 = half_l - 2.0 - block_l
    y0 = -block_w / 2

    layout = Layout(seed=seed, size=(length, width),
                    spawn={'x': -half_l + 3.0, 'y': 0.0, 'yaw': 0.0},
                    dock={'x': -half_l + 1.0, 'y': 0.0, 'yaw': math.pi},
                    wet_patch={})
    occupied = []
    for r in range(rows):
        cy = y0 + rack_depth / 2 + r * (rack_depth + aisle)
        for c in range(racks_per_row):
            cx = x0 + rack_length / 2 + c * (rack_length + cross_aisle)
            name = f'{chr(ord("A") + r)}{c + 1}'
            rack = Box(f'rack_{name}', round(cx, 3), round(cy, 3), rack_length, rack_depth, 2.0)
            layout.racks.append(asdict(rack))
            occupied.append(rack)
            # Pick stations: stand in the aisle, facing the rack (north and south faces).
            for side, sign in (('S', -1), ('N', 1)):
                sy = cy + sign * (rack_depth / 2 + 0.55)
                if abs(sy) < half_w - 0.6:
                    layout.stations.append({'id': f'{name}-{side}', 'x': round(cx, 3),
                                            'y': round(sy, 3),
                                            'yaw': round(-sign * math.pi / 2, 4)})

    # Structural pillars in the cross aisles' line, between rack rows only where there is room.
    for c in range(racks_per_row - 1):
        px = x0 + (c + 1) * rack_length + c * cross_aisle + cross_aisle / 2
        for py in (y0 - 1.0, y0 + block_w + 1.0):
            if abs(py) < half_w - 0.5:
                pillar = Box(f'pillar_{len(layout.pillars)}', round(px, 3), round(py, 3),
                             0.4, 0.4, 3.0)
                layout.pillars.append(asdict(pillar))
                occupied.append(pillar)

    # Keep-out zones for clutter: spawn, dock and the approach path between them.
    keep_out = [Box('spawn', layout.spawn['x'], 0.0, 1.6, 1.6, 0),
                Box('dock', layout.dock['x'], 0.0, 1.6, 1.6, 0),
                Box('approach', (layout.spawn['x'] + x0) / 2, 0.0, x0 - layout.spawn['x'], 2.0, 0)]

    # Wet-floor patch in the open staging area (low friction: wheels slip here).
    wx = round(rng.uniform(-half_l + 4.5, x0 - 1.8), 2)
    wy = round(rng.choice([-1, 1]) * rng.uniform(2.5, half_w - 2.5), 2)
    layout.wet_patch = {'x': wx, 'y': wy, 'sx': 2.0, 'sy': 2.0, 'mu': 0.02}

    # Clutter: loose boxes and pallets, never blocking aisles, driving lanes, racks or the dock.
    aisle_boxes = []
    for r in range(rows - 1):
        ay = y0 + (r + 1) * rack_depth + r * aisle + aisle / 2
        aisle_boxes.append(Box('aisle', x0 + block_l / 2, ay, block_l + 2.0, aisle, 0))
    # Driving lanes around the rack block (north, south, east, and a west lane 1.6 m in front of
    # it). Day 6 lesson: a pallet left in the south lane got pushed 3 m by the mapping tour.
    lane_w = 2 * 1.6
    west_edge = x0 - 1.6 - lane_w / 2
    lane_l = half_l - west_edge
    aisle_boxes += [
        Box('lane_s', west_edge + lane_l / 2, (-half_w + y0) / 2, lane_l, y0 + half_w, 0),
        Box('lane_n', west_edge + lane_l / 2, (half_w + y0 + block_w) / 2, lane_l,
            half_w - y0 - block_w, 0),
        Box('lane_e', (x0 + block_l + half_l) / 2, 0.0, half_l - x0 - block_l, width, 0),
        Box('lane_w', x0 - 1.6, 0.0, lane_w, width, 0),
    ]
    for c in range(racks_per_row - 1):   # cross aisles between rack columns
        cx = x0 + (c + 1) * rack_length + c * cross_aisle + cross_aisle / 2
        aisle_boxes.append(Box('cross', cx, 0.0, cross_aisle, width, 0))
    wet = Box('wet', wx, wy, 2.0, 2.0, 0)
    tries = 0
    while len(layout.clutter) < clutter and tries < 2000:
        tries += 1
        kind = rng.choice(['box', 'box', 'pallet'])
        sx, sy, sz = ((0.4, 0.4, 0.4) if kind == 'box' else (1.2, 0.8, 0.15))
        cand = Box(f'{kind}_{len(layout.clutter)}', round(rng.uniform(-half_l + 1, half_l - 1), 2),
                   round(rng.uniform(-half_w + 1, half_w - 1), 2), sx, sy, sz,
                   round(rng.uniform(-math.pi, math.pi), 3))
        if any(cand.overlaps(o, ROBOT_CLEARANCE) for o in occupied + keep_out):
            continue
        if any(cand.overlaps(a) for a in aisle_boxes) or cand.overlaps(wet, 0.3):
            continue
        if any(cand.overlaps(Box(**c), 0.6) for c in layout.clutter):
            continue
        layout.clutter.append(asdict(cand))
    # AprilTags (36h11), placed last so they never change the random clutter. 'yaw' is the tag's
    # outward normal; z is the tag centre. Tag 0 on the wall above the dock, for docking; tags
    # 1..rows on the west ends of the first rack column, facing the staging area.
    tag_z = 0.3          # the camera is ~0.11 m above the floor: keep tags low
    layout.tags.append({'id': 0, 'size': 0.3, 'x': round(-half_l + 0.003, 3), 'y': 0.0,
                        'z': 0.6, 'yaw': 0.0, 'mount': 'dock wall'})
    # Tag 5 on the dock's front face, level with the camera, for the final docking approach.
    layout.tags.append({'id': 5, 'size': 0.16, 'x': round(layout.dock['x'] - 0.6 + 0.003, 3),
                        'y': 0.0, 'z': 0.15, 'yaw': 0.0, 'mount': 'dock face'})
    for r in range(rows):
        rack = layout.racks[r * racks_per_row]
        layout.tags.append({'id': r + 1, 'size': 0.2,
                            'x': round(rack['x'] - rack['sx'] / 2 - 0.003, 3), 'y': rack['y'],
                            'z': tag_z, 'yaw': round(math.pi, 4), 'mount': rack['name']})
    return layout


# ----------------------------------------------------------------------------- SDF output
def _box_geom(sx, sy, sz):
    return f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'


def _mat(rgb):
    return f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>'


def _static_box(name, x, y, z, sx, sy, sz, rgb, yaw=0.0):
    g = _box_geom(sx, sy, sz)
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose>'
            f'<link name="link"><collision name="c">{g}</collision>'
            f'<visual name="v">{g}{_mat(rgb)}</visual></link></model>')


def _rack(r):
    """Return a pallet rack: solid lower level (LiDAR sees it), uprights and two shelves."""
    x, y, ln, d, h = r['x'], r['y'], r['sx'], r['sy'], r['sz']
    parts = [f'<collision name="c"><pose>0 0 {h / 2} 0 0 0</pose>{_box_geom(ln, d, h)}'
             '</collision>',
             f'<visual name="base"><pose>0 0 0.25 0 0 0</pose>{_box_geom(ln, d, 0.5)}'
             f'{_mat("0.78 0.55 0.30")}</visual>']
    for i, z in enumerate((1.0, 1.6)):
        parts.append(f'<visual name="shelf{i}"><pose>0 0 {z} 0 0 0</pose>'
                     f'{_box_geom(ln, d, 0.05)}{_mat("0.95 0.45 0.10")}</visual>')
    for i, (ux, uy) in enumerate([(sx * (ln / 2 - 0.05), sy * (d / 2 - 0.05))
                                  for sx in (-1, 1) for sy in (-1, 1)]):
        parts.append(f'<visual name="upright{i}"><pose>{ux} {uy} {h / 2} 0 0 0</pose>'
                     f'{_box_geom(0.08, 0.08, h)}{_mat("0.10 0.25 0.55")}</visual>')
    return (f'<model name="{r["name"]}"><static>true</static><pose>{x} {y} 0 0 0 0</pose>'
            f'<link name="link">{"".join(parts)}</link></model>')


def _loose(c):
    rgb = '0.78 0.55 0.30' if c['name'].startswith('box') else '0.55 0.40 0.22'
    mass = 4.0 if c['name'].startswith('box') else 15.0
    sx, sy, sz = c['sx'], c['sy'], c['sz']
    ixx, iyy = mass * (sy * sy + sz * sz) / 12, mass * (sx * sx + sz * sz) / 12
    izz = mass * (sx * sx + sy * sy) / 12
    g = _box_geom(sx, sy, sz)
    return (f'<model name="{c["name"]}"><pose>{c["x"]} {c["y"]} {sz / 2} 0 0 {c["yaw"]}</pose>'
            f'<link name="link"><inertial><mass>{mass}</mass><inertia><ixx>{ixx:.4f}</ixx>'
            f'<iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz></inertia></inertial>'
            f'<collision name="c">{g}</collision><visual name="v">{g}{_mat(rgb)}</visual>'
            f'</link></model>')


def _tag(t):
    """Return an AprilTag model: a textured unit quad facing +x, black square = size."""
    edge = round(t['size'] * 10 / 8, 4)       # texture = 8 tag cells + 1 white cell each side
    tex = f'model://kestrel_gazebo/models/apriltags/tag36_11_{t["id"]:05d}.png'
    return (f'<model name="apriltag_{t["id"]}"><static>true</static>'
            f'<pose>{t["x"]} {t["y"]} {t["z"]} 0 0 {t["yaw"]}</pose><link name="link">'
            f'<visual name="v"><geometry><mesh>'
            f'<uri>model://kestrel_gazebo/models/apriltags/unit_quad.obj</uri>'
            f'<scale>1 {edge} {edge}</scale></mesh></geometry>'
            f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
            f'<pbr><metal><albedo_map>{tex}</albedo_map><roughness>1.0</roughness>'
            f'<metalness>0.0</metalness></metal></pbr></material></visual></link></model>')


def _marking(name, x, y, sx, sy, rgb):
    # Visual only: painted floor lines do not affect physics.
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} 0.001 0 0 0</pose>'
            f'<link name="link"><visual name="v">{_box_geom(sx, sy, 0.001)}{_mat(rgb)}</visual>'
            f'</link></model>')


def to_sdf(layout, name):
    length, width = layout.size
    hl, hw, t, wh = length / 2, width / 2, 0.2, 2.5
    floor = (f'<geometry><plane><normal>0 0 1</normal><size>{length + 4} {width + 4}</size>'
             '</plane></geometry>')
    out = [
        '<?xml version="1.0"?>',
        f'<!-- Generated by generate_warehouse.py (seed {layout.seed}). Do not edit by hand. -->',
        '<sdf version="1.9">',
        f'<world name="{name}">',
        '<physics name="2ms" type="ignored"><max_step_size>0.002</max_step_size>'
        '<real_time_factor>1.0</real_time_factor></physics>',
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '<plugin filename="gz-sim-scene-broadcaster-system"'
        ' name="gz::sim::systems::SceneBroadcaster"/>',
        '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
        '<render_engine>ogre2</render_engine></plugin>',
        '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '<gravity>0 0 -9.81</gravity>',
        '<scene><ambient>0.6 0.6 0.6 1</ambient><background>0.07 0.09 0.15 1</background>'
        '<shadows>false</shadows></scene>',
        '<light type="directional" name="sun"><cast_shadows>false</cast_shadows>'
        '<pose>0 0 10 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse>'
        '<specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.2 -0.9</direction></light>',
        f'<model name="floor"><static>true</static><link name="link"><collision name="c">{floor}'
        '<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>'
        f'</collision><visual name="v">{floor}{_mat("0.55 0.57 0.60")}</visual></link></model>',
    ]
    wall = '0.82 0.82 0.80'
    out.append(_static_box('wall_n', 0, hw + t / 2, wh / 2, length + 2 * t, t, wh, wall))
    out.append(_static_box('wall_s', 0, -hw - t / 2, wh / 2, length + 2 * t, t, wh, wall))
    out.append(_static_box('wall_e', hl + t / 2, 0, wh / 2, t, width, wh, wall))
    out.append(_static_box('wall_w', -hl - t / 2, 0, wh / 2, t, width, wh, wall))
    out += [_rack(r) for r in layout.racks]
    out += [_static_box(p['name'], p['x'], p['y'], p['sz'] / 2, p['sx'], p['sy'], p['sz'],
                        '0.70 0.70 0.70') for p in layout.pillars]
    out += [_loose(c) for c in layout.clutter]

    # Yellow aisle edge lines along every rack face.
    for r in layout.racks:
        for s in (-1, 1):
            out.append(_marking(f'line_{r["name"]}_{"n" if s > 0 else "s"}', r['x'],
                                round(r['y'] + s * (r['sy'] / 2 + 0.15), 3),
                                r['sx'], 0.06, '0.98 0.80 0.08'))

    # Wet floor: a 2 mm low-friction sheet, marked blue (the robot can still drive onto it).
    w = layout.wet_patch
    g = _box_geom(w['sx'], w['sy'], 0.002)
    out.append(f'<model name="wet_floor"><static>true</static>'
               f'<pose>{w["x"]} {w["y"]} 0.001 0 0 0</pose><link name="link">'
               f'<collision name="c">{g}<surface><friction><ode><mu>{w["mu"]}</mu>'
               f'<mu2>{w["mu"]}</mu2></ode></friction></surface></collision>'
               f'<visual name="v">{g}{_mat("0.25 0.55 0.95")}</visual></link></model>')

    # Charging dock: a low green block against the west wall with a floor target in front.
    d = layout.dock
    out.append(_static_box('dock', round(d['x'] - 0.75, 3), d['y'], 0.15, 0.3, 0.6, 0.3,
                           '0.13 0.85 0.37'))
    out.append(_marking('dock_target', d['x'], d['y'], 0.9, 0.7, '0.13 0.60 0.30'))
    out += [_tag(t) for t in layout.tags]
    out.append('</world>\n</sdf>\n')
    return '\n'.join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--out', required=True, help='output path without extension')
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--rows', type=int, default=4)
    ap.add_argument('--racks-per-row', type=int, default=2)
    ap.add_argument('--clutter', type=int, default=8)
    a = ap.parse_args(argv)
    layout = build_layout(seed=a.seed, rows=a.rows, racks_per_row=a.racks_per_row,
                          clutter=a.clutter)
    name = a.out.rstrip('/').split('/')[-1]
    with open(a.out + '.sdf', 'w') as f:
        f.write(to_sdf(layout, name))
    with open(a.out + '.layout.json', 'w') as f:
        json.dump(asdict(layout), f, indent=1)
    print(f'{a.out}.sdf: {len(layout.racks)} racks, {len(layout.stations)} pick stations, '
          f'{len(layout.pillars)} pillars, {len(layout.clutter)} clutter, '
          f'{len(layout.tags)} tags, '
          'wet patch at '
          f'({layout.wet_patch["x"]}, {layout.wet_patch["y"]})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
