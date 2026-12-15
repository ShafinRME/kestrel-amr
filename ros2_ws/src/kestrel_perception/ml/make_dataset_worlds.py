#!/usr/bin/env python3
"""
Generate randomized Gazebo worlds for the synthetic object-detection dataset.

    make_dataset_worlds.py --out ~/kestrel_data/worlds --seeds 101 102 103 104 105 [--objects 26]

Each world is the Kestrel warehouse (racks, walls, dock, tags; no default clutter) plus a random
set of static boxes and pallets: random sizes, cardboard / wood / plastic shades, yaw, some boxes
stacked on pallets, and a random light level. Writes <out>/ds_<seed>.sdf and ds_<seed>.json (every
object's class, centre, size and yaw: the ground truth the auto-labeller projects into images).
"""
import argparse
import json
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'kestrel_gazebo', 'scripts'))
import generate_warehouse as gw  # noqa: E402

CLASSES = ['box', 'pallet']
CARDBOARD = [(0.78, 0.55, 0.30), (0.70, 0.50, 0.28), (0.85, 0.68, 0.45), (0.60, 0.42, 0.25)]
PALLET = [(0.55, 0.40, 0.22), (0.62, 0.48, 0.30), (0.15, 0.30, 0.60), (0.45, 0.45, 0.45)]
CLEARANCE = 0.3


def jitter(rgb, rng, amount=0.05):
    return tuple(min(1.0, max(0.0, c + rng.uniform(-amount, amount))) for c in rgb)


def place_objects(layout, rng, count):
    """Random non-overlapping boxes and pallets on the floor; some boxes stacked on pallets."""
    half_l, half_w = layout.size[0] / 2, layout.size[1] / 2
    blocked = [gw.Box(**r) for r in layout.racks] + [gw.Box(**p) for p in layout.pillars]
    blocked.append(gw.Box('dock', layout.dock['x'] - 0.5, 0.0, 1.4, 1.2, 0))
    blocked.append(gw.Box('spawn', layout.spawn['x'], layout.spawn['y'], 1.2, 1.2, 0))
    objects, footprints, tries = [], [], 0
    while len(objects) < count and tries < 5000:
        tries += 1
        cls = 'pallet' if rng.random() < 0.55 else 'box'
        if cls == 'box':
            sx, sy, sz = rng.uniform(0.3, 0.6), rng.uniform(0.3, 0.6), rng.uniform(0.25, 0.6)
            rgb = jitter(rng.choice(CARDBOARD), rng)
        else:
            sx, sy = rng.choice([(1.2, 0.8), (1.0, 1.0), (1.2, 1.0)])
            sz = rng.uniform(0.12, 0.16)
            rgb = jitter(rng.choice(PALLET), rng)
        x = rng.uniform(-half_l + 0.8, half_l - 0.8)
        y = rng.uniform(-half_w + 0.8, half_w - 0.8)
        yaw = rng.uniform(-math.pi, math.pi)
        cand = gw.Box('c', x, y, sx, sy, sz, yaw)
        if any(cand.overlaps(b, CLEARANCE) for b in blocked + footprints):
            continue
        footprints.append(cand)
        objects.append({'name': f'{cls}_{len(objects)}', 'cls': cls, 'x': round(x, 3),
                        'y': round(y, 3), 'z': round(sz / 2, 3), 'sx': round(sx, 3),
                        'sy': round(sy, 3), 'sz': round(sz, 3), 'yaw': round(yaw, 3),
                        'rgb': [round(c, 3) for c in rgb]})
        if cls == 'pallet' and rng.random() < 0.5:          # a box sitting on the pallet
            bs = rng.uniform(0.35, 0.6)
            bh = rng.uniform(0.3, 0.6)
            objects.append({'name': f'box_{len(objects)}', 'cls': 'box', 'x': round(x, 3),
                            'y': round(y, 3), 'z': round(sz + bh / 2, 3), 'sx': round(bs, 3),
                            'sy': round(bs, 3), 'sz': round(bh, 3),
                            'yaw': round(yaw + rng.uniform(-0.3, 0.3), 3),
                            'rgb': [round(c, 3) for c in jitter(rng.choice(CARDBOARD), rng)]})
    return objects


def object_sdf(o):
    rgb = ' '.join(str(c) for c in o['rgb'])
    return gw._static_box(o['name'], o['x'], o['y'], o['z'], o['sx'], o['sy'], o['sz'], rgb,
                          o['yaw'])


def make_world(seed, count):
    rng = random.Random(seed)
    layout = gw.build_layout(seed=7, clutter=0)
    objects = place_objects(layout, rng, count)
    name = f'ds_{seed}'
    sdf = gw.to_sdf(layout, name)
    light = rng.uniform(0.45, 0.85)                       # random overall light level
    sdf = sdf.replace('<ambient>0.6 0.6 0.6 1</ambient>',
                      f'<ambient>{light:.2f} {light:.2f} {light:.2f} 1</ambient>')
    sdf = sdf.replace('</world>', '\n'.join(object_sdf(o) for o in objects) + '\n</world>')
    meta = {'world': name, 'seed': seed, 'classes': CLASSES, 'objects': objects,
            'racks': layout.racks, 'pillars': layout.pillars, 'size': layout.size,
            'dock': layout.dock}
    return name, sdf, meta


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--out', required=True)
    ap.add_argument('--seeds', type=int, nargs='+', default=[101, 102, 103, 104, 105])
    ap.add_argument('--objects', type=int, default=26)
    a = ap.parse_args(argv)
    os.makedirs(os.path.expanduser(a.out), exist_ok=True)
    for seed in a.seeds:
        name, sdf, meta = make_world(seed, a.objects)
        base = os.path.join(os.path.expanduser(a.out), name)
        with open(base + '.sdf', 'w') as f:
            f.write(sdf)
        with open(base + '.json', 'w') as f:
            json.dump(meta, f, indent=1)
        n = {c: sum(o['cls'] == c for o in meta['objects']) for c in CLASSES}
        print(f'{base}.sdf: {n}')


if __name__ == '__main__':
    main()
