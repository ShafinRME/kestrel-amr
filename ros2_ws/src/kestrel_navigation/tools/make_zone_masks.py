#!/usr/bin/env python3
"""
Generate the Nav2 costmap-filter masks (keepout, speed) from config/zones.yaml.

    make_zone_masks.py [--zones zones.yaml] [--layout world.layout.json] [--map map.yaml]
                       [--out dir]

The masks have the saved map's exact size, resolution and origin, so a cell in a mask is the same
cell in the map. Both are written in map_server "raw" mode: the pixel value is the mask value.
  keepout_mask  0 free, 1-99 graded cost (scaled by Nav2 to costmap cost), 100 lethal
  speed_mask    0 no limit, N -> speed limit 100 - N percent (filter info: base 100, multiplier -1)
"""
import argparse
import math
import os

import yaml

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
DEFAULTS = {
    'zones': os.path.join(SRC, 'kestrel_navigation', 'config', 'zones.yaml'),
    'layout': os.path.join(SRC, 'kestrel_gazebo', 'worlds', 'kestrel_warehouse.layout.json'),
    'map': os.path.join(SRC, 'kestrel_localization', 'maps', 'kestrel_warehouse.yaml'),
    'out': os.path.join(SRC, 'kestrel_navigation', 'maps'),
}


class Grid:
    """Map geometry: width x height cells, resolution, origin of the lower-left corner."""

    def __init__(self, width, height, resolution, origin_x, origin_y):
        self.width, self.height = width, height
        self.resolution, self.origin_x, self.origin_y = resolution, origin_x, origin_y

    def center(self, i, j):
        """World position of cell (i = column from the left, j = row from the bottom)."""
        return (self.origin_x + (i + 0.5) * self.resolution,
                self.origin_y + (j + 0.5) * self.resolution)


def read_pgm_size(path):
    """Width and height from a PGM header (P5 binary or P2 ascii)."""
    with open(path, 'rb') as f:
        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                raise ValueError(f'{path}: truncated PGM header')
            line = line.split(b'#')[0]
            tokens += line.split()
    if tokens[0] not in (b'P5', b'P2'):
        raise ValueError(f'{path}: not a PGM file')
    return int(tokens[1]), int(tokens[2])


def grid_from_map_yaml(map_yaml):
    with open(map_yaml) as f:
        m = yaml.safe_load(f)
    image = os.path.join(os.path.dirname(map_yaml), m['image'])
    w, h = read_pgm_size(image)
    return Grid(w, h, float(m['resolution']), float(m['origin'][0]), float(m['origin'][1]))


def rect_distance(x, y, x0, y0, x1, y1):
    """Distance from (x, y) to the axis-aligned rectangle; 0 inside."""
    dx = max(x0 - x, 0.0, x - x1)
    dy = max(y0 - y, 0.0, y - y1)
    return math.hypot(dx, dy)


def keepout_value(dist, core_margin, band, band_max, band_min):
    """Mask value at distance `dist` from the zone rectangle (0 inside it)."""
    if dist <= core_margin:
        return 100
    d = dist - core_margin
    if d > band or band <= 0:
        return 0
    return int(round(band_max + (band_min - band_max) * d / band))


def zone_rect(zone, layout):
    """(x0, y0, x1, y1) of a zone given as rect: [...] or from_layout: <key>."""
    if 'rect' in zone:
        x0, y0, x1, y1 = (float(v) for v in zone['rect'])
        return min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)
    r = layout[zone['from_layout']]
    return (r['x'] - r['sx'] / 2, r['y'] - r['sy'] / 2, r['x'] + r['sx'] / 2, r['y'] + r['sy'] / 2)


def build_masks(grid, zones, layout):
    """Return (keepout, speed) as lists of rows, row 0 = bottom (lowest y)."""
    keepout = [[0] * grid.width for _ in range(grid.height)]
    speed = [[0] * grid.width for _ in range(grid.height)]
    keep = [(zone_rect(z, layout), z) for z in zones.get('keepout', [])]
    slow = [(zone_rect(z, layout), z) for z in zones.get('speed', [])]
    for z in zones.get('speed', []):
        if not 1 <= int(z['percent']) <= 99:
            raise ValueError(f"speed zone {z['name']}: percent must be 1-99")
    for j in range(grid.height):
        for i in range(grid.width):
            x, y = grid.center(i, j)
            for rect, z in keep:
                v = keepout_value(rect_distance(x, y, *rect), float(z.get('core_margin', 0.0)),
                                  float(z.get('band', 0.0)), int(z.get('band_max', 70)),
                                  int(z.get('band_min', 10)))
                keepout[j][i] = max(keepout[j][i], v)
            for (x0, y0, x1, y1), z in slow:
                if x0 <= x <= x1 and y0 <= y <= y1:
                    # Overlapping zones: the slowest wins (largest mask value).
                    speed[j][i] = max(speed[j][i], 100 - int(z['percent']))
    return keepout, speed


def write_pgm(path, rows):
    """Binary PGM. Image row 0 is the top (highest y), so rows are written in reverse."""
    h, w = len(rows), len(rows[0])
    with open(path, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h))
        for row in reversed(rows):
            f.write(bytes(row))


def write_mask_yaml(path, image_name, grid):
    text = (f'image: {image_name}\nmode: raw\nresolution: {grid.resolution}\n'
            f'origin: [{grid.origin_x}, {grid.origin_y}, 0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    with open(path, 'w') as f:
        f.write(text)


def generate(zones_path, layout_path, map_path, out_dir):
    import json
    with open(zones_path) as f:
        zones = yaml.safe_load(f)
    with open(layout_path) as f:
        layout = json.load(f)
    grid = grid_from_map_yaml(map_path)
    keepout, speed = build_masks(grid, zones, layout)
    os.makedirs(out_dir, exist_ok=True)
    for name, rows in (('keepout_mask', keepout), ('speed_mask', speed)):
        write_pgm(os.path.join(out_dir, name + '.pgm'), rows)
        write_mask_yaml(os.path.join(out_dir, name + '.yaml'), name + '.pgm', grid)
    return grid, keepout, speed


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    for key, default in DEFAULTS.items():
        ap.add_argument(f'--{key}', default=default)
    a = ap.parse_args(argv)
    grid, keepout, speed = generate(a.zones, a.layout, a.map, a.out)
    cell = grid.resolution ** 2
    lethal = sum(v == 100 for row in keepout for v in row) * cell
    slow = sum(v > 0 for row in speed for v in row) * cell
    print(f'masks {grid.width} x {grid.height} @ {grid.resolution} m -> {a.out}')
    print(f'keepout: {lethal:.1f} m2 lethal; speed zones: {slow:.1f} m2')


if __name__ == '__main__':
    main()
