#!/usr/bin/env python3
"""
Render a recorded run (run_recorder.py JSON) to an animated GIF for the README and the project page.

    make_demo_gif.py showcase/data/run_job.json docs/images/demo_job.gif [--speed 10] [--fps 10]

Draws the warehouse from the layout JSON, then per frame: the robot (ground truth) and its own estimate,
the trail, Nav2's plan, LiDAR points, YOLO detections and a status bar (mission step, mode, time).
Only Pillow is needed.
"""
import argparse
import bisect
import json
import math
import os

from PIL import Image, ImageDraw, ImageFont

BG, GRID, WALL = (10, 16, 28), (22, 31, 48), (51, 65, 85)
RACK, RACK_EDGE, TEXT, MUTED = (51, 65, 85), (71, 85, 105), (226, 232, 240), (148, 163, 184)
ACCENT, PLAN, DET, OK, WARN, FAULT = (34, 211, 238), (167, 139, 250), (244, 114, 182), \
    (34, 197, 94), (245, 158, 11), (239, 68, 68)


def font(size):
    for name in ('DejaVuSansMono.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf',
                 'consola.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


class View:
    """World (metres, y up) to image pixels."""

    def __init__(self, w, h, size, top=0):
        self.w, self.h, self.top = w, h - top, top
        self.s = min(w / (size[0] + 0.6), self.h / (size[1] + 0.6))

    def __call__(self, x, y):
        return self.w / 2 + x * self.s, self.top + self.h / 2 - y * self.s


def rect_poly(v, cx, cy, sx, sy, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)):
        pts.append(v(cx + c * dx - s * dy, cy + s * dx + c * dy))
    return pts


def draw_world(img, v, lay, zones):
    d = ImageDraw.Draw(img, 'RGBA')
    hx, hy = lay['size'][0] / 2, lay['size'][1] / 2
    for x in range(-int(hx), int(hx) + 1):
        d.line([v(x, -hy), v(x, hy)], fill=GRID)
    for y in range(-int(hy), int(hy) + 1):
        d.line([v(-hx, y), v(hx, y)], fill=GRID)
    for x0, y0, x1, y1 in zones:
        d.rectangle([v(x0, y1), v(x1, y0)], fill=(245, 158, 11, 30), outline=(245, 158, 11, 90))
    w = lay['wet_patch']
    d.polygon(rect_poly(v, w['x'], w['y'], w['sx'] + 0.9, w['sy'] + 0.9), fill=(239, 68, 68, 40))
    d.polygon(rect_poly(v, w['x'], w['y'], w['sx'], w['sy']), fill=(239, 68, 68, 110))
    f = font(max(10, int(v.s * 0.42)))
    for r in lay['racks']:
        d.polygon(rect_poly(v, r['x'], r['y'], r['sx'], r['sy'], r.get('yaw', 0)), fill=RACK,
                  outline=RACK_EDGE)
        d.text(v(r['x'], r['y']), r['name'].replace('rack_', ''), fill=MUTED, font=f, anchor='mm')
    for p in lay.get('pillars', []):
        d.polygon(rect_poly(v, p['x'], p['y'], p['sx'], p['sy']), fill=(100, 116, 139))
    for c in lay.get('clutter', []):
        col = (180, 120, 60, 150) if c['name'].startswith('pallet') else (214, 170, 110, 190)
        d.polygon(rect_poly(v, c['x'], c['y'], c['sx'], c['sy'], c.get('yaw', 0)), fill=col)
    for t in lay.get('tags', []):
        x, y = v(t['x'], t['y'])
        d.rectangle([x - 3, y - 3, x + 3, y + 3], fill=DET)
    dk = lay['dock']
    d.polygon(rect_poly(v, dk['x'] + 0.25, dk['y'], 0.5, 1.0), fill=(34, 211, 238, 60), outline=ACCENT)
    d.rectangle([v(-hx, hy), v(hx, -hy)], outline=WALL, width=3)


def robot(d, v, pose, fill, outline):
    x, y, th = pose
    pts = rect_poly(v, x, y, 0.6, 0.5, th)
    d.polygon(pts, fill=fill, outline=outline)
    tip = v(x + 0.24 * math.cos(th), y + 0.24 * math.sin(th))
    l = v(x + 0.12 * math.cos(th + 2.2), y + 0.12 * math.sin(th + 2.2))
    r = v(x + 0.12 * math.cos(th - 2.2), y + 0.12 * math.sin(th - 2.2))
    d.polygon([tip, l, r], fill=(4, 32, 42) if fill else outline)


def render(run, lay, out, speed=10.0, fps=10, width=720, title=None):
    zones = [(-2.4, -4.3, 9.0, -2.1), (-2.4, 2.1, 9.0, 4.3), (-11.0, -1.5, -8.8, 1.5)]
    bar = 54
    h = int(width * (lay['size'][1] + 0.6) / (lay['size'][0] + 0.6)) + bar
    v = View(width, h, lay['size'], top=bar)
    base = Image.new('RGB', (width, h), BG)
    draw_world(base, v, lay, zones)
    fr = run['frames']
    ts = [f['t'] for f in fr]
    t0, t1 = ts[0], ts[-1]
    plans = run.get('plans', [])
    pts = [p['t'] for p in plans]
    big, small = font(17), font(13)
    frames = []
    step = speed / fps
    t = t0
    dist = 0.0
    last_i = 0
    while t <= t1 + 1e-6:
        i = max(0, bisect.bisect_right(ts, t) - 1)
        for k in range(last_i + 1, i + 1):
            dist += math.hypot(fr[k]['gt'][0] - fr[k - 1]['gt'][0], fr[k]['gt'][1] - fr[k - 1]['gt'][1])
        last_i = i
        f = fr[i]
        img = base.copy()
        d = ImageDraw.Draw(img, 'RGBA')
        trail = [v(q['gt'][0], q['gt'][1]) for q in fr[:i + 1:3]]
        if len(trail) > 1:
            d.line(trail, fill=(34, 211, 238, 110), width=2)
        pi = bisect.bisect_right(pts, f['t']) - 1
        if pi >= 0 and f.get('mode') != 'IDLE':
            path = [v(*p) for p in plans[pi]['pts']]
            if len(path) > 1:
                d.line(path, fill=PLAN, width=2)
        scan = next((fr[j]['scan'] for j in range(i, max(-1, i - 15), -1) if fr[j].get('scan')), None)
        for x, y in scan or []:
            px, py = v(x, y)
            d.rectangle([px - 1, py - 1, px + 1, py + 1], fill=(34, 211, 238, 200))
        dets = next((fr[j]['dets'] for j in range(i, max(-1, i - 5), -1) if fr[j].get('dets')), [])
        for x, y, cls, sc in dets:
            px, py = v(x, y)
            r = v.s * 0.3
            d.rectangle([px - r, py - r, px + r, py + r], outline=DET, width=2)
            d.text((px + r + 3, py - r), f'{cls} {round(sc * 100)}%', fill=DET, font=small)
        if f.get('est'):
            robot(d, v, f['est'], None, TEXT)
        robot(d, v, f['gt'], ACCENT, (4, 32, 42))
        # status bar
        d.rectangle([0, 0, width, bar], fill=(17, 26, 46))
        mode = f.get('mode') or 'IDLE'
        col = {'AUTO': OK, 'DOCKING': ACCENT, 'ESTOP': FAULT, 'FAULT': FAULT}.get(mode, MUTED)
        d.text((12, 9), title or run.get('title', ''), fill=TEXT, font=big)
        d.text((12, 32), f'{mode:8}', fill=col, font=small)
        d.text((90, 32), (f.get('step') or '')[:34], fill=TEXT, font=small)
        err = ''
        if f.get('est'):
            err = f"loc err {math.hypot(f['gt'][0] - f['est'][0], f['gt'][1] - f['est'][1]) * 100:.1f} cm"
        d.text((width - 12, 32), f'{t - t0:5.0f} s  {dist:4.1f} m  {err}  ×{speed:g}', fill=MUTED,
               font=small, anchor='ra')
        frames.append(img.convert('P', palette=Image.ADAPTIVE, colors=96))
        t += step
    frames += [frames[-1]] * fps          # hold the last frame for 1 s
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0,
                   optimize=True)
    return len(frames)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('run')
    ap.add_argument('out')
    ap.add_argument('--layout', default=None, help='default: layout.json next to the run')
    ap.add_argument('--speed', type=float, default=10.0)
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--width', type=int, default=720)
    ap.add_argument('--title', default=None)
    a = ap.parse_args(argv)
    with open(a.run) as f:
        run = json.load(f)
    with open(a.layout or os.path.join(os.path.dirname(a.run), 'layout.json')) as f:
        lay = json.load(f)
    n = render(run, lay, a.out, a.speed, a.fps, a.width, a.title)
    print(f'{a.out}: {n} frames, {os.path.getsize(a.out) / 1e6:.1f} MB')


if __name__ == '__main__':
    main()
