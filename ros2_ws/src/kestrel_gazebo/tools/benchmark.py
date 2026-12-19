#!/usr/bin/env python3
"""
Navigation benchmark: drive to N random goals in the warehouse and score every leg (sim only).

    benchmark.py --layout <world>.layout.json [--goals 50] [--seed 14] [--out results.json]

Goals are random poses (position and heading) drawn with a fixed seed, so a run can be repeated
exactly. A goal is kept only if it lies in free floor: at least --clearance from walls, racks,
pillars, clutter and the dock, outside the spill keepout (core + band), and at least --min-leg
from the previous goal. Each leg is scored against Gazebo ground truth with the same rules as
nav_check.py (Nav2 SUCCEEDED, position <= 0.15 m, heading <= 12 deg, no LiDAR contact).
Prints a table and summary statistics and writes them to --out as JSON.
Exit code 0 if the success rate reaches --target (default 0.95).
"""
import argparse
import json
import math
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_check import angle_diff, MAX_POS_ERR, MAX_YAW_ERR  # noqa: E402

WALL_X, WALL_Y = 11.0, 8.0          # inner half size of the warehouse (layout 'size' / 2)
KEEPOUT_MARGIN = 0.45 + 0.6         # zones.yaml: spill core margin + graded band


def in_rect(x, y, cx, cy, sx, sy, yaw=0.0, grow=0.0):
    """Return True if (x, y) lies inside a rotated rectangle grown by grow on every side."""
    c, s = math.cos(-yaw), math.sin(-yaw)
    dx, dy = x - cx, y - cy
    lx, ly = c * dx - s * dy, s * dx + c * dy
    return abs(lx) <= sx / 2 + grow and abs(ly) <= sy / 2 + grow


def is_free(x, y, layout, clearance=0.6):
    """Return True if a robot centred at (x, y) keeps clearance from everything in the layout."""
    hx, hy = layout['size'][0] / 2, layout['size'][1] / 2
    if abs(x) > hx - clearance or abs(y) > hy - clearance:
        return False
    for key in ('racks', 'pillars', 'clutter'):
        for o in layout.get(key, []):
            if in_rect(x, y, o['x'], o['y'], o['sx'], o['sy'], o.get('yaw', 0.0), clearance):
                return False
    w = layout['wet_patch']
    if in_rect(x, y, w['x'], w['y'], w['sx'], w['sy'], 0.0, KEEPOUT_MARGIN):
        return False
    d = layout['dock']
    if in_rect(x, y, d['x'] + 0.3, d['y'], 0.8, 1.2, 0.0, clearance):
        return False
    return True


def sample_goals(layout, n, seed, clearance=0.6, min_leg=3.0, start=None):
    """Draw n free goals (x, y, yaw) with a fixed seed; successive goals at least min_leg apart."""
    rng = random.Random(seed)
    hx, hy = layout['size'][0] / 2, layout['size'][1] / 2
    prev = start
    goals = []
    tries = 0
    while len(goals) < n:
        tries += 1
        if tries > 200000:
            raise RuntimeError('could not place enough free goals')
        x, y = round(rng.uniform(-hx, hx), 2), round(rng.uniform(-hy, hy), 2)
        if not is_free(x, y, layout, clearance):
            continue
        if prev is not None and math.hypot(x - prev[0], y - prev[1]) < min_leg:
            continue
        yaw = rng.uniform(-math.pi, math.pi)
        goals.append((x, y, round(yaw, 3)))
        prev = (x, y)
    return goals


def percentile(values, p):
    """Interpolate the p-th percentile of values, p in 0..100; nan for an empty list."""
    v = sorted(values)
    if not v:
        return math.nan
    k = (len(v) - 1) * p / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def summarize(rows):
    """Return summary statistics for a list of leg result dicts."""
    n = len(rows)
    ok = [r for r in rows if r['pass']]
    pos = [r['pos_m'] for r in rows if r['result'] == 'SUCCEEDED']
    yaw = [r['yaw_deg'] for r in rows if r['result'] == 'SUCCEEDED']
    loc = [r['loc_m'] for r in rows if r['loc_m'] is not None and math.isfinite(r['loc_m'])]
    dist = sum(r['dist_m'] for r in rows)
    sim = sum(r['sim_s'] for r in rows)
    r3 = lambda v: round(v, 3) if math.isfinite(v) else None  # noqa: E731
    return {
        'legs': n, 'passed': len(ok), 'success_rate': round(len(ok) / n, 3) if n else 0.0,
        'collisions': sum(1 for r in rows if r['contact']),
        'pos_m': {'median': r3(percentile(pos, 50)), 'p95': r3(percentile(pos, 95)),
                  'max': r3(max(pos)) if pos else None},
        'yaw_deg': {'median': r3(percentile(yaw, 50)), 'p95': r3(percentile(yaw, 95)),
                    'max': r3(max(yaw)) if yaw else None},
        'loc_m': {'median': r3(percentile(loc, 50)), 'p95': r3(percentile(loc, 95)),
                  'max': r3(max(loc)) if loc else None},
        'closest_m': r3(min((r['closest_m'] for r in rows), default=math.nan)),
        'distance_m': round(dist, 1), 'sim_s': round(sim, 1),
        'mean_speed_mps': round(dist / sim, 3) if sim else None,
        'failures': [{k: r[k] for k in ('leg', 'goal', 'result', 'pos_m', 'yaw_deg', 'contact')}
                     for r in rows if not r['pass']],
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--layout', required=True)
    ap.add_argument('--goals', type=int, default=50)
    ap.add_argument('--seed', type=int, default=14)
    ap.add_argument('--clearance', type=float, default=0.6)
    ap.add_argument('--target', type=float, default=0.95)
    ap.add_argument('--out', default='benchmark_results.json')
    ap.add_argument('--leg-timeout', type=float, default=240.0, help='sim seconds per leg')
    ap.add_argument('--leg-wall-timeout', type=float, default=480.0,
                    help='real seconds per leg: beyond this the simulation has stalled')
    a = ap.parse_args(argv)
    with open(a.layout) as f:
        layout = json.load(f)
    sp = layout['spawn']
    goals = sample_goals(layout, a.goals, a.seed, a.clearance, start=(sp['x'], sp['y']))

    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    import rclpy
    from rclpy.parameter import Parameter
    from nav_check import make_pose, Monitor

    rclpy.init()
    nav = BasicNavigator('benchmark')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    mon = Monitor(nav)
    nav.waitUntilNav2Active(localizer='robot_localization')
    while mon.pose is None:
        rclpy.spin_once(nav, timeout_sec=0.5)

    rows, stalled, nav2_down = [], False, False
    names = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.CANCELED: 'CANCELED',
             TaskResult.FAILED: 'FAILED'}
    for k, (gx, gy, gyaw) in enumerate(goals, 1):
        mon.reset_leg()
        t0, wall0 = nav.get_clock().now(), time.time()
        if not nav.goToPose(make_pose(nav, gx, gy, gyaw)):
            # Nav2 refuses goals only when its stack is down: every later leg would fail too.
            nav2_down = True
            print(f'[{k:02d}] NAV2 DOWN: goal rejected, stopping the benchmark here', flush=True)
            break
        timed_out = False
        while not nav.isTaskComplete():
            if time.time() - wall0 > a.leg_wall_timeout:
                stalled = True
                break
            if (nav.get_clock().now() - t0).nanoseconds * 1e-9 > a.leg_timeout:
                nav.cancelTask()
                timed_out = True
        if stalled:
            print(f'[{k:02d}] SIM STALLED after {a.leg_wall_timeout:.0f} s real time: '
                  'stopping the benchmark here', flush=True)
            break
        result = nav.getResult()
        for _ in range(10):
            rclpy.spin_once(nav, timeout_sec=0.1)
        sim_s = (nav.get_clock().now() - t0).nanoseconds * 1e-9
        x, y, yaw = mon.pose
        pos_err = math.hypot(gx - x, gy - y)
        yaw_err = math.degrees(abs(angle_diff(gyaw, yaw)))
        loc_err = math.hypot(mon.amcl[0] - x, mon.amcl[1] - y) if mon.amcl else None
        res = 'TIMEOUT' if timed_out else names.get(result, str(result))
        ok = (res == 'SUCCEEDED' and pos_err <= MAX_POS_ERR
              and yaw_err <= math.degrees(MAX_YAW_ERR) and not mon.contact)
        row = {'leg': k, 'goal': [gx, gy, gyaw], 'result': res, 'sim_s': round(sim_s, 1),
               'wall_s': round(time.time() - wall0, 1), 'dist_m': round(mon.travelled, 2),
               'pos_m': round(pos_err, 3), 'yaw_deg': round(yaw_err, 1),
               'loc_m': round(loc_err, 3) if loc_err is not None else None,
               'closest_m': round(mon.min_range, 2), 'contact': mon.contact, 'pass': ok}
        rows.append(row)
        print(f'[{k:02d}] ({gx:6.2f},{gy:6.2f}) {res:9} {sim_s:5.1f} s {mon.travelled:5.1f} m  '
              f'pos {pos_err:.3f}  yaw {yaw_err:4.1f}  loc {row["loc_m"]}  '
              f'closest {mon.min_range:.2f}  {"PASS" if ok else "FAIL"}', flush=True)

    s = summarize(rows) if rows else {'legs': 0, 'passed': 0, 'success_rate': 0.0}
    s.update({'seed': a.seed, 'goals_planned': len(goals), 'stalled': stalled,
              'nav2_down': nav2_down,
              'date': time.strftime('%Y-%m-%d %H:%M')})
    with open(a.out, 'w') as f:
        json.dump({'summary': s, 'legs': rows}, f, indent=1)
    print(f"\n{s['passed']}/{s['legs']} legs passed ({s['success_rate'] * 100:.0f} %), "
          f"collisions {s.get('collisions')}, {s.get('distance_m')} m in {s.get('sim_s')} s sim")
    if rows:
        print(f"position error median {s['pos_m']['median']} m, p95 {s['pos_m']['p95']} m; "
              f"heading median {s['yaw_deg']['median']} deg; "
              f"localization median {s['loc_m']['median']} m, p95 {s['loc_m']['p95']} m")
    ok_all = not stalled and len(rows) == len(goals) and s['success_rate'] >= a.target
    print('BENCHMARK PASS' if ok_all else 'BENCHMARK FAIL')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
