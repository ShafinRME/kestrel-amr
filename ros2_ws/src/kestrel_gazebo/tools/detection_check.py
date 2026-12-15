#!/usr/bin/env python3
"""
Scored check of the YOLO object detector (Day 12), against Gazebo ground truth (sim only).

    detection_check.py --layout <world>.layout.json

Runs in the normal warehouse, whose clutter the model never saw in training. Needs bringup with
the camera on and a trained model installed (object_detector then starts with perception). For
each box / pallet in the layout the robot drives to a viewpoint ~2.2 m away facing it, stops, and
for COLLECT_S sim seconds compares /objects/detections with the truth:
  visible     ground-truth objects in view: projected into the image with the robot's true camera
              pose and confirmed by the depth image (the auto-labeller's geometry)
  recall      share of visible objects detected (same class, within MATCH_DIST of its footprint)
              in at least half of the frames
  precision   share of all per-frame detections that match an object of their class
  error       distance from each matched detection to the object's footprint (the detector
              reports the visible front surface, so ~0 is perfect)
Pass: recall >= 0.8, precision >= 0.9, mean error <= 0.15 m over all viewpoints.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_check import make_pose, Monitor  # noqa: E402, I100

COLLECT_S = 3.0
MATCH_DIST = 0.4
VIEW_DIST = 2.2
MIN_RECALL, MIN_PRECISION, MAX_ERROR = 0.8, 0.9, 0.15


def footprint_distance(x, y, o):
    """2D distance from a point to an object's rotated footprint (0 inside)."""
    c, s = math.cos(-o['yaw']), math.sin(-o['yaw'])
    lx = c * (x - o['x']) - s * (y - o['y'])
    ly = s * (x - o['x']) + c * (y - o['y'])
    return math.hypot(max(abs(lx) - o['sx'] / 2, 0.0), max(abs(ly) - o['sy'] / 2, 0.0))


def object_class(o):
    return 'pallet' if o['name'].startswith('pallet') else 'box'


def match(detections, objects):
    """Greedy matching. Returns (matched pairs [(det, obj, dist)], unmatched detections)."""
    pairs, used, extra = [], set(), []
    for d in sorted(detections, key=lambda d: -d['score']):
        best = None
        for i, o in enumerate(objects):
            if i in used or object_class(o) != d['cls']:
                continue
            dist = footprint_distance(d['x'], d['y'], o)
            if dist <= MATCH_DIST and (best is None or dist < best[1]):
                best = (i, dist)
        if best is None:
            extra.append(d)
        else:
            used.add(best[0])
            pairs.append((d, objects[best[0]], best[1]))
    return pairs, extra


def viewpoint(o, centre=(-5.0, 0.0)):
    """Robot pose VIEW_DIST from an object, on the side towards the open floor, facing it."""
    dx, dy = centre[0] - o['x'], centre[1] - o['y']
    n = math.hypot(dx, dy) or 1.0
    x, y = o['x'] + VIEW_DIST * dx / n, o['y'] + VIEW_DIST * dy / n
    return x, y, math.atan2(o['y'] - y, o['x'] - x)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    ap.add_argument('--leg-timeout', type=float, default=150.0)
    a = ap.parse_args(argv)
    with open(a.layout) as f:
        layout = json.load(f)
    clutter = [dict(o, z=o['sz'] / 2) for o in layout['clutter']]

    from ament_index_python.packages import get_package_prefix
    sys.path.insert(0, os.path.join(get_package_prefix('kestrel_perception'), 'lib',
                                    'kestrel_perception'))
    from camera_geometry import label_for  # noqa: E402
    from tag_localizer import transform  # noqa: E402
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener
    from vision_msgs.msg import Detection3DArray

    rclpy.init()
    nav = BasicNavigator('detection_check')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    mon = Monitor(nav)
    st = {'collect': False, 'dets': [], 'depth': None, 'info': None, 'frames': 0, 'truth': None}

    def on_dets(msg):
        if st['collect']:
            st['frames'] += 1
            st['dets'].append([{'cls': d.results[0].hypothesis.class_id,
                                'score': d.results[0].hypothesis.score,
                                'x': d.results[0].pose.pose.position.x,
                                'y': d.results[0].pose.pose.position.y}
                               for d in msg.detections])

    nav.create_subscription(Detection3DArray, '/objects/detections', on_dets, 10)
    nav.create_subscription(Image, '/camera/depth_image', lambda m: st.__setitem__('depth', m),
                            qos_profile_sensor_data)
    nav.create_subscription(CameraInfo, '/camera/camera_info',
                            lambda m: st.__setitem__('info', m), qos_profile_sensor_data)
    tf = Buffer()
    TransformListener(tf, nav)
    nav.waitUntilNav2Active(localizer='robot_localization')
    while mon.pose is None or st['info'] is None or not tf.can_transform(
            'base_footprint', 'camera_optical_link', rclpy.time.Time()):
        rclpy.spin_once(nav, timeout_sec=0.5)
    tr = tf.lookup_transform('base_footprint', 'camera_optical_link', rclpy.time.Time()).transform
    t_base_cam = transform([tr.translation.x, tr.translation.y, tr.translation.z],
                           [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])
    k = np.array(st['info'].k).reshape(3, 3)

    def spin_for(sim_s):
        t0 = nav.get_clock().now()
        while (nav.get_clock().now() - t0).nanoseconds * 1e-9 < sim_s:
            rclpy.spin_once(nav, timeout_sec=0.05)

    total = {'visible': 0, 'found': 0, 'dets': 0, 'true': 0, 'err': []}
    rows = []
    for o in clutter:
        x, y, yaw = viewpoint(o)
        t0 = nav.get_clock().now()
        nav.goToPose(make_pose(nav, x, y, yaw))
        while not nav.isTaskComplete():
            if (nav.get_clock().now() - t0).nanoseconds * 1e-9 > a.leg_timeout:
                nav.cancelTask()
        if nav.getResult() != TaskResult.SUCCEEDED:
            print(f'[{o["name"]}] viewpoint not reachable, skipped', flush=True)
            continue
        spin_for(1.0)
        st['dets'], st['frames'], st['collect'] = [], 0, True
        spin_for(COLLECT_S)
        st['collect'] = False
        px, py, pyaw = mon.pose
        t_world_base = transform([px, py, 0.0], [0.0, 0.0, math.sin(pyaw / 2),
                                                 math.cos(pyaw / 2)])
        dm = st['depth']
        depth = np.frombuffer(dm.data, np.float32).reshape(dm.height, dm.width)
        visible = [c for c in clutter if label_for(c, t_world_base @ t_base_cam, k, dm.width,
                                                   dm.height, depth) is not None
                   and math.hypot(c['x'] - px, c['y'] - py) <= 4.5]
        # Match frame by frame (each object at most once per frame).
        frames = max(st['frames'], 1)
        hits, n_true, n_dets, err = {}, 0, 0, []
        for frame in st['dets']:
            pairs, extra = match(frame, clutter)
            for _, obj, dist in pairs:
                hits[obj['name']] = hits.get(obj['name'], 0) + 1
                err.append(dist)
            n_true += len(pairs)
            n_dets += len(pairs) + len(extra)
        found = {n for n, c in hits.items() if c >= frames / 2}
        recall = (sum(v['name'] in found for v in visible) / len(visible)) if visible else 1.0
        precision = n_true / max(n_dets, 1)
        total['visible'] += len(visible)
        total['found'] += sum(v['name'] in found for v in visible)
        total['dets'] += n_dets
        total['true'] += n_true
        total['err'] += err
        rows.append((o['name'], len(visible), recall, precision,
                     float(np.mean(err)) if err else math.nan, frames))
        print(f'[{o["name"]}] visible {len(visible)}  recall {recall:.2f}  precision '
              f'{precision:.2f}  error {rows[-1][4]:.2f} m  ({frames} frames)', flush=True)

    recall = total['found'] / max(total['visible'], 1)
    precision = total['true'] / max(total['dets'], 1)
    err = float(np.mean(total['err'])) if total['err'] else math.inf
    print('\nviewpoint   visible  recall  precision  error m')
    for name, vis, r, p, e, _ in rows:
        print(f'{name:11} {vis:7d} {r:7.2f} {p:10.2f} {e:8.2f}')
    print(f'\noverall: recall {recall:.2f}, precision {precision:.2f}, position error {err:.2f} m '
          f'over {len(rows)} viewpoints')
    ok = rows and recall >= MIN_RECALL and precision >= MIN_PRECISION and err <= MAX_ERROR
    print('DETECTION CHECK PASS' if ok else 'DETECTION CHECK FAIL')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
