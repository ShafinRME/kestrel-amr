#!/usr/bin/env python3
"""
Capture an auto-labelled YOLO dataset from a running dataset world (sim only).

    capture_dataset.py --world ~/kestrel_data/worlds/ds_101.json --out ~/kestrel_data/yolo --n 150

Needs: sim.launch.py running that world with the camera, and a ros_gz bridge for
/world/<name>/set_pose (started by run_capture.sh). For each sample the robot is teleported to a
random free pose looking at a random object (0.8-4 m away, +-25 deg off-centre; 10 % of samples
look anywhere, for backgrounds), and after it settles one RGB + depth frame is taken.

Labels come from geometry, never by hand: each object's 8 box corners are moved into the camera
frame with the robot's *ground-truth* pose (not the commanded one: it may slide a little after the
teleport) and the URDF camera transform, projected with the camera intrinsics, and the clipped
2D box is kept only if the depth image agrees that the object is really there (not hidden behind a
rack or another object) and enough of it is in the image.
Output: <out>/images/<world>_<i>.jpg and <out>/labels/<world>_<i>.txt (YOLO: cls cx cy w h, 0-1).
"""
import argparse
import json
import math
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from camera_geometry import (  # noqa: E402, F401, I100, I101  (re-exported for tests)
    box_corners, CLASS_IDS, label_for, MIN_DEPTH_AGREEMENT, MIN_SIDE_PX, MIN_VISIBLE_FRACTION,
    to_camera, yolo_line)

ROBOT_RADIUS = 0.4


def pose_is_free(x, y, meta):
    hl, hw = meta['size'][0] / 2, meta['size'][1] / 2
    if abs(x) > hl - ROBOT_RADIUS or abs(y) > hw - ROBOT_RADIUS:
        return False
    for b in meta['objects'] + meta['racks'] + meta['pillars']:
        c, s = math.cos(-b.get('yaw', 0.0)), math.sin(-b.get('yaw', 0.0))
        lx, ly = c * (x - b['x']) - s * (y - b['y']), s * (x - b['x']) + c * (y - b['y'])
        dx, dy = max(abs(lx) - b['sx'] / 2, 0.0), max(abs(ly) - b['sy'] / 2, 0.0)
        if math.hypot(dx, dy) < ROBOT_RADIUS:
            return False
    return math.hypot(x - meta['dock']['x'], y - meta['dock']['y']) > 1.2


def sample_pose(meta, rng):
    for _ in range(500):
        if rng.random() < 0.1:
            x = rng.uniform(-meta['size'][0] / 2 + 1, meta['size'][0] / 2 - 1)
            y = rng.uniform(-meta['size'][1] / 2 + 1, meta['size'][1] / 2 - 1)
            yaw = rng.uniform(-math.pi, math.pi)
        else:
            o = rng.choice(meta['objects'])
            d, phi = rng.uniform(0.8, 4.0), rng.uniform(-math.pi, math.pi)
            x, y = o['x'] + d * math.cos(phi), o['y'] + d * math.sin(phi)
            yaw = phi + math.pi + rng.uniform(-0.45, 0.45)
        if pose_is_free(x, y, meta):
            return x, y, yaw
    raise RuntimeError('no free pose found')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--world', required=True, help='ds_<seed>.json from make_dataset_worlds.py')
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=150)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args(argv)
    with open(os.path.expanduser(a.world)) as f:
        meta = json.load(f)
    out = os.path.expanduser(a.out)
    os.makedirs(os.path.join(out, 'images'), exist_ok=True)
    os.makedirs(os.path.join(out, 'labels'), exist_ok=True)
    rng = random.Random(a.seed + meta['seed'])

    import cv2
    from geometry_msgs.msg import Pose
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from ros_gz_interfaces.msg import Entity
    from ros_gz_interfaces.srv import SetEntityPose
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener
    from tag_localizer import transform  # noqa: E402

    rclpy.init()
    node = Node('capture_dataset')
    state = {'img': None, 'depth': None, 'info': None, 'truth': None}

    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    node.create_subscription(Image, '/camera/image', lambda m: state.__setitem__('img', m),
                             qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/depth_image',
                             lambda m: state.__setitem__('depth', m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/camera_info',
                             lambda m: state.__setitem__('info', m), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/ground_truth/odom',
                             lambda m: state.__setitem__('truth', m), qos_profile_sensor_data)
    tf = Buffer()
    TransformListener(tf, node)
    client = node.create_client(SetEntityPose, f'/world/{meta["world"]}/set_pose')
    while not client.wait_for_service(timeout_sec=2.0):
        print('waiting for the set_pose bridge ...', flush=True)
    while state['info'] is None or not tf.can_transform(
            'base_footprint', 'camera_optical_link', rclpy.time.Time()):
        rclpy.spin_once(node, timeout_sec=0.2)
    tr = tf.lookup_transform('base_footprint', 'camera_optical_link', rclpy.time.Time()).transform
    t_base_cam = transform([tr.translation.x, tr.translation.y, tr.translation.z],
                           [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])
    k = np.array(state['info'].k).reshape(3, 3)

    def spin_until(cond, timeout=10.0):
        t0 = node.get_clock().now()
        while not cond():
            rclpy.spin_once(node, timeout_sec=0.05)
            if (node.get_clock().now() - t0).nanoseconds * 1e-9 > timeout:
                return False
        return True

    counts = {c: 0 for c in CLASS_IDS}
    saved = 0
    for i in range(a.n):
        x, y, yaw = sample_pose(meta, rng)
        req = SetEntityPose.Request()
        req.entity = Entity(name='kestrel', type=Entity.MODEL)
        req.pose = Pose()
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, 0.03
        req.pose.orientation.z, req.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        if state['truth'] is None:
            spin_until(lambda: state['truth'] is not None)
        t_cmd = stamp(state['truth']) + 0.6                    # let it settle and re-render
        if not spin_until(lambda: state['img'] is not None and state['depth'] is not None and
                          stamp(state['img']) > t_cmd and stamp(state['depth']) > t_cmd and
                          stamp(state['truth']) > t_cmd, timeout=20.0):
            print(f'sample {i}: no fresh frame, skipped', flush=True)
            continue
        img, dep, gt = state['img'], state['depth'], state['truth'].pose.pose
        t_world_base = transform([gt.position.x, gt.position.y, gt.position.z],
                                 [gt.orientation.x, gt.orientation.y, gt.orientation.z,
                                  gt.orientation.w])
        t_world_cam = t_world_base @ t_base_cam
        rgb = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)
        depth = np.frombuffer(dep.data, np.float32).reshape(dep.height, dep.width)
        lines = []
        for o in meta['objects']:
            box = label_for(o, t_world_cam, k, img.width, img.height, depth)
            if box is not None:
                lines.append(yolo_line(CLASS_IDS[o['cls']], box, img.width, img.height))
                counts[o['cls']] += 1
        name = f'{meta["world"]}_{i:04d}'
        cv2.imwrite(os.path.join(out, 'images', name + '.jpg'),
                    cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(os.path.join(out, 'labels', name + '.txt'), 'w') as f:
            f.write('\n'.join(lines) + ('\n' if lines else ''))
        saved += 1
        if i % 25 == 0:
            print(f'{meta["world"]}: {i}/{a.n} images, labels so far {counts}', flush=True)
    print(f'{meta["world"]}: saved {saved} images, labels {counts}', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
