#!/usr/bin/env python3
"""
Camera geometry shared by the dataset auto-labeller and the detection check.

Project an object's oriented 3D box into the image and decide, with the depth image, whether it
is really visible. No ROS imports, so it is unit-tested directly.
"""
import math

import numpy as np

CLASS_IDS = {'box': 0, 'pallet': 1}
MIN_VISIBLE_FRACTION = 0.3      # of the projected box inside the image
MIN_DEPTH_AGREEMENT = 0.25      # of sampled box pixels whose depth fits the object
MIN_SIDE_PX = 5


def box_corners(o):
    """8 world-frame corners of an object's oriented box (centre x, y, z; size; yaw)."""
    c, s = math.cos(o['yaw']), math.sin(o['yaw'])
    pts = []
    for dx in (-0.5, 0.5):
        for dy in (-0.5, 0.5):
            for dz in (-0.5, 0.5):
                lx, ly = dx * o['sx'], dy * o['sy']
                pts.append([o['x'] + c * lx - s * ly, o['y'] + s * lx + c * ly,
                            o['z'] + dz * o['sz']])
    return np.array(pts)


def to_camera(points_world, t_world_cam):
    """Nx3 world points into the camera optical frame (z forward)."""
    t_cam_world = np.linalg.inv(t_world_cam)
    homo = np.hstack([points_world, np.ones((len(points_world), 1))])
    return (t_cam_world @ homo.T).T[:, :3]


def label_for(o, t_world_cam, k, width, height, depth=None):
    """(x0, y0, x1, y1) pixel box of a visible object, or None."""
    pc = to_camera(box_corners(o), t_world_cam)
    if np.any(pc[:, 2] < 0.1):          # partly behind the camera: skip
        return None
    u = k[0, 0] * pc[:, 0] / pc[:, 2] + k[0, 2]
    v = k[1, 1] * pc[:, 1] / pc[:, 2] + k[1, 2]
    full = (u.min(), v.min(), u.max(), v.max())
    x0, y0 = max(0.0, full[0]), max(0.0, full[1])
    x1, y1 = min(width - 1.0, full[2]), min(height - 1.0, full[3])
    if x1 - x0 < MIN_SIDE_PX or y1 - y0 < MIN_SIDE_PX:
        return None
    area_full = (full[2] - full[0]) * (full[3] - full[1])
    if (x1 - x0) * (y1 - y0) < MIN_VISIBLE_FRACTION * area_full:
        return None
    if depth is not None:
        zmin, zmax = pc[:, 2].min() - 0.15, pc[:, 2].max() + 0.15
        us = np.linspace(x0, x1, 10).astype(int)
        vs = np.linspace(y0, y1, 10).astype(int)
        patch = depth[np.ix_(vs, us)]
        ok = np.isfinite(patch) & (patch >= zmin) & (patch <= zmax)
        if ok.mean() < MIN_DEPTH_AGREEMENT:
            return None
    return x0, y0, x1, y1


def yolo_line(cls_id, box, width, height):
    x0, y0, x1, y1 = box
    return (f'{cls_id} {(x0 + x1) / 2 / width:.6f} {(y0 + y1) / 2 / height:.6f} '
            f'{(x1 - x0) / width:.6f} {(y1 - y0) / height:.6f}')
