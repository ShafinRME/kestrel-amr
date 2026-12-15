#!/usr/bin/env python3
"""
Write AprilTag (family 36h11) textures and a unit quad mesh for Gazebo.

    make_apriltag_textures.py [--ids 0 1 2 3 4] [--out models/apriltags]

Each PNG is the tag (8 x 8 cells: 6 x 6 data + 1 black border) plus a 1-cell white quiet zone,
so the black square is 8/10 of the image. The world generator scales the quad so that the black
square has the tag's nominal size (what apriltag_ros calls `size`). OpenCV's
DICT_APRILTAG_36h11 uses the same codes as the AprilTag library.
"""
import argparse
import os

import cv2
import numpy as np

CELL_PX = 24            # pixels per tag cell: sharp edges after the renderer's texture filtering
QUAD_OBJ = """# Unit quad in the y-z plane, facing +x (the tag's outward normal), 1 x 1 m.
# Seen from +x, image left is -y and image top is +z, so the texture is not mirrored.
mtllib unit_quad.mtl
v 0 -0.5 -0.5
v 0 0.5 -0.5
v 0 0.5 0.5
v 0 -0.5 0.5
vt 0 0
vt 1 0
vt 1 1
vt 0 1
vn 1 0 0
usemtl tag
f 1/1/1 2/2/1 3/3/1 4/4/1
"""


def tag_image(tag_id):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    tag = draw(d, tag_id, 8 * CELL_PX, borderBits=1)
    return np.pad(tag, CELL_PX, constant_values=255)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--ids', type=int, nargs='+', default=[0, 1, 2, 3, 4, 5])
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                  '..', 'models', 'apriltags'))
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    for i in a.ids:
        cv2.imwrite(os.path.join(a.out, f'tag36_11_{i:05d}.png'), tag_image(i))
    with open(os.path.join(a.out, 'unit_quad.obj'), 'w') as f:
        f.write(QUAD_OBJ)
    with open(os.path.join(a.out, 'unit_quad.mtl'), 'w') as f:
        f.write('newmtl tag\nKa 1 1 1\nKd 1 1 1\n')
    print(f'{len(a.ids)} tags -> {os.path.abspath(a.out)}')


if __name__ == '__main__':
    main()
