#!/usr/bin/env python3
"""
Save the slam_toolbox map: occupancy grid (AMCL / Nav2) and serialized pose graph (resume mapping).

    save_map.py --out <dir>/kestrel_warehouse [--world-offset -8.0 0.0]

slam_toolbox's map frame starts where the robot started. With --world-offset (the spawn x y, spawn
yaw 0) the grid's origin is shifted so the saved map frame equals the Gazebo world frame. Then pick
stations from the layout JSON and Gazebo ground truth can be used directly as map coordinates.
"""
import argparse
import os
import subprocess
import sys

import rclpy
from slam_toolbox.srv import SerializePoseGraph
import yaml


def serialize(path):
    rclpy.init()
    node = rclpy.create_node('save_map')
    client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    if not client.wait_for_service(timeout_sec=10.0):
        node.get_logger().error('slam_toolbox serialize service not available')
        return False
    req = SerializePoseGraph.Request()
    req.filename = path
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
    ok = future.result() is not None and future.result().result == 0
    node.destroy_node()
    rclpy.shutdown()
    return ok


def shift_origin(yaml_path, dx, dy):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    meta['origin'] = [round(meta['origin'][0] + dx, 4), round(meta['origin'][1] + dy, 4),
                      meta['origin'][2]]
    with open(yaml_path, 'w') as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
    return meta


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True, help='path without extension')
    ap.add_argument('--world-offset', nargs=2, type=float, default=None, metavar=('X', 'Y'))
    a = ap.parse_args(argv)
    out = os.path.abspath(a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)

    cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', out,
           '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0']
    if subprocess.run(cmd).returncode != 0:
        print('map_saver_cli failed')
        return 1
    if a.world_offset:
        meta = shift_origin(out + '.yaml', *a.world_offset)
        print(f'map frame aligned to world: origin {meta["origin"]}')
    if not serialize(out):
        print('pose graph serialization failed')
        return 1
    print(f'saved {out}.yaml/.pgm and {out}.posegraph/.data')
    return 0


if __name__ == '__main__':
    sys.exit(main())
