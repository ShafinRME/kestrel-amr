#!/usr/bin/env python3
"""
Record a robot run to compact JSON for the replay player on the project page (sim only).

    run_recorder.py --out run.json [--title "Job mission"] [--duration 900]

Records, in the map frame (the saved map is aligned to the Gazebo world frame):
  - ground-truth pose (/ground_truth/odom) and the robot's own estimate (map -> base_link TF), 5 Hz
  - LiDAR points (/scan through TF, every 4th beam), 2 Hz
  - the global plan (/plan) whenever it changes, thinned to <= 80 points
  - YOLO detections (/objects/detections) and the mission step and mode (/kestrel/robot_state)
  - the real-time factor (sim seconds per wall second), so a stalled simulator shows in the file
Stops after --duration wall seconds, on Ctrl+C, or when the file /tmp/stop_recorder exists.
"""
import argparse
import json
import math
import os
import time

MODE_NAMES = ['IDLE', 'MANUAL', 'AUTO', 'DOCKING', 'ESTOP', 'FAULT']


def yaw_of(q):
    """Return the yaw of a quaternion with fields x, y, z, w."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def scan_points(ranges, angle_min, angle_inc, pose, step=4, rmax=12.0):
    """Turn every step-th valid beam into map-frame [x, y] pairs (cm precision)."""
    x0, y0, th = pose
    out = []
    for i in range(0, len(ranges), step):
        r = ranges[i]
        if not (math.isfinite(r) and 0.05 < r < rmax):
            continue
        a = th + angle_min + i * angle_inc
        out.append([round(x0 + r * math.cos(a), 2), round(y0 + r * math.sin(a), 2)])
    return out


def thin_path(points, max_points=80):
    """Keep at most max_points of a path, always including the last point."""
    if len(points) <= max_points:
        return [[round(x, 2), round(y, 2)] for x, y in points]
    step = (len(points) - 1) / (max_points - 1)
    idx = sorted({round(i * step) for i in range(max_points)})
    return [[round(points[i][0], 2), round(points[i][1], 2)] for i in idx]


def summarize(frames):
    """Return distance driven by the true pose, sim duration and the slowest real-time factor."""
    dist = 0.0
    for a, b in zip(frames, frames[1:]):
        dist += math.hypot(b['gt'][0] - a['gt'][0], b['gt'][1] - a['gt'][1])
    rtfs = [f['rtf'] for f in frames if f.get('rtf') is not None]
    return {'distance_m': round(dist, 2),
            'sim_s': round(frames[-1]['t'] - frames[0]['t'], 1) if frames else 0.0,
            'min_rtf': round(min(rtfs), 2) if rtfs else None,
            'mean_rtf': round(sum(rtfs) / len(rtfs), 2) if rtfs else None}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--out', required=True)
    ap.add_argument('--title', default='Recorded run')
    ap.add_argument('--duration', type=float, default=900.0, help='wall seconds')
    a = ap.parse_args(argv)

    import rclpy
    from nav_msgs.msg import Odometry, Path
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    import tf2_ros
    from vision_msgs.msg import Detection3DArray
    from kestrel_interfaces.msg import RobotState

    rclpy.init()
    n = rclpy.create_node('run_recorder', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)
    st = {'clk': None, 'gt': None, 'scan': None, 'dets': [], 'mode': 'IDLE', 'step': ''}
    plans, events = [], []

    def on_clock(m):
        st['clk'] = m.clock.sec + m.clock.nanosec * 1e-9

    def on_gt(m):
        p = m.pose.pose
        st['gt'] = [round(p.position.x, 3), round(p.position.y, 3),
                    round(yaw_of(p.orientation), 3)]

    def on_scan(m):
        st['scan'] = m

    def on_plan(m):
        pts = thin_path([(p.pose.position.x, p.pose.position.y) for p in m.poses])
        if pts and (not plans or plans[-1]['pts'] != pts) and st['clk'] is not None:
            plans.append({'t': round(st['clk'], 2), 'pts': pts})

    def on_dets(m):
        out = []
        for d in m.detections:
            if d.results:
                r = d.results[0]
                p = r.pose.pose.position
                out.append([round(p.x, 2), round(p.y, 2), r.hypothesis.class_id,
                            round(r.hypothesis.score, 2)])
        st['dets'] = out
        st['dets_t'] = time.time()

    def on_state(m):
        mode = MODE_NAMES[m.mode] if m.mode < len(MODE_NAMES) else str(m.mode)
        step = m.current_step
        if (mode, step) != (st['mode'], st['step']) and st['clk'] is not None:
            events.append({'t': round(st['clk'], 2), 'mode': mode, 'step': step})
        st['mode'], st['step'] = mode, step

    n.create_subscription(Clock, '/clock', on_clock, 10)
    n.create_subscription(Odometry, '/ground_truth/odom', on_gt, qos_profile_sensor_data)
    n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    n.create_subscription(Path, '/plan', on_plan, 10)
    n.create_subscription(Detection3DArray, '/objects/detections', on_dets, 10)
    n.create_subscription(RobotState, '/kestrel/robot_state', on_state, 10)

    def est_pose():
        try:
            tr = buf.lookup_transform('map', 'base_link', Time()).transform
            return [round(tr.translation.x, 3), round(tr.translation.y, 3),
                    round(yaw_of(tr.rotation), 3)]
        except Exception:  # noqa: BLE001 - TF not ready yet
            return None

    def lidar_pose(stamp):
        try:
            tr = buf.lookup_transform('map', st['scan'].header.frame_id, stamp).transform
            return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        except Exception:  # noqa: BLE001
            return None

    frames = []
    t_wall0 = time.time()
    last_pose = last_scan = 0.0
    prev = None
    print(f'recording to {a.out} ...', flush=True)
    try:
        while time.time() - t_wall0 < a.duration and not os.path.exists('/tmp/stop_recorder'):
            rclpy.spin_once(n, timeout_sec=0.02)
            now = time.time()
            if st['clk'] is None or st['gt'] is None or now - last_pose < 0.2:
                continue
            last_pose = now
            f = {'t': round(st['clk'], 2), 'gt': st['gt'], 'est': est_pose(),
                 'mode': st['mode'], 'step': st['step']}
            if prev is not None:
                f['rtf'] = round((st['clk'] - prev[0]) / max(now - prev[1], 1e-3), 2)
            prev = (st['clk'], now)
            if st['scan'] is not None and now - last_scan >= 0.5:
                pose = lidar_pose(Time.from_msg(st['scan'].header.stamp)) or lidar_pose(Time())
                if pose:
                    s = st['scan']
                    f['scan'] = scan_points(list(s.ranges), s.angle_min, s.angle_increment, pose)
                    last_scan = now
            if st['dets'] and now - st.get('dets_t', 0) < 1.0:
                f['dets'] = st['dets']
            frames.append(f)
            if len(frames) % 150 == 0:
                print(f'  {len(frames)} frames, sim {f["t"]:.0f} s, rtf {f.get("rtf", 0):.2f}',
                      flush=True)
    except KeyboardInterrupt:
        pass
    run = {'title': a.title, 'recorded': time.strftime('%Y-%m-%d %H:%M'),
           'frame': 'map', 'summary': summarize(frames) if frames else {},
           'frames': frames, 'plans': plans, 'events': events}
    with open(a.out, 'w') as fh:
        json.dump(run, fh, separators=(',', ':'))
    print(f'saved {len(frames)} frames, {len(plans)} plans, {len(events)} events: '
          f'{run["summary"]}', flush=True)
    n.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
