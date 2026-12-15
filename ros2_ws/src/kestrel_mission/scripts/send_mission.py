#!/usr/bin/env python3
"""
Send a mission to the mission manager and print its progress.

    ros2 run kestrel_mission send_mission.py "GOTO A1-N; WAIT 3; GOTO B2-S; DOCK dock_A"
    ros2 run kestrel_mission send_mission.py --name "Pick B2" --cancel-after 10 "GOTO D2-S"

Steps: GOTO <station>, DOCK dock_A, UNDOCK, WAIT <seconds>, VERIFY_ITEM <box|pallet>.
Exit code 0 if the mission completed.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mission_core as mc  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('steps')
    ap.add_argument('--name', default='')
    ap.add_argument('--cancel-after', type=float, default=0.0, help='wall seconds, 0 = never')
    a = ap.parse_args(argv)
    steps = mc.parse_steps(a.steps)

    from kestrel_interfaces.action import ExecuteMission
    from kestrel_interfaces.msg import Mission, MissionStep
    import rclpy
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node('send_mission')
    client = ActionClient(node, ExecuteMission, '/kestrel/execute_mission')
    if not client.wait_for_server(timeout_sec=30.0):
        print('mission manager not available')
        return 2
    goal = ExecuteMission.Goal()
    goal.mission = Mission(id=time.strftime('M-%Y%m%d-%H%M%S'), name=a.name or a.steps,
                           priority=Mission.PRIORITY_NORMAL)
    goal.mission.steps = [MissionStep(type=s['type'], target=s['target'],
                                      expected_class=s['expected_class'],
                                      wait_s=float(s['wait_s'])) for s in steps]

    def on_fb(msg):
        f = msg.feedback
        print(f'  [{f.current_step_index + 1}/{len(steps)}] {f.current_step_label:22} '
              f'{f.progress * 100:3.0f} %  eta {f.eta_s:5.0f} s', flush=True)

    fut = client.send_goal_async(goal, feedback_callback=on_fb)
    rclpy.spin_until_future_complete(node, fut)
    gh = fut.result()
    if not gh.accepted:
        print('mission REJECTED (another mission running, or ESTOP latched)')
        return 1
    print(f'mission {goal.mission.id} accepted: {len(steps)} steps')
    res = gh.get_result_async()
    t0 = time.time()
    while not res.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if a.cancel_after and time.time() - t0 > a.cancel_after:
            print('canceling ...')
            gh.cancel_goal_async()
            a.cancel_after = 0.0
    r = res.result().result
    print(f'result: {"SUCCESS" if r.success else "FAILED"}: {r.message} '
          f'({r.steps_completed}/{len(steps)} steps, {r.total_time_s:.1f} s)')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if r.success else 1


if __name__ == '__main__':
    sys.exit(main())
