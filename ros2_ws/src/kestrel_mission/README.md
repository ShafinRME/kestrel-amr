# kestrel_mission

Runs warehouse missions: one action call for a whole job. Starts with bringup.

```
ros2 run kestrel_mission send_mission.py "GOTO A1-N; WAIT 2; GOTO inspect_box_4; VERIFY_ITEM box; DOCK dock_A; UNDOCK"
ros2 run kestrel_mission send_mission.py --cancel-after 10 "GOTO D2-S"
ros2 service call /kestrel/set_mode kestrel_interfaces/srv/SetMode "{mode: 4}"   # ESTOP (latched)
ros2 service call /kestrel/set_mode kestrel_interfaces/srv/SetMode "{mode: 0}"   # IDLE clears it
ros2 topic echo /kestrel/robot_state
```

| Step | Does |
|---|---|
| `GOTO <station>` | Nav2 to a rack face (A1-N ... D2-S), `staging`, or a spot in `config/stations.yaml`; one retry |
| `DOCK dock_A` / `UNDOCK` | precise docking via `/kestrel/dock` |
| `VERIFY_ITEM box\|pallet` | YOLO must see the class within 3.5 m in at least half of 2 s of frames |
| `WAIT <s>` | wait (loading), cancelable |

The whole mission is validated before the robot moves. Logic without ROS: `scripts/mission_core.py`
(tested). Scored check: `scripts/day13_mission_test.sh`. Design: [ADR 0013](../../../docs/adr/0013-mission-manager.md).
