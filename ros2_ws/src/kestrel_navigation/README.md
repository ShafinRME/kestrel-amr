# kestrel_navigation

Nav2 configuration for Kestrel (ROS 2 Jazzy, Nav2 1.3).

- `config/nav2_params.yaml`: Smac 2D planner, Regulated Pure Pursuit, behaviors, BT navigator, velocity
  smoother, collision monitor, costmaps (global: static + obstacle + inflation; local: 4 x 4 m rolling).
- `launch/navigation.launch.py`: starts the Nav2 servers and their lifecycle manager
  (`use_sim_time`, `params`, `log_level`). Normally started by `kestrel_bringup/bringup.launch.py`.

Velocity chain (all `geometry_msgs/TwistStamped`):
`controller_server / behavior_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed ->
collision_monitor -> /diff_drive_controller/cmd_vel`

Scored check: `kestrel_gazebo/tools/nav_check.py` (5 pick stations, ground truth). Design notes:
[ADR 0007](../../../docs/adr/0007-navigation-nav2.md).

**Status:** Day 7 (Nav2 + RPP). Day 8: the custom Kestrel Pure Pursuit controller plugin; Day 9: keepout and
speed zones.

## Zones (Day 9)

Keepout and speed zones live in [`config/zones.yaml`](config/zones.yaml). After editing it:

```
python3 ros2_ws/src/kestrel_navigation/tools/make_zone_masks.py   # rewrites maps/*_mask.*
```

| Zone | Rule |
|---|---|
| spill (world `wet_patch`) | keepout: lethal core = spill + 0.45 m (robot radius + 10 cm), 0.6 m graded band |
| picking aisles | 60 % speed |
| dock approach | 40 % speed |

The keepout filter is in the global costmap (planner), the speed filter in the local costmap
(5 Hz, so the limit applies within ~0.1 m of entering a zone). `zones:=false` turns them off.
Scored check: `scripts/day09_zone_test.sh` / `zone_check.py`. Design: [ADR 0009](../../../docs/adr/0009-keepout-and-speed-zones.md).
