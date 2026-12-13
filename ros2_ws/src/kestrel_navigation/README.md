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
