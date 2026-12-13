# kestrel_controller

**Kestrel Pure Pursuit**: our own C++ path-following controller, loaded by Nav2's
`controller_server` as a plugin (`nav2_core::Controller`, via pluginlib). It is the default
`FollowPath` controller; `controller:=rpp` swaps in Nav2's Regulated Pure Pursuit for comparison.

```
ros2 launch kestrel_bringup bringup.launch.py                   # Kestrel Pure Pursuit
ros2 launch kestrel_bringup bringup.launch.py controller:=rpp   # Nav2 RPP
```

## How it steers

Every control cycle (20 Hz):

1. **Prune and transform.** Drop the plan poses the robot has passed (closest pose within the
   next 10 m), then transform the next ~3 m of plan into the robot frame (x forward, y left).
2. **Carrot.** Lookahead distance `L = clamp(speed * lookahead_time, min, max)`. The carrot is
   the exact point where the circle of radius `L` around the robot leaves the path (circle-segment
   intersection, not the nearest sample), or the goal if the whole path is inside the circle.
3. **Turn on the spot** if the carrot is more than `rotate_to_heading_min_angle` off the heading
   (differential drive: better than a wide arc in a 2.2 m aisle). `w = gain * error`, clipped to
   the max rate and to `sqrt(2 * accel * |error|)` so it brakes before overshooting.
4. **Arc.** Otherwise drive the circle through the carrot: curvature `k = 2y / L^2`, `w = v * k`.
   Speed `v` starts at `desired_linear_vel` (or the speed-limit zone's value) and is reduced by:
   - **turns**: turning radius `1/|k|` below `regulated_linear_scaling_min_radius` scales `v` down
   - **obstacles**: distance to the nearest obstacle, recovered by inverting the inflation-layer
     cost, below `cost_scaling_dist` scales `v` down
   - **goal approach**: within `approach_velocity_scaling_dist` of the goal `v` falls linearly,
     floored at `min_approach_linear_velocity`

   If `w` would exceed the max turn rate, `v` is reduced instead so the robot stays on the arc.
5. **Goal.** Once the goal is within the goal checker's xy tolerance the controller latches into
   turning on the spot to the goal heading (latched so localization jitter cannot restart it).
6. **Collision check.** The command is simulated `collision_horizon` seconds ahead with the robot
   footprint on the local costmap (for turns on the spot: the swept angle). If the footprint would
   touch a lethal cell the controller throws `NoValidControl` and Nav2's recoveries take over.

## Code layout

| File | What |
|---|---|
| `include/.../pure_pursuit_core.hpp`, `src/pure_pursuit_core.cpp` | the control law, no ROS types (unit-tested) |
| `include/.../kestrel_pure_pursuit.hpp`, `src/kestrel_pure_pursuit.cpp` | the Nav2 plugin: TF, plan pruning, costmap, collision check, parameters |
| `kestrel_controller_plugin.xml` | pluginlib registration |
| `test/test_pure_pursuit_core.cpp` | 16 gtests: lookahead, carrot geometry, curvature, slow-downs, turn on the spot, goal behaviour |

## Parameters (`FollowPath.*` in `kestrel_navigation/config/nav2_params.yaml`)

All can be changed live, e.g. `ros2 param set /controller_server FollowPath.desired_linear_vel 0.3`.

| Parameter | Default | Meaning |
|---|---|---|
| `desired_linear_vel` | 0.5 m/s | cruise speed |
| `lookahead_time` / `min_lookahead_dist` / `max_lookahead_dist` | 1.5 s / 0.3 / 0.9 m | adaptive lookahead |
| `regulated_linear_scaling_min_radius` / `_min_speed` | 0.9 m / 0.25 m/s | turn slow-down |
| `approach_velocity_scaling_dist` / `min_approach_linear_velocity` | 0.6 m / 0.08 m/s | goal approach |
| `rotate_to_heading_min_angle` / `rotate_to_heading_angular_vel` | 0.6 rad / 1.2 rad/s | turn on the spot |
| `rotate_gain` / `max_angular_accel` | 2.5 /s / 2.5 rad/s² | turn-on-the-spot response and braking |
| `collision_horizon` | 1.0 s | footprint check ahead |
| `cost_scaling_dist` / `inflation_cost_scaling_factor` | 0.4 m / 3.0 | obstacle slow-down (factor must match the inflation layer) |
| `transform_tolerance` | 0.2 s | max TF age |

## Debug topics

`/lookahead_point` (PointStamped, robot frame), `/local_plan` (Path, robot frame),
`/kestrel_pp_mode` (String: `track`, `rotate_to_path`, `rotate_to_goal`, on change).

Design notes and the comparison with RPP: [ADR 0008](../../../docs/adr/0008-kestrel-pure-pursuit.md).
