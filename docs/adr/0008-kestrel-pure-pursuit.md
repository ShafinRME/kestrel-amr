# ADR 0008: Kestrel Pure Pursuit, our own Nav2 controller

- **Status:** accepted (Day 8, 2026-12-13)
- **Context:** Day 7 drove with Nav2's Regulated Pure Pursuit (RPP). A robotics role needs proof that
  we can write and test the control layer ourselves, not only configure it. The controller must plug
  into the existing Nav2 stack (planner, BT, velocity smoother, collision monitor) unchanged.

## Decisions

1. **A `nav2_core::Controller` plugin, not a separate node.** Nav2 already owns the control loop,
   goal and progress checkers and recoveries; a plugin gets all of that and stays swappable
   (`controller:=kestrel|rpp`). Loaded by pluginlib from `kestrel_controller_plugin.xml`.
2. **Pure pursuit with regulation, written from scratch.** Same family as RPP because it suits a
   differential-drive robot in aisles: geometric, few parameters, easy to reason about.
   - adaptive lookahead `clamp(v * 1.5 s, 0.3, 0.9 m)`, carrot from an exact circle-segment
     intersection
   - speed reduced on turns (radius < 0.9 m), near obstacles (distance recovered by inverting the
     inflation cost, < 0.4 m) and in the last 0.6 m before the goal (floor 0.08 m/s)
   - turn on the spot when the carrot is > 0.6 rad off, braking-limited `w <= sqrt(2 a |err|)`
   - if `w` saturates, reduce `v` to stay on the same arc
   - footprint simulated 1 s ahead on the local costmap; `NoValidControl` if it would hit
3. **The control law has no ROS types** (`pure_pursuit_core`), so 16 gtests cover the geometry and
   regulation without a simulator. The plugin only does TF, plan pruning, costmap and parameters.
4. **Live-tunable parameters** through one key -> field table shared by load and the
   `on_set_parameters` callback, validated on a copy and swapped atomically.

## Evidence (5-shelf mission, `day07_nav_test.sh`, 41 m)

| Controller | Setup | Result | Mission sim time | Position error | Closest to racks |
|---|---|---|---|---|---|
| Kestrel PP | headless | 5/5 | **102 s** | 4.5-13 cm | 0.39-0.40 m |
| Kestrel PP | GUI + RViz load | 5/5 | 116 s | 4.4-12 cm | 0.34-0.40 m |
| Nav2 RPP | headless | 5/5 | 117 s | 2.8-11 cm | 0.38-0.39 m |

Kestrel PP finishes the mission ~13 % faster than RPP (it holds cruise speed longer because the
turn slow-down uses the arc to the carrot only) at the same safety margin; RPP parks slightly
more precisely. Both are within the 15 cm mission budget, whose largest part is AMCL error.

## Lessons

1. **A goal latch needs a margin.** First version latched "at goal, turn to heading" as soon as the
   estimated distance was inside the goal checker's 5 cm. Under GUI load localization wobbles by a
   cm: the controller latched, finished turning and stood still while the goal checker still saw
   5.1 cm and waited. The progress checker aborted after 20 s on 4 of 5 legs (mission 193 s).
   A recorder in the goal frame (`scripts/tools/goal_recorder.py`) showed latching at a true 8-11 cm.
   Fix: latch at 80 % of the tolerance and unlatch to creep closer if the turn is done but we are
   outside it. Mission under load 193 s -> 116 s, no aborts.
2. **Near the goal the carrot's bearing is noise.** With the carrot a few cm away, a 1 cm position
   error swings its bearing by tens of degrees; turning on the spot for it makes the robot spin.
   Only turn on the spot for the carrot if it is >= half the minimum lookahead away or behind.
3. **Test the geometry, not the plumbing.** Splitting the law from the plugin made every bug in
   the carrot and regulation math show up in a 0.1 s gtest instead of a 20 min mission.

## Limits / next

- No reversing (not needed in this warehouse). No dynamic-obstacle prediction: the costmap and the
  collision monitor handle people and carts.
- Day 14 benchmark: randomized missions, Kestrel PP vs RPP vs MPPI, success rate and timing.
