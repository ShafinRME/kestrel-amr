# ADR 0007: Navigation with Nav2 (Smac 2D, Regulated Pure Pursuit, collision monitor)

- **Status:** accepted (2026-12-10)
- **Decision 1: Smac 2D planner + Regulated Pure Pursuit (RPP) controller.** Smac 2D is cost-aware A* on the
  costmap with a built-in smoother; a differential-drive robot that can turn on the spot does not need a
  kinematically feasible (Hybrid-A*) planner. RPP is simple, explainable and is the baseline the custom
  Kestrel Pure Pursuit plugin (Day 8) will be benchmarked against. It slows on tight curves and near
  obstacles and turns in place towards the path heading (`use_rotate_to_heading`).
- **Decision 2: costmaps.** Global: static map + LiDAR obstacle layer + inflation (0.55 m, decay 3.0) in
  `map`. Local: 4 × 4 m rolling window in `odom`, LiDAR obstacles + inflation. Footprint 0.51 × 0.47 m
  (chassis + wheels + ~3 cm). The 2.2 m aisles stay open with ~0.6 m of free corridor in the middle.
- **Decision 3: a collision monitor as the last stage of the velocity chain.**
  `controller / behaviors → cmd_vel_nav → velocity_smoother → cmd_vel_smoothed → collision_monitor →
  /diff_drive_controller/cmd_vel`, all `TwistStamped` (`enable_stamped_cmd_vel: true`). It reads the raw
  scan, independent of planner and costmaps: stop box 0.33 m ahead, slow-down box (40 %) 0.45 m ahead.
- **Decision 4: missions are scored against simulator ground truth.** `nav_check.py` drives to five pick
  stations on five racks (from the world's layout JSON; map frame = world frame since ADR 0006) and checks
  Nav2's result, true position/heading error at the station (≤ 0.15 m, ≤ 12°) and LiDAR contact.
- **Evidence (`day07_nav_test.sh`, headless, 2026-12-13):** 5/5 stations, 41 m in 117 s sim; true position
  error 6.3-12.4 cm (goal tolerance 8 cm), heading 2.4-3.6 deg, AMCL error 1.3-3.2 cm, no contact.
  Before the AMCL retune (run 3): Nav2 succeeded 5/5 but AMCL was off by up to 1.06 m in an aisle.
- **Lessons (all found by the scored run, not by watching RViz):**
  1. `default_server_timeout: 20` (ms) from Nav2's sample config aborted goals whenever the laptop was busy
     ("Timed out while waiting for action server to acknowledge goal request for follow_path"). Now 200 ms.
  2. A slow-down box reaching past the pick-station stand-off (0.55 m from the rack face) multiplied with
     RPP's approach scaling to ~1.5 cm/s; the progress checker then aborted the last metre. Box now 0.45 m.
  3. The ros2_control spawners' default 5 s switch timeout is in *sim* time's controller loop; with Gazebo
     GUI + RViz + Nav2 the sim ran at ~0.15× and activation failed silently: controllers stayed `inactive`,
     Nav2 commanded 0.5 m/s and nothing moved. Spawners now get 60–120 s timeouts.
  4. Starting the localization and navigation lifecycle managers together lost a `map_server`
     state-change reply under load and stalled AMCL. Nav2 now starts `nav_delay` (10 s) later.
  5. Nav2 reported success 5/5 while the robot stood up to 1.06 m from the station: AMCL (Nav2 sample
     sensor model z_hit/z_rand 0.5/0.5, sigma 0.2, 90 beams) slid along a rack aisle. Scoring against
     ground truth, plus a separate AMCL-error column, made it visible. Sharper model: 1.3-3.2 cm.
  6. (found in the user's RViz test, after v0.1) With Gazebo GUI + RViz the sim ran at ~0.1x and wheel
     odometry reached the EKF late; robot_localization dropped the late messages and kept integrating
     the last velocity, so the EKF ran 1.08 m ahead in a 4 m drive (wheels were exact) and AMCL, with the
     motion noise lowered to 0.05, followed it (0.83 m). Fix: `smooth_lagged_data` + 2 s history, EKF
     20 Hz, goal tolerance 5 cm, and `LOAD=1` in the test runs the mission with GUI + RViz. Raising
     AMCL alphas to 0.1 was tried and reverted (10 cm slide in the central aisle). Headless and
     GUI-load both 5/5, 2-11 cm, AMCL <= 5 cm. Headless-only testing hid this: test under the load users actually create.
- **Limits:** the 2D LiDAR plane (0.23 m) cannot see the 15 cm pallets; they are kept out of driving lanes by
  the generator, and the depth camera joins the costmap on Day 8+. In long aisles AMCL's along-aisle error
  can grow because both rack faces look the same along the aisle; the retune fixed it here, but a world
  with longer aisles needs a re-check (or the depth camera / AprilTags as extra landmarks).
