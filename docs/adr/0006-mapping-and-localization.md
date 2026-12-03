# ADR 0006: Mapping and localization (slam_toolbox, AMCL, gyro bias removal)

- **Status:** accepted (2026-12-03)
- **Decision 1: slam_toolbox (graph SLAM) to build maps, Nav2 AMCL (particle filter) to localize.**
  Graph SLAM keeps every scan as a node and re-optimizes the whole trajectory when it recognises a place,
  which suits building a map once. AMCL is light and robust for daily operation on a fixed map, and it can
  solve global localization (no initial pose). Both publish only `map → odom`: the EKF keeps `odom → base`.
- **Decision 2: saved maps are aligned with the Gazebo world frame.** `save_map.py --world-offset` shifts the
  grid origin by the spawn pose, so layout JSON pick stations and ground truth are directly map coordinates.
- **Decision 3: remove gyro bias with a zero-velocity update** (`imu_bias_estimator.py`). While the wheels
  report standstill, the gyro's output is pure bias; its running mean is subtracted before the EKF.
- **Evidence (headless, `day06_build_map.sh`, `day06_sim_test.sh`):**
  | | before | after |
  |---|---|---|
  | EKF after the 73 m mapping tour | 3.50 m, 4.1° | 0.20 m, 1.4° |
  | SLAM pose at the end of the tour | | 0.041 m, 0.03° |
  | AMCL tracking RMSE (2 × 2 m loop) | | 0.046 m (max 0.086 m, heading < 0.8°) |
  | AMCL global localization | | converged in 3.8 s sim, final error 0.030 m |
- **Lessons:** (1) The first 3.5 m EKF error was not only gyro bias: the generator had put a pallet in a driving
  lane and the tour pushed it 3 m. Wheels slipped, the EKF could not see it, SLAM still held 5–22 cm.
  Clutter is now restricted to the staging area and a test sweeps the robot along the tour for 20 seeds.
  (2) Scoring AMCL against the *latest* ground truth added ~5 cm of artificial error (AMCL's pose belongs to
  the scan time, ~0.1 s earlier); truth is now interpolated at the pose timestamp.
  (3) Launch arguments are shared with included launch files: an empty `map` default in bringup erased
  the localization launch's own default. Bringup now always passes the map path.
- **Limits:** a 2D LiDAR at 0.23 m cannot see objects lower than that (the 15 cm pallet is missing from the
  map); the depth camera covers them on Day 8. Loop closure was not verified separately from the logs.
