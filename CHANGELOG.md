# Changelog

## [1.0.0] - 2026-12-19 "Platform (simulation)"

### Added (Day 16)
- README landing page: demo GIFs rendered from recorded runs (`showcase/tools/make_demo_gif.py`), results table, quick start.
- Scope note: the hardware bench and the live Mission Control app moved to the next milestone; v1.0 is the complete simulation platform.

### Fixed (Day 16)
- **Nav2 shut itself down on a busy laptop** (the "D2-S stall" since Day 11; user benchmark 12/50): the lifecycle
  watchdog (bonds) checks sim-time heartbeats on wall time. Bonds off in simulation (`bond_timeout: 0`). Freeze test
  (Gazebo paused 25 s mid-leg): 0/3 -> 3/3. Benchmark under the same heavy load: **50/50**. ADR 0015.
- `benchmark.py` stops with `NAV2 DOWN` on the first rejected goal; the benchmark script logs system load.

## [0.5.0] - 2026-12-17 "Autonomy"

### Added (Day 15)
- **Navigation benchmark** `benchmark.py`: 50 seeded random goals on free floor, scored on ground truth.
  **50/50 (100 %), 0 collisions, 554 m**, stop error median 4.0 cm (p95 6.9 cm). `docs/BENCHMARK.md`, ADR 0014.
- Benchmark section on the project page (goal map, stats, error histogram).

### Fixed (Day 15)
- bt_navigator `default_server_timeout` 200 ms -> 2 s: a ~0.5 s simulator pause aborted 1 of 50 goals.

### Added (Day 14)
- **Live project page** https://shafinrme.github.io/kestrel-amr/ (`showcase/`, GitHub Pages workflow).
- `run_recorder.py` and a replay player on the page: two real recorded runs (7-step job mission, 5-shelf tour).

## Earlier (Days 8-13, released in 0.5.0)

### Added (Day 13)
- **Mission manager** (`kestrel_mission`): `/kestrel/execute_mission` runs GOTO / DOCK / UNDOCK / VERIFY_ITEM /
  WAIT missions with up-front validation, per-step feedback and ETA, cancel, latched ESTOP via
  `/kestrel/set_mode`, and `/kestrel/robot_state`. `send_mission.py` CLI. Starts with bringup.
- `mission_check.py`: 5/5 (typo, 7-step job with dock, missing item, cancel, ESTOP). ADR 0013.

### Fixed (Day 13)
- EKF ran 9-21 % ahead of the wheels under full camera + YOLO load (robot stopped 2 m short of a shelf):
  wheel odometry x, y now fused too; EKF error <= 3 cm over a 9 m drive.
- object_detector timed inference with sim time (logged 0.0 ms).

### Added (Day 12)
- **Box and pallet detection:** synthetic randomized worlds + depth-verified auto-labeller (750 images),
  YOLO11n fine-tuned on CPU (held-out world: mAP50 0.978), exported to ONNX. `object_detector` runs it with
  ONNX Runtime (29 ms/frame) and publishes `/objects/detections` with map positions from depth.
  `detection_check.py`: recall 1.00, precision 1.00, 1 cm error in the normal warehouse. ADR 0012.
- `kestrel_perception/ml/` is AGPL-3.0 (Ultralytics); the rest of the repo stays MIT.
- Test tools: wall-clock stall guard in nav/zone checks.

### Added (Day 11)
- **Precise docking:** `kestrel_interfaces/Dock` action and `dock_server` (`/kestrel/dock`): Nav2 staging,
  visual servo on tag 5 (new, on the dock face) to a pre-dock pose with a two-mode go-to-pose law, blind final
  approach on odometry, undock; LiDAR corridor check while Nav2 is idle. Starts with perception.
- `dock_check.py`: 4/4 trials, gap 0.9-2.2 cm, lateral <= 0.3 cm, yaw <= 0.4 deg. 13 new tests. ADR 0011.

### Added (Day 10)
- **AprilTags** (36h11) in the generated world: tag 0 above the dock, tags 1-4 on rack ends (textured OBJ
  quads, `make_apriltag_textures.py`); world/map otherwise unchanged.
- `kestrel_perception`: `apriltag_ros` on the front camera + `tag_localizer` (robot pose on the map from
  known tags -> `/tag_pose`, size-scaled range limit). Starts with bringup when the camera is on; RViz arrow.
- `tag_check.py`: 7 viewpoints scored on ground truth: 0.7-3.4 cm, <= 0.8 deg, 100 % of frames; the
  out-of-range tag is correctly ignored. 13 new tests. ADR 0010.

### Fixed (Day 10)
- Gazebo could not resolve `model://kestrel_gazebo/...` (per-package install prefixes).

### Added (Day 9)
- **Keepout and speed zones** with Nav2 costmap filters, defined in `kestrel_navigation/config/zones.yaml`:
  the world's wet-floor spill is a keepout (lethal core incl. robot radius + graded band), picking aisles 60 %,
  dock approach 40 %. `tools/make_zone_masks.py` generates map-aligned raw-mode masks (7 tests, incl. a
  stale-mask check). Mask + filter-info servers in `navigation.launch.py` (`zones:=true|false`, also in
  bringup). RViz shows both zones.
- `zone_check.py`: detour, refused goal, aisle and dock speed limits scored on ground truth (3 tests).
  Result 4/4; 5-shelf mission 5/5 (146 s with the slower aisles). ADR 0009.

### Fixed (Day 9)
- Test scripts wait for `diff_drive_controller` to be active (up to 5 min) before driving.

### Added (Day 8)
- `kestrel_controller`: **Kestrel Pure Pursuit**, our C++ Nav2 controller plugin (`nav2_core::Controller`):
  adaptive lookahead with exact circle-path carrot, turn / obstacle / goal-approach slow-downs, braking-limited
  turns on the spot, footprint collision check 1 s ahead, live-tunable parameters, debug topics
  (`/lookahead_point`, `/local_plan`, `/kestrel_pp_mode`). ROS-free control law with 16 gtests.
- Default `FollowPath` controller; `controller:=rpp` (bringup or navigation launch) swaps in Nav2 RPP from
  `config/controller_rpp.yaml` for comparison.
- Result, 5-shelf mission: 5/5 headless (102 s vs RPP 117 s) and under GUI load (116 s), 4-13 cm. ADR 0008.

### Fixed (Day 7, after v0.1)
- EKF ran ahead of the wheels (1.08 m in 4 m) when the sim was slowed by the Gazebo GUI + RViz: late wheel
  odometry was dropped. `smooth_lagged_data: true`, `history_length: 2.0`, 20 Hz. Goal tolerance 8 -> 5 cm so
  AMCL error fits the 15 cm budget. Verified headless and under GUI load: both 5/5, 2-11 cm, AMCL <= 5 cm.

## [0.1.0] - 2026-12-13 "First steps"

### Added (Day 7)
- `kestrel_navigation`: Nav2 configuration (`nav2_params.yaml`) and `navigation.launch.py`: Smac 2D planner,
  Regulated Pure Pursuit controller, behaviors, BT navigator, waypoint follower, velocity smoother and a
  collision monitor on the raw scan (stop / slow-down boxes). Global costmap static + obstacle + inflation,
  local 4 x 4 m rolling costmap. `TwistStamped` end to end into `diff_drive_controller`.
- Bringup starts Nav2 by default (`nav:=true`, `nav_delay:=10`); RViz shows costmaps, plans, footprint,
  collision boxes and the Navigation 2 panel; goals with **2D Goal Pose**.
- `nav_check.py`: 5 pick stations on 5 racks scored against ground truth (result, position, heading,
  AMCL error, LiDAR contact) + 7 unit tests. Result: 5/5, position 6-12 cm, AMCL 1-3 cm, no contact.
- ADR 0007.

### Fixed (Day 7)
- ros2_control spawners timed out (5 s) when the sim ran at ~0.15x with GUI + RViz + Nav2: controllers stayed
  inactive and the robot ignored every command. Spawners now get 60-120 s timeouts.
- Nav2 goals aborted under load (BT `default_server_timeout` 20 ms -> 200 ms).
- Final approach to pick stations stalled (slow-down box beyond the station stand-off) -> progress checker abort.
- Localization and navigation lifecycle bringup at the same moment lost a `map_server` reply; Nav2 now starts later.
- AMCL slid up to 1 m along rack aisles; sharper sensor model (sigma 0.1, z_hit 0.8, 180 beams) and lower
  motion noise: 1-3 cm at the stations.

### Added (Day 6, 2026-12-03)
- `kestrel_bringup/bringup.launch.py`: `mode:=sim|hw|replay`, `slam:=true|false`, `world:=kestrel_warehouse|seed_N|<file>`; RViz top-down map view with AMCL particles.
- slam_toolbox online-async mapping, `save_map.py` (grid + pose graph, map aligned to the world frame), saved warehouse map.
- Nav2 AMCL with map_server and lifecycle manager; initial pose from launch arguments; global localization.
- `imu_bias_estimator.py`: gyro bias removal by zero-velocity update, in front of the EKF.
- `map_tour.py` (repeatable mapping route from the layout JSON), `amcl_check.py` (RMSE vs time-matched ground truth, global localization). ADR 0006.
- `camera:=false` launch argument to skip RGB-D rendering.

### Fixed (Day 6)
- Generator placed clutter in driving lanes and cross aisles; the mapping tour pushed a pallet 3 m. Clutter now stays in the staging area (route-clear test over 20 seeds).
- EKF heading drifted 4° in 73 m from gyro bias; now 1.4°.

### Added (Day 5, 2026-12-03)
- `kestrel_localization`: robot_localization EKF (wheel odometry + IMU gyro) → `/odometry/filtered`, TF `odom → base_footprint`.
- Procedural warehouse generator (`generate_warehouse.py`): seeded, racks with pick stations, pillars, clutter, wet-floor patch, dock; writes SDF + layout JSON. 48 unit tests.
- Default world is now the generated `kestrel_warehouse` (seed 7); the test bay stays available.
- `ekf_check.py`: scores wheels vs EKF against ground truth on dry and wet floor. ADR 0005.

### Changed (Day 5)
- `diff_drive_controller` no longer publishes TF (`enable_odom_tf: false`); the EKF owns `odom → base_footprint`.

### Added (Day 4, 2026-12-03)
- Gazebo Harmonic simulation: `kestrel_gazebo/launch/sim.launch.py` (GUI or headless), `kestrel_test_bay` world, ros_gz bridge config, RViz sim view.
- Simulated sensors: 360° gpu_lidar (`/scan`), IMU with noise and bias (`/imu`), RGB-D camera (`/camera/*`), ground-truth odometry (`/ground_truth/odom`).
- ros2_control through `gz_ros2_control`: `joint_state_broadcaster` + `diff_drive_controller` with velocity/acceleration limits and a command timeout.
- `drive_check.py`: automated manoeuvre comparing command, ground truth and wheel odometry.
- URDF tests for the `sim:=true` model; ADR 0004.

### Fixed (Day 4)
- Wheels turned 10% more than odometry believed (cylinder rim contact); sphere wheel collisions bring heading error from 14° to 0.005°.
- Resource folders added after the first CMake configure were never installed; packages now re-configure when a folder is added.

### Added (Day 3, 2026-12-03)
- Monorepo layout with 12 ROS 2 packages (`ros2_ws/src`).
- `kestrel_interfaces`: `RobotState`, `Mission`, `MissionStep` messages; `SetMode` service; `ExecuteMission` action.
- `kestrel_description`: Kestrel URDF/xacro (0.45 × 0.35 m differential drive, lift deck, LiDAR, IMU, RGB-D frames), RViz config, display launch, URDF tests.
- CI on GitHub Actions (`ros:jazzy`): rosdep, colcon build, colcon test, Docker image build and smoke test.
- Development Docker image and VS Code dev container (WSLg GUI passthrough).
- Architecture document, ADRs 0001–0003, contributing guide.
