<div align="center">

# 🦅 Kestrel AMR

**An autonomous warehouse robot built from scratch on ROS 2 Jazzy and Gazebo: localization, navigation with a custom C++ controller,
AprilTag docking, YOLO perception and a mission manager. Every result is measured against simulator ground truth.**

### ▶ [Live project page: watch recorded runs, results and architecture](https://shafinrme.github.io/kestrel-amr/) (no ROS needed)

[![ci](https://github.com/ShafinRME/kestrel-amr/actions/workflows/ci.yml/badge.svg)](https://github.com/ShafinRME/kestrel-amr/actions/workflows/ci.yml)
[![release](https://img.shields.io/github/v/release/ShafinRME/kestrel-amr?color=22d3ee)](https://github.com/ShafinRME/kestrel-amr/releases)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22d3ee)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-f59e0b)
![License: MIT](https://img.shields.io/badge/license-MIT-a78bfa)

<img src="docs/images/demo_job.gif" width="720" alt="Recorded run: the robot drives to a shelf, YOLO detects boxes, then it docks at the charger">

<sub>A real recorded run, rendered from the robot's logs (×8 speed): filled robot = ground truth, outline = the robot's own estimate,
purple = Nav2 plan, cyan dots = LiDAR, pink = YOLO detections.</sub>

</div>

## Results

| What | Result | How it is measured |
|---|---|---|
| **Navigation benchmark** | **50/50 random goals (100 %), 0 collisions, 553 m**; stop error median 4.2 cm, p95 7.3 cm | [`benchmark.py`](ros2_ws/src/kestrel_gazebo/tools/benchmark.py): 50 seeded random poses, ground truth · [report](docs/BENCHMARK.md) |
| Full job mission | 7/7 steps in 168 s: 3 stops 1.8–3.9 cm, shelf check, dock, undock | `mission_check.py` (5/5 scenarios incl. cancel and latched E-stop) |
| Precise docking | gap 0.9–2.2 cm, lateral ≤ 0.3 cm, heading ≤ 0.4°, 4/4 | `dock_check.py`, AprilTag visual servoing |
| YOLO box/pallet detection | held-out mAP50 **0.978**; live recall 1.00, precision 1.00, 1 cm position error | trained only on auto-labelled synthetic images, ONNX Runtime on CPU |
| Localization | AMCL RMSE 4.6 cm; global localization 3.8 s; EKF 0.26° heading on a 0.02-friction spill (wheels: 13.4°) | `amcl_check.py`, `ekf_check.py` |
| Own C++ controller | 5-shelf route in 102 s vs 117 s for Nav2's Regulated Pure Pursuit | `nav_check.py`, same route, same tolerances |

<img src="docs/images/demo_tour.gif" width="560" alt="Recorded five-shelf navigation tour">

## What's inside

| Layer | Built here | Uses |
|---|---|---|
| Missions | `mission_manager` (`ExecuteMission` action: GOTO, DOCK, UNDOCK, VERIFY_ITEM, WAIT; validation before moving; latched E-stop; `RobotState`) | rclpy actions |
| Navigation | **Kestrel Pure Pursuit** Nav2 controller plugin (C++), keepout + speed zones from one YAML, `dock_server` (polar go-to-pose law) | Nav2, Smac 2D, collision monitor, costmap filters |
| Perception | synthetic dataset generator + depth-verified auto-labeller, YOLO11n → ONNX detector node with 3D positions, tag localizer | apriltag_ros, ONNX Runtime, Ultralytics (training) |
| Localization | IMU bias estimator (ZUPT), map aligned to the world frame | robot_localization EKF, slam_toolbox, AMCL |
| Robot & sim | URDF/xacro (LiDAR, IMU, RGB-D), seeded warehouse generator, ground-truth check scripts, run recorder | Gazebo Harmonic, ros2_control |
| Tooling | GitHub Actions CI (build + ~190 unit tests (pytest, gtest) + ~140 lint checks), Docker image, GitHub Pages site with a replay player | |

Design decisions with the trade-offs and the failures behind them: [15 ADRs](docs/adr/). Two good ones:
[ADR 0013](docs/adr/0013-mission-manager.md) (an EKF that ran 21 % ahead under CPU load) and
[ADR 0015](docs/adr/0015-sim-freeze-lifecycle-bonds.md) (Nav2's watchdog shutting down a healthy robot).

## Quick start

**Native (Ubuntu 24.04 + ROS 2 Jazzy):**
```bash
git clone https://github.com/ShafinRME/kestrel-amr.git && cd kestrel-amr/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch kestrel_bringup bringup.launch.py              # Gazebo + localization + Nav2 + missions + RViz
ros2 run kestrel_mission send_mission.py "GOTO A1-N; WAIT 2; GOTO inspect_box_4; VERIFY_ITEM box; DOCK dock_A"
```

**Scored checks (headless):**
```bash
L=$(ros2 pkg prefix kestrel_gazebo)/share/kestrel_gazebo/worlds/kestrel_warehouse.layout.json
ros2 launch kestrel_bringup bringup.launch.py gui:=false rviz:=false camera:=false &
ros2 run kestrel_gazebo nav_check.py --layout $L          # 5 pick stations
ros2 run kestrel_gazebo benchmark.py --layout $L --goals 50   # random-goal benchmark
```

**Docker** (build + tools; the simulation needs a GPU on the host):
```bash
docker build -f docker/Dockerfile -t kestrel-amr .
docker run -it --rm kestrel-amr ros2 interface show kestrel_interfaces/action/ExecuteMission
```

**Tests:** `colcon test && colcon test-result --verbose` (CI runs them on every pull request).

## Repository layout

```
ros2_ws/src/
  kestrel_interfaces/    RobotState, Mission, MissionStep · SetMode · ExecuteMission, Dock actions
  kestrel_description/   URDF/xacro model and sensors
  kestrel_gazebo/        warehouse generator, worlds, check scripts, benchmark, run recorder
  kestrel_control/       ros2_control diff drive
  kestrel_localization/  EKF, SLAM, AMCL, IMU bias estimator
  kestrel_navigation/    Nav2 parameters, zone masks
  kestrel_controller/    Kestrel Pure Pursuit (C++ Nav2 controller plugin)
  kestrel_perception/    AprilTags, dock server, YOLO detector, ml/ (training, AGPL-3.0)
  kestrel_mission/       mission manager, send_mission CLI
  kestrel_bringup/       top-level launch
  kestrel_benchmark/, kestrel_hw/   placeholders for the hardware phase
showcase/   project page (GitHub Pages) + replay data    docs/   architecture, ADRs, benchmark report
docker/     development image                            .github/  CI and Pages workflows
```

## Status and roadmap

- ✅ **v0.1** (Day 7): robot, sensors, EKF, SLAM, AMCL, Nav2
- ✅ **v0.5** (Day 15): own controller, zones, AprilTags, docking, YOLO, mission manager, benchmark, live page
- ✅ **v1.0** (Day 16): simulation platform complete; recorded-run replays; Nav2 robust to simulator stalls
- ⏭ Next: ESP32 + micro-ROS hardware bench (real IMU, encoder motor), live Mission Control web app over foxglove_bridge, moving obstacles in the benchmark

Day-by-day log: [CHANGELOG](CHANGELOG.md).

## Author
**Md. Shafin Ahmed**, MSc in Robotics & Mechatronics Engineering, University of Dhaka.
[Portfolio](https://ahmedshafin.vercel.app/) · [LinkedIn](https://www.linkedin.com/in/mdshafinahmed/) · Related: [AMR Navigation Simulator](https://amr-nav-sim.vercel.app/) · [Mechatronics Drive Lab](https://mechatronics-drive-lab.vercel.app/)

Code: MIT License. `ros2_ws/src/kestrel_perception/ml/` is AGPL-3.0 (Ultralytics).
