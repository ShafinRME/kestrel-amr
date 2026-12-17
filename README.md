<div align="center">

# 🦅 Kestrel AMR

**▶ Live project page: [shafinrme.github.io/kestrel-amr](https://shafinrme.github.io/kestrel-amr/)** (results, architecture, build log; no ROS needed)

**An open-source autonomous warehouse robot on ROS 2: simulation, localization, navigation, docking, perception and missions, every result measured against ground truth.** Hardware bench and live mission-control app are on the roadmap.

[![ci](https://github.com/ShafinRME/kestrel-amr/actions/workflows/ci.yml/badge.svg)](https://github.com/ShafinRME/kestrel-amr/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22d3ee)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-f59e0b)
![License: MIT](https://img.shields.io/badge/license-MIT-a78bfa)

</div>

> **Status: active development (Dec 2026 – present).** Built in public on a 21-day plan, and every milestone is committed as it lands.
> Releases: `v0.1` "First steps" (robot, SLAM, Nav2) · `v0.5` "Autonomy" (custom controller, perception, missions) · `v1.0` "Platform" (hardware, Mission Control, showcase site).

## What Kestrel will do

| Capability | How |
|---|---|
| Know where it is | EKF fusion of wheel odometry + IMU (`robot_localization`), SLAM (`slam_toolbox`), AMCL |
| Move safely | Nav2 with **Kestrel Pure Pursuit**, a custom C++ controller plugin benchmarked against RPP and MPPI; keepout and speed zones |
| See | AprilTag precision docking; YOLO trained on auto-labelled synthetic Gazebo data, running on CPU via ONNX Runtime |
| Do work | Mission manager with behaviour trees behind an `ExecuteMission` action (go, verify item, dock) |
| Prove it | Headless benchmark harness running randomized missions, with success rate, localization error and collisions published as reports |
| Touch the real world | ESP32 + micro-ROS bench rig (real IMU and encoder motor) behind the same ROS 2 interfaces as the simulation |
| Be operated | Next.js **Mission Control** (live map, missions, telemetry, diagnostics) and a public replay site |

## Repository layout

```
ros2_ws/src/
  kestrel_interfaces/   RobotState, Mission, MissionStep msgs · SetMode srv · ExecuteMission action
  kestrel_description/  URDF/xacro model, RViz config, display launch
  kestrel_gazebo/       worlds, procedural warehouse generator, bridges          (Day 4-5)
  kestrel_control/      ros2_control: diff drive controller                      (Day 4)
  kestrel_localization/ EKF, SLAM, AMCL parameters                               (Day 5-6)
  kestrel_bringup/      top-level launch: mode:=sim|hw|replay                    (Day 6)
  kestrel_navigation/   Nav2 parameters, behaviour trees, zone masks             (Day 7-9)
  kestrel_controller/   Kestrel Pure Pursuit Nav2 controller plugin (C++)       (Day 8)
  kestrel_perception/   AprilTags, YOLO (ONNX), depth to 3D                      (Day 10-12)
  kestrel_mission/      mission manager + BT nodes                               (Day 13)
  kestrel_benchmark/    N-mission benchmark harness                              (Day 14)
  kestrel_hw/           ESP32 micro-ROS hardware bridge                          (Day 15-16)
firmware/   ESP32 micro-ROS firmware          ml/      synthetic data and training
web/        Mission Control + showcase site   docs/    architecture, ADRs, devlog
docker/     development image                 .github/ CI
```

## Quick start

**Native (Ubuntu 24.04 + ROS 2 Jazzy):**
```bash
git clone git@github.com:ShafinRME/kestrel-amr.git && cd kestrel-amr/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
ros2 launch kestrel_description display.launch.py      # the robot in RViz
ros2 interface show kestrel_interfaces/action/ExecuteMission
```

**Docker:**
```bash
docker build -f docker/Dockerfile -t kestrel-amr .
docker run -it --rm kestrel-amr
```
Or open the folder in VS Code and choose **Reopen in Container** (`.devcontainer/`).

**Simulation + navigation:**
```bash
ros2 launch kestrel_bringup bringup.launch.py            # Gazebo + AMCL on the saved map + Nav2 + RViz
ros2 launch kestrel_bringup bringup.launch.py controller:=rpp   # same, Nav2 RPP instead of Kestrel Pure Pursuit
ros2 launch kestrel_bringup bringup.launch.py zones:=false      # without keepout / speed zones (zones.yaml)
# RViz: "2D Goal Pose" -> click and drag in an aisle. Headless scored mission (5 pick stations):
ros2 run kestrel_gazebo nav_check.py --layout \
  $(ros2 pkg prefix kestrel_gazebo)/share/kestrel_gazebo/worlds/kestrel_warehouse.layout.json
```

**Tests:** `colcon test && colcon test-result --verbose`. CI runs these on every push.

## Roadmap

- [x] Day 3: monorepo, interfaces, robot description, CI, Docker
- [x] Day 4: Gazebo sensors (LiDAR, IMU, RGB-D) + ros2_control diff drive
- [x] Day 5–6: procedural warehouse worlds, EKF, SLAM, AMCL
- [x] Day 7: Nav2 navigation, **v0.1**: 5/5 pick stations, 6–12 cm, no contact
- [ ] Day 8–14: custom controller (Day 8 ✅ [Kestrel Pure Pursuit](ros2_ws/src/kestrel_controller)), zones (Day 9 ✅), AprilTag localization (Day 10 ✅), precise docking (Day 11 ✅), YOLO box/pallet detection (Day 12 ✅), mission manager (Day 13 ✅), perception and ML, missions, benchmarks, **v0.5**
- [ ] Day 15–20: hardware bench, Mission Control, showcase site, **v1.0**

## Docs
- [Architecture](docs/ARCHITECTURE.md)
- [Architecture Decision Records](docs/adr/)
- [Contributing and conventions](CONTRIBUTING.md)

## Author
**Md. Shafin Ahmed**: MSc in Robotics & Mechatronics Engineering, University of Dhaka.
[Portfolio](https://ahmedshafin.vercel.app/) · [LinkedIn](https://www.linkedin.com/in/mdshafinahmed/) · Related: [AMR Navigation Simulator](https://amr-nav-sim.vercel.app/) · [Mechatronics Drive Lab](https://mechatronics-drive-lab.vercel.app/)

MIT License.
