# ADR 0004: Simulation control path and wheel contact model

- **Status:** accepted (2026-12-03)
- **Decision 1: drive through ros2_control, not a Gazebo DiffDrive plugin.** The simulated robot uses
  `gz_ros2_control/GazeboSimSystem` with the standard `diff_drive_controller`. The same controller and the
  same `controllers.yaml` will run against the ESP32 hardware interface on Day 15-16, so simulation and
  hardware share one control path. Only the hardware plugin changes.
- **Decision 2: sphere collision for drive wheels.** With cylinder collisions the physics engine reported
  contact at the wheel rims. The automated drive check (`kestrel_gazebo/tools/drive_check.py`) measured the
  robot turning **151.5°** while wheel odometry reported **137.5°**, a ratio of 1.10. That matches an
  effective track of 0.36 m (the inner rims) instead of 0.40 m. With a sphere of the wheel radius, contact is
  one point under the wheel centre, and the heading error dropped to **0.005°**. The visual stays a cylinder.
- **Decision 3: ground truth is published separately** (`/ground_truth/odom`, frame `world`) and never enters
  TF, so localization can be scored against it without leaking the answer into the estimator.
- **Consequences:** sim-to-real differences are limited to the hardware plugin and real wheel/floor contact.
  On a CPU-only laptop the simulation runs at about 0.5× real time, with sensors at about half their
  configured rates in wall-clock terms. All nodes use `use_sim_time`, so the algorithms are unaffected.
