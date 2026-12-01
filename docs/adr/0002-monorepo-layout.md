# ADR 0002: Monorepo with one package per responsibility

- **Status:** accepted (2026-12-03)
- **Context:** the project spans ROS 2 packages, ESP32 firmware, ML tooling and two web apps that must evolve together. For example, a message change must update the robot and the dashboard in one commit.
- **Decision:** a single repository. ROS code lives in `ros2_ws/src`, with **one package per responsibility** (interfaces, description, control, localization, navigation, controller plugin, perception, mission, benchmark, hardware). `firmware/`, `ml/`, `web/` and `docs/` sit next to it.
- **Why packages are this granular:** each one has its own dependencies and tests. CI failures point at one area, and a recruiter or reviewer can read a single package and understand it.
- **Consequences:** one CI pipeline and one version history; skeleton packages exist from Day 3 so the structure is visible from the start.
