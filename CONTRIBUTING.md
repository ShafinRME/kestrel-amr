# Contributing and conventions

## Workflow
1. One branch per day or feature: `day04-gazebo-sensors`, `fix/ekf-imu-frame`.
2. Small commits using **Conventional Commits**:
   `feat(nav): add speed zones` · `fix(description): correct caster height` · `test(controller): lookahead edge cases` · `docs: ADR 0004` · `ci: cache rosdep`.
3. Open a pull request. CI (build + tests + linters) must be green before merging.
4. Tag milestones: `v0.1`, `v0.5`, `v1.0`.

## Code
- **C++17:** RAII, no raw `new`, `const`-correct, parameters declared with descriptors and validated, lifecycle nodes for long-running components.
- **Python:** type hints, small pure functions with tests, no logic inside ROS callbacks that can't be unit-tested.
- **No magic numbers:** every tunable is a ROS parameter in YAML.
- **Every package has tests;** `colcon test` must pass locally before pushing.

## Build and test
```bash
cd ros2_ws
colcon build --symlink-install
colcon test && colcon test-result --verbose
```
