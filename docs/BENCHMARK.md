# Navigation benchmark (v0.5)

Run: 2026-12-17 16:16 · `tools/benchmark.py --goals 50 --seed 14` · headless Gazebo, camera off, Nav2 + Kestrel Pure Pursuit.
Reproduce: `wsl -d Kestrel-Ubuntu -e bash scripts/day15_benchmark_test.sh` (about 70 min on a 4-core laptop at ~0.5x real time).

Goals: 50 random poses (position and heading) on free floor, >= 0.6 m from everything, outside the spill keepout,
successive goals >= 3 m apart. Each leg is scored against Gazebo ground truth: Nav2 SUCCEEDED, stop within 0.15 m
and 12 deg, no LiDAR return inside the robot outline.

## Summary

| Metric | Value |
|---|---|
| Success | **50/50 (100 %)** |
| Collisions | 0 (closest LiDAR return 0.4 m) |
| Final position error | median 4.0 cm, p95 6.9 cm, max 8.9 cm |
| Final heading error | median 4.9 deg, p95 6.01 deg, max 6.3 deg |
| AMCL error at the goal | median 1.6 cm, p95 10.0 cm, max 11.4 cm |
| Distance / sim time | 553.8 m in 1520.5 s (0.364 m/s average incl. turns and zones) |

**Earlier run, same goals: 49/50.** Leg 14 aborted: the simulator clock paused for about 0.5 s, the planner acknowledged
a replan after the behaviour tree's 200 ms `default_server_timeout`, and bt_navigator aborted the goal (robot well
localized, 5 cm). The timeout is now 2 s (ADR 0014); the re-run above passed all 50.

Why ~4 cm and ~5 deg: Nav2's goal checker accepts 5 cm / 0.12 rad (6.9 deg) by the robot's *own* estimate, and the robot stops as soon as it is inside; the true error adds AMCL's error on top.
Localization p95 ~10 cm comes from a few goals in open floor far from racks, where AMCL has fewer features.

## Legs

| # | goal (x, y) | result | sim s | m | pos cm | yaw deg | loc cm | closest m |
|---|---|---|---|---|---|---|---|---|
| 1 | (-4.33, 2.95) | SUCCEEDED | 12.8 | 4.68 | 7.3 | 5.1 | 1.5 | 1.55 |
| 2 | (6.11, -6.11) | SUCCEEDED | 38.2 | 15.96 | 5.3 | 4.5 | 3.2 | 0.49 |
| 3 | (-7.37, 2.43) | SUCCEEDED | 46.9 | 16.95 | 1.4 | 3.8 | 1.9 | 0.53 |
| 4 | (-3.58, -6.67) | SUCCEEDED | 24.4 | 10.35 | 5.9 | 4.5 | 0.3 | 0.69 |
| 5 | (2.37, 5.96) | SUCCEEDED | 50.5 | 17.2 | 4.0 | 5.9 | 1.5 | 0.52 |
| 6 | (-8.55, 1.43) | SUCCEEDED | 31.0 | 12.51 | 1.9 | 4.0 | 1.2 | 0.53 |
| 7 | (-7.01, -6.49) | SUCCEEDED | 23.5 | 8.67 | 3.8 | 5.5 | 1.7 | 0.4 |
| 8 | (6.56, 0.01) | SUCCEEDED | 45.3 | 15.85 | 5.8 | 4.9 | 2.7 | 0.52 |
| 9 | (7.00, -6.57) | SUCCEEDED | 27.3 | 10.63 | 4.4 | 5.1 | 3.8 | 0.47 |
| 10 | (-10.38, 3.85) | SUCCEEDED | 55.2 | 21.1 | 6.4 | 4.2 | 0.9 | 0.4 |
| 11 | (0.57, -6.51) | SUCCEEDED | 36.7 | 16.29 | 4.9 | 3.8 | 1.3 | 0.44 |
| 12 | (-0.99, -0.24) | SUCCEEDED | 25.3 | 10.32 | 8.9 | 5.0 | 1.6 | 0.5 |
| 13 | (2.10, -6.48) | SUCCEEDED | 25.8 | 9.56 | 1.0 | 4.9 | 1.6 | 0.5 |
| 14 | (-5.80, 5.85) | SUCCEEDED | 39.0 | 17.15 | 3.5 | 4.4 | 0.5 | 0.51 |
| 15 | (-9.54, -5.71) | SUCCEEDED | 35.3 | 12.53 | 3.0 | 5.2 | 1.5 | 0.49 |
| 16 | (4.51, 7.10) | SUCCEEDED | 52.9 | 20.98 | 3.8 | 3.4 | 1.6 | 0.52 |
| 17 | (-3.36, 1.11) | SUCCEEDED | 33.8 | 10.89 | 1.4 | 3.8 | 1.3 | 0.53 |
| 18 | (-6.85, 2.05) | SUCCEEDED | 11.8 | 3.61 | 2.9 | 5.5 | 0.7 | 1.09 |
| 19 | (-10.23, -3.00) | SUCCEEDED | 22.3 | 6.24 | 4.2 | 2.9 | 1.4 | 0.56 |
| 20 | (1.89, -3.48) | SUCCEEDED | 39.4 | 13.12 | 1.0 | 4.2 | 2.0 | 0.55 |
| 21 | (-3.12, -3.98) | SUCCEEDED | 18.6 | 5.08 | 1.9 | 5.6 | 1.3 | 0.58 |
| 22 | (2.29, 6.67) | SUCCEEDED | 35.4 | 14.97 | 5.8 | 6.3 | 1.2 | 0.52 |
| 23 | (9.73, 4.12) | SUCCEEDED | 28.1 | 9.15 | 3.8 | 5.0 | 2.4 | 0.54 |
| 24 | (-2.55, 7.36) | SUCCEEDED | 41.1 | 13.68 | 2.8 | 4.9 | 1.3 | 0.49 |
| 25 | (6.02, -2.97) | SUCCEEDED | 44.4 | 16.1 | 7.2 | 4.1 | 3.1 | 0.52 |
| 26 | (-3.53, -3.80) | SUCCEEDED | 32.6 | 9.64 | 3.4 | 5.0 | 11.4 | 0.73 |
| 27 | (-6.59, 3.08) | SUCCEEDED | 21.7 | 7.8 | 3.7 | 5.8 | 1.6 | 0.89 |
| 28 | (-5.31, -0.84) | SUCCEEDED | 14.1 | 4.25 | 2.1 | 5.3 | 1.9 | 1.1 |
| 29 | (-1.65, -5.94) | SUCCEEDED | 18.6 | 6.9 | 5.0 | 3.9 | 1.5 | 0.48 |
| 30 | (-7.78, 3.61) | SUCCEEDED | 29.2 | 12.22 | 6.0 | 5.0 | 1.4 | 0.44 |
| 31 | (3.70, -4.45) | SUCCEEDED | 42.9 | 14.83 | 5.6 | 3.9 | 1.3 | 0.43 |
| 32 | (1.26, -7.26) | SUCCEEDED | 13.1 | 3.7 | 3.4 | 5.6 | 2.1 | 0.57 |
| 33 | (-5.15, -0.48) | SUCCEEDED | 26.7 | 10.4 | 5.1 | 3.3 | 1.3 | 0.57 |
| 34 | (8.01, -7.01) | SUCCEEDED | 43.9 | 15.48 | 3.1 | 3.9 | 3.4 | 0.53 |
| 35 | (6.46, -3.12) | SUCCEEDED | 21.1 | 6.93 | 1.8 | 4.3 | 3.0 | 0.52 |
| 36 | (6.25, -0.08) | SUCCEEDED | 20.8 | 6.59 | 4.7 | 6.3 | 11.2 | 0.52 |
| 37 | (-5.54, 2.90) | SUCCEEDED | 31.3 | 12.64 | 2.7 | 4.9 | 0.4 | 0.56 |
| 38 | (9.42, 6.42) | SUCCEEDED | 44.8 | 16.19 | 5.5 | 4.2 | 2.5 | 0.52 |
| 39 | (-3.39, 6.98) | SUCCEEDED | 28.8 | 12.91 | 3.7 | 6.1 | 11.0 | 0.52 |
| 40 | (-7.99, 7.30) | SUCCEEDED | 13.1 | 5.27 | 4.0 | 4.9 | 2.8 | 0.52 |
| 41 | (-1.26, 6.41) | SUCCEEDED | 21.9 | 7.26 | 6.6 | 0.1 | 1.0 | 0.53 |
| 42 | (0.43, -6.07) | SUCCEEDED | 36.3 | 16.29 | 3.5 | 2.9 | 2.3 | 0.46 |
| 43 | (3.85, 2.98) | SUCCEEDED | 31.1 | 11.13 | 4.8 | 5.5 | 8.8 | 0.5 |
| 44 | (2.25, -0.43) | SUCCEEDED | 15.8 | 3.76 | 0.2 | 5.5 | 1.0 | 0.52 |
| 45 | (-3.34, -0.03) | SUCCEEDED | 15.1 | 5.66 | 4.6 | 5.3 | 1.3 | 0.62 |
| 46 | (7.85, -3.60) | SUCCEEDED | 37.4 | 12.25 | 2.9 | 4.6 | 3.1 | 0.49 |
| 47 | (0.46, 2.92) | SUCCEEDED | 38.2 | 11.62 | 4.9 | 4.1 | 1.4 | 0.5 |
| 48 | (2.97, -2.10) | SUCCEEDED | 21.3 | 6.8 | 4.7 | 3.3 | 1.7 | 0.55 |
| 49 | (1.95, 6.47) | SUCCEEDED | 25.7 | 8.76 | 4.9 | 5.1 | 3.7 | 0.5 |
| 50 | (-2.14, -0.38) | SUCCEEDED | 30.0 | 10.93 | 4.4 | 5.0 | 0.7 | 0.47 |
