# Navigation benchmark

Run: 2026-12-19 12:07 · `tools/benchmark.py --goals 50 --seed 14` · headless Gazebo, camera off, Nav2 + Kestrel Pure Pursuit.
Reproduce: `wsl -d Kestrel-Ubuntu -e bash scripts/day15_benchmark_test.sh` (70-90 min on a 4-core laptop at ~0.4x real time).
System load during this run: median 22, max 30 on 8 virtual CPUs (a heavily loaded laptop).

Goals: 50 random poses (position and heading) on free floor, >= 0.6 m from everything, outside the spill keepout,
successive goals >= 3 m apart. Each leg is scored against Gazebo ground truth: Nav2 SUCCEEDED, stop within 0.15 m
and 12 deg, no LiDAR return inside the robot outline.

## Summary

| Metric | Value |
|---|---|
| Success | **50/50 (100 %)** |
| Collisions | 0 (closest LiDAR return 0.39 m) |
| Final position error | median 4.2 cm, p95 7.3 cm, max 7.9 cm |
| Final heading error | median 4.8 deg, p95 6.055 deg, max 6.4 deg |
| AMCL error at the goal | median 1.7 cm, p95 9.1 cm, max 10.2 cm |
| Distance / sim time | 553.3 m in 1512.5 s (0.366 m/s average incl. turns and zones) |

Why ~4 cm and ~5 deg: Nav2's goal checker accepts 5 cm / 0.12 rad (6.9 deg) by the robot's *own* estimate, and the
robot stops as soon as it is inside; the true error adds AMCL's error on top.

## History (same 50 goals, seed 14)

| Date | Change | Result | Why |
|---|---|---|---|
| 17 Dec | first run, BT server timeout 200 ms | 49/50 | a ~0.5 s sim pause; planner acknowledged a replan late (ADR 0014) |
| 17 Dec | BT server timeout 2 s | 50/50 | |
| 19 Dec | (user's laptop, heavy load) | 12/50 | lifecycle watchdog false alarm shut Nav2 down at leg 13 (ADR 0015) |
| 19 Dec | watchdog 60 s + auto restart | 16/50 | watchdog fired again; the restart came back half-broken |
| 19 Dec | **watchdog off in simulation** | **50/50** | under the same heavy load |

## Legs

| # | goal (x, y) | result | sim s | m | pos cm | yaw deg | loc cm | closest m |
|---|---|---|---|---|---|---|---|---|
| 1 | (-4.33, 2.95) | SUCCEEDED | 13.6 | 4.67 | 7.9 | 4.5 | 1.0 | 1.55 |
| 2 | (6.11, -6.11) | SUCCEEDED | 38.5 | 15.98 | 6.0 | 6.0 | 3.2 | 0.5 |
| 3 | (-7.37, 2.43) | SUCCEEDED | 46.3 | 16.92 | 2.0 | 4.5 | 0.8 | 0.53 |
| 4 | (-3.58, -6.67) | SUCCEEDED | 24.6 | 10.35 | 5.2 | 5.6 | 1.7 | 0.68 |
| 5 | (2.37, 5.96) | SUCCEEDED | 50.1 | 17.2 | 4.4 | 5.9 | 1.2 | 0.5 |
| 6 | (-8.55, 1.43) | SUCCEEDED | 30.6 | 12.5 | 0.4 | 3.4 | 0.2 | 0.52 |
| 7 | (-7.01, -6.49) | SUCCEEDED | 23.7 | 8.68 | 4.4 | 5.0 | 0.9 | 0.39 |
| 8 | (6.56, 0.01) | SUCCEEDED | 45.8 | 15.85 | 5.2 | 5.0 | 3.2 | 0.55 |
| 9 | (7.00, -6.57) | SUCCEEDED | 27.2 | 10.62 | 4.0 | 3.7 | 4.6 | 0.46 |
| 10 | (-10.38, 3.85) | SUCCEEDED | 55.0 | 21.09 | 5.1 | 3.2 | 1.6 | 0.41 |
| 11 | (0.57, -6.51) | SUCCEEDED | 36.3 | 16.26 | 7.5 | 4.8 | 3.0 | 0.44 |
| 12 | (-0.99, -0.24) | SUCCEEDED | 25.3 | 10.3 | 7.0 | 4.3 | 0.6 | 0.49 |
| 13 | (2.10, -6.48) | SUCCEEDED | 25.7 | 9.56 | 1.3 | 5.3 | 2.0 | 0.5 |
| 14 | (-5.80, 5.85) | SUCCEEDED | 39.7 | 17.25 | 4.1 | 4.0 | 1.2 | 0.52 |
| 15 | (-9.54, -5.71) | SUCCEEDED | 35.4 | 12.52 | 2.2 | 4.9 | 0.7 | 0.46 |
| 16 | (4.51, 7.10) | SUCCEEDED | 52.8 | 20.95 | 4.9 | 4.6 | 1.4 | 0.52 |
| 17 | (-3.36, 1.11) | SUCCEEDED | 33.8 | 10.89 | 2.6 | 4.8 | 2.3 | 0.55 |
| 18 | (-6.85, 2.05) | SUCCEEDED | 12.0 | 3.59 | 2.6 | 4.4 | 0.7 | 1.11 |
| 19 | (-10.23, -3.00) | SUCCEEDED | 21.8 | 6.2 | 3.7 | 5.0 | 0.8 | 0.56 |
| 20 | (1.89, -3.48) | SUCCEEDED | 38.6 | 13.0 | 3.8 | 4.9 | 1.6 | 0.57 |
| 21 | (-3.12, -3.98) | SUCCEEDED | 18.3 | 5.05 | 1.9 | 4.8 | 1.6 | 0.58 |
| 22 | (2.29, 6.67) | SUCCEEDED | 35.0 | 14.96 | 6.0 | 5.2 | 3.1 | 0.51 |
| 23 | (9.73, 4.12) | SUCCEEDED | 28.2 | 9.16 | 3.7 | 4.8 | 2.6 | 0.51 |
| 24 | (-2.55, 7.36) | SUCCEEDED | 41.2 | 13.75 | 2.6 | 4.4 | 2.0 | 0.48 |
| 25 | (6.02, -2.97) | SUCCEEDED | 44.3 | 16.09 | 7.5 | 5.9 | 3.3 | 0.49 |
| 26 | (-3.53, -3.80) | SUCCEEDED | 32.5 | 9.64 | 4.3 | 6.4 | 9.8 | 0.72 |
| 27 | (-6.59, 3.08) | SUCCEEDED | 20.7 | 7.79 | 4.0 | 4.9 | 1.1 | 0.89 |
| 28 | (-5.31, -0.84) | SUCCEEDED | 12.6 | 4.18 | 3.1 | 5.1 | 0.5 | 1.1 |
| 29 | (-1.65, -5.94) | SUCCEEDED | 18.4 | 6.93 | 4.7 | 5.2 | 1.6 | 0.5 |
| 30 | (-7.78, 3.61) | SUCCEEDED | 28.8 | 12.18 | 4.4 | 3.7 | 0.4 | 0.45 |
| 31 | (3.70, -4.45) | SUCCEEDED | 42.4 | 14.84 | 5.3 | 4.2 | 2.1 | 0.43 |
| 32 | (1.26, -7.26) | SUCCEEDED | 13.1 | 3.67 | 3.2 | 5.3 | 3.9 | 0.55 |
| 33 | (-5.15, -0.48) | SUCCEEDED | 25.8 | 10.39 | 5.9 | 4.0 | 1.8 | 0.51 |
| 34 | (8.01, -7.01) | SUCCEEDED | 44.0 | 15.47 | 3.7 | 4.5 | 4.5 | 0.51 |
| 35 | (6.46, -3.12) | SUCCEEDED | 21.3 | 6.91 | 1.6 | 3.6 | 2.7 | 0.51 |
| 36 | (6.25, -0.08) | SUCCEEDED | 20.5 | 6.56 | 6.1 | 4.8 | 8.2 | 0.52 |
| 37 | (-5.54, 2.90) | SUCCEEDED | 31.0 | 12.6 | 3.6 | 4.9 | 1.0 | 0.53 |
| 38 | (9.42, 6.42) | SUCCEEDED | 44.6 | 16.18 | 5.5 | 4.7 | 3.1 | 0.53 |
| 39 | (-3.39, 6.98) | SUCCEEDED | 28.3 | 12.85 | 2.2 | 5.6 | 10.2 | 0.5 |
| 40 | (-7.99, 7.30) | SUCCEEDED | 13.1 | 5.32 | 3.0 | 4.7 | 2.3 | 0.48 |
| 41 | (-1.26, 6.41) | SUCCEEDED | 21.5 | 7.27 | 5.2 | 5.5 | 0.5 | 0.52 |
| 42 | (0.43, -6.07) | SUCCEEDED | 36.1 | 16.29 | 3.9 | 5.5 | 1.8 | 0.44 |
| 43 | (3.85, 2.98) | SUCCEEDED | 30.5 | 11.13 | 4.7 | 6.2 | 10.2 | 0.53 |
| 44 | (2.25, -0.43) | SUCCEEDED | 15.7 | 3.77 | 1.1 | 5.7 | 1.7 | 0.52 |
| 45 | (-3.34, -0.03) | SUCCEEDED | 15.5 | 5.66 | 5.2 | 4.8 | 0.2 | 0.61 |
| 46 | (7.85, -3.60) | SUCCEEDED | 37.5 | 12.27 | 3.4 | 2.9 | 3.1 | 0.49 |
| 47 | (0.46, 2.92) | SUCCEEDED | 38.1 | 11.64 | 5.7 | 6.1 | 1.0 | 0.49 |
| 48 | (2.97, -2.10) | SUCCEEDED | 21.3 | 6.77 | 5.9 | 0.1 | 1.7 | 0.53 |
| 49 | (1.95, 6.47) | SUCCEEDED | 25.6 | 8.74 | 4.4 | 4.0 | 1.0 | 0.52 |
| 50 | (-2.14, -0.38) | SUCCEEDED | 29.8 | 10.89 | 4.1 | 3.4 | 0.6 | 0.47 |
