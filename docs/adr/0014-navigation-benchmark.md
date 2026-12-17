# ADR 0014: Random-goal navigation benchmark

- **Status:** accepted (Day 15, 2026-12-17)
- **Context:** the 5-shelf check (Day 7) always drives the same 5 legs. A success rate means something only over
  many varied goals, the same way every time, so a change can be compared before and after.

## Decisions

1. **`benchmark.py`: N random goal poses from a fixed seed** (default 50, seed 14). A goal is kept only on free
   floor: >= 0.6 m from walls, racks, pillars, clutter and the dock, outside the spill keepout core + band, and
   >= 3 m from the previous goal. Headings are random too, so the controller must also turn in place.
2. **Same scoring as `nav_check.py`, on ground truth:** Nav2 SUCCEEDED, final position <= 0.15 m, heading <= 12 deg,
   no LiDAR return inside the robot outline. Plus AMCL's own error at the goal (informational). Target >= 95 %.
3. **Results as JSON** (`summary` + every leg) that the project page renders directly, and `docs/BENCHMARK.md`.
4. **bt_navigator `default_server_timeout` 200 ms -> 2000 ms.** First run: 49/50. Leg 14 aborted while the robot
   was well localized (5 cm): Gazebo's clock paused for ~0.5 s ("control loop rate inf Hz"), the planner
   acknowledged a replan after 200 ms and the behaviour tree aborted the whole goal. The timeout is wall-clock,
   the pause is not under our control on a loaded laptop. 2 s covers it; a dead server is still reported.

## Evidence

| Run (seed 14, 50 goals) | Success | Collisions | Position median / p95 | AMCL median / p95 |
|---|---|---|---|---|
| timeout 200 ms | 49/50 (98 %) | 0 | 4.2 / 6.7 cm | 1.8 / 7.5 cm |
| timeout 2000 ms | **50/50 (100 %)** | 0 | 4.0 / 6.9 cm | 1.6 / 10.0 cm |

554 m driven in 1521 s sim time. Full table: `docs/BENCHMARK.md`.

## Consequences

- One command gives a comparable number for any future change (controller, costmaps, localization).
- Not covered yet: moving obstacles and people, and goals in narrow spaces (< 0.6 m clearance).
- The same simulator pauses explain the intermittent D2-S "stall" seen since Day 11: with the longer timeout a
  short pause no longer aborts a goal; a long one is still caught by the tests' wall-clock guard.
