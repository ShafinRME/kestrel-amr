# ADR 0015: Lifecycle bonds off in simulation

- **Status:** accepted (Day 16, 2026-12-19)
- **Context:** since Day 11 some long runs ended with Nav2 shut down mid-mission (first seen on the 5-shelf D2-S
  leg, filed as a "sim stall"). On 2026-12-19 the user's 50-goal benchmark went **12/50**: at leg 13
  `CRITICAL FAILURE: SERVER collision_monitor IS DOWN after not receiving a heartbeat for 10000 ms`, Nav2 reset,
  every later goal was rejected. The robot itself was fine (AMCL error 4-6 cm).

## Root cause

Nav2's lifecycle manager supervises its servers with **bonds**: each server heartbeats, the manager shuts the whole
stack down if one is silent for `bond_timeout`. The servers run on **sim time**, the manager checks on **wall time**.
On this 4-core laptop the simulation sometimes freezes for seconds or crawls (system load 20-35 on 8 virtual CPUs
in the 19 Dec runs vs ~3 control-loop misses on 17 Dec); a heartbeat then goes missing and the supervisor kills a
healthy robot. It is a false alarm, not a navigation fault.

## What was tried

| Setting | Evidence | Result |
|---|---|---|
| bond 10 s (Nav2 default) | user benchmark 19 Dec | **12/50**, Nav2 down at leg 13 |
| bond 10 s | freeze test: Gazebo paused 25 s mid-leg | **0/3**, same CRITICAL FAILURE |
| bond 60 s + respawn reconnection | freeze test | 3/3 |
| bond 60 s + respawn reconnection | 50-goal benchmark, heavy load | **16/50**: heartbeat missing 60 s, the "restart" came back half-broken (controller_server failed to activate), localization then lost |
| **bonds off (`bond_timeout: 0.0`)** | freeze test | **3/3**, no lifecycle events |
| **bonds off** | 50-goal benchmark, same heavy load (median 22, max 30) | **50/50**, 0 collisions, 553 m, median 4.2 cm |

## Decision

All three lifecycle managers (localization, zones, navigation): `bond_timeout: 0.0` in simulation. A server that
really crashes is still caught: its goals fail, and the tests report it. On hardware the clock cannot freeze;
the hardware launch should set a bond of a few seconds.

## Consequences

- Long simulation runs no longer die on a busy laptop; the intermittent "D2-S stall" is explained and closed.
- `benchmark.py` stops with `NAV2 DOWN` on the first rejected goal instead of logging dozens of failures that are
  really one event; the benchmark script logs system load every 30 s.
- Lessons: when a timeout compares two clocks, a pause in one looks like a failure in the other. And an automatic
  restart that is not tested can be worse than no restart.
