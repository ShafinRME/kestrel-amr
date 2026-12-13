# ADR 0009: Keepout and speed zones (Nav2 costmap filters)

- **Status:** accepted (Day 9, 2026-12-13)
- **Context:** a real warehouse has places a robot must never drive (a spill, a charging bay
  under maintenance) and places it must be slow (aisles where people pick, the dock approach).
  These must be easy to edit, aligned with the saved map, and enforced by Nav2 itself.

## Decisions

1. **One source of truth, `kestrel_navigation/config/zones.yaml`.** Rectangles in the map frame,
   or taken from the world layout (`from_layout: wet_patch`). `tools/make_zone_masks.py` writes
   `maps/keepout_mask` and `maps/speed_mask` with the saved map's exact size, resolution and
   origin, in map_server **raw** mode (pixel value = mask value, no thresholds to get wrong).
   A test regenerates them and fails if the committed masks are stale.
2. **Nav2 costmap filters, not a custom layer.** `KeepoutFilter` and `SpeedFilter`, each fed by a
   map_server (mask) and a costmap_filter_info_server (type, base, multiplier) under their own
   lifecycle manager. Speed: `limit % = 100 - mask` (base 100, multiplier -1); Kestrel Pure
   Pursuit already implements `setSpeedLimit`.
3. **Keepout = lethal core that includes the robot's radius, plus a graded band.** Filters run
   after the inflation layer, so a keepout gets no inflation. The planner plans the robot's
   centre, so the lethal core is the spill + 0.45 m (corner radius 0.35 + 0.10 m), and a 0.6 m
   band of falling cost keeps plans further out.
4. **Keepout in the global costmap only; speed filter in the local costmap.** See lessons.

## Zones

| Zone | Where | Rule |
|---|---|---|
| spill (keepout) | world `wet_patch`, 2 x 2 m, friction 0.02 | never enter |
| picking aisles | between rack rows A/B and C/D | 60 % (0.30 m/s) |
| dock approach | x < -8.8 m, \|y\| < 1.5 m | 40 % (0.20 m/s) |

## Evidence (`zone_check.py`, ground truth)

| Leg | Result |
|---|---|
| detour behind the spill | succeeded, drove 8.5 m vs 6.1 m straight, body never closer than 0.73 m |
| goal on the spill | refused by the planner, robot did not enter |
| picking aisle | top 0.30 m/s inside (limit 0.30), 0.50 m/s outside |
| dock approach | top 0.13 m/s (limit 0.20) |

5-shelf mission: 5/5, 3.6-14 cm, 146 s sim (102 s without zones: four stations are in aisles).

## Lessons

1. **Plans hug a keepout unless the robot's size is in the mask.** First version had a 0.15 m
   lethal margin: the centre-point plan ran along it and our controller's footprint check (with
   the keepout also in the local costmap) saw the body about to overlap and refused every command
   ("Controller patience exceeded"). Fix: core includes the robot radius; keepout only in the
   planner's map, whose plan is already body-safe.
2. **Filter latency = costmap update period.** The speed filter checks the robot's zone once per
   costmap update. At 1 Hz (global) the robot entered the 2.2 m dock zone 0.5 m at full speed
   (0.34 m/s vs 0.20). Raising the global costmap to 4 Hz halved the sim's real-time factor and
   broke localization; the 5 Hz, 4 x 4 m local costmap does it for free.
3. **Wait for what the test actually needs.** A run failed because the diff-drive spawner took
   over 2 minutes on a loaded machine and the new test started before the wheels were active.
   Both test scripts now wait for `diff_drive_controller` to be active (up to 5 min).

## Limits / next

- Rectangles only (enough for this warehouse); polygons would be a small generator change.
- Zones are static. Dynamic zones (a spill reported at run time) would republish the masks.
