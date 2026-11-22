# LiDAR holds only for what is on the path and near — 2026-11-21

Owner: "There was so much error on lidar detection, it detects too sensitive - just like a fire
extinguisher or even a door it detects a moving object or person. Person walking beside was not
walking on it's pathway yet it still detects as obstacle problem, please make sure that it will
work as intended and the walking person on the rear of garby won't collide to it so no need to
stop or collide unless if the person was so near - if the person was not on its pathway make
still run. It keeps sstopping even if there was no one blocking its way or even the person was far
away. Make the collision/obstacle break near like 1meter."

Pi only: `NEAR-20261121`. **MCU upload: None** for this part. Deploy the whole `RasPi/`. Evidence
and checks: `artifacts/lidar-near-only-2026-11-21/VERIFICATION.md`. Later the same day it ships
inside Pi `STRAIGHT-20261121` with `docs/straight-park-2026-11-21.md`, whose part needs an
Executor upload.

## What today's floor log shows (`~/garby-logs/bridge.log`, 12:23-13:29)

Builds in the log: Pi `CENTRE-20261120`; the bridge reported `TURNSCALE-20261116` until 13:04
and `CENTRE-20261120` after; the executor's `[HEADING CENTRE ...]` lines from 13:23 are the
`CENTRE` build's. Holds counted over the day:

| Hold | Count | Rule |
| --- | --- | --- |
| `Front clearance blocked (FRONT)` | 120 | nearest return within 95 cm in the 45 degrees ahead |
| `Moving-object prediction: STOP` | 31 | mover predicted to touch within 2 s, e.g. "2.8 m away", "1.9 m away" |
| `... caution speed` | 31 | any mover closing within 2.5 m, or contact within 4 s |
| `... turn held` | 20 | mover reaching the spin circle within 2 s, also while driving straight |
| `Turn sweep blocked` | 19 | a return within 8 cm of the circle a spin sweeps (13:23:09-27 the whole turn) |
| `Front clearance blocked (FRONT_LEFT/RIGHT ...)` | 6 | front diagonals, 60 cm |

Two measured faults explain the owner's complaints about moving people:

1. **Far away and beside.** The predictor stopped GARBY for any mover predicted to touch a
   footprint grown by 15 cm each side plus the mover's radius within 2 s. In the model of the
   owner's hallway that stops for a walker 3.65 m away, and for a person passing 11-14 cm beside
   the robot, which is where everyone passing walks in a 1.85 m hallway with a 60 cm robot
   (`before-fix.txt`: 15 failures on the unchanged code).
2. **Still things that seem to move.** `[DRIVE:F]` is the executor's step rate over its
   calculated 78.4 steps/cm; the floor takes 147 (four parkings on 2026-11-19, and 13:23 today
   the leaving-centre fit learned 148.3, `spc=148.3`). The Pi took the report as the robot's
   speed: 79 cm/s at `MAX_SPEED` against a real 42. Every still object then seemed to move along
   with GARBY at 37 cm/s, against a 35 cm/s "moving" threshold, which only the speed allowance
   kept below it. The ray-cast model did not turn its still posts into movers even so; real
   partial views (a fire extinguisher, a door frame) had that much less margin. Not proven as
   the cause of the owner's fire-extinguisher sightings: no moving-robot scans were recorded.

The 120 FRONT holds cannot be explained from the log: it never said what was there. During the
13:24-13:25 flicker the hallway scene listed no standing object ahead, so the trigger was
either a return of 1-2 rays (under the scene's 3), or something within the first 30 cm (inside
the assumed body outline; FRONT does not use the outline). `FRONT_BOX, TURN_FRONT` at 13:24:25
and 13:24:28 put a return 30-50 cm ahead of the LiDAR. The 13:25:48-13:26:37 hold followed a
Continue with the robot 10.9 degrees off its hallway (`[HEADING HALLWAY ok walls=-0.01
hdg=-10.93]`). The 95 cm limit itself is near enough for the owner's "1 meter" and is unchanged;
the Pi now logs what each FRONT stop saw.

## What changed

1. **Near-only moving-object holds** (`RasPi/motion_tracker.py`). The path is the body plus the
   front box's 10 cm each side (it was 15), 20 cm ahead and 10 cm behind. On course to reach it:
   within 2 s and within `MOVER_STOP_GAP_CM` (100 cm) of the body, `F=O`; within 4 s and
   `MOVER_SLOW_GAP_CM` (200 cm), `F=W`. A mover reaching the spin circle within 2 s holds a turn
   (`T=O`) only within 100 cm of the circle. The "any mover closing within 2.5 m" caution is
   gone. Gaps run from the mover's near edge to the body outline. Unchanged: a mover catching up
   from behind never stops a robot that drives forward or stands; while backing it does (near
   only); movers-only steps, the read-only front bypass, unknown-ego rules.
2. **Floor speed** (`RasPi/motion_tracker.py`). `[DRIVE:F]` is multiplied by 78.36/147 once, on
   parsing (`GARBY_FLOOR_STEPS_PER_CM`, default 147, range 60-300). The executor is unchanged.
   The mounting-angle learner (`wall_heading_offset.py`) now measures real travel too.
3. **Front diagonals** (`final_w_serial.py`, `hallway_geometry.front_diagonal_lane_cm`). Their
   60 cm stop counts only returns in the body's lane (body width + 10 cm each side). Beside the
   lane a person or wall no longer stops GARBY; inside it nothing changes. That matters in the
   first 30 cm ahead of the LiDAR, beside the FRONT sector: the front box starts at the assumed
   front edge, so there the lane limit is the only stop (the existing body-lane test caught a
   first version that dropped it). The whole sectors still feed CL/CR (steering vetoes), and if
   the lane cannot be computed the whole sectors hold.
4. **Log**: `Front stop: nearest return 0.80 m at -1 deg (+ = left), 3 ray(s) there`, once per
   FRONT sector stop, with "inside the assumed body outline" when it is. Diagnostic only.
5. Monitor label: "Stop: front 95 / sides 22 cm; shown only: front diagonals 60 / rear 35 cm".

## What it costs (the owner's choice, stated)

* A walker closing at 1.8 m/s (1.4 m/s plus GARBY's 0.42) is stopped for at 0.80 m (model),
  about 0.45 s before reaching the robot. GARBY stops; a person who keeps walking can still walk
  into it.
* A runner closing at 4.9 m/s was stopped for at 0.25 m in the model, 0.05 s before contact
  (one scan at 5.75 Hz is 85 cm at that speed).
* Someone walking up behind a backing robot holds it within 1 m, not 2 m.

## Not changed

The 95 cm FRONT limit and front box, the 160 cm slow zone, hallway objects (`F=W` to 4 m), side
bands (2 cm) and the 22 cm side limit, the spin sweep, parking, leaving contact guard, sonar,
every executor and bridge rule. Missing or stale scans still hold.

## Owner's steps

1. Deploy the whole `RasPi/` and restart the GARBY service. No board needs flashing.
2. Floor run: in `~/garby-logs/bridge.log`, each `Front stop:` line names the distance, bearing
   and ray count of what stopped it. Lines saying "inside the assumed body outline", or the same
   bearing and distance every time, mean the robot is seeing itself: measure the LiDAR-to-edge
   distances and set `GARBY_CHASSIS_*` (`docs/lidar-near-range-2026-11-20.md`).
3. Walk past GARBY beside it, then toward it head-on: the log should show
   `Moving-object prediction: STOP (moving object 0.x m from the robot ...)` only for the second.
