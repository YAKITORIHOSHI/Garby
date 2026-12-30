# Step nudge, a seated person beside GARBY and the 44 cm body (2026-12-05)

Build `STEPNUDGE-20261205`: executor and Pi. The S3 bridge stays on `TOFFIX-20261203`.
**MCU upload: Executor only** (the whole `MAIN_EXECUTOR_CODE` sketch), plus `RasPi/`.
The changes have not been flashed. The robot has run `SIDEPASS-20261205` since
15:05:55 on Dec 5 (bridge log).

## The owner's request

After the 15:13 floor run:

> First was the nudge away from a detected object/person by ToF, the turn was too
> aggressive to the point that it actual turn going to the wall. Maybe we can just do this
> instead -> Nudge away just a little - tilt to run straight forward - Nudge away just a
> little again if needed. If the center or side was free then we can go make garby at
> center of hallway again.
>
> The person was seating at the side of hallway makes garby stop and if they were standing
> garby continue the run, so make the ToF reading more optimized on to this and if the
> seating person was 0.35m above away then continue the run. Think deeper on this matter
> because we are just going on a loop fixing this issue.
>
> Priotize the Nudge away because the turn was too much and the accuracy was not right.

The owner also measured the body: "Garby system motor below was 44cm wide and right on point
the trash bin was also 44cm wide, as for its height it was 110cm", and then "I mean the whole
robot below along with its chasis". The firmware had assumed 60 cm.

## Why GARBY turned toward the wall

The 15:13 run's log shows five causes acting together:

1. **The gyro started with a wrong bias.** The S3 started at 15:12:59 with a gyro bias of
   -0.561 deg/s. The rest of the day it read +0.04. A still-window refresh may move the
   bias by at most 0.2 deg/s, so the S3 never corrected it. The executor's wall fusion learns
   the drift, but it clamped the drift at 0.2 deg/s.
2. **The walls were turned away during a long hold.** A foot held GARBY on the long hallway
   for a minute, and the gyro heading drifted with it. The executor accepts wall fits only
   within 15 degrees of the route's heading, and that heading is a gyro value from the last
   turn. Once the drift passed 15 degrees, every wall fit was refused.
3. **The respin used the stale target.** On release, the SIDEPASS respin found GARBY more than
   20 degrees off the route's heading. It spun 65.6 degrees at 15:15:22 and 20 degrees at
   15:16:43 toward that stale target, which pointed at a wall.
4. **A vetoed side blocked the way back.** Beside a person, a vetoed side (the bridge's
   clearance or the ToF's near side) refused every steering command toward that side. A
   GARBY aimed toward the far wall therefore could not turn back to parallel, and it drove on.
5. **The ToF nudge wove.** The nudge let go once GARBY was 8 cm across and took hold again
   when it drifted back, at up to 8 degrees each time.

The nudge's own offset was small (10 cm). The sharp turns came from causes 1 to 4.

## Why a seated person stopped GARBY

- **The body was assumed 16 cm too wide.** With 60 cm, the thin band reached 58 cm from the
  centre line. With the real 44 cm it reaches 50 cm, which is 28 cm from the body's side.
- **The thin check compared returns taken at different places.** The check that tells a
  foot from a wider thing compared neighbouring sectors as one snapshot, in sector order.
  At 34-54 cm/s, neighbouring sectors' returns can be one sweep cycle apart: 0.9 s and up
  to 30 cm of travel. A stale neighbour reads the same foot 10-20 cm farther, so the foot
  looked like a lone thin thing. A newer neighbour may lie at a smaller bearing than the
  hit once the travel is counted. A stale no-target reading counted as seeing past the foot,
  although from where it was taken the foot was not yet in that beam.
- **A lone thin return was judged at the shot's own bearing.** The full window takes in a
  foot up to 9.5-13.5 degrees off that bearing, so the foot was placed 10-15 cm nearer the
  path than it was.

## Changes

Executor (`HeadingControl.h`, `MAIN_EXECUTOR_CODE.cpp`, `FrontRangeSweep.h`):

- **Drift clamp.** The executor's learned gyro drift may reach 1.0 deg/s (`MAX_DRIFT_DPS`;
  it was 0.2).
- **Wall window.** The 15-degree window for wall fits is now centred on the hallway
  direction tracked so far. It uses the route's heading only before the first fit.
- **Respin and map heading.** Both use `parallelHeading()`: the walls' direction while they
  steer the straight, otherwise the route's. A GARBY whose gyro drifted is no longer "off
  its route" when the walls agree with it.
- **Vetoes.** A vetoed side stops steering toward that side only past parallel to the
  hallway. With one side vetoed, GARBY can still turn back to parallel. With both sides
  vetoed it does not steer at all. A veto never adds a turn the other way.
- **Step nudge.**
  - Each step moves GARBY 10 cm from where it stands.
  - The next step comes only when GARBY is within 3 cm of the last step and running within
    0.5 degrees of the hallway.
  - The total is capped at 30 cm, and room to the far wall is kept.
  - The step holds while the thing is beside the path. With neither side or both sides
    near, GARBY goes back to the centre line.
  - The nudge and the way back are limited to 4 degrees (`MAX_CLEARANCE_STEER_DEG`; it was
    8) until GARBY is within 10 cm of the centre line.
- **Body width.** `HALF_WIDTH_CM` and `PARK_HALF_WIDTH_CM` are 22. The ToF body corridor
  is 30 cm from the centre line, and the thin band is 50 cm (28 cm from the side).
- **Thin check.**
  - Every return is first moved to where GARBY stood for the shot being judged (wheel
    travel and turn), and runs are built in that bearing order.
  - A side counts as "seen past" only when the return lies within 20 degrees (two sectors)
    of the run.
  - A thin run is judged at the bearing its run is centred on. The body corridor keeps its
    7-degree allowance.

Pi: `PI_SOFTWARE_ID` and `EXPECTED_EXECUTOR_BUILD` changed to `STEPNUDGE-20261205`. Nothing
else changed on the Pi.

## Not changed

- **The Pi's LiDAR outline is still 60 cm wide.** The Pi treats LiDAR returns inside the
  outline as GARBY itself. At 44 cm, anything that sticks out 22-30 cm from the centre would
  become an obstacle and could hold GARBY indefinitely. First take a scan with nothing around
  GARBY. If no return lies 22-30 cm from the centre line, set `GARBY_CHASSIS_WIDTH_CM=44`.
- **The S3's boot bias.** A wrong bias at power-on still stays until restart. The executor
  now follows it, up to 1 deg/s, through the walls. `GYRO_SCALE` is the separate follow-up
  from SIDEPASS.
- **The front and rear lengths** are not measured.

## Evidence (host simulation)

The scene is a person whose feet are 35 cm from the body's side. Each figure counts holds
out of 108 starts (servo angle, sweep direction, noise and lateral start). The first figure
uses a 9.5-degree half-width across the beam, the second the 13.5-degree worst case.

| Scene | SIDEPASS executor | STEPNUDGE executor |
|---|---|---|
| Seated 35 cm, feet forward | 99 / 108 (looks in 78 / 102) | 0 / 0 |
| Standing 35 cm, shifting a foot | 98 / 96 | 8 / 4, each 0.2 s at most, no look |
| Standing 40 cm | 100 / 107 | 0 / 1 (0.2 s) |
| Seated 40 cm | 69 / 105 | 0 / 0 |
| Standing 50 cm | 4 / 8 | 0 / 0 |

Other checks, each of which fails on the SIDEPASS executor:

| Check | SIDEPASS | STEPNUDGE |
|---|---|---|
| Aimed 10 degrees at the far wall, near side vetoed | ends +10 degrees, 88.6 cm across | ends at 0 degrees, at most 14 cm across |
| Gyro 0.6 deg/s off, held 60 s | respins, 38.4 degrees off, 53 cm across | no respin, 0.5 degrees, 1.1 cm |
| Step nudge beside a person | 56 cm across, 15 degrees, lets go while beside | 27.5 cm at most, 4 degrees, back to 2 cm |

The details, commands and hashes are in
[VERIFICATION.md](../artifacts/step-nudge-2026-12-05/VERIFICATION.md).

## Limits and floor checks

- These results come from the simulation. Its beam model is an estimate. The real window's
  width across, dark feet and the servo lag are not measured.
- A standing person 35 cm away who shifts a foot can still cause a hold of up to 0.2 s.
- At 4 degrees, one 10 cm step takes about 1.5 m of travel. This is slow by design, and the
  owner asked for "just a little".
- The door leaf in the simulation (16 cm from the side) is now passed with a nudge and no
  look.

Floor checks:

1. A seated person 35 cm from the side, then 40 and 50 cm: no stop.
2. Standing at 35 and 50 cm: no stop, at most a brief pause.
3. A person 20-30 cm from the side: GARBY steps away 10 cm at a time without weaving, and
   never aims at the far wall.
4. Hold GARBY for a minute on the long hallway, then release it: no respin, and
   `[HEADING FUSE ..]` lines keep coming.
5. Turn GARBY 45 degrees by hand while it is held: it spins back to the walls' direction.
