# Straight before the hallway run, parking at the wall — 2026-11-21

Owner (both routes: "Make it vice versa, apply it to the Collection Area to Base too"):

> the system keeps adjusting itself before running on the hallway just to make sure it was exactly
> centered ... using the map please let garby know that it was already straight on its pathway so
> instead of adjusting itself after going center just make it nudge itself on the run ...
> (1) From 'Base' -> Center of Hallway (2) Turn 90-degrees on the hallway to prepare on the long
> hallway run. (3) Current: Adjust itself after moving forward from 'Base' until it was centered. |
> What we need: Adjust itself to make sure garby was straight on its pathway regardless if it was
> centered as long as it was straight. Nudge itself on the run to make it centered, make use of
> lidars map reading to execute everything here. (4) Run on the hallway with the new optimzation.
> (5) Park near the wall and not 1 foot away just like the last time.

Executor and Pi `STRAIGHT-20261121` (the Pi part also carries `docs/lidar-near-only-2026-11-21.md`).
**MCU upload: Executor only** (`MAIN_EXECUTOR_CODE`). Deploy the whole `RasPi/`. The bridge is
unchanged (`CENTRE-20261120`). Not flashed, not run on the robot. Evidence:
`artifacts/straight-park-2026-11-21/VERIFICATION.md`.

## What the log showed (`~/garby-logs/bridge.log`)

* The sideways centring the owner saw, `[HEADING CENTER pass=1 y=+6.1 ... move=R 10.6cm at 35 deg]`
  at 12:25 and two sidesteps at 12:28, came from the executor on the board before about 13:04.
  `JANITOR-20261120` had already removed it. From 13:04 the boards ran `CENTRE-20261120`, and the 13:23
  run shows no sidestep: `[HEADING HALLWAY ok walls=-0.38 hdg=-1.48]`.
* That build only *checked* the robot before the run; it never straightened it. The 90-degree
  turn's own squaring gave up because something held the robot (`align=HALTED ... spins=9`; the spin
  sweep held that turn 16 times), so the run began 1.5 degrees off, and the Continue at
  13:26 began 10.9 degrees off (`hdg=-10.93`), for the heading hold to steer out while driving.
* Parking: the last floor parkings (12:27 today, Nov 19) were the older creep version, ending with
  the rear "1.5-1.7 cm" from the wall by the assumed 30 cm rear edge. The station recording of
  2026-11-14 had the wall 22.1-22.3 cm behind the LiDAR with the robot standing there, so its rear
  is at most 22 cm back: those parkings ended at least 8 cm from the wall, more if the edge is
  nearer the LiDAR. The current one-move parking (8200 steps, contact guard) has never run on the
  floor. In the model it stops 9.8 cm from the wall at B's turn spot (76.7 cm). Since 2026-11-20 the
  return's turn spot is on the hallway centre line, about 92 cm from A's wall; from there 8200
  steps (56 cm) end 14.2 cm short.

## What changed (executor; the same code runs on both routes)

1. **Straight, not centred** (`checkHallwayBeforeLongRun`, `HeadingControl` `HALLWAY_STRAIGHT_*`).
   Standing still before the long run, two agreeing wall scans give the hallway axis (as before:
   facing 20 degrees off the route, or walls 15 degrees off it, is a route fault). More than 1
   degree off that axis, the robot spins in place onto it, under full turn gates (spin sweep `T=`,
   GO, MPU). A hold waits and never cancels the straightening. It re-measures the walls after each
   spin, at most 3 spins, then drives; the heading hold steers out anything left. Within 1 degree
   it does not move. It never moves sideways: the long straight's centring brings it to the centre
   line while it drives, as since 2026-11-19. Log: `[HEADING HALLWAY straightening hdg=+3.00]`,
   `[HEADING HALLWAY ok walls=.. hdg=.. spins=1]`.
2. **Parking at the wall** (`backIntoPlace`/`backingPlan`, `HeadingControl` `PARK_*`).
   * `PARK_REAR_EDGE_CM` 30 -> 22, and the Pi's `GARBY_CHASSIS_REAR_CM` default with it: the most
     the station recording allows. The contact guard now stops the rear 0.5 cm (predicted) from
     the wall for a 22 cm edge.
   * The route's backing step is `PARK_BACK_MAX_STEPS` (12000). With the parking wall measured at
     the turn spot (the squaring pair; on a Continue a still pair, no spin) and within reach, the
     robot backs until the contact guard ends the move. The move is capped at the measured travel
     to the guard + 7% + 1 cm, so a wall lost from view on the way cannot take it much further.
     With no wall measured, or one beyond 12000 steps, it backs the owner's 8200, as before; a
     continued step keeps that 8200 total.
   * Log: `[PARK back=START steps=<planned> of=<left> wall=<cm> square=..]`.

Steps (1), (2) and (4) were already as asked and are unchanged: the leaving straight stops at the
LiDAR-measured centre (2026-11-20), the turn is led by the walls, and the long run centres while
driving. Step 4 of each route is still the route's own 5 calibration bumps (5 x 100 steps,
3.4 cm) between the turn and the run; they may look like adjusting, and are left as the owner's
route.

## Model results (`tests/firmware`, kinematic; not physical acceptance)

| Case | Before | After |
| --- | --- | --- |
| 22 cm off centre, 3 deg off the axis | started the run 3.00 deg off | spun to -0.01 deg, y still 22.0 cm |
| 22 cm off centre, 0.4 deg off | no motion | no motion |
| B's turn spot, wall 76.7 cm, rear edge 22 | rear 9.8 cm from the wall | 1.6 cm, 7810 steps |
| centre-line turn spot, wall 92 cm, rear edge 22 | 14.2 cm, 8200 steps | 1.3 cm, 10100 steps |
| wheels 6% short / 5% long per step | (8200 guard cases) | 1.8 cm / 1.0 cm |
| real rear edge 12 cm, wall 92 cm | | 11.3 cm, never into the wall |
| no wall seen | 8200 | 8200 |

## Limits and the owner's steps

* The rear edge is the recording's upper bound, not a tape measurement. If the real edge is nearer
  the LiDAR, GARBY parks that much further off (with a 12 cm edge, about 11 cm). Measure the LiDAR's
  centre to the rear edge and set it in **both** places: `PARK_REAR_EDGE_CM` in
  `MAIN_EXECUTOR_CODE/HeadingControl.h` (needs an Executor upload) and `GARBY_CHASSIS_REAR_CM` in
  `/etc/default/garby-bridge`.
* The guard uses the floor's 147 steps/cm; another floor needs its own figure.
* Flash `MAIN_EXECUTOR_CODE` (whole sketch), deploy `RasPi/`, then on the floor read
  `[HEADING HALLWAY ...]` after each turn onto the hallway and `[PARK back=START ...]` /
  `[PARK back=WALL_GUARD gap=..]` at each parking.
