# Location, turns, parking and holds for the janitors — 2026-11-19 (evening)

The owner sent ten "critical issues" after the evening floor runs. This report says what the
floor log showed for each, what changed, how it was checked and what only the floor can show.
Floor logs: `artifacts/janitor-run-2026-11-19/floor-2026-11-19-1635-1702.log` (16:35-17:02,
executor `PARKCLOSE`) and `floor-2026-11-19-1821-2012.log` (18:21-20:12, executor and Pi
`CHECKSON-20261119`). Build ID of this change: **`JANITOR-20261120`** (Pi and executor). `JANITOR-20261119` was its
state on the evening of 2026-11-19, before the final review's two parking fixes and a log line
(2026-11-20); the Pi service ran that Pi code from 2026-11-20 01:03 until the owner asked for a
restart: `JANITOR-20261120` has run on the Pi since 01:40.

## 1. "The app does not know where garby is" (items 1, 9, 10)

What happened (18:25-18:28): the outbound route ended at B (`OUTBOUND COMPLETE`, route place
POINT_B). At 18:26:02 the phone's emergency stop turned the executor IDLE; the shutdown and
power-on that followed kept it IDLE. `route-place.json` still said POINT_B, so the app showed
"at the Collection area", but Return to Base needed the executor's own OUTBOUND COMPLETE (the
app's `isReadyToReturn` + `AT_DESTINATION` gate and the executor's `[RESET]` rule). Only "Go"
was offered. The place memory itself worked through every shutdown (items 10): the file kept
POINT_B / POINT_A across the 16:49, 16:55, 17:00, 18:26 and 18:36 shutdowns.

Changed:

* **Executor** `[RESET:<id>:B]`: from a stationary IDLE executor with motors and a ready link it
  restores the parked-at-B state and queues the ordinary return behind every motion gate. Any
  other state answers `[RESET FAILED:<id>]` with no side effect: it never stops or faults a route
  in progress and never prints `[RETURN REJECTED]` (the Pi reads that as a fault). A plain
  `[RESET:<id>]` from IDLE keeps its old meaning (refused). The S3 forwards `[RESET...` lines
  unchanged, so the bridge needs no flash.
* **Pi** `RasPi/route_policy.py`: Go (A -> B) only from the remembered Base with the executor
  IDLE; Return from the remembered Collection area (IDLE: `[RESET:<id>:B]`, OUTBOUND COMPLETE:
  `[RESET:<id>]`). Both need the link, a released stop and nothing pending. The return relay
  refuses others before sending anything (`already_at_base`, `stopped_on_the_way`,
  `place_unknown`, `robot_not_ready`); the phone's Go fails with `at_collection_area` etc.;
  `manualDisposalReady` follows. The operator mirror carries `route` {place, placeName,
  placeSource, placeAt, canGo, goBlocked, canReturn, returnBlocked, canSetPlace, setPlaceBlocked}.
  The reset command is polled every 2 s while the place is B (it was 10 s unless at destination).
* **Developer (item 9)**: `DEV_PLACE_BASE` / `DEV_PLACE_COLLECTION` set the place by hand
  whenever no route moves (source `OPERATOR`, kept through shutdown); `DEV_ROUTE_TO_COLLECTION`
  / `DEV_ROUTE_TO_BASE` set the start place and run that route through the ordinary start paths.
  The phone shows them under Developer → "Where GARBY is" and "Test a route".
* Place names in the record are now "Base" / "Collection area".

Still true: the place is the last route evidence. A robot carried by hand is not noticed until
someone sets the place. The executor's own load/gas automatic start is not place-aware (the Pi
re-latches its stored stop at every start, and Release sets "manual start required").

## 2. The two wall crashes (item 3)

16:45:02 the route faulted at the end of the long hallway (fixed in CHECKSON: short ramp stops).
Front, back and sides were then set read-only (16:45:43-16:46:03), the stop released, and at
16:46:45 **Go** was pressed with GARBY still at the hallway end: the whole A -> B route ran from
the wrong place. Its long-hallway start saw the walls 109 degrees off the route
(`[HEADING CENTER skip=WALLS_OFF_ROUTE walls=+108.9]`), skipped centring and drove on the MPU
(`lidar=0`, rejected walls) toward a wall with the front checks read-only; four Continues did the
same (16:47:33-16:49:06). Nothing in the nudge steered it into the walls: in every normal run
|y| stayed within 10 cm.

Changed: Go is refused away from the Base (above), and `checkHallwayBeforeLongRun()` stops the
route (fault, nothing moves) when the robot faces more than 20 degrees off its route or two
agreeing still wall scans lie more than 15 degrees off it. Front/back read-only still persist
between runs (unchanged): with them on, the front wall stop is off.

## 3. Centring by nudging while running (item 2)

The leaving straight ends 2-21 cm past the centre line (`HEADING CENTER pass=1 y=-9.7, -7.8,
-20.8, ...`), and `centerBeforeLongRun()` then sidestepped (35-degree turn, drive, turn back,
up to 3 times): "the motors keep adjusting". It is gone. The long run checks its walls standing
still (above) and the existing in-run centring (5 degrees, up to 15 near a wall after three
agreeing scans) brings it onto the centre line while it drives. Model: from 22, 12 and 30 cm off
centre it reaches the centre line within 160000 steps and the body never comes within 35 cm of a
wall (`test_navigation`).

## 4. Sonar only on the long hallway run (item 4)

Already true in the executor now on the robot (`CHECKSON-20261119`, flashed between 17:02 and
18:18: its `left=` / `restarts=` fields are in the 18:23 log): `sonarLeftOut()` keeps the obstacle
sonar out of everything but the long hallway straight. The "Local sonar obstacle" holds of the
leaving straight are in the 16:41 run (PARKCLOSE). Every CHECKSON run today had the sonar
switched off from the phone. The stops on the way to the centre in the CHECKSON runs were the
LiDAR (`FRONT_BOX`, 18:23:13), item 5.

## 5. LiDAR: moving objects only outside the long hallway (item 5)

Changed (Pi, `station_mode.RouteLeg.movers_only`, `LidarDistanceReader._movers_only_step`): on
every step of a forward run but the long hallway and its bumps — leaving (`STEP_STATION` bumps
and straight), both route turns, the backing step — while its `[LEG:..]` notice is fresh, the link
up, a route running and `[DRIVE]` agrees with the step, the sector limits, front box, slow zone,
hallway objects, side bands/sectors, rear box and rear bands do not hold or slow GARBY. Still
holding: a moving object predicted to reach it, the spin sweep `T=` for a turn (anything inside
the circle it sweeps, walls too), missing/stale scans, the operator stop, heading feedback; and
while leaving, anything within `LEAVING_CONTACT_CM` = 25 cm ahead of the front edge in the swept
corridor (`GARBY_LEAVING_CONTACT_CM`, 0 = off; the far wall stood 45-75 cm away at the centre on
the floor). A lost notice or a disagreeing `[DRIVE]` restores every limit. Zones shown:
`LEAVING_MOVERS_ONLY`, `TURN_MOVERS_ONLY`, `PARKING_MOVERS_ONLY`.

Cost of the owner's choice: a static object (a bin, a person standing still) farther than 25 cm
ahead while leaving, or beside the robot while it backs, does not stop it. The 2D LiDAR cannot
tell a standing person from a bin.

## 6. Turns led by the LiDAR (item 6)

Every gyro "90" on the floor ended 4-11 degrees short of the walls (`wall_before -4.2..-8.4` at
the centre turn, `PARK rear=CORRECTING err -9.3..-10.8` before parking) and needed a second spin:
the S3's `GYRO_SCALE` 100/90 reads about 10 % more rotation than the walls do. Now the last
`TURN_LIDAR_WINDOW_DEG` (25) before the commanded heading turn at `TURN_LIDAR_SPEED_HZ` (650,
~12 deg/s) and each fresh wall scan moves the stop to where the walls say square is (the hallway
walls; the parking wall for the turn before parking), at most 15 degrees from the command. Two
still scans then confirm. Model with the gyro 10 % off: `gyro=+81.3 lidar=8 align=OK
wall_before=-0.04 spins=1`. The MPU keeps the heading between scans and on the straights.
`GYRO_SCALE` itself was not changed (an S3 flash, and no longer needed for route turns).

## 7. Parking (item 7) — and the measured objection

Changed: square the rear to its wall once at the turn spot (two still scans; a wall not measured
within 4 s, or more than 15 degrees off, leaves the turn's heading), then back the whole step,
**8200 steps** on both routes, in ONE move at `BACKING_SPEED`. No measuring stops, no creep, no
extra 300. The Pi holds it only for a moving object near GARBY (item 5). Holds resume the rest; a
Continue part-way in skips the squaring (no spin beside the wall). More than 6 degrees of MPU turn
while backing ends it where it stands. Two defects found in the final review and fixed, each with
a test that failed first: with no wall to square to after a wall-led turn, the drift check now
measures from the heading the robot stands at, not the route target up to 15 degrees away (it
would have stopped the parking at once); and time the motion gate holds a squaring spin (a person
walking past the spot) no longer uses up the 4 s, which had left the model backing in 6 degrees
off square after a 6 s hold (`test_rear_parking` 2b and 2c, 2026-11-19 21:27 and 2026-11-20).

**Objection, with the floor numbers.** The four complete floor parkings of 2026-11-19 (a fifth was continued part-way) reached the wall after
6341, 6441, 6601 and 6605 steps from the turn spot (wall 73.9-77.9 cm from the LiDAR there;
146-149 steps per cm). A blind 8200 would push the rear 11-13 cm into the wall. So one
deviation from "don't mind the wall" remains: a contact guard. A fresh parking-wall scan that
predicts the nearer rear corner within `PARK_CONTACT_GUARD_CM` = 0.5 cm at the stop ends the same
single move there (scan age and braking at 147 steps/cm). Model, floor geometry: stopped 1.6 cm
from the wall after 6242 steps. A negative `PARK_CONTACT_GUARD_CM` switches it off; then the
rear reaches the wall and the wheels keep turning. With no wall in view the full 8200 run. The
leaving straight overshoots the centre for the same reason: 500 + 8200 steps is about 2300 more
than the centre-to-wall distance at the spots.

## 8. The app (items 8, 9)

Home now answers "Where is GARBY?" and "What is it doing?" in plain words, shows one main action
for the place (Go to the Collection area / Return to Base / Release stop / wait / ask the
supervisor), then the bin and air, then "System details · for the supervisor". An **i** at the end
of the top bar opens "How to use GARBY" (places, sending, changing the bag with shutdown, bringing
it back, the red STOP and its three choices, colours, when to call the supervisor;
`ui/HomeInstructions.kt`). Controls: "After the red STOP", "Sensors · for the supervisor", and
Developer → "Where GARBY is" and "Test a route" first. The Activity tab's return follows
`route.canReturn`. Firebase rules: the four new actions. Codex (the owner's chosen subagent) did
the model, view-model and Home work until its usage limit (resets 2026-11-21 01:30); Claude
reviewed every line against the real signatures and finished it.

## Verification (details in `artifacts/janitor-run-2026-11-19/VERIFICATION.md`)

* Pi: full suite 817 OK (52 skipped: Tk without a display, the opt-in app check), new
  `test_route_policy` (17) and `test_movers_only` (18, replacing `test_centre_turn`), updated
  disposal/parking tests.
* Firmware host: full runner PASS, 1025 checks (C++11 parse of both sketches, every test binary);
  new and rewritten checks in `test_rear_parking` (20), `test_navigation`, `test_controller`,
  `test_continue_run`, `test_route_reverse`; `test_parking_extra` retired.
* ESP32 executor target: compiles with no warnings (441126 bytes, `JANITOR-20261120`). The bridge
  source is byte-identical.
* App: 83 plain-Kotlin model tests compiled with kotlinc 2.4.21 and run (JUnit 4.13.2);
  `tools/static_quality_check.py` PASS and the cross-repo contract test (21) OK on 2026-11-20;
  Compose files are **uncompiled** (no Android SDK here).
* Monitor window tests under Xvfb: 82 of 84; the two map-label width checks fail the same way on
  the unchanged code.

## Deployment and what only the floor can show

* **MCU upload: Executor only** (`MAIN_EXECUTOR_CODE`, `JANITOR-20261120`). BLE bridge: none.
* Pi: the whole `RasPi/` directory (new `route_policy.py`) and a service restart: done on the
  owner's request at 2026-11-20 01:40 (SIGTERM to the bridge, the service's `Restart=always`
  started `JANITOR-20261120`; first LiDAR scan 01:40:37, no errors; robot not connected then).
* App: build the APK on the Windows PC; publish the Firebase rules (the four new actions).
* Not shown by any test: the LiDAR-led turn on the real scan smear, where the contact guard really
  stops (`PARK_REAR_EDGE_CM` 30 cm is unmeasured), the movers-only rule with real people, a robot
  started by hand from a wrongly set place.
