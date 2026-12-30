# GARBY deployment and acceptance

## The bin counts as full at 40 cm again, on a steady level — 2026-12-31

Use `BINLEVEL-20261231` for the complete executor sketch and the entire `RasPi/` directory. The S3
bridge stays on `TOFFIX-20261203`. Put the Pi's files in place first: an executor that wants 40 cm refuses
the frames of a Pi that still calls 90 cm full. Everything the section below asks for still has to be done.

1. Bin in its place, empty, lid closed: Home reads one steady level of 91-98 cm and **Has room**.
2. Lid open or bin out for a minute: the number moves seldom, the picture does not vanish, and no alarm sounds.
3. Hold a board 30 cm below the sensor for 20 s with the motors isolated: Home says **Full** and the
   log says `Threshold reached: bin level`. Take it away: **Has room** within about 15 s.

## Things at the side, dots, tilt recovery, parking and the self-started run — 2026-12-24

Use `SIDETILT-20261224` for the complete executor sketch and the entire `RasPi/` directory. The S3
bridge stays on `TOFFIX-20261203`. Verify that the Pi log or the phone's Developer tab reports both
expected controller build IDs. Supervise the first runs.

Before the first run, measure from the LiDAR's centre to GARBY's rearmost and front edges. Set
`PARK_REAR_EDGE_CM` (executor) and `GARBY_CHASSIS_REAR_CM` (Pi) together if the rear is not 22 cm.

1. On the bench, controllers on, emergency stop pressed: start the ToF sweep on the Developer tab with
   the thin armchair foot 40, 60 and 80 cm ahead, then with nothing ahead. The log shows
   `[TOF SEES ..]` and `[TOF LAG ms=..]`. The foot is seen at each distance.
2. Long hallway, a person standing or sitting 20 cm and more beside the body: GARBY passes. Nearer, at
   most one stop with a look.
3. The armchair foot in the path: GARBY stops short and holds. The foot beside the body: it passes.
4. Turn GARBY 10, 15 and 30 degrees while it drives: it slows, comes back to the centre without
   reaching the wall, and from 20 degrees spins back in place.
5. Park at the Collection area with a person standing behind GARBY, who then steps away:
   `[PARK back=FINISH ..]` and the rear ends at the wall.
6. Return to Base with the bin still full, then restart GARBY: no new run. Empty the bin for 10 s: the
   next full bin starts one.
7. Watch the phone's map for ten minutes with nobody near: no single dots within 2 m.

## Posture, the nudge, Collection parking and the run after a return — 2026-12-05

Use `POSTURE-20261205` for the complete executor sketch and the entire `RasPi/`
directory. The S3 bridge stays on `TOFFIX-20261203`; the app is unchanged. Verify that
the Pi log reports both expected controller build IDs.

1. The long hallway past an open door: `[HEADING FUSE ..]` shows `ctr` easing back to 0,
   not swinging between +4 and -4, and `y` crosses the centre line at most once per thing
   passed.
2. One person on each side of the hallway: GARBY runs straight between them, not angled.
3. Park at the Collection area with someone standing behind GARBY:
   `[PARK back=START ... wall=..]` shows the measured wall (not `-1.0`) and the rear ends
   at the wall.
4. Return to Base with the bin still full: no new run, reminder beeps, and the log says
   "GARBY came back to the Base with the bin not emptied". Empty the bin: the next full bin
   starts a run.
5. A trash bin 30-50 cm from GARBY's side: no stop. 10-15 cm: one stop and one look, then
   GARBY passes without stopping again. A bin reaching into its path still holds it.

## Step nudge, a seated person beside GARBY and the 44 cm body — 2026-12-05

Use `STEPNUDGE-20261205` for the complete executor sketch and the entire `RasPi/`
directory. The S3 bridge stays on `TOFFIX-20261203`; the app is unchanged. Verify that
the Pi log reports both expected controller build IDs.

1. A person seated 35 cm beside the body's side, feet forward, then 40 and 50 cm: GARBY
   passes without stopping.
2. A person standing 35 and 50 cm beside: no look, at most a short pause.
3. A person 20-30 cm beside the path: GARBY steps away 10 cm at a time, runs straight
   between steps, never aims at the far wall, and returns to the centre once past.
4. Hold GARBY on the long hallway for a minute, then step away: it drives on without a
   respin, and `[HEADING FUSE ..]` lines continue through the hold.
5. While it is held, turn it about 45 degrees by hand: it spins back to the hallway
   (`[HEADING STRAIGHT respin ..]`) and drives on straight.
6. Before setting `GARBY_CHASSIS_WIDTH_CM=44` on the Pi, take a LiDAR scan with nothing
   around GARBY. No return may lie 22-30 cm from the centre line.

## A person beside GARBY, a tilted GARBY, Reverse to start and speed — 2026-12-05

Use `SIDEPASS-20261205` for the complete executor sketch and the entire `RasPi/`
directory. The S3 bridge stays on `TOFFIX-20261203`; the app is unchanged. Verify that
the Pi log reports both expected controller build IDs. Supervise the first runs: the
cruise is 54 cm/s (was 42).

1. Long hallway, a person standing 35-50 cm beside the body's side: GARBY passes without
   a look. Note any pause.
2. Feet 20-30 cm beside the path: at most one look (`[TOF LOOK verdict=CLEAR ..]` in the
   log), then GARBY nudges away and passes.
3. Chair feet on both sides of the path, and a foot in the path: GARBY holds short.
4. Hold GARBY on the long hallway (stand in front), turn it about 45 degrees right by hand
   and step away: it spins back in place (`[HEADING STRAIGHT respin ..]`) and drives on
   straight.
5. Reverse to start from the long hallway: the turn-around logs `align=OK` or
   `CORRECTED`, and the `[HEADING FUSE ..]` lines on the way back show small `hdg`.
6. At 54 cm/s, watch for stalls with a full bin and test a stop at a sudden obstacle.

## ToF map, the look and nudging past still objects — 2026-12-04

Use `TOFMAP-20261204` for the complete executor sketch and the entire `RasPi/`
directory. The S3 bridge stays on `TOFFIX-20261203`, which both boards reported on
Dec 3. Verify that the Pi log reports both expected controller build IDs. The companion
app update draws the mapped points and keeps the cards' width.
[Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)

1. Supervised long hallway, a person standing with their feet about 15 cm beside the
   path: GARBY holds, shows "Looking closely at a low object ahead", sweeps slowly
   twice, then nudges away and passes. Note the hold time and the gap.
2. The same with the armchair beside the path, its feet about 15 cm from the body's
   side: the Map shows cyan squares at the feet, and GARBY passes them. With nothing
   moving, the phone never shows "Something low is moving near the path".
3. The armchair foot in the path: GARBY stops at least 20 cm short and stays,
   looking again about every 8 s. Move the chair away: it carries on.
4. A person steps beside the path during the look: the phone shows "Something low is
   moving near the path" and GARBY looks again.
5. A door leaf open into the hallway beside the path: GARBY nudges away and passes.
   With the leaf reaching into the path, it holds.
6. Phone Controls tab: open it while GARBY connects. The cards stay the full width
   and keep their size as the words change.

[Behavior and verification](docs/tof-map-2026-12-04.md)

## ToF fixes, sweep rule, bin threshold and threshold release — 2026-12-03

Use `TOFFIX-20261203` for the complete executor sketch, the complete S3 bridge
sketch and the entire `RasPi/` directory. Verify that the Pi log reports both
expected controller build IDs. The companion app update adds the ToF map, the
**ToF + servo** names and the 90 cm bin threshold.
[Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)

1. Idle, facing the open hallway: the Map's VL53L1X line reads a distance or "No
   target ahead" and the ToF map shows the forward reading.
2. Supervised, empty lane, at Base with the stop released: press Go. The route
   starts without a lasting "Checking low front clearance".
3. Start sweep with the stop released is refused. With EMERGENCY STOP on it sweeps,
   and Release ends it.
4. Read the empty bin's distance on Home. Report it if it is 90 cm or less.
5. Supervised, empty lane, EMERGENCY STOP on at Base: hold 4 kg or more on the scale
   for 10 s. The alarm sounds, the stop releases and the run starts after the
   warning. Repeat and press EMERGENCY STOP during the alarm: GARBY stays.
6. Idle for 10 minutes: no `BLE write glitch ... INSUFFICIENT_RESOURCE` in the log.

[Behavior and verification](docs/tof-fix-2026-12-03.md)

## Front optical sweep, shapes and doors — 2026-12-03

Use `TOFSWEEP-20261203B` for the complete executor sketch and the entire
`RasPi/` directory. Use `TOFSWEEP-20261203` for the complete S3 bridge
sketch. Verify that the Pi log reports both expected controller build IDs.
The companion app update draws door leaves; older apps skip them.
[Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)

1. Wheels lifted: start a Developer sweep and watch the servo cover ±64°
   smoothly, and check that the supply holds while it moves. Hold a thin pole
   about 50 cm ahead and compare its edge bearing in the two sweep directions
   on the phone. Adjust `SERVO_LAG_MS` if they differ.
2. Measure the hallway armchair's leg width and how far its arm reaches past
   the leg. Compare with `THIN_MAX_CM` (15 cm) and `THIN_OVERHANG_CM` (20 cm).
3. In a supervised, empty lane with a stop at hand: run the leaving straight
   and record where the wheels stop relative to the far wall (it should be
   the LiDAR centre, never the 60 cm optical hold).
4. Place a bin beside the hallway path, then a chair with its leg at the same
   place. Check that the bin passes and the chair holds with "Chair leg or foot
   near the path".
5. Open a hallway door outward and run the long hallway. Look for
   `Door leaf open into the hallway`, a violet square on the Map and a small
   offset away from the door, then the return to centre.

[Behavior and verification](docs/tof-sweep-2026-12-03.md) ·
[Thin-hold verification](artifacts/tof-sweep-resume-2026-12-03/VERIFICATION.md)

## Route optical clearance — 2026-12-02

Use `TOFROUTE-20261202` for both complete controller sketches and the entire
`RasPi/` directory. Verify that the Pi log reports both expected build IDs.
Use the matching companion app to see the contour in **Map**. The optional
profile travels in the existing leased map document.
[Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)

1. Secure GARBY with its wheels lifted and an empty bin. Time the servo's
   ordinary route sweep and verify settling at both ends of the fan. The
   Developer sweep uses a different optical window and bearing sequence.
2. With an empty, supervised test lane and a stop available at the robot,
   verify the leaving stop against the measured hallway centre. Record
   `[HEADING CENTRE ...]`, the far wall's distance and where the wheels stop.
3. Repeat with the actual thin, dark chair foot at sensor height, from several
   positions in the lane and under the site's lighting. Record detection
   distance, travel after the stop request and resumption after removal. Check
   a low object beside the hallway path with each steering direction permitted
   and vetoed. Compare the Map contour with the objects.
4. Check dropout and reacquisition with the wheels lifted. Look for
   `[TOF LOST:...]`, `[TOF READY]` and any `[TOF MAP:...]` session lines. A
   supervised run also needs supply measurements under motor and servo load
   to diagnose the Dec 1 power resets.

[Behavior and verification](docs/route-optical-sweep-2026-12-02.md)

## Optical surface sweep — 2026-12-01

Upload the complete `MAIN_EXECUTOR_CODE` and `BLE_Receiver-Final` sketches and
deploy the complete `RasPi/` directory for build `TOFSURFACE-20261201`. Install
the companion app with surface profiles. The setup uses the existing
`commands/frontRangeMap` and `map/frontRange` permissions.
[Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)

1. Secure GARBY with the wheels lifted and the bin empty. In stationary IDLE,
   enable front distance sensing and confirm the stop is released. Open
   **Controls → Developer → Optical range sweep**.
2. At the height of the VL53L1X, start with a flat target at tape-measured
   distances of 25, 50 and 75 cm. Compare the plotted profile and range at the
   centre and to either side. Check the actual servo angle and timing on both
   sweeps, including the reversal at each end.
3. Put a chair leg in the beam with another surface farther behind it. Use the
   **50 cm** or **1 m** scale, and check that the leg and background appear at
   their respective ranges with a break at the depth change. Repeat for the
   leg material and lighting at the installation. Move the leg out of the beam
   and verify its old returns disappear.
4. Stop the sweep and try leaving Developer, losing link, and applying the
   emergency stop in separate trials. Verify that the servo parks forward and
   full-field ranging resumes when enabled.

[Timing, field of view and data format](docs/optical-surface-sweep-2026-12-01.md)

## Optical range sweep — 2026-11-30

Deploy the complete `RasPi/` directory and upload the full `MAIN_EXECUTOR_CODE` sketch
(`TOFMAPFIX-20261130`). The bridge still uses `TOFMAP-20261130`. Upload the full
`BLE_Receiver-Final` sketch if its installed build predates sweep support. Use the updated
Android app and merge the `commands/frontRangeMap` and `map/frontRange` rules from its separate
repository into the deployed rules. [Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)

For a bench check, secure GARBY with the wheels off the floor and keep it idle with an
empty bin. With front distance sensing enabled and the emergency stop released, start the
sweep in **Controls → Developer → Optical range sweep**. Put a flat target at a tape-measured distance
and then place two targets at different distances and bearings. Compare readings at 0.5,
1 and 2 m, check left and right orientation, and time a complete pass. Try the materials
and lighting expected at the installation. Remove a target and verify its old returns fade.
Stop the sweep, leave Developer and apply the emergency stop in separate trials. Verify
the servo returns forward and regular ranging resumes when enabled. [Test limits and protocol](docs/developer-front-range-map-2026-11-30.md)

## Mobile front-range status and Continue run — 2026-11-30

Build the updated Android app from its separate checkout and deploy the complete
`RasPi/` directory for the firmware version reporting. The existing front-range
integration needs both complete `TOF-20261130` sketches. The Pi log reports that
ID for the bridge and the executor once each communicates. Verify installed
revisions before deciding which uploads are needed. [Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)

During supervised acceptance, check **Activity → General status → MCU → VL53L1X**
and the sensor line on **Map**. With the sensor reporting, Map shows a distance
when there is a fresh centre return. The status still appears without a LiDAR map
frame. To check route continuation, apply the emergency stop during a route and
wait for confirmation. Home should offer **Continue run**. Confirming it should
resume from the saved point when the robot's motion checks pass. A stop with no
saved route should offer **Release stop**. [Diagnosis and checks](docs/front-range-phone-2026-11-30.md)

## Ten-second automatic disposal thresholds — 2026-11-27

Deploy all of `RasPi/` and upload the entire `MAIN_EXECUTOR_CODE` sketch from build
`HOLD10-20261127`. **MCU upload requirement is Executor only.** The bridge build
`RUNSTART-20261123` forwards the new qualification digits in `SENSOR`.
The Pi service runs from this tree and loads its new files on the next start.
Use the matched pair for acceptance. With an older Pi, the new executor can use
its own weight qualification. With the updated Pi and older executor, the
executor rejects the extended frame and receives no automatic offer.

During supervised acceptance, isolate motion for alarm timing and use a clear
route for a dispatch check.

1. At armed idle at Base, test weight, bin level and gas separately. Record the
   first at-threshold measurement and the first alarm. Weight and warmed gas need
   at least 10 s of readings. At an exact three-second echo cadence, the bin
   qualifies at the 12 s check. Allow for the next `SENSOR` write and relay.
2. Interrupt each streak before it qualifies. Confirm a new full span is needed.
   Repeat the interruption during the 4 s warning. With every other sensor below
   threshold, the outbound cause must remain absent.
3. With the emergency stop latched, a qualifying source sounds the alarm while
   the wheels remain held. With the stop released at Base and the app closed,
   check that the full warning precedes `[AUTO DISPOSAL:…]` and that motion obeys
   the route's own gates. Repeat the stop during the warning.

[Report](docs/threshold-hold-2026-11-27.md) ·
[Verification](artifacts/threshold-hold-2026-11-27/VERIFICATION.md)

## Start-up and power-pull safety — 2026-11-27

The boot service runs `RasPi/` from this tree, so the Pi part takes effect at the service's
next start (a reboot, or `sudo systemctl restart garby-bridge`). Upload the full
`MAIN_EXECUTOR_CODE` sketch build `STARTUP-20261127` (it contains `BUZZER-20261125`).
**MCU upload requirement is Executor only.** The bridge forwards the executor's new boot line
unchanged. Mixed versions are safe: an older executor sends no boot line, and the Pi then says
so once. Older Pi software ignores the line.

With the wheels lifted or the route clear, and someone at the emergency stop:

1. Restart the Pi service and read the Logs tab: `Pi supply: ...` with the USB limit,
   `Start-up: ... ready after N s` for each part, then `Start-up complete`, or after 90 s
   what is still missing. Before the executor is flashed: `The executor has not reported its
   firmware ...`; after: `Executor firmware STARTUP-20261127 (last start: POWERON, up N s)`.
2. With a threshold reached at the Base, power the robot on: the alarm sounds at once, and
   the log says the automatic run waits 60 s after start-up. After that it starts as before.
3. Gas from a serial fixture right after the sensor board connects: no gas alarm until
   `Gas sensors warmed up` (3 min).
4. Send a phone Go while the Pi is still booting, before `The system clock was set ...`. It
   stays pending, and once the clock is set it is refused as expired if it was old. Press the
   phone emergency stop during the boot: it applies at once.
5. While GARBY runs, cut the Pi's power and power it on again: the log names the lost run
   with its last input voltage.
6. On the weaker supply only, and only if the owner wants the evidence: plug in both USB
   devices. Each trip is now a WARNING with what to do, and the LiDAR restarts after 30 s, not 2 s.

[Report](docs/startup-safety-2026-11-27.md) ·
[Verification](artifacts/startup-safety-2026-11-27/VERIFICATION.md)

## Threshold buzzer and automatic run — 2026-11-25

Upload the full `MAIN_EXECUTOR_CODE` sketch build `BUZZER-20261125`, then deploy the
entire matching `RasPi/` directory (`BUZZER-20261125`) and restart the Pi service.
**MCU upload requirement is Executor only.** The bridge relays the new `SENSOR` fields and
the executor's new lines unchanged. Mixed versions fail safe: the previous Executor treats a
frame with `ARM=1`, or bin/gas evidence with `AUTO=0`, as no offer.

With the wheels lifted or the route clear, and someone at the emergency stop:

1. Power on the executor: two short beeps.
2. With Emergency Stop latched, place 4 kg on the scale: within half a second a 4 s alarm
   (10 beeps), no motion, and on the Logs tab "Buzzer alarm: weight threshold reached" and
   "Automatic run waits: the emergency stop is on".
3. At the remembered Base, Release stop: the alarm sounds again and about 4 s later the
   outbound run starts by itself, with no Start.
4. Repeat with only the bin level (trash within 40 cm of the bin sonar) and with only the gas
   rule from a serial fixture.
5. Press Emergency Stop during the 4 s warning: no run; Release, and the whole warning sounds
   before the wheels may move.
6. Take the weight off: the reminder beeps stop and the log shows "Buzzer alarm ended".
7. After a Developer test that moved the wheels, confirm that nothing starts by itself until
   Go or the Developer place is set to Base.
8. Danger tab, GARBY parked at idle with the stop released: Shut down Pi is offered without
   the emergency stop, and after the next power-on a full bin starts by itself again.

Check the scale lines (`Scale: … kg (raw …, zero …)`) against a known mass. If the bin level
never appears, the log now says whether the sensor board sends no `ULTRASONIC` line or an
unusable one. [Report](docs/threshold-buzzer-2026-11-25.md) ·
[Verification](artifacts/threshold-buzzer-2026-11-25/VERIFICATION.md)

## Automatic disposal triggers — 2026-11-25

Upload the full `MAIN_EXECUTOR_CODE` sketch build `DISPOSAL-20261125`, then
activate the entire matching `RasPi/` directory. **MCU upload requirement is
Executor only.** The new Executor accepts the previous Pi's bin and load offer.
The matching Pi sends the gas field through the existing BLE bridge.

For supervised acceptance, start with GARBY armed and idle at its remembered
Base. With motion isolated, confirm that two measurements at 4.00 kg request an
outbound run. Repeat with only three valid bin echoes at or below 40 cm. Use a
serial sensor fixture on an isolated bench for the gas rule and verify
`[AUTO DISPOSAL:GAS]` is emitted for confirmed readings. Exercise a latched stop
and confirm all three trigger sources leave the wheels stopped. After Release,
verify GARBY stays at idle until a deliberate Start. During an ordinary obstacle
hold, verify the accepted route resumes on fresh clearance. [Verification report](docs/verification/2026-11-25-automatic-disposal/change-manifest.md)

## Bin sensor feedback — 2026-11-25

Deploy the entire `RasPi/` directory and start the service with build
`SENSORS-20261125`. Upload that build of the complete `MAIN_EXECUTOR_CODE`
sketch. **MCU upload requirement is Executor only.** Both changes use the
existing BLE and Android telemetry formats.

With motion isolated and Emergency Stop latched, boot with the installed bin
empty for tare. On the dashboard, look for a fresh zero, then apply a known
mass and verify the reported kilograms. Place a flat target at a known distance
under the bin sonar and verify the measured centimetres and later updates.
An explicit `ULTRASONIC:999` timeout should display **No echo** in the app that
supports this state. A silent level stream should show unavailable while gas
continues updating.

If weight remains unavailable, inspect the Executor USB console for tare status
and use the HX711 wiring and raw-count checks in the November 23 investigation.
If only level remains unavailable, check the bin sonar wiring and aim, then
capture the sensor board's 9600-baud output with exclusive access to its port.
[Pinout](MAIN_EXECUTOR_CODE/PINOUTS.txt) ·
[Load-cell investigation](docs/automatic-disposal-2026-11-23.md) ·
[Sensor feedback verification](docs/verification/2026-11-25-bin-sensor-feedback/change-manifest.md)

## Automatic disposal and load-cell checks — 2026-11-23

Upload the whole `MAIN_EXECUTOR_CODE` sketch and deploy the entire `RasPi/` folder,
both build `DISPOSAL-20261123`. **MCU upload requirement is Executor only.** Install
the executor first. It accepts automatic disposal only after the matching Pi is in place.
The existing BLE bridge relays the updated sensor packet and the executor's acceptance notice.

With the wheels lifted and Emergency Stop within reach, check the known distances just
above, at and below 40 cm. Three fresh echoes at or below the threshold should request
the route from idle at Base. A no-echo report clears the bin evidence. Repeat with
the bin sensor unavailable and two stable load conversions at 4.00 kg. Check the reason
in the Pi log. At the Collection area, with an unknown place, or after Emergency Stop
and Release, a qualifying reading must leave GARBY stationary.

Boot with the installed bin empty for tare. Record raw and displayed readings for the
two bags and a reference mass at the dispatch threshold, then repeat with the combined
load centred and off-centre. Use the recorded counts to distinguish filter lag,
calibration error, converter saturation and mechanical loading. A field calibration
procedure and gas references are available in the investigation. [Automatic disposal
and load-cell investigation](docs/automatic-disposal-2026-11-23.md)

## Dashboard sensor updates — 2026-11-23

Deploy the entire `RasPi/` folder and upload build `SENSORS-20261123` of the whole
`MAIN_EXECUTOR_CODE` sketch. **MCU upload requirement is Executor only.** The bridge
relays the existing `LOAD_CELL` line, and Android reads the existing Firebase fields.

For supervised acceptance, observe bin weight, bin level and the three gas readings
on the dashboard during idle, a run, an obstacle hold and a latched emergency stop.
Steady readings should refresh about every five seconds while sensors and links are
live. With the stop confirmed, a change in the weight on the tared scale should
reach the dashboard while the wheels stay stopped. Verify that an unavailable
weight clears its live reading and that a valid zero restores it.

## Home trip tracker — 2026-11-22

Install the updated Android app and deploy the entire `RasPi/` folder with `trip_progress.py`.
The new wheel-travel reports require build `TRIP-20261122` of the whole `MAIN_EXECUTOR_CODE`
sketch. **MCU upload requirement is Executor only.** The existing bridge relays the reports.
The existing Firebase operator read permissions cover the trip field.

For supervised acceptance, observe Home during outbound and return travel. The marker moves
along the path, stays put when GARBY holds and reaches the destination after parking. Check
that a lost connection labels the last position and that the live marker resumes when the
next report arrives. The trip estimate depends on wheel travel and the calibrated route.

## Location, LiDAR-led turns, one-move parking, movers-only holds — 2026-11-19 evening

Build `JANITOR-20261120` (the evening's `JANITOR-20261119` plus two parking fixes, 2026-11-20)
requires **Executor only**: the whole `MAIN_EXECUTOR_CODE` sketch, plus the whole `RasPi/`
directory (new `route_policy.py`) and a service restart. The BLE bridge source is byte-identical
(no S3 flash). Build the APK on the Windows PC and publish the Firebase rules (four new Developer
actions). Preserve `~/.local/state/garby/route-place.json`. Pi: done on the owner's request,
2026-11-20 01:40 (the service runs `JANITOR-20261120`); the executor upload and the APK remain.
Squaring check: walk past the robot while it squares up before parking; it must pause, then
still square (`[PARK rear=ALIGNED`) before `[PARK back=START ... square=WALL]`.

Supervised acceptance, emergency stop at hand, people warned:
1. Location: run A -> B, press the phone's STOP at B, Shut down, power on, Release stop: Home must
   say "At the Collection area" and offer **Return to Base**; it must run B -> A. Go must be
   refused at B. Developer → Where GARBY is: set Base / Collection area; Test a route both ways.
2. Leaving: with nothing in the way the far wall must not hold the straight; a bin within 25 cm of
   the front edge must; a person walking toward GARBY must.
3. Turns: `[HEADING TURN ... lidar=N align=OK spins=1]` with N > 0 at both turns; check squareness
   by eye. Before parking: `[PARK rear=ALIGNED passes=0]` or a small correction.
4. Long hallway: no `[HEADING CENTER` lines; `[HEADING HALLWAY ok`; watch the nudge bring GARBY to
   the centre line from where the leaving step left it.
5. Parking: one `[BACK:START]`; `[PARK back=WALL_GUARD gap=..]` expected at both spots (the wall is
   ~6400 steps behind the turn spot); measure the real gap and report it with the log. If the rear
   touches the wall, `PARK_REAR_EDGE_CM`/`GARBY_CHASSIS_REAR_CM` (30 cm, unmeasured) is too short.
   A person walking behind must hold it; walls, bins and the bands beside must not.

## Checks-on, location memory and 300 backward steps — 2026-11-19

Build `CHECKSON-20261119` requires **Executor only**: the whole `MAIN_EXECUTOR_CODE`
sketch, plus the whole `RasPi/` directory. The bridge source/protocol is unchanged; its
earlier pending requirements remain separate. This software task did not upload firmware,
restart the runtime, send robot commands or edit live database records.

Preserve `~/.local/state/garby/route-place.json` (or `GARBY_ROUTE_PLACE_FILE`) and the runtime
user across deployment. Confirm the existing phone retains Base/Collection point after
shutdown and reconnect, and changes to In transit when a route starts. A fault or lost link
keeps the last route record; it does not establish a new arrival. The November 17
UNKNOWN-on-fault behavior below is superseded by this persistent record.

For supervised acceptance, compare checks-on and read-only with the same geometry: a wall
beside the swept path must not veto steering away, while a thin object in the path, side veto,
missing scans and emergency stop retain their holds. Check stronger centring in both
directions, at doors and posts, and a caution-speed transition near the end of a straight.
Obstacle sonar now holds only long hallway route travel; low objects outside the LiDAR plane
are not covered during route turns/centring/leaving. Developer selections keep their scope.

The final backing budget is 10400 instead of 10100 steps on both routes; its last adjustment
requests 300 steps at creep speed, with the rear contact guard allowed to stop early. Check
`[PARK rear=EXTRA_BACK ...]` / `EXTRA_DONE`, a hold and Continue during that adjustment, and
measure the actual rear gap. LiDAR-to-rear-edge remains unmeasured (30 cm assumed); this
request changes steps, not chassis geometry. Current software evidence and remaining limits:
`docs/checks-on-location-2026-11-19.md`.

## Parking against the wall and the centre turn — 2026-11-19

Upload the whole `MAIN_EXECUTOR_CODE` sketch (`PARKCLOSE-20261119`, **Executor only**) and
deploy the whole `RasPi/` folder (`PARKCLOSE-20261119`; the service restart does it). The S3 is
unchanged. Before trusting "almost touching", measure the LiDAR centre to the robot's rearmost
point and set `PARK_REAR_EDGE_CM` and `GARBY_CHASSIS_REAR_CM` together if it is not 30 cm. Park
at B and A with the emergency stop at hand: the log shows `[PARK rear=CLOSING ...]` creeps and
`[PARK rear=WALL_REACHED gap=.. k=..]`; measure the real gap. Leaving a spot, the centre turn
starts without a `FRONT_BOX` hold (`CENTRE_TURN_FRONT_IGNORED` in the zone list). Steps:
`docs/park-close-centre-turn-2026-11-19.md`, "Floor checks".

## Route arrival database reporting — 2026-11-17

This change requires **Executor only**: upload the entire `MAIN_EXECUTOR_CODE` sketch
(`ARRIVAL-20261117`) and deploy the entire `RasPi/` directory (`ARRIVAL-20261117`). The
existing bridge forwards the new completion line; this does not remove any earlier pending
bridge upload requirement. Installed firmware and Pi deployment are unverified here.

After deployment, observe Firebase `devices/garby-bin-01/status` during supervised,
already-authorized route acceptance. A completed outbound route must show `POINT_B` and a
`lastArrival` naming Disposal area. A successful ordinary or continued return must show
`POINT_A`, `isAtStation = true`, and a Station arrival sourced from `RETURN_COMPLETE`.
While driving, current location must be `IN_TRANSIT`; faults and link uncertainty must make
it `UNKNOWN`. Confirm that boot, idle after a test/release, an incomplete route and RESET ACK
do not invent station arrival, and that reconnect replays the actual completed endpoint.

These fields report executor route completion; they do not measure physical arrival or slip.
Database rules must permit the Pi's existing administrative status writes and app status
reads. No live rules, records, services or hardware were changed by the software checks.
Exact source/build evidence and remaining limits: `docs/route-arrival-2026-11-17.md`.

## MPU scale, developer speed and map layout — 2026-11-17

Upload **Both** complete `BLE_Receiver-Final` and `MAIN_EXECUTOR_CODE` sketches and deploy
the entire `RasPi/` directory, build `TURNSCALE-20261116`. This includes prior pending source
changes; intermediate images do not require separate uploads. Installed versions remain
unverified by this software-only task.

The MPU scale is provisional: the owner estimated 100° on the floor for 90° reported.
`100/90` corrects rate and integration together; keep the requested target at 90°. Under
supervision, measure settled left and right turns from floor reference marks. If the scale
needs refinement, use `new = current * physical / reported` with measurements from both
directions; a discrepancy caused by slip, mounting or inertia is not proof of scale error.
Check both routes' heading behavior before accepting the new global MPU calibration.

Confirm the Developer speed settings: 2351 steps/s minimum/default (nominally 30 cm/s),
remote Slow/Fast 2351/4702, RunStart maximum 8000. These are wheel-speed settings, not
guaranteed chassis speed; ramps/short moves and measured-turn approach can be slower.
Verify braking and emergency stop with the payload; software counts cannot measure slip
or stopping distance. Selected sensor gates and all live leases retain their scope.

On the map, inspect the right sidebar's state/hold, scan status, bin sensors, range,
caption, hit count and zone information. Scroll for lower details. The canvas should
fill its panel, and the top button should say **Developer**. Other tabs retain visible
header holds and the emergency stop stays visible. Test at 800×480 and the owner's usual
window size. Source/test/build evidence: `docs/developer-turn-speed-2026-11-17.md`.

## Developer 90-degree floor turns — 2026-11-16

Upload **Both** complete sketches and deploy the entire `RasPi/` directory, all
`TURNTEST-20261116`. This includes the immediate turn stop and earlier RunStart updates;
no separate intermediate `TURNSTOP-20261116` executor upload is needed. Software builds do
not establish which firmware is installed. Saved flasher state reports no connected board.

In Developer tests, confirm **Turn left 90°** / **Turn right 90°** explain that GARBY must
be on the floor with its wheels down, and Cancel sends no movement. Deselect MPU and both
buttons must be disabled. For physical acceptance, supervise each direction on the floor,
measure the settled chassis angle, and verify the immediate endpoint stop. Keep the chosen
sensor checks active for floor acceptance. Missing MPU holds the test; unchanged heading
ends it as `NO_ROTATION` with the floor notice. An undetected MPU also needs its connection
checked. Confirm emergency stop and a lost test connection stop it once. The new 30-second
limit does not extend the 800 ms connection lease. No hardware action is part of these
software checks. Evidence and build configurations:
`docs/developer-90-turns-2026-11-16.md`.

## Immediate turn endpoint stop — 2026-11-16

Upload **Executor only**, the whole `MAIN_EXECUTOR_CODE` sketch, build
`TURNSTOP-20261116`. This turn change needs no additional bridge flash or Pi deployment.
Earlier `RUNSTART-20261116B` bridge/Pi changes keep their own deployment requirement;
installed revisions are unverified here. Saved executor flasher state has no board selected
or connected; compilation uses the documented ESP32 Dev Module, 4 MB, PSRAM disabled
configuration below, without an upload port.

After upload, verify the executor boot build ID. With the chassis able to rotate on the
floor, supervise short left and right turns, then both 90-degree turns, measuring the
settled chassis angle and observing any wheel slip or missed steps at the abrupt endpoint.
Lifted wheels cannot validate an MPU turn: the chassis must rotate. Confirm that a target
stop is followed by the usual settled heading/wall checks and that an obstacle, missing
heading and emergency stop still hold or stop the turn. No hardware action is part of the
software checks. Details: `docs/turn-force-stop-2026-11-16.md`.

## You decide when it moves — 2026-11-16

Pi only (`DECIDE-20261116`): restart the monitor from this folder; no MCU upload. Check on the
bench: start Manual disposal, let it hold, switch a read-only group: the stop latches and the
line above the tabs says why; Release stop leaves GARBY idle. Close the monitor during a held
route and reopen it: the route is stopped on connection, not driven on. Details:
`docs/operator-decides-2026-11-16.md`.

## Sides read-only — 2026-11-16

Pi only (`SIDES-20261116`): restart the monitor from this folder. No MCU upload for this
change; both boards still need `REMOTE-20261116`. Check: Controls → **Sides: read only** with
something right beside GARBY; the hold above the tabs clears, the side readings say "Reading
only", and the LiDAR footer says "Threshold bypass: sides". Turn it back to checks on before
leaving the bench. Details: `docs/side-read-only-2026-11-16.md`.

## Remote control — 2026-11-16

Upload **both complete sketches** and deploy the whole `RasPi/` folder, all `REMOTE-20261116`
(it includes `BACKTEST`, `REARPARK` and `CONTROLS`). Bench check with the wheels lifted:
Developer tests… → Remote control → Slow; hold ▲ two seconds and let go (both wheels forward,
then stop), the same with ▼, ◀ and ▶; hold ▲ and close the window (it stops). On the floor, Slow
first: nothing watches for obstacles while driving by hand. Details:
`docs/remote-control-2026-11-16.md`.

## Danger tab, start at boot — 2026-11-18

Pi (`DANGER-20261118`): deploy the entire `RasPi/` directory. **No MCU upload for this change.**
Still pending from earlier today: the executor sketch `PARKTURN-20261118` (Executor only).
App: a new APK with the Danger tab; database rules: merge the updated example (two new actions,
`PI_REBOOT`, `PI_SHUTDOWN`). Then, once on the Pi: `sudo python3 RasPi/install_startup.py`.
Check, wheels lifted or robot stopped: `systemctl is-enabled garby-bridge` says `enabled`;
`sudo -n -l` lists `(root) NOPASSWD: /usr/bin/systemctl poweroff, /usr/bin/systemctl reboot`; on the
phone, with the emergency stop confirmed, Danger → Reboot Raspberry Pi answers "the Pi is
restarting" and the Pi reports again about a minute later with the stop still on. Details:
`docs/danger-tab-startup-2026-11-18.md`.

## Two windows and logs in the monitor — 2026-11-16

Pi only: deploy the whole `RasPi/` folder (`CONTROLS-20261116`). **No MCU upload for this
change.** Still pending: the executor sketch `BACKTEST-20261116` (the bridge already has it).
To let the monitor's Restart reboot the Pi from an ssh session, run once
`sudo install -m 644 RasPi/49-garby-reboot.rules /etc/polkit-1/rules.d/`. Check: the monitor
prints one line naming `~/garby-logs/bridge.log`, the *Log* tab fills, **Developer tests…** opens
a second window with its own EMERGENCY STOP, and clicking a greyed-out Manual disposal explains
why. Details: `docs/gui-controls-2026-11-16.md`.

## Backward developer test — 2026-11-16

Upload **both complete sketches** and deploy the whole `RasPi/` folder, all
`BACKTEST-20261116`. The flasher log shows `REARPARK-20261116` built and uploaded to both
boards at 03:54/04:12 EST; this build contains it unchanged. Bench check with the wheels lifted:
Backward ~5 cm with LiDAR unticked turns both wheels about a quarter turn the other way from
Forward (result `-400` steps each). With LiDAR ticked, a box held behind the robot keeps it
still and the result names the rear check. Put a flat wall behind the robot and read the rear
wall's distance and angle on the Live line before the first floor parking. Steps:
`docs/backward-test-2026-11-16.md`, section 3.

## Rear-wall parking alignment — 2026-11-16

Deploy the entire matching `RasPi/` directory and upload **both complete sketches**,
all build ID `REARPARK-20261116`. This replaces the earlier `PARK-20261116` source
build, including its earlier pending executor changes; it does not require separate
uploads of those older images. No installation or physical acceptance is established
by the software checks. Current saved flasher state has no board selected or connected;
target compilation uses the documented production configurations below, not a port.

Before floor use, verify the LiDAR mounting yaw/reflection with a chassis physically
square to a flat rear wall. Two wall scans can establish relative alignment, but cannot
tell mounting error from chassis error without this physical reference. Keep the
existing calibrated parking counts and measure the final rear gap: outbound parking
still obeys the 35 cm rear box behind the configured rear edge; the station wall is
ignored only on its existing station step. A wall inside that stop box holds outbound
parking even when the wall is fitted correctly. No new clearance bypass was added.

Then supervise short rear approaches, rear-wall loss/recovery, an obstacle hold, a small
alignment correction with full spin clearance, emergency stop and continued parking,
before both complete routes. There is no rear sonar below the LiDAR plane. Detailed
procedure and saved software evidence: `docs/rear-wall-parking-2026-11-16.md`.

## Deployment-only folders and developer-turn fix — 2026-11-16

Deploy the whole `RasPi/` folder; since 2026-11-16 it contains only runtime files (no tests,
simulator or preview). Upload **only the executor** sketch, `DEVTEST-20261116`; the bridge's
`DEVTEST-20261115` is current. Bench check: with the wheels lifted, a Turn test now spins once
and reports that the gyro saw no rotation, and any hold ends a test at once with its cause
named. Run the software checks from the repository root: `python3 -B -m unittest discover -s
tests/pi -p 'test_*.py'` and `python3 -B tools/run_firmware_tests.py`.

## Developer tests and motion-hold diagnosis — 2026-11-15

This change requires **both complete sketches**, `DEVTEST-20261115`, and the whole matching
`RasPi/` directory. The owner confirmed the bridge is ESP32-S3 N16R8; select 16 MB flash and
octal PSRAM (`esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi`). Executor remains ESP32 Dev Module,
4 MB flash / PSRAM disabled. Saved port selections do not prove a present upload connection.

The developer panel remains disabled on older firmware. Once installed, begin with wheels
lifted, verify emergency stop, and use **Read sensors** first. Forward/single-motor tests can
deliberately omit selected sensor gates; keep them supervised. Test the default all-on gates,
each intended isolated combination, lost test connection, emergency stop and restoration of
normal route gates. A test ends at IDLE and requires a new deliberate start; it cannot resume
an interrupted normal route. Do not use a test result as proof of physical distance or braking.

The recent start hold is independently reproduced by recorded LiDAR data; the chassis outline
is still unmeasured. Identify the near return and measure the LiDAR/body geometry before
changing production clearance settings. Developer overrides do not calibrate that outline.
Procedure, wire contracts and saved verification: `docs/developer-tests-start-hold-2026-11-15.md`.
Source and software verification are separate from upload/physical acceptance, which were
not performed in this investigation.

## Phone control and headless — 2026-11-15

Pi only (`PHONE-20261114`): deploy the entire `RasPi/` directory. Before the app's controls
work, merge the rules example from the app repository into the database rules and add each
operator's uid under `operators/`. Then `bash RasPi/run_headless.sh doctor` and `start`.
`sudo python3 RasPi/install_startup.py` installs the boot service, which now runs
`run_headless.sh run` (saved log, status file). First-use steps are in
`docs/phone-control-headless-2026-11-15.md`; none has been run yet.

## Station steps, reverse run, map markers — 2026-11-14

Flash both complete sketches with build ID `REVERSE-20261114` and deploy the entire matching
`RasPi/` directory at the same time. This build replaces `CONTINUE-20261114` (it contains it):
if that build was never flashed, flash only this one. The executor's operator status line
gains `:REV=`, which an older Pi does not parse (its operator controls would read as
unsupported; emergency stop still works). The new Pi accepts the older lines.

New optional Pi settings, all in `RasPi/garby-bridge.env.example`: `GARBY_WALL_FAR_FIT`,
`GARBY_WALL_HEADING_LEARN`, `GARBY_WALL_HEADING_OFFSET_FILE`, `GARBY_STATION_WALL_MIN_GAP_CM`.
Two values wait for a tape measure: the chassis outline (`GARBY_CHASSIS_*`) and the sonar's
distance to the station wall when parked (`STATION_PARK_GAP_CM` in
`MAIN_EXECUTOR_CODE/SonarSweep.h`, an executor rebuild).

Acceptance steps (wheels lifted first, then supervised on the floor) and the log lines to send
back are in `docs/objects-station-reverse-2026-11-14.md`; none has been run yet.

## Continue run — 2026-11-14

Flash both complete sketches with build ID `CONTINUE-20261114` and deploy the entire matching
`RasPi/` directory at the same time: the executor's operator status line gains `:RESUME=`,
which an older Pi does not parse (its operator controls would read as unsupported; emergency
stop still works). The new Pi also accepts the older line. Keep the Pi stop-state and
request-ID files. Acceptance steps (wheels lifted first, then supervised on the floor) are in
`docs/continue-run-sonar-range-2026-11-14.md`; none has been run yet.

## Test2 turn recovery — 2026-11-14

Use matching complete bridge and executor sketches with build ID `RECONNECT-20261114`.
The bridge preserves turn-sweep protection across BLE reconnect and requires the executor's
turn-state replay after bridge restart. Both firmware images are required for that recovery
contract. A Pi test-only repair adds no new Pi runtime deployment; the earlier disposal
feature still requires the entire matching `RasPi/` directory and reviewed cloud rules.

Under supervised acceptance with the robot secured, interrupt BLE during a held turn.
Occupied, stale and missing turn-sweep evidence must keep it stopped after reconnect;
fresh clear sweeps must resume the interrupted turn. Repeat with a bridge-only restart:
no GO is permitted before executor turn-state replay. Confirm ordinary straight travel,
emergency stop and controller restart retain their existing behavior. These physical checks
were not performed in this software review. Installed firmware identity remains unknown.

Software checks do not establish physical safety. Historical serial inventories
and saved flasher selections do not prove that a board is currently connected.
Read current hardware state before uploading. Physical route direction, servo
position, LiDAR mounting and stop behavior require secured hardware acceptance.

## Manual disposal — 2026-11-13

Upload requirement for this change: **Both**, complete `BLE_Receiver-Final` and
`MAIN_EXECUTOR_CODE` sketches, build ID `DISPOSAL-20261113`. Deploy the entire `RasPi/`
directory and build/install the updated Android app (versionCode 6) on Windows. Review and
merge the supplied disposal-only Firebase rule example into the actual rules before
using app control. No rules, software, firmware or phone installation were deployed by
this task. Installed versions and earlier pending uploads remain unknown. The new images
include the earlier local source changes; no separate additional flash of those sources is
needed when these complete images are installed.

Follow [`docs/manual-disposal-2026-11-13.md`](docs/manual-disposal-2026-11-13.md) for Windows
build commands and a supervised acceptance sequence. Confirm cancel sends nothing, an
idle robot accepts a below-threshold request once, obstacles/heading loss still hold, and
emergency stop, busy/fault state, stale eligibility, duplicate requests, offline delivery and
reconnect cannot start a later unintended run. Arrival and the existing explicit return
are separate checks. Physical acceptance and low-end phone performance remain unverified.

## Local testing revision — 2026-11-13, heading recovery and scan age

The owner requested that these changes stay local for comparison with the remote
repository. No remote update is part of this task.

Both controller builds are `REVIEW-20261113`. This change requires the complete
`BLE_Receiver-Final` and `MAIN_EXECUTOR_CODE` sketches and the complete `RasPi/`
directory, with its required NumPy dependency. The executor fixes recovery through
STOP/sonar holds and requires walls after a long outage with a new reference.
The bridge expires steering permission from acquisition age; the Pi refreshes
that age after queue/writer-lock waits. Wire grammar is unchanged. Earlier
pending images and installed revisions remain unknown.

Evidence: `docs/review-fixes-2026-11-13.md` and
`artifacts/review-fixes-2026-11-13/`. No upload, Pi deployment, service restart or
live robot action was performed here.

For secured acceptance, record boot build IDs. Confirm STOP:MPU during a straight
or turn brakes and requires the recovered heading and wall pair, followed by
fresh GO/sonar clearance. Missing required walls must keep it stopped and fail
the segment at the original five-minute deadline. An ordinary obstacle with
valid heading must remain recoverable beyond five minutes. Capture Pi/executor
logs; software models do not establish physical alignment, slip or stopping
distance. Retain previous matching images and the whole Pi directory for rollback.

## Previous revision — 2026-11-12, holds that resume, sonar sweep, prediction

Executor build `NAV-20261112` plus the complete `RasPi/` directory; the bridge stays
`NAV-20261111` (unchanged source; flash it too if the S3 still runs an older build, since the
executor needs its M/W lines). Image hashes: `artifacts/obstacle-sweep-hold-2026-11-12/`.
Nothing was uploaded by this work. A Pi without this revision still works with the new
executor (the `[DRIVE]` lines are ignored), and an older executor with this Pi only loses the
ego-motion input (the prediction then assumes any robot speed from 0 to 75 cm/s).

Acceptance: bench steps B1-B4 and floor steps F1-F2 in
`docs/obstacle-sweep-hold-2026-11-12.md` (servo sweep and bearings, hold/low-power/resume
with a box and with a hand, a person walking toward the LiDAR, the pre-run centring lines,
people in the hallway), with a saved Pi log and the executor USB log. Rollback: reflash the
previous executor image and restore the previous `RasPi/` directory.

## Earlier revision — 2026-11-11, hallway navigation redesign

Build `NAV-20261111` on both boards plus the complete `RasPi/` directory, deployed
together: the Pi adds `T=`/`F=W` and wall fields, and the bridge<->executor UART lines
changed (an old executor rejects the new heading lines; an old Pi gives no turn
sweep, so turns hold `STOP:TURN_UNKNOWN`). Images and hashes:
`artifacts/navigation-2026-11-11/`. Nothing was uploaded by this work.

Acceptance follows `docs/navigation-2026-11-11.md`: calibration steps 1-8, bench
steps A1-A7 (wheels lifted; A4 checks that the new side band and spin sweep do not
see the robot's own structure), then floor steps F1-F2 with a saved log
(`bash RasPi/run_bridge.sh 2>&1 | tee ~/garby-$(date +%F-%H%M).log`). In the general
checklist below, step 10's tap/FRONT items and the nudge items of step 5 are
superseded: verify the yaw sign (A2), MPU turns with wall alignment and the
continuous steering instead. Rollback: reflash the previous images of both boards
and restore the previous `RasPi/` together.

## Earlier revision — 2026-11-09, front direction and circular scan

The [BLE investigation](docs/ble-establish-2026-11-09.md) records owner-reported
USB success and battery failure with the S3 fed through the Executor. Verify and
repair standalone power/startup before accepting battery operation. The Pi-only
diagnostic update needs complete `RasPi/` deployment and no MCU upload; it does
not repair supply voltage. Follow the report's single-input power checks and
require successful battery-only discovery/readiness plus stable rails/reset logs.

The [LiDAR left/right correction](docs/lidar-left-right-2026-11-09.md) is Pi-only.
Deploy the complete current `RasPi/` directory. The reported swapped lateral
readings use `GARBY_LIDAR_REFLECT_LEFT_RIGHT=1` by default, with the existing yaw
offset retained. While parked, verify objects at real left/right/front/rear in
both map and summaries. Motor turns/nudges were not confirmed reversed and are
unchanged. This correction needs no BLE or Executor firmware upload; earlier
unuploaded direction firmware remains a separate deployment item.

The [follow-up integration fixes](docs/front-direction-circular-review-2026-11-09.md)
change only the Pi runtime and monitor: acquisition age survives missing plot
geometry, missing sectors remain unavailable, and processing errors immediately
invalidate health and queue STOP. Deploy the complete updated `RasPi/` directory.
The executor source and `FRONT-20261109` image below are unchanged by the follow-up.

The owner confirms the November 7 build still ran backward. The
[current direction correction](docs/motor-direction-2026-11-09.md) sets the two
DIR polarities to `false/true`, with boot ID `FRONT-20261109`. Calibrated route
values and turn/nudge algorithms are preserved. Compile-only software checks
do not deploy this change.

For deployment, use the new executor image and the entire `RasPi/` directory,
including `lidar_map.py`. The S3 firmware is unchanged. The
[circular LiDAR view](docs/circular-lidar-2026-11-09.md) shows the current local
scan with up to 360 angular bins; the button returns to the eight summaries.
It does not locate the robot or build a persistent floor map.

Before floor acceptance, confirm the executor boot ID and DIR values, then
verify physical forward travel, motor sides and both named turns/nudges with
wheels lifted. While parked, put an object at the real front and real left;
check that the circular plot and eight summaries agree. Verify the mounting
offset from observation rather than changing it to match motor polarity.
Check stale scans disappear, the selected front/rear read-only bypasses retain
readings and Start behavior, and emergency stop remains latched. Follow the
current direction report for the remaining supervised route checks.

## Earlier revision — 2026-11-07, motor direction

The [direction change](docs/motor-direction-2026-11-07.md) reverses forward, backward, left, right and nudges through the
two DIR polarities in `MAIN_EXECUTOR_CODE.h`. Flash only `MAIN_EXECUTOR_CODE`, then power-cycle the robot. The S3 sketch and
the Pi are unchanged. Software tested only. Before any floor run, follow that report's checks in order. Its first
concern is which way the LiDAR faces, since the robot now travels the opposite way.

## Earlier revision — 2026-11-07, build B

The [centering revision](docs/centering-spec-2026-11-07.md) changes only the `BLE_Receiver-Final` sketch, including
`SteeringAssist.h`. Its image and hashes are in `artifacts/centering-spec-2026-11-07/`. Confirm
`[BRIDGE BUILD:CENTER-20261107B]` in the Pi log. Executor sources are byte-identical and `RasPi/` needs no change. Follow
that report's physical checks, starting with `ENABLE_LIDAR_CENTERING = false`. No upload was performed for this work. It
supersedes the [first centering revision](docs/lidar-mpu-centering-2026-11-07.md) of the same day.

## Coordinated revision — 2026-10-30

The latest [steering stability revision](docs/nudging-2026-10-30.md) requires the
complete updated `RasPi/` directory and `BLE_Receiver-Final` sketch including
`MpuHeading.h` and `SteeringAssist.h`. Its S3 build/evidence directory is
`artifacts/nudging-2026-10-30/`, superseding the earlier S3 SMS image. The current
executor source is unchanged: retain its matching operator/SMS/heading firmware.
Old numeric Pi steering packets lack required nearest-clearance/acquisition
evidence and cannot nudge with the new S3. Follow the revision's measured
corridor, isolated-object and loaded-run acceptance steps before claiming
improved straightness. No upload or runtime restart was performed for this work.

Use the complete updated `RasPi/` directory and both updated firmware sketches
for the [tabbed monitor/operator controls](docs/gui-operator-controls-2026-10-30.md)
and [important SMS notices](docs/sms-notices-2026-10-30.md). The latest matching
executor build and earlier paired source/binary hashes and software checks are in
`artifacts/sms-notices-2026-10-30/`; these images include the earlier GUI/operator
changes and supersede its operator-only binaries. Existing Android source does
not need changing for these local features. A matching compiled image is not
evidence it has been uploaded.

Preserve `~/.config/garby/operator-stop` and its adjacent `.request-id` reservation
file when deploying. Desktop/service processes must use the same configured
`GARBY_OPERATOR_STOP_FILE` and runtime-lock identity. The reboot button requires
confirmed STOP and existing OS permission for orderly `systemctl` reboot; it
does not install boot startup or grant that permission. Reboot leaves STOP
latched and requires explicit release and a new manual start.

After software review, hardware acceptance must be explicitly authorized and
performed with secured/lifted wheels and an accessible physical stop:

1. Verify actual servo default view (70 degrees), disable obstacle sonar and
   confirm ping cessation/position hold. Re-enable and confirm fresh-clear
   gating. Bin-level sensing must remain independent.
2. Verify emergency stop during movement, queued GO/start/return resistance,
   link loss and reconnection, explicit release to stationary IDLE, and no
   automatic route resumption. Measure real stop latency and braking distance.
3. Verify confirmed-stop coordinated restart, denied Pi reboot permission,
   missing acknowledgement, startup after OS reboot and retained stop state.
   The separate bin/gas board is excluded from the reset path.
4. Verify the preserved `CONTACT_NUMBER`, SIM/antenna/service and modem
   registration. With separate authorization for an actual text, confirm a
   message at the recipient handset. `+CMGS`/`OK` alone proves submission only.
5. Disconnect only Pi internet while keeping cellular service and controller
   links working; verify sustained internet loss and confirmed recovery. Verify
   a Firebase-only failure is described separately, and unknown/stale health
   data cannot report a false recovery.
6. Exercise sensor/link/thermal and route notices through controlled failure
   injection, then verify priority, coalescing, spacing and recovery pairing.
   Do not create a real overheating, unsafe motion or electrical fault for a test.

The modem now has one persistent UART owner; raw debug-console passthrough is
disabled. SMS cannot provide immediate notice during complete cellular/power
loss, and RAM notices can be lost across restart. Queued texts never delay STOP
or the motion safety loop. No live SMS, hardware upload or reboot was performed
by the recorded software verification.

## Build and prepare

Run from the repository root:

```powershell
python -B tools/verify_project.py
```

Verified target baseline: ESP32 core 3.3.11, NimBLE-Arduino 2.5.1,
FastAccelStepper 1.2.7, ESP32Servo 3.2.1, HX711 0.6.4;
The updated BLE bridge uses FQBN `esp32:esp32:esp32s3`; the main controller
retains `esp32:esp32:esp32`. See [S3/MPU wiring](BLE_Receiver-Final/NOTE.txt)
for GPIO8/9 I2C and RX18/TX17 bridge UART. Both sketches need updating for the
heading-segment notices. Android uses the checked-in Gradle wrapper (9.9.1), Java21,
and Android SDK 37.2 (target 37). On a network-share checkout, set an absolute
`garby.buildRoot` in `Garby_MobileApp/local.properties` to build on a local disk.
Host behavioral tests require MSVC C++ Build Tools on Windows
or g++/clang++ on Unix. Full validation exports each sketch's flashing binaries
under `artifacts/firmware/<sketch>/` and builds debug plus unsigned release APKs.

Flash the main controller, then BLE bridge, with wheels lifted and an accessible
hardwired emergency stop. Deploy the entire `RasPi/` directory; a single Python
file is insufficient. Install the new Android APK after updating all nodes.
The correlated return protocol is a coordinated release, not compatible with
old controller return acknowledgements.

New BLE notification framing also requires the complete Pi directory including
`ble_support.py`. After flashing, isolate the connection with the
[BLE connection guide](BLE_CONNECTION_GUIDE.md) before starting ROS/Firebase.

## Raspberry Pi configuration

Install ROS2/rclpy, sensor_msgs, and a built YDLIDAR ROS2 driver workspace.
Install the full dependency list into the Python used by the service for
Android/cloud telemetry and remote return requests:

```bash
python3 -m pip install -r RasPi/requirements-firebase.txt
```

Confirm that this Python can import ROS packages; an unrelated virtualenv can
hide them. For a lean local installation, use `RasPi/requirements.txt` instead
and omit `--require-firebase` from preflight. Without the optional Firebase SDK,
cloud updates and remote return requests are unavailable; local sensing and
BLE safety still operate. Installing the lean list does not uninstall Firebase.

For the desktop monitor, install system Tk support with
`sudo apt install python3-tk` on Raspberry Pi OS/Debian/Ubuntu and run the launcher
without `--headless` in a desktop session. The UI uses standard Tkinter widgets
and system fonts, with no third-party UI package. The headless service does not
need Tk or a desktop. `python3 tools/preview_ui.py` previews simulated readings
using only Python and Tk, without ROS or robot hardware.

Copy `RasPi/garby-bridge.env.example` to `/etc/default/garby-bridge` and edit every
deployment-specific path. The LiDAR and sensor board are detected from their data
on any port; `bash RasPi/run_bridge.sh --check-runtime` reports what was found (`WAIT`
when one is not there yet; `--require-devices` makes that a failure). A
sensor board on GPIO14/15 first needs `dtparam=uart0=on`. Sensor UART = 9600;
bridge-to-main UART = 115200. Set the Firebase service-account path privately;
do not put it into the Android app or source control.

For bin-distance feedback, deploy the whole `RasPi/` directory and use the updated
[Android app](https://github.com/YAKITORIHOSHI/Garby-Mobile-App). Verify a measured
distance, a reported no-echo event, and recovery to a measured distance on the Bin
card. A no-echo event shows **No echo**. A silent or disconnected sensor shows
**No data**. Use a target at a known distance to check accuracy within the bin.

```bash
set -a
source /etc/default/garby-bridge
set +a
source "$GARBY_ROS_SETUP"
source "$GARBY_LIDAR_WORKSPACE_SETUP"
bash RasPi/run_bridge.sh --check-runtime --require-firebase
bash RasPi/run_bridge.sh --headless
```

The launcher sources both ROS and the workspace overlay. Its defaults are
`/opt/ros/humble/setup.bash` and `/home/garby/ros2_ws/install/setup.bash`; override
them for the actual installation. Merely sourcing the ROS distribution does
not expose a workspace-built YDLIDAR package.

Optional service:

```bash
sudo python3 RasPi/install_startup.py --user garby
sudo systemctl start garby-bridge
journalctl -u garby-bridge -f
```

/etc/default/garby-bridge is optional (2026-11-18); the installer sets the current
checkout path and selected service user, and installs the phone's power permission. See RasPi/README.md for setup. The service starts headless and restarts on process failure.
No echo and missing scans remain fail closed; restarting a process is not proof
that sensors or communication are healthy.

Keep `GARBY_RUNTIME_LOCK_FILE` identical for production, the simulator, and the
BLE connection probe; the Pi default is `/tmp/garby-bridge.lock`. A second owner
exits with a lock error. Stop the owning service/process before switching tools.
The lock releases on exit, and its file remains; do not delete it while a program
owns it. GARBY only terminates its own LiDAR process group. If an older external
driver is running, stop its specific service/process before starting GARBY.

## Wheels-lifted acceptance

Record board IDs, firmware versions, configuration, payload, and serial logs.

1. Verify hardwired emergency-stop action, motor-driver reset/brownout behavior,
   regulated supplies, common ground, UART crossing, and safe sonar echo voltage.
2. Boot MCU/bridge with Pi absent: no wheel motion. Start Pi without scans:
   `STOP:WAITING_DATA` or `STOP:STALE`, never GO.
3. Verify `[MCU READY]`, BLE connection, and repeated-clear startup sequence.
   Restart each node separately and confirm recovery starts stationary.
4. Check LiDAR physical FRONT/LEFT/BACK/RIGHT with a target at known positions.
   Set `GARBY_LIDAR_YAW_OFFSET_DEG` from observation, not assumptions. FRONT must be
   the way the robot travels: back readings never hold a forward move.
5. Confirm both motors accept short target moves. A motor command rejection
   must stop both and report a route fault. Verify physical left/right wheel
   assignment against the nudge commands. Start must roll both wheels forward,
   then turn left; if it does not, use the table in
   `docs/motor-direction-2026-11-07.md` before changing anything.
6. Measure sonar at 20, 45, 60, 72, 120, 150, and 250 cm. Check the new 18000 µs
   echo window and center-servo settling. Disconnect echo: UNKNOWN must not
   release a local obstacle latch.
7. Trigger outbound. Introduce an obstacle while moving; verify braking and
   ongoing five-second HALT diagnostics. Remove it to a position producing
   **valid clear echoes** and clear LiDAR sectors. Confirm automatic resumption
   toward the remaining original target. Repeat at least ten times.
8. Block LiDAR alone, sonar alone, and both. Add a sonar obstacle while already
   waiting on LiDAR. Clearance must satisfy both when local sonar was involved.
   No manual reset should be needed for a normal cleared obstacle.
9. Stop `/scan`, unplug LiDAR, disconnect BLE, reboot the bridge, and restore
   each. Confirm STOP during loss and automatic segment recovery only after
   fresh confirmations. Record disconnect reasons and supply measurements.
10. (Superseded 2026-11-11 by bench steps A2/F1 of `docs/navigation-2026-11-11.md`;
    kept for history.) Mount the MPU level with +Z up. Check that a left heading deviation requests
    a right correction and vice versa; verify actual wheel response. A side
    obstacle must veto a correction toward it without inventing another turn.
    Verify 1°/0.5° hysteresis, bounded taps, cooldown, new FRONT after each planned
    turn, reference preservation across an obstacle pause, and tap cancellation
    on an MPU read fault or gap. Measure stationary gyro drift and the longest
    intended run; relative heading alone cannot establish lateral position.
11. Verify every outbound and return turn/distance with wheels lifted before
    floor tests. The step signs/numbers in `pointsRun.ino` were preserved.
12. At a completed destination, request return from Android. Confirm matching
    ACK, RETURNING, and DONE after arrival. Duplicate the same request ID during
    return: no extra STOP, restart, or second route. A generic `[IDLE]` must
    not report completion of an unrelated request.
13. Request return during incomplete outbound: stationary rejection/fault.
    Force a return segment failure: stationary fault and matching FAILED.
    Retries must not clear a route fault or replay the route.
14. Boot with the bin empty and HX711 absent. MCU readiness and UART/sonar polling
    must continue; weight must show unavailable. Restore the empty-bin converter,
    verify background tare, then add a known load. Two new valid samples must
    trigger. Disconnect it again: old weight must not trigger another cycle.
    Check calibration and the 20 kg plausibility limit against the installed scale.
15. Attempt a simulator or `check_ble.py --connect` while production owns the
    lock: it must exit without taking the connection. Stop production, then
    verify the same tool can acquire the lock. Repeat after a process crash.

For a route fault, physically return the robot to its known base, then use the
local supervised `[RESET]` recovery token. Do not use the app to guess its location.

## Reduced-speed floor acceptance

Perform these with supervision and a clear test boundary:

- Measure stopping distance and payload stability for empty/max load, lowest
  expected battery, and lowest-traction floor, including communication loss.
- Confirm the 95 cm front, 60 cm front diagonal and 22 cm side
  envelopes cover the whole chassis and worst measured stop distance with a
  margin. The diagonal limit assumes the chassis stays within 22 cm of the LiDAR
  to each side; a wider chassis needs this limit reviewed.
- Drive the hallway past its narrowest post, centered and about 20 cm off center,
  and confirm no `F=O` stop. Then place an object in the robot's path and one
  beside it to confirm each stops the robot at the expected distance.
- Confirm motor trim and nudge signs, then evaluate correction strength. Source
  numbers do not prove real steering performance.
- With the robot secured and a physical stop available, verify front and rear
  read-only controls bypass only their selected distance thresholds, keep live
  readings and preserve Start readiness. Confirm side obstacles, missing/stale
  scans and emergency stop still block motion. Verify confirmed SONAR_OFF parks
  the servo at DEFAULT_VIEW and does not itself block a deliberately requested
  move; re-enabling sonar must require fresh clear confirmations.
- Using secured, soft surrogates with nobody in the robot's path, verify coverage
  for open doors, wall protrusions, extinguishers, trash bins, and objects at
  different heights and side angles. The 2D LiDAR does not classify people and
  can miss a person outside its scan plane; do not use a person as a test target.
- Validate the stop envelope with an independent physical stop available. The
  software thresholds and host tests do not establish an injury-prevention
  guarantee or a human-detection capability.
- Complete several full load-trigger and bin-level-trigger cycles including monitored
  obstacle clearance and operator return.
- Verify live Firebase authorization/authentication, cached-value expiry,
  return readiness, return failure display, and phone reconnection. Confirm the
  app's robot state follows each executor state, that the return screen shows the
  matching ACK, DONE and FAILED reason, and that the RTDB rules allow the app's
  writes to `commands/reset` and `fcmInstallationId` only.
- Verify SIM registration/SMS and any externally configured FCM sender separately.

## Diagnosing a robot that stays stopped

| Diagnostic | Check |
| --- | --- |
| `path=STALE` | `/scan` publication, ROS overlay, LiDAR serial port, Pi/BLE writes, UART wiring |
| `path=BLOCKED` | Actual front/rear/side LiDAR target and sector orientation |
| `sonar=UNKNOWN` | Echo voltage/wiring, servo settling, sonar supply, target angle/range; no echo cannot prove clear |
| Valid clear path and sonar, confirmation below 3 | Look for intermittent bad echoes or STOP packets resetting the evidence |
| `[MOTOR] Wheel target rejected` | Stepper connection, speed/acceleration setup, library/board selection, driver wiring |
| `[ROUTE FAULT]` | Recover the physical position; do not replay the full route |
| BLE disconnect | Capture reason and supply/radio data; proper nominal power alone does not establish radio or scheduling health |
| Weight unavailable | HX711 wiring/power, empty-bin tare, calibration, converter samples, one-second freshness |
| Runtime lock unavailable | Stop the existing GARBY service/simulator/probe; check the shared lock path and access |

Sign off with recorded evidence. Until then the software is built and host-tested,
and physical operation remains unaccepted.
