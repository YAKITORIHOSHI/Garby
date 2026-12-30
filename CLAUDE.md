@AGENTS.md

# Claude Code notes

Active sources: `RasPi/final_w_serial.py` and its helpers, `BLE_Receiver-Final/` (S3 bridge),
`MAIN_EXECUTOR_CODE/` (motor controller), `Garby_MobileApp/app/` (Android).
`RasPi/`, `BLE_Receiver-Final/` and `MAIN_EXECUTOR_CODE/` hold only deployable files; tests,
the Pi simulator and bench sketches are in `tests/` (`tests/pi`, `tests/firmware`, `tests/sketches`).
`WebConnect-GarbyController` is not production.
The boot service (`garby-bridge.service`) runs `RasPi/` straight from this tree: an edit there is
live at the service's next start, so build multi-step changes in `~/garby-work/<task>/` first.
Newest findings: `docs/bin-level-2026-12-31.md` (owner, 2026-12-31, on the phone's bin card: "Look at the
full indicator ... why is it there? And why everytime it keeps vanishing and not stable"; then "40 cm" and "if
gas threshold reach, full, or heavy it MUST carry on by itself without human intervention". The 90 cm of Dec 3
sat 1 cm above the empty bin's floor, and the phone got single raw echoes: 68/131/95/144 cm within seconds with
the bin out, and one `-1` blanked the level. Now `bin_level()` is the middle echo of 15 s for the phone, the
monitor, the alarm and the run; full at 40; a stray echo no longer restarts the 10 s. Executor + Pi
`BINLEVEL-20261231`, **MCU upload: Executor only** (one constant and the build name since SIDETILT) + RasPi/ + APK;
Pi live, executor not flashed), then
`docs/side-tilt-2026-12-24.md` (owner, 2026-12-24, on Dec 5's `STEPNUDGE` run: still
people and things at the side stop GARBY, the ToF sweep "not accurate", "a random dot floating" on the map,
"depending on tilt of garby ... adjust its nudge intensity", off to the Collection area again after a
return, parking there "far again from the wall", the phone's LiDAR warning while the map was fine. Now:
LiDAR outline 44 cm and 5 cm beside it for still things (movers 10); a ToF shot counts 2.5 degrees around
its bearing (was 7), the servo lag is measured at rest, thin runs are judged at their edge and the 20 cm
overhang needs thin returns on both sides; the look uses 8 x 8 at 130 deg/s and a full-window second look
when it misses what held GARBY; returns of 0.5-1.5 MCPS within 80 cm count when neighbours agree (the
school's thin armchair foot: bench check open, `[TOF SEES ..]`); a lone 1-2 ray LiDAR dot within 2 m must be
solid or proven by travel; the inner wheel slows by up to 60% with the tilt, 90 cm lookahead, 6-degree limit,
spin back in place beyond 20 degrees while driving; parking looks again at rest and finishes the gap; the Pi
keeps `binToEmpty` until the bin was seen emptied for 10 s; `trip.stepsCm` and `launcher.boards` for the phone.
A scan of Dec 24 suggests the rear edge is ~8 cm behind the LiDAR, not 22: the owner must measure it. Executor
+ Pi `SIDETILT-20261224`, **MCU upload: Executor only** + RasPi/ + APK, not flashed;
`artifacts/side-tilt-2026-12-24/VERIFICATION.md`. The app (repository Garby-Mobile-App, versionCode 10) has the
tabs Home, Status, Map, Help and Developer, updates itself from its release and signs out at 5:00), then
`docs/posture-park-2026-12-05.md` (owner, 2026-12-05 night, after the 17:36-17:43
STEPNUDGE run: the nudge "goes sideways first", "Maintain the posture", "a little zigzag ...
looping and goes sideways again and again", Collection parking "far from the wall again", a run
to the Collection area by itself after Return to Base, a trash bin at the side stops GARBY "time
to time". The FUSE lines swung y +22/-12 cm with `ctr` pinned at +-4: with both sides vetoed
(Pi door-leaf bit left, a bin latched right) the executor did not steer at all and held 5 deg
toward a wall, and each flicker of the door-leaf bit took a new 10 cm step. The squaring timed
out after `CORRECTING err=-1.50` (a person behind) and dropped the wall: blind 8200 steps. The
bin read 64 cm (90) and nobody emptied it, so the return re-armed the run. The bin reached ~1 cm
into a centred body's path. Now: a veto limits the steering target to parallel, both vetoes hold
parallel; the Pi's edge bit keeps its side near for 120 cm and gives one step, further steps need
a low return beside the path, both sides near keep the step; after a clear look unexplained
returns lose the 7-deg allowance for 120 cm; the squaring's last measured wall sets the backing;
a completed return holds automatic runs until the bin is emptied (`SENT_BACK`, new text). Left
for the owner: a still object reaching into the path (or one the look cannot see) holds GARBY;
options in the doc. Executor + Pi `POSTURE-20261205`, **MCU upload: Executor only** + RasPi/,
executor flashed Dec 5 19:12 and never driven; `artifacts/posture-park-2026-12-05/VERIFICATION.md`), then
`docs/step-nudge-2026-12-05.md` (owner, 2026-12-05 evening: the ToF nudge's
turn "going to the wall", "Nudge away just a little - tilt to run straight forward - Nudge away
just a little again if needed", a person seated 0.35 m beside must not stop GARBY, and the body is
44 cm wide ("the whole robot below along with its chasis"). The 15:13 run on SIDEPASS had a wrong
S3 boot bias (-0.56 deg/s, executor drift clamp 0.2). The 15-degree route window turned the walls
away during a minute's hold, the respin spun 65.6 and 20 degrees toward a wall, and a vetoed side
blocked the way back to parallel. Now: drift up to 1 deg/s, the window follows the tracked axis,
the respin and the map use `parallelHeading()`, and a veto stops only past parallel. The nudge
steps 10 cm at a time at 4 degrees, up to 30 cm, and steps again once straight. The ToF
corridor/parking use 22 cm half-width; the Pi's LiDAR outline stays 60 until a self-return scan.
`shape()` moves returns for travel and needs witnesses within 20 degrees; a thin run is judged at
its centre. Seated 35 cm: 99/108 holds -> 0/108. Executor + Pi `STEPNUDGE-20261205`, **MCU
upload: Executor only** + RasPi/, not flashed (the robot runs SIDEPASS since 15:05:55);
`artifacts/step-nudge-2026-12-05/VERIFICATION.md`), then
`docs/side-pass-2026-12-05.md` (owner, 2026-12-05: a person "0.5m away at the
side" stopped GARBY, a 45-degree hand tilt "does not actually nudging", Reverse to start "was working
before but not anymore", "so slow": the 13:10 run spent 114 of 259 s on the long hallway held, ~90 by
the ToF, five looks in 35 s; the thin overhang is judged at the shot's bearing, the look map reaches
90 cm, after a clear look thin returns use the body corridor for 120 cm unless on both sides,
`[TOF LOOK ..]` log; a straight starting/resuming >20 deg off route spins back in place; turn walls may
move a turn by 14% (25 deg on the 180 turn-around: the S3 gyro reads ~10% high, `GYRO_SCALE` is the
follow-up); MAX_SPEED 8000 / CAUTION 5000 = 54 / 34 cm/s at the floor's 147 steps/cm (6160 was
42 cm/s); executor + Pi `SIDEPASS-20261205`, S3 stays TOFFIX, **MCU upload: Executor only** +
RasPi/, not flashed; `artifacts/side-pass-2026-12-05/VERIFICATION.md`), then
`docs/tof-map-2026-12-04.md` (owner, 2026-12-04: nudge away from still things close
to GARBY (door leaf, armchair, a person beside it), "when stopped then read the area", "map the
object using the ToF", cards whose width "suddenly goes lower": the Dec 3 17:41 LiDAR holds were all
on the path; the ToF thin rule (58 cm from the centre line) held for feet beside it and never
cleared; now the look: held 1.5 s at rest on the long hallway, 4 x 4 window, two passes at 90 deg/s,
posts <= 15 cm, seat between posts across the path <= 90 cm, moving = second pass new by 8 cm (not
within 6 deg of the ends: a still foot there looked forever); clear -> a 24-point odometry map that
explains route shots (no overhang), holds mapped points in the corridor (60 cm, released beyond 72),
keeps the nudge on until the rear passes; `[TOFM:1:..]` -> `frontRange.o` -> cyan squares;
`CONFIRMING_CLEARANCE` instead of a blip of LOCAL_OBSTACLE; phone `motionHold` settles 1 s; Controls
cards fill the width; executor + Pi `TOFMAP-20261204`, S3 stays TOFFIX, **MCU upload: Executor
only** + RasPi/ + APK, executor flashed Dec 5 12:26 (bridge log); the app was built and tested here with the Nov 30 toolchain;
`artifacts/tof-map-2026-12-04/VERIFICATION.md`), then
`docs/tof-fix-2026-12-03.md` (owner, 2026-12-03, testing TOFSWEEP: "No usable
front reading" and routes held at "Checking low front clearance" with nothing ahead: Short mode
reaches ~1.3 m and `OutOfBounds`/`WrapTarget`/`SignalFail` shots read as unknown and erased
sector readings; now no target, `SigmaFail` holds < 72 cm, unknown to 1.3 m, empty beyond, an
unknown shot keeps the last usable reading; ToF map card below the LiDAR map; "ToF + servo"
switch/toggle names; Developer sweep only while the emergency stop is latched (Release ends it);
bin full at 90 cm (clear 95; empty bin read 91-98 cm, ~1 cm margin); a qualified threshold at
Base releases a stop latched before the alarm (`release_stop_for_threshold`, executor reports
EMERGENCY_STOP last; a stop pressed during the alarm stays); S3 MTU-sized notifications end
INSUFFICIENT_RESOURCE write refusals; ClockWatch 0.25 s steps + scan high-water rebase (timesyncd
sub-2 s steps dropped scans); one WARNING/INFO per cloud outage (4G hotspot ~10% loss); the
16:09:49 stale stop was a maintenance `find /`; all three parts `TOFFIX-20261203`, **MCU
upload: Both** + RasPi/ + APK, on both boards from 17:38 Dec 3 (the log's build lines);
`artifacts/tof-fix-2026-12-03/VERIFICATION.md`), then
`docs/tof-sweep-2026-12-03.md` (owner, 2026-12-03: the VL53L1X sweep was
slow because it stopped at every bearing (a servo frame + 2 ms/deg, then one 20 ms single shot:
16.7 readings/s, 1.2 s to revisit an end bearing); now the servo (0-1023 written through
`map(pos, 0, 1023, 0, 180)`) sweeps without stopping at 250 deg/s and the sensor ranges back to
back (50/s), each result at the mid-shot bearing less `SERVO_LAG_MS` 30 (estimate), late reads
dropped; routes +-60 (holds +-50), survey +-70, Developer +-64; a <= 15 cm foreground run is a
leg/foot (`THIN`, corridor +20 cm, `LOCAL_THIN`), bins keep the body corridor, the leaving
straight's still far wall holds only within 25 cm; Pi door leaves (straight, 45-120 cm, >= 15 deg
off axis) set the `E` nudge bit from 250 cm ahead and are violet map squares (kind 4; app in the
independent checkout `~/garby-work/tof-sweep-2026-12-03/Garby-Mobile-App`, which also carries
Dec 2's Map profile); Pi and executor `TOFSWEEP-20261203B` retain the wider thin hold through
a missed width reading. S3 uses `TOFSWEEP-20261203`. Both uploads are pending.
See `artifacts/tof-sweep-resume-2026-12-03/VERIFICATION.md`), then Codex's
`docs/route-optical-sweep-2026-12-02.md` and `docs/optical-surface-sweep-2026-12-01.md`, then
`docs/threshold-hold-2026-11-27.md` (owner, 2026-11-27: gas, bin level
and weight each need 10 s at threshold before automatic dispatch. The Pi qualifies gas
on fresh UART reports after warm-up and confirms the bin level on three-second echo checks.
The executor times weight on HX711 conversion acquisition. `SENSOR` carries independent
`Q=<bin><gas>` flags through the existing bridge. A qualified source sounds the 4 s
warning and can dispatch from armed idle at Base. Pi + executor `HOLD10-20261127`,
**MCU upload: Executor only**. See `artifacts/threshold-hold-2026-11-27/VERIFICATION.md`), then
`docs/startup-safety-2026-11-27.md` (owner: check "the preparation and startup for
each one of every components for safety measures ... logging or any cause of the power pull":
USB over-current trips of the Pi 5's shared USB limit, with the LiDAR and the CH340 gas board on the
weaker supply, were only in the kernel journal; now `power_watch.py` logs supply, limit and every
trip, and the LiDAR waits 30-120 s after a trip instead of re-tripping every 2 s; `run_record.py`
names a run lost to a power cut; the Pi has no clock battery (clock 69 min slow until NTP at
18:06): phone requests other than ESTOP wait for the network time (`clock_state.py`; a Go/Return
tapped while off could pass as fresh), the cloud waits up to 90 s (no `invalid_grant` ERRORs), and
the stale-scan ERROR at a clock step is INFO; gas counts 180 s after each sensor port open (cold MQ
heaters); no automatic run for 60 s after the Pi starts or `[MCU READY]`; `startup_report.py`
logs part readiness, firmware vs the sketches and brownout/crash restarts; executor sends
`[EXECUTOR BOOT:FW=..:RESET=..:UP_S=..]`, lets the HX711 settle 500 ms before its zero (the zero
came from unsettled conversions) and drives STEP low first; Pi + executor `STARTUP-20261127`,
**MCU upload: Executor only**, not flashed; bridge unchanged;
`artifacts/startup-safety-2026-11-27/VERIFICATION.md`), then
`docs/threshold-buzzer-2026-11-25.md` (owner: no buzzer at the load, gas or bin
thresholds, and "bypass release stop and all and run all by itself": the executor had no alarm at
all and the Pi sent bin/gas only inside a run offer; now a 4 s alarm in every state, reminders,
boot beeps, and a threshold starts the outbound run after Release with no Start (Pi `AUTO=1` offer,
warning first, every motion gate; a latched emergency stop still blocks); scale zero band, stuck
HX711, `[LOAD ..]` and `bin_alerts.py` log lines; Danger tab allowed when parked without the stop;
phone reconnect diagnosed only (`RobotAlertWatcher` keeps the shared connection stream subscribed);
Nov 25 work copy lost at a power-off and replayed Nov 27; Pi + executor `BUZZER-20261125`,
**MCU upload: Executor only** + RasPi/, not flashed/deployed;
`artifacts/threshold-buzzer-2026-11-25/VERIFICATION.md`), then Codex's
`docs/automatic-disposal-2026-11-23.md` and `docs/verification/2026-11-25-*`, then
`docs/ghost-rear-bumps-2026-11-21.md` (owner: a green map dot with nothing
there, "a window reflection": the 15:28-15:32 floor log held the long hallway on FRONT stops of ONE
ray; `RasPi/scan_speckle.py` leaves out a 1-return segment until the 2 scans before agree (2-return:
1 scan) after the robot's `[DRIVE]` motion, NaN for every consumer and both maps; rear movers
(behind the spin centre) hold only on a course into the body closing >= 1 m/s
(`REAR_MOVER_MIN_CLOSING_CM_S`), parking step keeps the old rule (`MotionTracker.parking`); "far
person" stops were those one-ray holds, every person STOP was within 1 m; calibration bumps off
both routes (5 steps; `BUMPS`/RunStart C kept); Pi + executor `GHOST-20261121`, **MCU upload:
Executor only** + RasPi/, not flashed/deployed; `artifacts/ghost-rear-bumps-2026-11-21/VERIFICATION.md`),
then `docs/straight-park-2026-11-21.md` (owner, both routes: straight, not centred,
before the hallway run, nudge-centre while driving; "Park near the wall and not 1 foot away":
`checkHallwayBeforeLongRun` spins in place onto the wall axis when >1 deg off (holds wait, max 3,
never sideways); the sidesteps the owner saw at 12:25/12:28 were the pre-13:04 executor;
`PARK_REAR_EDGE_CM`/`GARBY_CHASSIS_REAR_CM` 30 -> 22 (station recording bound), backing step
12000 = limit, backs to the contact guard when the wall is measured, 8200 blind; executor + Pi
`STRAIGHT-20261121`, **MCU upload: Executor only** + RasPi/, not flashed;
`artifacts/straight-park-2026-11-21/VERIFICATION.md`), then
`docs/lidar-near-only-2026-11-21.md` (owner: LiDAR "too sensitive", people
beside or far away stop it, "break near like 1meter": movers hold only on the path (body + 10 cm
each side) within 1 m (slow 2 m, turn 1 m of the spin circle); `[DRIVE:F]` converted to floor
speed (78.4 -> 147 steps/cm, `GARBY_FLOOR_STEPS_PER_CM`); front diagonals' 60 cm counts only the
body's lane; `Front stop:` log names what tripped FRONT (120 unexplained FRONT holds on the
2026-11-21 floor log); Pi `NEAR-20261121`, MCU upload None, not deployed;
`artifacts/lidar-near-only-2026-11-21/VERIFICATION.md`), then
`docs/lidar-near-range-2026-11-20.md` (owner: "can't read 0.2 m sometimes": no code change; driver/SDK/Pi drop nothing above 0.1 m; the X3 reads close flat surfaces well but small things and edges at ~0.2 m return 13-49% of rays (triangulation optics), yet stay visible every scan for the holds; the unmeasured 60x60 outline treats returns within 30 cm as the robot itself and the station recording puts the real rear edge <= 22 cm behind the LiDAR: measure and set GARBY_CHASSIS_*, rear tied to PARK_REAR_EDGE_CM; `artifacts/lidar-near-range-2026-11-20/`), then
`docs/leaving-centre-2026-11-20.md` (owner: the leaving straight's fixed 8200
steps replaced by the LiDAR: the Pi fits the wall ahead and behind and sends `CX` on the
`STEP_TO_CENTRE` leg, the S3 forwards a `C` line, the executor stops at the midpoint (line fit of CX
against wheel position, learned steps/cm, last 10 cm slow, 8200 = limit and no-wall travel);
Reverse to start retraces the real travel (`RouteResume` `shortBy`); long hallway and parking
unchanged; build `CENTRE-20261120` on all three parts, **MCU upload: Both** + whole RasPi/, not
flashed, no hardware actions; `artifacts/leaving-centre-2026-11-20/VERIFICATION.md`), then
`docs/janitor-run-2026-11-19.md` (owner's 10-point list, evening of Nov 19: the 16:46 wall crash was Go pressed at the hallway end after a route fault; Go only from the remembered Base, Return to Base also from an idle robot at the Collection area via `[RESET:<id>:B]` (`RasPi/route_policy.py`), Developer place/route buttons; no stand-still centring, the nudge centres while driving, `checkHallwayBeforeLongRun` faults a robot not lined up with its hallway; LiDAR-led route turns; parking = square once + one 8200-step reverse with a wall contact guard (floor: wall 6340-6610 steps behind the turn spot); movers-only LiDAR holds on leaving, turns and parking; app Home/Controls regrouped with an 'i' guide; Codex hit its usage limit mid-app (resets Nov 21); Claude's session hit its limit during the final checks and was continued on Nov 20: two parking fixes (drift measured from the heading it stands at; gate holds do not use up the 4 s squaring), the app's `tools/static_quality_check.py` markers, README; `artifacts/janitor-run-2026-11-19/VERIFICATION.md`; Pi/executor `JANITOR-20261120`, Executor only upload + whole RasPi/ + APK + rules), then `docs/checks-on-location-2026-11-19.md` (Codex continued the interrupted
checks-on task: CF covers the swept path rather than side walls in diagonals; thin returns,
side vetoes and PATH STOP remain; centring grows from 5 to 15 degrees after 3 agreeing lateral
scans, width-mismatch handling; short wheel ramps resume missing travel; sonar only on long
hallway routes; route_place.py persists A/B/In-transit across shutdown; owner requested 300 more
backward steps for parking, finite creep with contact guard and saved Continue remainder;
Pi/executor `CHECKSON-20261119`, Executor only upload + whole RasPi deployment required,
no hardware actions in this task; app unchanged), then
`docs/park-close-centre-turn-2026-11-19.md` (owner: park "ALMOST touching the
wall": floor log showed `k=0.50/0.52` wheel travel and a 12-14 cm gap; two-stage backing with a
measured creep to 1.5 cm, no spin beside the wall, Pi rear bands ignore the parking wall; the
centre turn after the leaving steps (`STEP_CENTRE_TURN`, LEG flag 8) is held only by movers, the
spin sweep and side clearance; people who stop already release in ~0.8 s; stray `s` in
pointsRun.ino fixed; Executor + Pi `PARKCLOSE-20261119`, Executor only upload; app alerts and
route arrow prepared, not built), then `docs/warnings-rundown-2026-11-19.md` (owner: warnings rundown on the Windows
PC, where `Q:` is the Pi's share: no warnings left in GARBY code, MSVC host-test casts written out
with the ESP32 machine code proven identical by `objdump -d`, two library warnings left; Logs tab
white liquid-glass container with phone-only Copy/Clear; Controls on the shared marble; the
Android SDK is on that PC, so the app builds there with the cached Gradle 9.9.1 `-p` (the
wrapper will not start from the share); MCU upload None), then
`docs/status-logs-2026-11-19.md` (owner: Activity-tab general status from the
mirror's `parts` (`RasPi/part_status.py`, executor `[PARTS SIM= MOT= LOAD=]`), a Logs tab fed by
`cloud_control.LogPublisher` under a `commands/logs` lease, tabs Home/Controls/Map/Activity/Logs,
a just-plugged silent LiDAR re-probed every 3 s for 20 s; Pi + executor `STATUS-20261119`, not
flashed; JDK 21 is installed now but there is no Android SDK, so only plain-Kotlin files compile
here), then `docs/boot-start-without-devices-2026-11-18.md` (owner: the boot service checks
only the Pi itself; its preflight failed on an unplugged LiDAR/sensor board so GARBY never
started and the Danger tab stayed grey; those and Bluetooth power are now `WAIT`,
`--require-devices` for the bench; the installed service started by itself at 23:59), then
`docs/danger-tab-startup-2026-11-18.md` (owner: phone Danger tab with Reboot /
Shut down Raspberry Pi via `sudo systemctl` plus the moved "Restart Pi and controllers";
`RasPi/pi_power.py`, `PI_REBOOT`/`PI_SHUTDOWN`, `canPowerPi`; one-command boot startup
`sudo python3 RasPi/install_startup.py` with the `garby-power.sudoers` rule; parking and A <-> B
checked, one held case at B left for the owner; an absent LiDAR is searched for every 2 s and
started without a restart; Pi `DANGER-20261118`, no MCU change; the owner installed the boot
service and sudo rule that evening) and
`docs/pi-heat-resets-2026-11-18.md` (owner: "throttling ... overheats ... resetting": journal and
sysstat show light load, a working fan, no kernel under-voltage, one abrupt reset at 14:05:55;
headless runs now always log, a minute `Pi health` line with clock/fan/load/input voltage,
`video` group via the installer, builds at nice 10 with 2 jobs), then
`docs/parking-turns-2026-11-18.md` (owner's floor run: B -> A faced the station
wall, B froze after its last turn, the first leg stopped at the far wall; B -> A now turns left
twice like A -> B, rear-wall/turn wall corrections up to 15 deg for ~100-degree turns, leaving-step
sonar horizon, parking wall left out of R= with a 5 cm executor stop, MAX_SPEED 6160; build
`PARKTURN-20261118`, Executor only + RasPi/, not flashed), then
`docs/phone-controls-rundown-2026-11-18.md` (owner: every phone control
checked; the Pi's phone Developer handler called missing functions; phone arrows are Pi-timed
0.6 s nudges; Pi `PHONEDEV-20261118`), then `docs/runstart-2026-11-16.md` (owner: a RunStart tab in the Developer
window, a list of Forward/Backward/Turn left/Turn right/Bump calibrate steps with "+" and a bin,
locked once started, max speed and acceleration, no LiDAR/sonar/MPU checks; emergency stop,
Continue run and Reverse to start from the executor's saved exact place; `[TEST:id:P|C|U:..]`,
`[RUN AT/SAVED/CLEAR]`; lists up to 8000 steps/s since build `RUNSTART-20261116B` on all three
parts, `RUNSTART-20261116` (5600 cap) is on both boards. Before it the owner's
"weird noise, one motor" report: route motor code unchanged since Nov 15, the remote drove both
wheels fine, bench tests were held by the LiDAR on the desk), then
`docs/operator-decides-2026-11-16.md` (first saved log: a held Manual
disposal route survived closing the monitor and drove on by itself when the LiDAR cleared
or read-only was switched on; now both latch the operator stop; Pi `DECIDE-20261116`), then
`docs/side-read-only-2026-11-16.md` (owner: sides read-only, the third
LiDAR group; `side_disabled` makes `_side_status()` clear and drops the rear-half bands from
`R=`; spin sweep stays with front/back; Pi `SIDES-20261116`), then `docs/remote-control-2026-11-16.md` (owner: hold-to-drive arrows in the
Developer window, `W/S/A/D` mask 0, Slow 400 / Fast 2000 steps/s, no step value, no time limit,
no sensor gates by the owner's choice; `[TEST END]` on release, 500 ms lease, window must keep
saying "held"; build `REMOTE-20261116` on all three parts), then `docs/gui-controls-2026-11-16.md` (owner runs the monitor over `ssh -Y`; a
"Manual disposal that did nothing" was a running route held by bench objects inside the side
limit while the greyed button ignored clicks; Developer tests now in their own window, greyed
controls explain themselves, Log tab + `~/garby-logs/bridge.log` instead of the terminal,
`RasPi/49-garby-reboot.rules` for Restart over ssh; Pi `CONTROLS-20261116`; executor still on
`REARPARK`, `BACKTEST` executor not flashed), then `docs/backward-test-2026-11-16.md` (owner: "backward was not working at all",
wheels lifted: nothing could reverse on the bench, a lifted route faults at its first turn; new
Developer test `B` inside the parking rear scope, live rear-wall reading; build `BACKTEST-20261116`
on all three parts; the flasher installed Codex's `REARPARK-20261116` on both boards that morning),
then `docs/rear-wall-parking-2026-11-16.md` (Codex: parking squares the rear to its LiDAR wall,
D lines), then `docs/reverse-parking-2026-11-16.md` (both routes end by backing into their
parking spot: `RouteOp::BACKING`, Pi `R=`, bridge `[BACK:START]`/`GO:BACK`; likely-person label
needs motion relative to the drifting still scene; build `PARK-20261116` on all three parts;
the owner's flasher failed to build `DEVTEST-20261116`, so that was never installed), then
`docs/developer-tests-start-hold-2026-11-15.md` (a start that never moved was a
LiDAR side-band hold from returns at the body's front edge; Developer tests tab; stricter person
marker; executor `DEVTEST-20261116` with quiet test turns, bridge `DEVTEST-20261115`; tests moved
to `tests/`), then `docs/phone-control-headless-2026-11-15.md` (phone control and the map over
Firebase, `run_headless.sh`, thermal profile) and `docs/objects-station-reverse-2026-11-14.md`
(likely-person red dots, hallway objects, station steps, Reverse to start, far wall fit and LiDAR
mounting-angle learning, bench steps); progress is in `docs/work-plan-2026-11-14.md`. Before it: `docs/continue-run-sonar-range-2026-11-14.md` (Continue
run after an emergency stop, route step lists, 110 cm sonar range, two-echo forward stop) and
`docs/obstacle-sweep-hold-2026-11-12.md` (stuck-forever root causes, holds that
resume, low power, sonar sweep, moving-object prediction, pre-run centring, buzzer, bench steps), `docs/lidar-map-2026-11-12.md` (X3 scan truncation, radar map) and
`docs/navigation-2026-11-11.md` (navigation design, calibration).

```bash
python3 -B tools/verify_project.py --host-only 2>&1 | grep -vE '^PASS'
bash RasPi/run_bridge.sh --check-runtime
bash RasPi/run_bridge.sh --check-ble     # scan only; --connect needs wheels lifted
arduino-cli compile --fqbn esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi --build-path <scratch> BLE_Receiver-Final   # S3 N16R8 (owner, 2026-11-15)
arduino-cli compile --fqbn esp32:esp32:esp32:FlashSize=4M,PSRAM=disabled --build-path <scratch> MAIN_EXECUTOR_CODE
```

Load `garby-robot-maintenance` for protocol, firmware or field-triage work. It has the bench isolation
needed before running the bridge: this tree holds a real Firebase key and the operator stop latch.
Android cannot build here (JDK 21 yes, no Android SDK): plain-Kotlin model files and their JUnit
tests can be compiled with a downloaded `kotlinc` matching `gradle/libs.versions.toml`.

## Keeping token use down

- `final_w_serial.py`, `BLE_Receiver-Final.ino` and `MAIN_EXECUTOR_CODE.cpp` run to 2,000-2,800 lines:
  `grep -n` first, then read a range.
- Dated reports at the root, in `docs/` and in `artifacts/` are history. Read the newest one only.
- Filter test output with `grep -vE '^PASS'`. The full Pi suite (`python3 -B -m unittest discover -s tests/pi`) takes about 1-2 minutes; run
single modules from `tests/pi` while iterating (they import `raspi_path`, which puts `RasPi/` on the path).
