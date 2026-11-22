@AGENTS.md

# Claude Code notes

Active sources: `RasPi/final_w_serial.py` and its helpers, `BLE_Receiver-Final/` (S3 bridge),
`MAIN_EXECUTOR_CODE/` (motor controller), `Garby_MobileApp/app/` (Android).
`RasPi/`, `BLE_Receiver-Final/` and `MAIN_EXECUTOR_CODE/` hold only deployable files; tests,
the Pi simulator and bench sketches are in `tests/` (`tests/pi`, `tests/firmware`, `tests/sketches`).
`WebConnect-GarbyController` is not production.
Newest findings: `docs/ghost-rear-bumps-2026-11-21.md` (owner: a green map dot with nothing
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
