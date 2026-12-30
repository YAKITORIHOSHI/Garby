# GARBY project maintenance

## Ownership and workflow

- Keep this repository and its release package for robot source, tools and verification.
  Use links or an external checkout for Android interoperability. Keep app source, Gradle
  files, app evidence and APKs out of the repository and release package.
  [Garby-Mobile-App](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)
- Publish exactly one robot release named `Most Latest` (tag `latest`). Its sole asset is
  `GarbyMostLatest.zip`, a `git archive` of the published commit. Keep historical
  Test1/Test2 archives outside the repository. [Release notes](RELEASE_NOTES.md)
- Start with the README and relevant architecture sections. Apply the maintenance skill
  to runtime, firmware and protocol work. Current user instructions and authorization
  take precedence. [README](README.md) · [System architecture](SYSTEM_ARCHITECTURE.md) ·
  [GARBY robot maintenance](.agents/skills/garby-robot-maintenance/SKILL.md)
- After changes, use the verification and handoff skills. Summarize actual edits with
  file links, checks and skips, Pi deployment and the MCU upload requirement traced to
  production consumers (**BLE bridge only**, **Executor only**, **Both**, **None**, or
  **Unverified** with the missing evidence). Report actual upload status and any earlier
  pending firmware separately. Upload entire sketches.
  [Software verification](skills/garby-software-verification/SKILL.md) ·
  [Change handoff](skills/garby-change-handoff/SKILL.md)
- Use CLI Creator for durable command-line tooling. Its guidance grants no extra
  project or hardware permissions. [CLI Creator](skills/cli-creator/SKILL.md)

## Source and hardware boundaries

- `RasPi/final_w_serial.py` is the Pi entry point. Deploy all of `RasPi/` for its
  helpers. Keep `RasPi/`, `BLE_Receiver-Final/` and `MAIN_EXECUTOR_CODE/` for runtime.
  Keep tests, fixtures, the Pi simulator and bench sketches in `tests/` (`tests/pi`,
  `tests/firmware`, `tests/sketches`), and desktop helpers such as `preview_ui.py` in
  `tools/`. Bench sketches are fixtures.
- Edit root sketch source (`.ino/.cpp/.h`) per each sketch's `AGENTS.md`. Keep flasher
  caches, `.pio` and `.opencode` read-only. An authorized coordinated change can span
  Pi, bridge, executor, host tests and docs.
- Read the flasher UI or its read-only saved `project_state.json` for board choices.
  Saved state and old ports cannot prove a current connection. Installed packages
  and PlatformIO cannot establish the selected board.
- Flashing, live commands, service restarts, database mutations, SMS tests and OS
  reboots require specific authorization beyond source edits and software checks.
  Use authorization already granted for the action.

## Contracts that must survive changes

### Motion permission, heading and steering

- Fail closed on missing, stale or invalid path evidence. Preserve sequence order,
  acquisition age, confirmation intervals and the readiness handshake. Health,
  Firebase, UI and SMS never grant GO. Keep each PATH snapshot's LiDAR deadline
  through the bounded BLE queue and revalidate before GATT write. End-to-end age
  validation requires controller checks too.
- Keep `GARBY_LIDAR_REFLECT_LEFT_RIGHT=1` as the default. Reflect the lateral axis
  after yaw rotation for both maps, summaries, walls and nearest CL/CR. `0` keeps
  the prior sensor orientation on an alternate installation. The November 9 report
  covered LiDAR/map readings only. Preserve motor turns and DIR polarity.
  [LiDAR orientation](docs/lidar-left-right-2026-11-09.md)
- Stream one continuous bridge heading (`M`, 50 Hz) from boot across segments and
  BLE outages. The executor fuses it with wall scans (`W`) matched by scan age.
  `WL/WR/H` provide centring evidence independently of nearest-object `CF/CL/CR`
  clearance. The bridge derives per-side steering permission from clearance.
  A veto keeps the heading GARBY steers to from pointing toward its side past
  parallel to the hallway, and with both sides vetoed it steers to parallel. It never
  turns GARBY past parallel the other way (2026-12-05: aimed at the far wall, GARBY
  could not turn back; that evening, with no steering at all while both sides were
  vetoed, it held 5 degrees toward a wall). [Posture](docs/posture-park-2026-12-05.md)
  A repeated acquisition `A` cannot refresh
  permission age or be fused twice. Retain MPU heading hold without walls. [Navigation](docs/navigation-2026-11-11.md)
- Use a long-baseline fit only for `H` when it agrees with the near fit. Correct only
  `H` for learned mounting drift (`RasPi/wall_heading_offset.py`, up to 0.1 degrees
  per 3 m and +/-3 degrees total). Centre while driving with slew (8 degrees/s), a 90 cm
  lookahead, a 2 cm deadband and 5/2 cm hysteresis. Raise the 5-degree bound progressively to 15 degrees
  near a wall after three agreeing lateral scans. Steering follows the tilt (owner, 2026-12-24): from
  `TILT_FROM_DEG` (6) off the heading it steers to, the inner wheel may slow by more, up to
  `TILT_SPEED_CUT` (60%) at 20 degrees, and past `TILT_SLOW_DEG` (8) GARBY keeps the caution speed until
  within 4. The speed difference
  between the wheels starts from their real speeds, and a change of speed keeps it. Tune in `HeadingControl.h` (executor)
  and `SteeringAssist.h` (bridge). [Floor checks](docs/checks-on-location-2026-11-19.md)
- Every route turn is MPU-measured. Within `TURN_LIDAR_WINDOW_DEG` it slows to
  `TURN_LIDAR_SPEED_HZ`. Fresh side walls set the square stop (rear wall before
  backing), within `TURN_ALIGN_MAX_CORRECTION_DEG` (15 degrees) of command or
  `TURN_ALIGN_MAX_FRACTION` (14%) of the turn when larger (25 degrees for Reverse to
  start's turn-around: the S3 gyro reads up to 10% high, 2026-12-05). Two
  agreeing still scans confirm an ordinary turn. Use the MPU end target without
  walls. Developer turns are MPU-only. [LiDAR-led turns](docs/janitor-run-2026-11-19.md)
- At rest before the long hallway, `checkHallwayBeforeLongRun()` checks the
  `HALLWAY_START_MAX_ERROR_DEG` route tolerance and two agreeing wall scans within
  15 degrees of route when available. A failed check faults at rest. More than
  `HALLWAY_STRAIGHT_DEG` (1 degree) off the measured axis calls for an in-place spin
  under full turn gates, waiting through holds and remeasuring, up to
  `HALLWAY_STRAIGHT_MAX_SPINS` (3). Centre during the straight. Keep sidesteps
  out of routes. [Straight start](docs/straight-park-2026-11-21.md) A straight that
  starts or resumes more than `STRAIGHT_RESPIN_DEG` (20 degrees) off the hallway (the
  walls' axis while they steer it, else the route's) spins back in place the same way
  first (owner, 2026-12-05: turned 45 degrees by hand). The same while it drives (2026-12-24): it stops, then spins
  back under the turn gates. The route's heading alone drifted 30 degrees in a held minute and spun GARBY
  toward a wall.
  [Tilted GARBY](docs/side-pass-2026-12-05.md) ·
  [Step nudge](docs/step-nudge-2026-12-05.md) · [Tilt](docs/side-tilt-2026-12-24.md)
- Invalid MPU triggers `STOP:MPU`. Require heading to start a route and finish
  turns. Brake on stream loss and wait `HEADING_RECOVERY_MS` (5 min, low power
  after 10 s) before faulting. A new S3 reference after the outage needs walls
  confirming the route grid within 8 degrees. An interrupted turn can still
  show the old hallway.
- Re-estimate gyro bias only outside turns, after at least 1 s with STOP latched
  or the executor reporting IDLE, OUTBOUND COMPLETE or ROUTE FAULT. Limit correction to 0.2 degrees/s per window
  and 1 degree/s from boot.
- On `[MCU READY]`, end bridge segment/turn notices and restart the executor's
  route frame. `[MCU ALIVE]` is a recovery ping. Both preserve the bridge heading.
- `waitUntilMotionPermitted()` waits for fresh GO, cleared STOP and applicable
  sonar clearance. A new STOP holds again. A segment fails only on explicit reset,
  operator stop, latched fault, rejected wheel command, wrong-way or step-limit
  turn, or heading timeout. After 10 s without clearance use 80 MHz and slower
  status polls. Keep the optical sweep active on a guarded straight so its
  bearings stay fresh. Restore normal power on clear evidence before motion. The buzzer
  beeps driving, chirps held and stays quiet idle, parked, faulted or stopped by
  the operator, apart from the threshold alarm below and two beeps at power-on.
- Rising step count means forward. Keep `false/true` DIR in `MAIN_EXECUTOR_CODE.h`,
  calibrated route signs/angles and wiring. The first MPU turn checks and can
  swap the assumed wheel sides. Steering uses that result. Open-loop step counts
  cannot prove wheel motion or measure slip. Require new evidence to change
  direction settings. Check the reported direction with
  `tests/firmware/test_motor_direction.cpp`. [Motor direction](docs/motor-direction-2026-11-09.md)

### LiDAR clearance and tracking

- Chassis zones add evidence to sector limits. The outline is environment-configured.
  The owner measured the width at 44 cm (2026-12-05). The Pi's
  outline uses it since 2026-12-24: no recorded scan has a return of GARBY itself 22-30 cm from the centre
  line. The lengths are unmeasured. FRONT stops at 95 cm. Front diagonals stop at 60 cm only in the
  body's lane: the width plus `still_margin_cm` (5 cm) each side for what stands still (owner, 2026-12-24:
  "already at the side of garby meaning it won't collide"). Movers, the slow zone and the rear box keep
  10 cm. That limit is the only stop beside
  FRONT inside the assumed outline. Unknown lane uses the full diagonals, which
  always feed CL/CR. [Lane clearance](docs/lidar-near-only-2026-11-21.md)
- Keep the front box in that lane to 95 cm, slow zone to 160 cm (`F=W` -> `GO:SLOW`), side bands
  within 2 cm of the body, spin sweep `T=` and rear box/bands `R=` in
  `RasPi/hallway_geometry.py`. The forward bands run from spin centre to front
  edge. Require clear `T=` from `[TURN:START]` through `[TURN:END]`. Sweep halves
  follow front/back read-only, the front box follows front read-only, and side
  band bypass belongs to sides read-only.
- Filter every scan before all consumers and both maps (`RasPi/scan_speckle.py`).
  After compensating `[DRIVE]` motion, a one-ray segment needs a match within
  6 cm in each of the two preceding scans. A two-ray segment needs a match in
  the preceding scan. Segments of three or more pass immediately. Unsupported rays become NaN. Nearer than `LONE_RANGE_CM`
  (200) one or two rays count only as a real thing (2026-12-24): SOLID, three or more returns within 8 cm
  there on one of the last six scans, or PROVEN, six sightings over 25 cm of GARBY's own travel. A rod or
  wire under about 2 cm is therefore noticed only after 30-50 cm of driving. Keep every ray on the first scan,
  a gap over 0.6 s or a filter fault. Preserve scan freshness and clearance
  limits. A wider match, fewer confirmations or filtering segments of three or
  more returns needs a new owner request. The added delay is about 0.35 s for
  one ray and 0.17 s for two.
  [Ghost returns](docs/ghost-rear-bumps-2026-11-21.md) · [Dots](docs/side-tilt-2026-12-24.md)
- `RasPi/motion_tracker.py` adds evidence for movers on course into the path
  (body plus 10 cm each side, 20 cm ahead and 10 cm behind). `F=O` needs contact
  within 2 s and `MOVER_STOP_GAP_CM` (100 cm). `F=W` needs 4 s and
  `MOVER_SLOW_GAP_CM` (200 cm). `T=O` uses 2 s and 100 cm from the spin circle.
  Front read-only bypasses this evidence.
- Behind the spin centre require a course into the body itself and relative
  closing speed of at least `REAR_MOVER_MIN_CLOSING_CM_S` (100 cm/s), within the
  same gaps. Rear turn holds use that speed toward the spin circle. Widening the
  gaps, lowering that speed or adding rear margins requires an owner request.
  During route parking (`MotionTracker.parking`) or any backing move, a mover
  GARBY closes on can hold it. The spin sweep still holds returns in
  its circle. [Rear movers](docs/ghost-rear-bumps-2026-11-21.md)
- Use `[DRIVE]` for ego motion or report speed unknown. Convert `[DRIVE:F]` from
  nominal 78.4 steps/cm to floor 147 (`GARBY_FLOOR_STEPS_PER_CM`) once in the Pi.
  Remove robot rotation using scan wall heading. The red **likely person**
  marker requires a person-sized, non-flat track moving over the ground. When
  most tracks drift together along the travel axis within wheel speed, require
  motion relative to those tracks. Labels and drift do not enter clearance.
- Describe the marker as an estimate for the map/log. The 2D LiDAR and legacy
  `H` packets report generic returns. Injury-prevention claims require separately
  validated people sensing and physical stopping-distance evidence.
- `RasPi/scene_objects.py` needs two fitted walls 120-450 cm apart. Exclude fixtures
  and end walls. Mark objects on the map and add `F=W` for one in path beyond the
  slow zone and within 4 m after three scans. Front read-only bypasses it.
- A straight cluster at a wall (8+ points, at most 3 cm spread), 45-120 cm long
  and at least 15 degrees off the hallway axis is an open door leaf (owner,
  2026-12-03). From 250 cm ahead of the front edge until passed, held 1 s, it
  adds its hinge side to the `E` edge bits for the executor's existing hallway
  nudge. It grants no permission. A leaf in the lane meets the ordinary limits.
  Map marker kind 4. [Doors](docs/tof-sweep-2026-12-03.md)

### Routes, leaving and station steps

- Both five-step routes in `pointsRun.ino` leave forward to the hallway centre,
  turn left, run the long hallway, turn left and back into the spot. Removing route bumps
  starts the long hallway 500 steps (~3.4 cm) earlier. Keep `RouteOp::BUMPS`,
  `runCalibrationBumps` and RunStart **Bump calibrate** (`C`) in the app and
  monitor. Restore route bumps only at the owner's request.
  [Current routes](docs/ghost-rear-bumps-2026-11-21.md)
- Keep `BACK_DISTANCE_HOLDS_MOTION` false. Forward moves ignore rear distances
  and rear-half side bands. Keep readings and missing/stale coverage holds.
  Turns retain full spin sweep. Reverse to start turns around and drives
  forward, undoing a backing step forward without turning.
- The leaving straights and return backing step carry `STEP_STATION`. With
  link up, a running route and fresh `[LEG:..]` (3.5 s), exclude long straight
  wall pieces and short joined pieces from LiDAR holds (`RasPi/station_mode.py`).
  Losing the notice restores ordinary limits. Station turns skip wall alignment.
  Only reverse traversal of the leaving steps currently faces the station wall
  forward. Keep the expected-wall sonar rule (`STATION_PARK_GAP_CM`, unmeasured).
  [Station and reverse](docs/objects-station-reverse-2026-11-14.md)
- Movers-only LiDAR rules cover a forward route's leaving straight, both turns
  and backing (also flagged leaving bumps if restored). Require link up, the
  route running, fresh `[LEG:..]` and fresh `[DRIVE]` consistent with that step
  (`_movers_only_step()` in `RasPi/final_w_serial.py`).
  Skip static sector, box, band, slow-zone and hallway-object holds. Keep mover
  stops, full `T=` spin sweep including walls, fresh scans, operator stop and
  heading gates. Leaving also holds within `LEAVING_CONTACT_CM` ahead of the
  front edge in the swept corridor (25 cm, `GARBY_LEAVING_CONTACT_CM`, 0 disables).
  Preserve `STEP_CENTRE_TURN` (8). Missing or disagreeing telemetry, the long
  hallway and reverse runs use ordinary limits. Expand scope only at the
  owner's request. The executor's independent low optical guard also covers
  the centre-led leaving straight. [Movers-only steps](docs/janitor-run-2026-11-19.md)
- `driveToHallwayCentre` runs on the leaving straight. A fresh forward
  `[LEG:..:S:..]` with `STEP_TO_CENTRE` (16, `RouteResume.h`) enables `CX`, the
  spin centre's travel to the midpoint of unmasked front/rear wall fits
  (`rear_wall.fit_front_wall` for the wall ahead). Require walls parallel
  within 3 degrees and 120-450 cm apart. Forward an age-checked
  UART `C`. Fit `CX` against wheel position at acquisition to estimate centre
  and floor steps/cm. Require two agreeing scans. Use 1200 steps/s for the last
  10 cm, bound the stop by braking distance and use 8200 steps as limit and
  fallback. Use `CX` for leaving position and the optical travel envelope.
  It grants no path permission.
  Carry actual travel (`RouteResume.shortBy`) through Continue and Reverse to
  start. [Leaving to centre](docs/leaving-centre-2026-11-20.md)

### Reverse parking

- The final step backs (`RouteOp::BACKING`, leg `K`). The preceding turn faces
  away and aligns to the rear wall. Fit `RD/RH` before station masking and send
  age/acquisition-checked UART `D`. Square with two agreeing still scans under
  full turn gates and MPU supervision. Limit corrections to 15 degrees and
  four passes, then accept 1.5 degrees. Keep the turn heading if the wall is
  over 15 degrees off or unavailable after `PARK_SQUARE_WAIT_MS` (4 s, excluding
  turn-gate holds). Skip squaring on Continue part-way in and omit a final
  MPU-only spin. [Rear wall](docs/rear-wall-parking-2026-11-16.md)
- Back in one move at `BACKING_SPEED` with equal wheel steps. A stationary pair
  (also on Continue) with the wall in reach sets the limit to travel to the
  guard plus 7% and 1 cm, capped by `PARK_BACK_MAX_STEPS` (12000). So does the last
  pair the squaring measured when a later one did not come in time (2026-12-05
  evening: it backed 8200 steps and stopped 17 cm short). Otherwise use
  `PARK_BACK_BLIND_STEPS` (8200 total, including Continue). At rest afterwards a new still look at the wall
  finishes what is left beyond `PARK_FINISH_CM` (1 cm), at most `PARK_FINISH_LOOKS` (2) times
  (2026-12-24). A hold brakes and
  resumes the remainder when permitted. MPU drift beyond `PARK_BACK_MAX_DRIFT_DEG`
  (6 degrees) ends parking in place. [Parking travel](docs/straight-park-2026-11-21.md)
- End the move when a fresh wall scan predicts the nearer rear corner within
  `PARK_CONTACT_GUARD_CM` (0.5 cm) after braking. Count the wheels' real travel since the scan, at
  `PARK_FLOOR_STEPS_PER_CM`. A negative guard disables it. Set `PARK_REAR_EDGE_CM`
  and `GARBY_CHASSIS_REAR_CM` together (22 cm
  from the station scan until tape-measured; a scan of 2026-12-24 suggests about 8). Backing sees only the LiDAR plane behind the robot.
  [Contact guard](docs/janitor-run-2026-11-19.md)
- During `[BACK:START]` through `[BACK:END]`, the bridge requires `R=C` and `B=C`
  for `GO:BACK`, independent of `F`. The executor requires `GO:BACK` for backing
  and never uses it forward. Replay scope in status. After bridge boot it is
  unknown until replayed. [Reverse scope](docs/reverse-parking-2026-11-16.md)
- Compute `R=` every scan. Ordinary holds use the box 35 cm behind the rear
  edge, rear side bands, side clearance and predicted movers. Back read-only
  bypasses the box and movers. Sides read-only bypasses side sectors and bands.
  A fresh `[LEG:..:K]` with link up and route running excludes fitted
  parking-wall returns from the box and bands. With the additional agreeing drive evidence for movers-only
  parking, `R=` holds only on movers and missing/stale scans. Loss of the leg
  restores ordinary rear holds.

### Operator controls and phone requests

- Latch operator stop independently of obstacle STOP. GO, reconnect and return
  cannot release it. Confirmed Release aborts to IDLE. A reached bin threshold
  may then start the next run by itself, and at Base the Pi may release an
  earlier stop for it (see Bin thresholds); otherwise it needs a new start.
  Continue uses that confirmed release and resumes the RAM checkpoint behind
  fresh GO and all gates. A new S3 reference needs wall confirmation.
  `[OP:<id>:REVERSE]` also needs confirmed release and `REV=1`. It retraces the
  route under all gates, then needs a new start. Preserve stop/request-ID files
  and both controllers' software-reboot stop markers.
  [Continue](docs/continue-run-sonar-range-2026-11-14.md) ·
  [Reverse](docs/objects-station-reverse-2026-11-14.md)
- `[RESET:<id>]` requests return/recovery. `[OP:<id>:REBOOT]` requests coordinated
  restart after confirmed STOP. The Pi sends `[RESET:<id>:B]` from the remembered
  Collection area with the executor IDLE. The S3 forwards it unchanged. A
  stationary IDLE executor with motors and link ready restores parked-at-B and
  queues ordinary gated return. Otherwise answer `[RESET FAILED:<id>]` with no
  side effects. Only the Pi's record identifies B.
  [Return to Base](docs/janitor-run-2026-11-19.md)
- `PI_REBOOT`/`PI_SHUTDOWN` are Pi-only through `OperatorControl.pi_power_request`
  and `sudo -n /usr/bin/systemctl reboot|poweroff`. While linked, require
  either the controllers' fresh IDLE/AT_DESTINATION report with the stop
  released, or a latched stop they confirm. Without link, latch and store the
  stop on the Pi unless GARBY was last seen parked or unknown. Keep a latched
  stop latched and block other actions until a failure is reported.
  Keep `RasPi/garby-power.sudoers` limited to those two commands. Pi tests use
  `GARBY_PI_POWER_DRY_RUN=1`. [Danger tab](docs/danger-tab-startup-2026-11-18.md)
- Front/back read-only bypasses only the chosen group's thresholds. Sides read-only
  (off at startup) bypasses side sectors and both bands for `F/B/R`. Keep readings,
  spin sweep scope with front/back, scan freshness, emergency stop, MPU and nearest
  clearance gates. Read-only adds no Start interlock and leaves pending starts
  intact. Changing any group during a route latches operator STOP, as does a Pi
  process whose first state report shows a running route. A BLE reconnect alone
  does not latch it. The operator
  then chooses Release, Continue or Reverse to start.
  [Operator control](docs/operator-decides-2026-11-16.md) ·
  [Sides read-only](docs/side-read-only-2026-11-16.md)
- `RasPi/cloud_control.py` claims `devices/<id>/commands/operator` in a transaction.
  Use the monitor's `operator_control.request` gate and report the executor's ACK.
  Apply at most once. A claim from a process that restarted ends `unconfirmed`.
  STOP requests expire at 120 s, other actions at 20 s. Status and leased map
  frames are telemetry. Phone stop is an operator convenience. The mirror's
  `motionHold` changes once a new value has lasted `HOLD_SETTLE_S` (1 s), so cards
  keep their shape; the monitor and logs show every change.
  [Phone control](docs/phone-control-headless-2026-11-15.md)
- The Pi 5 has no clock battery, so request ages need the network time. Until a
  time server has set the clock, phone requests other than ESTOP (operator relay,
  Go, Return to Base) stay pending and unjudged (`clock_state.NetworkTimeGate`).
  Then they are judged by their real age. ESTOP never waits.
  `GARBY_REQUIRE_NETWORK_TIME=0` disables the gate. Firebase initialisation waits
  up to 90 s for the time. [Start-up safety](docs/startup-safety-2026-11-27.md)
- `RasPi/route_policy.py` permits **Go** at remembered Base and IDLE. **Return to
  Base** needs remembered Collection area and either IDLE (`[RESET:<id>:B]`) or
  OUTBOUND COMPLETE (`[RESET:<id>]`). Both require link up, stop released and no
  pending request. Keep phone reasons `at_collection_area`, `stopped_on_the_way`,
  `place_unknown`, `already_at_base`, `robot_not_ready` and `operator.route`
  fields `place`, `canGo`, `goBlocked`, `canReturn`, `returnBlocked`,
  `canSetPlace`, `setPlaceBlocked`. `DEV_PLACE_BASE`/`DEV_PLACE_COLLECTION` set
  place as `OPERATOR` when no route moves. `DEV_ROUTE_TO_COLLECTION`/
  `DEV_ROUTE_TO_BASE` set start place and use ordinary Start paths. Route policy
  gates requests only. The executor's automatic start needs the Pi's `AUTO=1`
  offer, which follows the Go policy.
  Re-latch the Pi's stored stop at startup.
  [Route policy](SYSTEM_ARCHITECTURE.md#route-policy-2026-11-19-evening)
- `RasPi/route_place.py` persists A/B/In-transit in
  `~/.local/state/garby/route-place.json` (`GARBY_ROUTE_PLACE_FILE`). Restart,
  reconnect, IDLE, tests and faults preserve it. Starts set In transit. Only
  explicit completion records A/B, with this session's reverse LEG required
  for reverse completion. Adopt the database record on first install and
  preserve it on read failure. It serves history, display and route request
  gating. Localization, readiness and GO require independent evidence.
  [Route place](docs/checks-on-location-2026-11-19.md)

### Bin thresholds and the automatic run

- Each sensor qualifies from at least 10 s of fresh readings at threshold
  (owner, 2026-11-27). The executor measures the span from its HX711 conversions
  at or above 4.00 kg. The Pi evaluates bin echoes at or below 40 cm (owner,
  2026-12-31; 90 cm from 2026-12-03) at
  three-second intervals, with at least three confirmations, and times each
  qualifying gas rule on serial acquisition after heater warm-up. Lower, invalid
  or stale readings break the corresponding streak; for the bin the level decides that, never
  a single missed or far echo. A new reading must confirm
  the elapsed span. Preserve alarm hysteresis (weight below 3.85 kg, a bin level beyond
  40 cm and 5 cm deeper than the bin was full, and the bounded no-echo hold, gas 10% below threshold).
- The bin's level is the middle echo of the last 15 s (`SensorTransitionTracker.bin_level`), the
  same for the phone, the Pi monitor, the alarm and the automatic run (owner, 2026-12-31: the
  number "keeps vanishing and not stable"). Never publish or decide on a single echo.
  [Steady level](docs/bin-level-2026-12-31.md)
- The Pi sends `SENSOR:US=<cm|999>|AUTO=<0|1>[|GAS=1][|ARM=1]|Q=<bin><gas>`
  about once a second in every state. Each `Q` digit reports independent 10 s
  qualification (0 or 1). `US` and `GAS` retain alarm hysteresis. Older frames
  without `Q` can offer local weight dispatch only. `SENSOR` ages out after
  `PI_SENSOR_MAX_AGE_MS` and grants no clearance, readiness or GO.
- Any qualified threshold sounds the 4 s alarm (10 beeps) in every state, the
  emergency stop included, and three reminder beeps every 20 s while idle. Lesser
  sounds never cut it short. It reports `[AUTO ALARM:..]`, `[AUTO WAIT:..]`,
  `[AUTO START]` and `[LOAD RAW=.. ZERO=.. KG=.. STATE=..]`.
- At IDLE a qualified threshold starts the outbound route without Release+Start (owner,
  2026-11-25): Pi offer `AUTO=1` under 2 s old at the start, heading, motors and
  link ready, evidence still arriving, and the whole alarm sounded first as the
  warning. The route keeps every motion gate. A latched emergency stop blocks it;
  pressed during the warning it cancels the run. A stop latched before the alarm
  that is the only block left (`[AUTO WAIT:EMERGENCY_STOP]`, reported after every
  other block) is released by the Pi through the confirmed operator gate at Base,
  IDLE and ready, past the start-up hold, with nothing pending (owner, 2026-12-03).
  A stop pressed during the alarm stays until it ends. The Pi forgets that across
  its own restart. [Threshold release](docs/tof-fix-2026-12-03.md) A Developer test or arrow that
  drove the wheels, Reverse to start and a completed return to Base hold automatic
  runs until Go, Return to Base, `ARM=1` (place set to Base by hand) or, after a
  reverse or a return, an emptied bin (owner, 2026-12-05 evening and 2026-12-24: back from the Collection
  area with the same full bin, GARBY set off there again). The Pi keeps that hold through restarts
  (`binToEmpty` in the route-place record) until the bin was seen emptied for 10 s: a measured level
  beyond 40 cm with no gas alert and no alarm on the executor.
  Changing these rules needs an owner request.
  [Threshold timing](docs/threshold-hold-2026-11-27.md) ·
  [Threshold buzzer](docs/threshold-buzzer-2026-11-25.md)
- Start-up (owner request, 2026-11-27): the Pi withholds `AUTO=1` for
  `AUTO_START_HOLD_S` (60 s) after it starts or hears `[MCU READY]`. The alarm still
  sounds and Go is not held. Gas counts toward its threshold `GAS_WARMUP_S`
  (180 s) after each sensor port open, because the MQ heaters start cold. The
  executor uses no HX711 conversion for `LOAD_POWER_UP_SETTLE_MS` (500 ms) after
  power-up. [Start-up safety](docs/startup-safety-2026-11-27.md)

### Front optical range and developer tests

- Keep the executor VL53L1X and the Pi's ultrasonic bin-level sensing independent.
  Confirmed `SONAR_OFF` bypasses the optical gate and parks at `DEFAULT_VIEW`.
  On normal routes the optical guard covers leaving to the centre and the long
  hallway. Reverse traversal uses it on the long hallway. Route turns, backing,
  and calibration bumps keep their existing LiDAR scope. Developer tests use the
  selected sensors, including a stationary optical survey when a spin selects it.
  A test without the ToF + servo parks it forward. The Developer sweep map runs
  only while the confirmed emergency stop holds GARBY idle, and Release ends it
  (owner, 2026-12-03).
- Ordinary ranging uses back-to-back 20 ms Short-mode shots and the full receive
  window. Out-of-bounds, wrap and signal-fail results mean no target. A sigma-fail
  result counts nearer than the 72 cm clear distance, is unknown to 1.3 m and no
  target beyond. Other failures are unknown. An unknown shot breaks its bearing's
  clear streak but neither refreshes nor erases its last usable reading. Parked,
  keep the first usable result each 250 ms. [Status](docs/tof-fix-2026-12-03.md)
  The servo position (0-1023) is written as `map(position, 0, 1023, 0, 180)`
  and sweeps without stopping at 250 degrees/s (owner, 2026-12-03): ±60 degrees on
  a guarded straight, including while held (holds use −50 to +50 in 10-degree
  sectors), ±70 for the spin survey and ±64 for the Developer map. A result takes
  the commanded bearing at mid-shot less the servo's lag, which `SweepLag` measures at rest from the left
  and right sweeps (30 ms until then, `[TOF LAG ms=..]`). Returns between 0.5 and the driver's 1.5 MCPS
  count within 80 cm when neighbouring shots agree (`FaintRun`, thin dark feet). Bound
  each shot's end by polls and drop a moving-sweep result read over 12 ms late
  or before the servo can have arrived after a direct command or span change.
  Service a moving sweep every 5 ms while held. Require fresh coverage, keep
  samples at their acquisition wheel positions and project forward clearance within ±2.5 degrees of each
  bearing. For leaving, use the actual planned stop and the centre guide's
  scale (147 steps/cm until learned), plus the 25 cm margin. The 8200-step bound
  and LiDAR freshness/readiness gates still apply. Retain turn and rear gates.
- An in-path return within 60 cm holds a guarded straight. A hit clears once
  two passes have looked where it was and found it clear, followed by three usable clearance observations
  across at least 160 ms with fresh GO. Invalid shots cannot supply
  clearance. A foreground run no wider than `THIN_MAX_CM` (15 cm, after the
  27-degree field of view) is a leg or a foot. It is
  judged at its edge toward the path. `THIN_OVERHANG_CM` (20 cm, a seat above thin legs) widens the
  corridor only with thin returns on both sides of the path (owner, 2026-12-05: a person 0.5 m beside, then
  one seated 0.35 m beside; 2026-12-24: things standing at the side). Runs are built from every return seen from
  where GARBY stood for the shot (wheel travel and turn), in that bearing order. A side
  is seen past only within 20 degrees of the run. A thin return
  keeps that corridor until it clears and reports `LOCAL_THIN`. Wider objects keep the body corridor. On the leaving
  straight only, one still surface across every hold bearing (floor depth within
  6 cm or 8% plus 10% of travel for 1 s) is the far wall and holds within 25 cm.
  Both widths are estimates until the hallway chairs are measured. The hallway nudge
  steps 10 cm from where GARBY stands, never from the near side of the centre line. The
  next step comes once GARBY is within 3 cm of the last and runs within 0.5 degrees of
  the hallway, with a low return still beside the path, 30 cm at most. A side stays
  near until passed: a low return until the rear has passed it, the Pi's edge bit for
  `NUDGE_AHEAD_CM` (120) of travel after its last one (2026-12-05 evening: each flicker
  of a door-leaf bit took a new step, and GARBY zigzagged). With neither side near,
  GARBY returns to the centre line; with both, it keeps its step and runs parallel
  (owner, 2026-12-05: "Nudge away just a little - tilt to run straight forward - Nudge
  away just a little again if needed"; that evening: "Maintain the posture"). Each step needs fresh
  opposite-side optical clearance, the existing LiDAR steering permission, wall
  agreement and room to the far wall. The nudge and the way back are limited to 6 degrees (4 until
  2026-12-24) until GARBY is within 10 cm of the centre line. `[TOF:2:...]` reports the 15-value overlay and is
  telemetry. [Route optical ranging](docs/route-optical-sweep-2026-12-02.md) ·
  [Sweep and shapes](docs/tof-sweep-2026-12-03.md)
- The look (owner, 2026-12-04: "read the area"). On the long hallway, wheels at rest
  in a ToF hold for `LOOK_AFTER_MS` (1.5 s, timed by the hold, not by each bearing's
  latch) with the sweep still blocking and heading ready, the sensor takes the 8 x 8
  window (4 x 4 until 2026-12-24: too little light from thin feet) and sweeps two passes over ±70 degrees at
  `LOOK_DEG_PER_S` (130). Runs at one distance are trimmed `LOOK_TRIM_DEG` (4.5) a side; 15 cm or narrower
  is a post. When it misses what held GARBY, a second look with the full window decides.
  A point, or a seat between posts on both sides within `FURNITURE_SPAN_CM` (90), in
  the 38 cm corridor within 72 cm keeps the hold (look again in 5 s). A second-pass
  point near the path the first missed by `LOOK_MOVE_CM` (8) is moving (look again
  at once), except within `LOOK_EDGE_DEG` (8) of either end, where one pass stops
  and the other starts. Otherwise the passes become the map: up to 24 floor points
  within `MAP_HALF_WIDTH_CM` (90) of the centre line on odometry (wheel travel, MPU
  heading from the route's), forgotten at each
  straight, with the evidence and without heading. A shot the map explains (a point
  within `VIEW_HALF_DEG` (14) at its distance within 6 cm or 8%) is judged at the
  mapped places, without the thin overhang. Other shots keep the ordinary rules. A
  mapped point within `MAPPED_HALF_WIDTH_CM` (26) of the centre line holds within 60 cm and, once holding
  or after a blocked look, to 72 cm. Mapped points and unexplained returns 30-58 cm from the
  centre line keep that side's nudge until the rear has passed. `[TOFM:1:..]`
  carries up to 8 points to the map frame's `frontRange.o`, display only. After a
  clear look, until GARBY has driven `LOOKED_CLEAR_CM` (120), thin returns are judged
  by the body corridor, unless thin returns lie on both sides of the path, and a return
  the map does not explain is judged at its shot's bearing without that allowance (2026-12-05 evening: a bin beside the path held GARBY again after each clear look).
  `[TOF LOOK ..]` logs each verdict. Widths and span are estimates until measured.
  [ToF map](docs/tof-map-2026-12-04.md) · [Beside the path](docs/side-pass-2026-12-05.md)
- A single confirmed finite `[TEST:..]` from stationary IDLE may omit LiDAR (all
  zones/freshness), MPU and/or obstacle sonar for that test. Max 400 steps
  forward/back, 100 on one motor, 1-15 or exactly 90 degrees for MPU turns.
  Measured turns require fresh stationary MPU confirmation and 1-degree final
  tolerance. Use 2351 steps/s (nominal 30 cm/s, with ramps). Ordinary tests have
  8 s and 90-degree turns 30 s, with an 800 ms KEEP lease. Apply provisional MPU
  scale 100/90 once and retain degree targets pending floor evidence. A backward
  test uses the rear scope and requires `GO:BACK` with LiDAR selected.
  [Finite tests](docs/developer-tests-start-hold-2026-11-15.md) ·
  [Turn speed](docs/developer-turn-speed-2026-11-17.md) ·
  [Backward test](docs/backward-test-2026-11-16.md)
- Held arrows (`W/S/A/D`, mask 0) use 2351 or 4702 steps/s (nominal 30/60 cm/s),
  no step value, absolute time limit or sensor gates. Renew the 500 ms lease
  while the window shows the arrow pressed. `[TEST END]` ends the drive. A phone
  tap lasts `PHONE_NUDGE_S` (0.6 s). A phone hold uses an owner-bound Firebase
  lease with absolute expiry. Recheck expiry before GATT, end on release/expiry
  and require a new press after a stop. [Remote control](docs/remote-control-2026-11-16.md)
- RunStart `P` accepts up to 20 `F/B/L/R/C` entries of 1-650000 steps, max speed
  2351-10000 steps/s and acceleration 100-8500 steps/s². Use an 800 ms KEEP lease
  with no sensor gates or absolute time limit. Monitor and `DEV_RUN_START` share
  `request_run`, ranges and part-way lock. Save the list and wheel position on
  stop/completion. New confirmed `C` continues and `U` undoes it from IDLE with
  STOP released through the operator gate. Other motion, a new list or
  `[RUN CLEAR]` discards it. [RunStart](docs/runstart-2026-11-16.md)
- Emergency stop and link/protocol stops end tests. After wheel motion, a hold
  ends the test with its cause and no restart. Tests discard the route checkpoint
  and end at IDLE requiring a new start. Overrides expire with the test and
  cannot grant route GO or start/resume a route.

### Discovery, status and SMS

- `RasPi/port_detection.py` identifies devices by data. Probe by listening and
  skip ports held by the other role. Report a missing LiDAR as searching. Search
  every 2 s without backoff or restart and immediately after disappearance. Retry
  a new or replugged port every 3 s for 20 s, then every 30 s. Boot requires Pi software.
  `check_runtime.py` reports missing LiDAR, sensor board or Bluetooth power as
  `WAIT` unless `--require-devices`. Motion requires scans.
  [Boot](docs/boot-start-without-devices-2026-11-18.md)
- `RasPi/power_watch.py` logs the supply, the shared USB limit and per-port
  over-current trips. A trip inside a LiDAR driver attempt delays the restart 30 s,
  doubling per trip within 10 min up to 120 s. `RasPi/run_record.py` reports a run
  that ended without its shutdown. `RasPi/startup_report.py` logs part readiness,
  compares reported firmware with `EXPECTED_BRIDGE_BUILD`/`EXPECTED_EXECUTOR_BUILD`
  (a test keeps them equal to the sketch IDs) and names brownout or crash
  restarts. The executor sends `[EXECUTOR BOOT:FW=..:RESET=..:UP_S=..]` once per
  Bluetooth session and again 5 s later. A clock step of 0.25 s or more is logged
  and restarts the scan high-water marks. Stale scans across it log INFO and STOP
  is kept. All of this is log and display only.
  [Start-up safety](docs/startup-safety-2026-11-27.md)
- `[HEALTH:1:UUUUU]` carries internet/cloud/LiDAR/bin sensors/thermal as U/D/X.
  Keep it low priority, coalesced and age/session checked. Test internet
  independently of Firebase. Health is telemetry only. A lost network logs one
  WARNING and one INFO line on its return (`FirebaseManager._cloud_call`). Network
  errors are not ERRORs (`cloud_unreachable`).
- The S3 sends lines in notifications of up to the negotiated MTU less 3 bytes
  (244 at most, 20 before the exchange). 20-byte pieces used up NimBLE's 12
  buffers, and the Pi's writes were refused with INSUFFICIENT_RESOURCE
  (2026-12-03). [BLE writes](docs/tof-fix-2026-12-03.md)
- The persistent modem worker owns the UART. Motion, parser and Tk callbacks
  only enqueue bounded notices. Preserve priority, transition pairing,
  deduplication and attempt budgets across replacements and unknown telemetry.
  Never replay uncertain post-Ctrl-Z submissions. `+CMGS` and final `OK` confirm
  network submission only.
- `RasPi/part_status.py` publishes display-only Pi LiDAR/level/gas and MCU
  SIM/MPU/motor drivers/load cell in the operator mirror's `parts` (the LiDAR is working while scans arrive; a
  direction blind for 3 s is named), from
  `[PARTS SIM=R|N|X|? MOT=0|1 LOAD=0|1]`,
  `[TEST DATA:M=..]` and `[BRIDGE MPU|DIAG ..]`. A down link shows MCU parts
  unknown. `trip.stepsCm` carries each route step's length and `launcher.boards` each controller's firmware. Motor ready means step outputs started.
  [Status](docs/status-logs-2026-11-19.md)
- Keep the log buffer in headless runs and the full local log in `~/garby-logs`.
  `cloud_control.LogPublisher` writes the latest 200 lines to fixed
  `devices/<id>/logs/lines/0..199` slots and `logs/updatedAt` while the app renews
  `commands/logs`. Limit writes to those paths and never coalesce a parent
  and child path. Phone Copy and Clear act locally. Clear hides lines through
  the saved Pi run `startedAt` and line number. [Log controls](docs/warnings-rundown-2026-11-19.md)

## Verification and handoff

Run relevant checks from the root.

```bash
GARBY_PI_POWER_DRY_RUN=1 python3 -B -m unittest discover -s tests/pi -p 'test_*.py'
python3 -B tools/run_firmware_tests.py
python3 -B tools/source_sanity.py .
```

- Report Tk display skips. Host firmware checks substitute peripherals and stub
  `xTaskCreate`. For modem changes exercise the worker service and UART response
  parser. Use `tests/firmware/test_navigation.cpp` for kinematics. Physical
  straightness, slip and stopping distance require floor measurements.
- Firmware host tests use one translation unit. Compile each affected ESP32 target with
  verified configuration in an external build path to check cross-unit symbols
  and target compilation. Verification uses no upload flags or serial ports.
- Record exact checks, source/binary hashes and physical limits in dated artifacts.
  Preserve historical evidence. Update architecture, release and deployment notes
  for changed behavior. README covers purpose and usage. Keep history in
  `RELEASE_NOTES.md` and dated `docs/`. Report source, software, deployment and
  physical acceptance according to the evidence for each.
