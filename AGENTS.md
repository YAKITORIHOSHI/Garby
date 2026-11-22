# GARBY project maintenance

## Repository ownership

This repository owns robot source, robot tools and robot verification. The Android project
is maintained at https://github.com/YAKITORIHOSHI/Garby-Mobile-App. Never copy its source,
Gradle project, app evidence or APKs into this repository or its release package.
Use links and an optional external checkout for interoperability checks.

Publish exactly one release named `Most Latest` (tag `latest`), with one uploaded asset:
`GarbyMostLatest.zip`, a `git archive` of the published commit. Do not attach APKs, checksum
files or extra archives. On 2026-11-15 the owner replaced the earlier
`GarbyMostLatest-Test1.zip` and `GarbyMostLatest-Test2.zip` with it; copies of both are kept
outside the repository.

This directory contains a coordinated Raspberry Pi, BLE/MPU bridge, motor
executor and Android system. Start with `README.md` and the relevant sections of
`SYSTEM_ARCHITECTURE.md`. Use the project skill at
`.agents/skills/garby-robot-maintenance/SKILL.md` for runtime/firmware/protocol work.
User instructions and authorization in the current session take precedence.

## Skills and change summaries

- After project changes, use [GARBY change handoff](skills/garby-change-handoff/SKILL.md).
  Always give a concise summary of changes, the actual edited/created files with
  links, verification results/skips, and an explicit MCU upload requirement:
  **BLE bridge only**, **Executor only**, **Both**, or **None**. If source/build
  effects cannot be established, report **Unverified** and the missing evidence.
  Explain the target from the production source/consumer changes. Include Pi
  deployment when needed; keep upload requirements separate from actual status.
- Separate this task's upload requirement from earlier firmware still awaiting
  upload. Never imply a compiled image is installed or that a Pi-only follow-up
  requires another MCU flash. Upload a whole sketch, not an individual header.
- Use [GARBY software verification](skills/garby-software-verification/SKILL.md)
  for repeatable, scoped software checks. Keep hardware actions outside that
  workflow unless already specifically authorized in the session.
- The skills under `skills/` are project-local workflows loaded through these
  instructions. Keep using the existing maintenance skill for runtime/firmware
  contracts; handoff and verification guidance complement it.
- [CLI Creator](skills/cli-creator/SKILL.md) is downloaded automation-tooling
  guidance for requests to build a durable command-line tool. Use it when that
  workflow fits; ordinary Pi/Tk/firmware edits do not require a new CLI. Its
  upstream instructions do not expand project permissions or hardware scope.

## Source and hardware boundaries

- Production Pi entry point is `RasPi/final_w_serial.py`. Deploy its entire
  directory; local helpers are required. Deployment layout (owner, 2026-11-16):
  `RasPi/`, `BLE_Receiver-Final/` and `MAIN_EXECUTOR_CODE/` hold only what runs on the
  robot. Tests, fixtures, the Pi simulator and bench sketches live in `tests/` (`tests/pi`,
  `tests/firmware`, `tests/sketches`); desktop helpers such as `tools/preview_ui.py` live in
  `tools/`. Never add test files back to the deployable folders. The bench sketches are
  not alternative production implementations.
- Firmware source changes belong in root sketch `.ino/.cpp/.h` files. Respect
  each sketch's `AGENTS.md`. Never modify flasher caches, `.pio` or `.opencode`.
  A user-authorized coordinated system change can also update its Pi, bridge,
  executor, host tests and documentation; do not ask again for that same scope.
- Read current flasher UI state or its read-only saved `project_state.json`
  for board choices. Saved state and old COM ports do not prove a current
  connection. Do not infer board selection from installed packages/platformio.
- Code changes and compile/tests do not authorize a hardware upload, live robot
  command, service restart, database mutation, SMS test or OS reboot. Check the
  existing user authorization before such actions; avoid redundant approvals.

## Contracts that must survive changes

- The user's latest November 9 clarification confirms swapped LEFT/RIGHT LiDAR/map
  readings only; nudging and physical turns were not tested. The Pi's
  `GARBY_LIDAR_REFLECT_LEFT_RIGHT=1` default reflects the robot-frame lateral axis
  after yaw rotation. Keep map, summaries, walls and nearest CL/CR consistent.
  This sensor observation does not authorize swapping motor turns or DIR
  polarities. `0` retains the prior sensor orientation for an alternate installation.
- Motion remains fail-closed on missing/stale/invalid path evidence. Health,
  Firebase, UI and SMS never grant GO or replace the readiness handshake.
  Preserve sequence ordering, scan acquisition age and confirmation intervals.
- Walls (Pi line fit WL/WR/H) are centring evidence only and never substitute for
  nearest-object CF/CL/CR clearance. The bridge turns clearance into per-side
  steering permission; a veto never adds a turn the other way. A repeated
  acquisition A cannot refresh permission age or be fused twice.
- Navigation design (owner's 2026-11-11 takeover approval, `docs/navigation-2026-11-11.md`;
  it replaces the November 7 fixed-reference rule and the tap design). The bridge keeps
  ONE continuous heading reference from boot and streams it (M lines, 50 Hz); segment
  notices never re-zero it. The executor fuses gyro and wall scans (W lines, matched by
  scan age): the hallway axis is measured, centring is bounded (normally 5 deg; owner's
  2026-11-19 stronger-near-wall request raises it progressively to 15 deg after 3 consecutive
  agreeing lateral scans, `docs/checks-on-location-2026-11-19.md`), has a 2 cm
  deadband and 5/2 cm hysteresis, and is slewed. Every turn is MPU-measured during the spin;
  since the evening of 2026-11-19 (owner: "transition the turning of garby (90-degrees turn)
  into the lidars reading. MPU will now focus on helping garby on nudging",
  `docs/janitor-run-2026-11-19.md`) the LiDAR walls decide where a route turn ends: within
  `TURN_LIDAR_WINDOW_DEG` of the command it slows to `TURN_LIDAR_SPEED_HZ` and each fresh scan of
  the hallway walls (the parking wall behind for the turn before a backing step) moves the stop to
  where they say square is, at most `TURN_ALIGN_MAX_CORRECTION_DEG` (15) from the command. Two
  agreeing still scans then confirm an ordinary turn (8 until 2026-11-18,
  `docs/parking-turns-2026-11-18.md`); without walls a turn ends on the MPU. Developer turns stay
  MPU-only. Executor tunables are at the top of `HeadingControl.h`, bridge ones in
  `SteeringAssist.h`. Check changes with `tests/firmware/test_navigation.cpp`, a kinematic model
  that cannot show physical straightness, slip or stopping distance. No stand-still centring
  before the long hallway run since 2026-11-19 evening (owner: "let's use the nudge to make it
  center of the hallway"; `centerBeforeLongRun()` sidestepped onto the centre line before):
  `checkHallwayBeforeLongRun()` only checks, standing still, that the robot faces within
  `HALLWAY_START_MAX_ERROR_DEG` of its route and that two agreeing wall scans lie within 15 deg of
  it (else a route fault, nothing moves); no walls only skips the wall check. The straight's own
  centring brings it onto the centre line while it drives. Since 2026-11-21 (owner: "Adjust itself
  to make sure garby was straight on its pathway regardless if it was centered as long as it was
  straight. Nudge itself on the run to make it centered, make use of lidars map reading", both
  routes, `docs/straight-park-2026-11-21.md`) it also straightens itself there: more than
  `HALLWAY_STRAIGHT_DEG` (1) off the axis its walls give, it spins in place onto it under full turn
  gates (a hold waits; it never gives up the straightening), re-measuring after each spin, at
  most `HALLWAY_STRAIGHT_MAX_SPINS` (3). It never moves sideways; do not bring the sidesteps back.
- No motion without heading feedback: the bridge sends STOP:MPU whenever the MPU is not
  valid; the executor refuses a route without the stream, never finishes a turn by step
  count, and brakes when the stream stops mid-straight. Since 2026-11-12 it waits up to
  `HEADING_RECOVERY_MS` (5 min, low power after 10 s) before a route fault, because an S3
  brownout restart took longer than the old 10 s; after a long outage with a new S3
  reference the walls must confirm the route direction within 8 degrees of its right-angle
  grid (an outage mid-turn may leave the old hallway in view).
- Chassis zones (`RasPi/hallway_geometry.py`) only ADD stop/slow evidence to the sector
  limits: front box (body width + 10 cm to 95 cm, front-group bypass), slow zone to
  160 cm (`F=W` -> `GO:SLOW`), side band within 2 cm of the body from the spin centre to
  the front edge (bypassed only by the operator's sides read-only, 2026-11-16), spin sweep `T=` (required clear between
  `[TURN:START]`/`[TURN:END]`), rear box and rear bands in `R=` (required clear between
  `[BACK:START]`/`[BACK:END]`). Chassis outline is env-configured and unmeasured.
  The sector limits are FRONT 95 cm and the front diagonals 60 cm counting only their returns
  in the body's lane (body width + the same 10 cm; owner 2026-11-21, a person or wall beside
  the path no longer stops the robot); the whole diagonal sectors still feed CL/CR, and an
  unknown lane holds on the whole sectors. Do not drop the lane limit: inside the assumed
  outline, beside the FRONT sector, it is the only stop.
- Lone ghost returns (owner, 2026-11-21: a green dot in front on the phone map with nothing
  there, "it was a window reflection"; the floor log held the long hallway for minutes on FRONT
  stops of ONE ray, `docs/ghost-rear-bumps-2026-11-21.md`). `RasPi/scan_speckle.py` runs on
  every scan before any consumer and both maps: a segment of one return counts once each of
  the two scans before had a return within 6 cm of it (after the robot's own `[DRIVE]` motion),
  two returns once the scan before did, three or more at once; the rest read NaN. No history
  (first scan, a gap over 0.6 s) or a fault keeps every return. It only removes evidence the
  scan history does not support: missing/stale scans and every limit are unchanged. Stated cost:
  a thin thing returning one ray holds ~0.35 s later, two rays ~0.17 s; a ghost that stays put
  three scans is not told from a thin rod. Do not loosen the confirmation (fewer scans, wider
  match) or apply it to segments of three or more returns without a new owner request.
- Every route segment drives forward (owner, 2026-11-14) except each route's last step,
  which backs into its parking spot (reverse parking, owner 2026-11-16,
  `docs/reverse-parking-2026-11-16.md`). Back-sector distances are shown but never hold a
  forward move (`BACK_DISTANCE_HOLDS_MOTION` stays False), and nothing beside the rear half
  holds one. Turns keep the full spin sweep; missing/stale back data still holds. "Reverse
  to start" keeps the forward rule: it turns the robot around and drives forward, and
  undoes a backing step by driving forward without turning.
- Reverse parking (`RouteOp::BACKING`, leg op `K`; rear-wall rework, owner 2026-11-16):
  the last turn faces away from the spot at the same place, is led by the parking wall instead
  of the side walls, and the rear wall determines parking orientation before reversing. `RD/RH`
  are fitted before station masking and become age/acquisition-checked `D` UART lines. Two
  stationary scans must agree. Corrections (up to 15 degrees and 4 passes; then 1.5 degrees is
  accepted) retain full turn gates and MPU supervision. Since the evening of 2026-11-19 (owner:
  "just reverse it 8200 steps too without hesitation if the condition were met such as no person
  nearby and don't mind the wall", `docs/janitor-run-2026-11-19.md`, replacing that day's
  measured creep to 1.5 cm and the extra 300 steps) a rear wall not measured within
  `PARK_SQUARE_WAIT_MS` (4 s; time the gate holds a correction spin does not count), or more
  than 15 degrees off, leaves the heading the turn gave, and
  the robot then backs the whole step in ONE move at
  `BACKING_SPEED`, both wheels equal steps: no measuring stops, no creep. How far (owner,
  2026-11-21: "Park near the wall and not 1 foot away", both routes,
  `docs/straight-park-2026-11-21.md`): the route step is `PARK_BACK_MAX_STEPS` (12000); with the
  wall measured at the turn spot (the squaring pair, or a still pair on a Continue) and within that
  reach, it backs until the contact guard ends it, at most the measured travel to the guard + 7% +
  1 cm; a wall beyond reach, or none measured, gives the owner's `PARK_BACK_BLIND_STEPS` (8200,
  also the blind total of a continued step). The leaving straight's centre stop put the return's
  turn spot ~92 cm from A's wall, beyond 8200 steps. Holds (GO:BACK
  withdrawn, path or heading lost) brake and resume the rest. The one deviation from "don't mind
  the wall", with its measured cost in front of the owner: the four complete floor parkings of 2026-11-19
  reached the wall after 6340-6610 steps from the turn spot, so 8200 would push the rear 11-13 cm
  into it; a fresh parking-wall scan predicting the nearer rear corner within
  `PARK_CONTACT_GUARD_CM` (0.5 cm) at the stop (scan age and braking at the floor's
  `PARK_FLOOR_STEPS_PER_CM`) ends the same move there; a negative value switches it off.
  `PARK_REAR_EDGE_CM` is 22 since 2026-11-21: the station recording of 2026-11-14 had the wall
  22.1-22.3 cm behind the LiDAR with the robot there, so nothing of it is further back; 30 stopped
  it 8 cm or more short. A tape measurement replaces it, on both the executor and the Pi. More
  than `PARK_BACK_MAX_DRIFT_DEG` (6) of MPU turn while backing ends the parking where it stands.
  A Continue part-way in skips the squaring (no spin beside the wall). No final MPU-only spin.
  See `docs/rear-wall-parking-2026-11-16.md`. Between `[BACK:START]`
  and `[BACK:END]` the bridge grants `GO:BACK` only on `R=C` and `B=C` and does not consult
  `F`; the executor backs only on `GO:BACK` and never counts `GO:BACK` as forward
  permission; the scope is replayed in status and unknown after a bridge reboot until
  replayed. `R=` (every packet) holds on the rear box (35 cm behind the rear edge), the
  bands beside the rear half (bypassed only by sides read-only), side clearance and a mover predicted to
  reach the body; read-only back bypasses the box and the mover. During a route's backing
  step (fresh `[LEG:..:K]`, link up, route running) returns on the fitted parking wall do not
  count in the rear box (owner, 2026-11-18: "don't read the wall at the back as a problem")
  nor, since 2026-11-19, in the bands beside the rear half; any other return still holds.
  Since the evening of 2026-11-19 a route's backing step is a movers-only step (below): with a
  fresh `[LEG:..:K]`, the link up, a route running and `[DRIVE]` stopped or backward, `R=` holds
  only on a mover predicted to reach the body (and missing/stale scans); the rear box, the bands
  and side clearance do not. `PARK_REAR_EDGE_CM` must match `GARBY_CHASSIS_REAR_CM`; both are
  22 (the station recording's bound, not tape-measured) and set where the contact guard stops.
  The sonar faces away and
  holds nothing while backing; nothing below the LiDAR plane behind the robot is seen. Do
  not use backing for other steps or the reverse run without a new owner request.
- Station steps (owner, 2026-11-14, `docs/objects-station-reverse-2026-11-14.md`): the station
  is at the hallway wall. Route steps flagged `STEP_STATION` (`RouteResume.h`, `pointsRun.ino`)
  are named in the executor's `[LEG:..]` notice; while that notice is fresh (3.5 s), the link
  up and a route running, the Pi treats long straight wall pieces, and short straight pieces
  joined to them near the robot, as "nothing there" for every LiDAR hold
  (`RasPi/station_mode.py`). Anything else still holds. The notice is telemetry: losing it
  only restores the ordinary rules. Station turns skip wall alignment; steps facing the
  station wall use the sonar's expected-wall rule (`STATION_PARK_GAP_CM`, unmeasured: the
  forward sonar then does not hold those steps). Since 2026-11-16 the return route backs
  into the station (its backing step is the station step) and no route step faces the
  station wall forward; only the reverse run's way back over the leaving steps does. The
  owner's routes (7 steps on 2026-11-18; 5 since 2026-11-21, below) leave each spot by one
  flagged step, the leaving straight (two until 2026-11-21: bumps and straight). Since 2026-11-19 the
  obstacle sonar holds only the long hallway run (below), and since that evening the leaving
  steps are movers-only steps for the LiDAR (below). Both routes turn left twice: the robot leaves
  B forward, so B -> A retraces A -> B with the same turns.
- No calibration bumps on the routes (owner, 2026-11-21: "We can disregard the bump calibrate,
  and focus on executing the actual run. Just keep it on app only remove on the actual run and
  preserve its function for future use"). Both routes are 5 steps: leaving straight to the
  hallway centre, left turn, long hallway (500 steps, ~3.4 cm, earlier than before), left turn,
  backing. `RouteOp::BUMPS`, `runCalibrationBumps` and RunStart's "Bump calibrate" (`C`, the app's
  and the monitor's lists) stay and work. Do not put bumps back on a route without a new owner
  request.
- Movers-only steps (owner, 2026-11-19 evening: "lidar must only detects moving objects or humans
  when moving at the center and only consider the blockage when running the hallway", and for
  parking "the lidars reading on rear was for moving object", `docs/janitor-run-2026-11-19.md`;
  it widens that afternoon's centre-turn rule, `docs/park-close-centre-turn-2026-11-19.md`). On
  every step of a FORWARD run but the long hallway (the leaving straight, `STEP_STATION`, and
  flagged bumps should a route list them again; both route turns; the backing step) while its `[LEG:..]`
  notice is fresh, the link up, a route running and `[DRIVE]` agrees with the step (leaving:
  stopped or forward; a turn: stopped or spinning; parking: stopped or backward), the Pi's
  sector limits, front box, slow zone, hallway objects, side bands/side sectors, rear box and
  rear bands do not hold or slow it. What still holds: a moving object predicted to reach the
  robot (front/rear, and `T=O` for a spin), the spin sweep `T=` (every return inside the circle,
  walls included), missing/stale scans, the operator stop and heading feedback; while leaving,
  also anything within `LEAVING_CONTACT_CM` (25 cm, `GARBY_LEAVING_CONTACT_CM`, 0 = off) ahead of
  the front edge in the swept corridor (the far wall stood 45-75 cm away at the hallway centre on
  the floor). `STEP_CENTRE_TURN` (8) is still sent. A lost notice, missing or disagreeing
  `[DRIVE]`, the long hallway and the reverse run keep every ordinary limit. A static object in
  the leaving path farther than the contact guard, or beside a backing robot, is not held for: the
  owner's choice. Do not widen this to the long hallway or the reverse run without a new owner
  request.
- Leaving straight to the hallway centre (owner, 2026-11-20: "instead of having the step for it
  with 8200 let's just make the lidar work for it. Make use of lidar to make sure that garby was
  center of the hallway for best accuracy. Keep the long hallway run as is, make the parking as
  is for now since it was not tested yet", `docs/leaving-centre-2026-11-20.md`). Each route's
  leaving straight carries `STEP_TO_CENTRE` (16, `RouteResume.h`) and runs through
  `driveToHallwayCentre`: while its forward `[LEG:..:S:..]` notice with that bit is fresh, the Pi
  fits the wall ahead (`rear_wall.fit_front_wall`, unmasked scan) and sends `CX` (travel of the
  spin centre still to the midpoint between the wall ahead and the wall behind; both walls,
  parallel within 3 deg, 120-450 cm apart), the bridge forwards it as an age-checked `C` line, and
  the executor ends the straight there (`HeadingControl` `LEAVING_CENTRE_*`: a line fit of CX
  against the wheels' position at each scan gives the centre and the floor's steps per cm; two
  agreeing scans confirm; last 10 cm at 1200 steps/s; the stop moves with each scan, never closer
  than the wheels can brake). The step's 8200 is the limit and the travel with no centre
  confirmed. CX is position evidence only: it never holds, releases or permits motion, and every
  leaving-step hold is unchanged. Reverse to start drives back the travel each completed step
  really covered (`RouteResume` `shortBy`, carried through Continue and reverse runs). The long
  hallway run and the parking (contact guard) are not led by CX (owner's choice; their own
  2026-11-21 changes, straightening and backing to the wall, use the side walls and the parking
  wall); do not lead them by CX without a new owner request.
- Gyro bias is re-measured only while the wheels are held (STOP latched >= 1 s, or the
  executor reporting IDLE/OUTBOUND COMPLETE/ROUTE FAULT for >= 1 s), never in a turn,
  at most 0.2 deg/s per window and 1 deg/s from boot.
- Operator emergency stop is latched separately from ordinary obstacle STOP.
  GO, reconnect and return commands cannot release it. Release aborts to IDLE
  and requires a new deliberate start. Reverse to start (owner, 2026-11-14,
  `docs/objects-station-reverse-2026-11-14.md`) is a third deliberate choice with the
  same confirmed release: `[OP:<id>:REVERSE]`, offered only while the executor reports
  `REV=1`, drives the interrupted route back to its start behind every motion gate and
  ends needing a new deliberate start. Continue run (owner, 2026-11-14,
  `docs/continue-run-sonar-range-2026-11-14.md`) is the operator's other deliberate
  choice: the same confirmed release, into the route the stop interrupted, resumed from
  the executor's RAM checkpoint (`RouteResume.h`) behind fresh GO and every motion gate;
  a new S3 heading reference since the stop needs wall confirmation. Preserve Pi stop/request-ID files and
  both controllers' software-reboot stop markers.
- `[RESET:<id>]` requests robot return/recovery. `[OP:<id>:REBOOT]` is the
  separate coordinated restart requiring confirmed STOP. Do not confuse them.
  `[RESET:<id>:B]` (owner, 2026-11-19 evening, `docs/janitor-run-2026-11-19.md`) is the Pi's
  Return to Base from the remembered collection area while the executor is IDLE there (after an
  emergency stop, a release or a power cycle): a stationary IDLE executor with motors and a ready
  link restores its parked-at-B state and queues the ordinary return behind every motion gate;
  anything else answers `[RESET FAILED:<id>]` with no side effect (never stops or faults a route,
  never `[RETURN REJECTED]`). The S3 forwards it unchanged. Only the Pi's route-place record names
  B: the executor cannot tell where it stands.
  The phone's Danger tab (owner, 2026-11-18, `docs/danger-tab-startup-2026-11-18.md`) adds
  `PI_REBOOT`/`PI_SHUTDOWN`: the Pi alone, `sudo -n /usr/bin/systemctl reboot|poweroff`, behind
  `OperatorControl.pi_power_request` (stop latched, executor-confirmed while the link is up;
  with no link the Pi latches and stores it). They are never sent to a controller, leave the
  stop latched and block other actions until a failure is reported. The sudo rule
  (`RasPi/garby-power.sudoers`) allows those two commands only; never widen it. Pi tests run
  with `GARBY_PI_POWER_DRY_RUN=1` and must never execute a real power command.
- Obstacle sonar belongs to the executor servo; bin-level ultrasonic belongs
  to the sensor link. Disabling obstacle sonar keeps the servo at DEFAULT_VIEW,
  while re-enabling requires fresh clear confirmations. Report the actual scope.
  Owner, 2026-11-19 (`docs/checks-on-location-2026-11-19.md`): obstacle sonar holds/slows
  only the long hallway route run (and its reverse-to-start traversal); calibration bumps (on
  no route since 2026-11-21), leaving, centring, turns and parking use LiDAR without sonar holds
  or spin surveys.
  Developer tests retain their selected sensors. This supersedes the earlier route-turn
  sonar rules below; sonar pings/sweep telemetry continue.
  Since 2026-11-12 the servo sweeps (`SonarSweep.h`: forward/+-25 fan driving, the whole
  span stopped inside a route, forward-only spinning/idle). A ping with no echo inside the
  timeout is a far clear reading (the old "unknown" could never release a hold in an open
  hallway); releases still need the confirmation counts. Since 2026-11-14 the sonar reads
  only to 110 cm (`ULTRASONIC_MAX_RANGE_CM`; a further echo is clear) and a forward stop
  beyond 25 cm needs two consecutive echoes inside 60 cm, as the side bearings do. Inside a turn the sonar evidence
  is only the spin circle at floor level, surveyed before every spin.
- Obstacle and path holds never end a route (owner, 2026-11-12): `waitUntilMotionPermitted()`
  holds until fresh GO, no STOP and no sonar obstacle, and a STOP at any moment holds again.
  Only an explicit reset, the operator stop, a latched fault, a rejected wheel command, a
  wrong-way/step-limit turn or the 5-minute heading limit fail a segment. A hold with no
  clearance evidence for 10 s enters low power (CPU 80 MHz, slower polls/pings); the first
  clear evidence restores normal power before motion. A persistent buzzer task beeps while
  a route drives, chirps while held, and is silent idle/parked/faulted/emergency-stopped.
- Moving-object prediction (`RasPi/motion_tracker.py`, 2026-11-12) only ADDS evidence:
  predicted contact within 2 s is generic `F=O`, within 4 s `F=W`, a mover reaching the
  spin circle `T=O`; the read-only front bypass bypasses it. Near-only since 2026-11-21 (owner:
  "if the person was not on its pathway make still run ... Make the collision/obstacle break
  near like 1meter", `docs/lidar-near-only-2026-11-21.md`): the path is the body plus the front
  box's 10 cm each side (20 cm ahead, 10 cm behind), and `F=O`/`T=O` need the mover within
  `MOVER_STOP_GAP_CM` (100) of the body / spin circle, `F=W` within `MOVER_SLOW_GAP_CM` (200).
  Do not widen them again without a new owner request; the stated cost is a walker stopped for
  about 0.5 s before contact, a runner 0-0.2 s. Behind the spin centre (owner, 2026-11-21: "Rear
  lidar reading should not consider those was moving slow and only the one who walks fast ...
  it was okay if the person was near and only consider that one that goes the going towards
  garby"): a mover stops or slows GARBY only on a course into the body itself (no path margins)
  while closing on it at `REAR_MOVER_MIN_CLOSING_CM_S` (100) or faster relative to GARBY, within
  the same gaps; it holds a turn only while closing that fast on the spin circle. Followers at
  GARBY's pace, slow walkers and people passing close beside hold nothing; a fast walker at its
  back does (it replaces 2026-11-12's "catching up from behind never holds"). A route's parking
  step (fresh `[LEG:..:K]`, `MotionTracker.parking`) and any backing move keep the old rule: a
  mover the robot closes on holds it. The spin sweep `T=` still holds whatever is inside the
  circle. Do not lower the speed or add the margins back without a new owner request. It needs the executor's
  `[DRIVE:..]` telemetry for ego motion (telemetry only, grants nothing) and degrades to
  "robot speed unknown" without it. `[DRIVE:F]` counts the executor's calculated 78.4 steps/cm;
  the Pi converts it once to floor speed with the floor's measured 147
  (`GARBY_FLOOR_STEPS_PER_CM`); never convert it again in the executor without removing that.
  Since 2026-11-14 the wall heading of each scan removes
  the robot's own rotation from the tracks, and a person-sized, non-flat track proven to
  move over the ground is labelled a **likely person** (red dot on the map; owner's request).
  Since 2026-11-16 the label also needs motion relative to the other tracked objects when
  most of them drift together along the travel axis by no more than the wheel speed (wheels
  lifted, slip, a lagging report: still objects had been labelled). That label is display
  and report only: every stop/slow rule treats all movers alike, and none uses the drift.
- Hallway objects (`RasPi/scene_objects.py`, 2026-11-14) only ADD evidence: with both walls
  fitted 120-450 cm apart, returns between them are grouped into objects (wall fixtures and
  the end wall excluded) and marked on the map; one standing in the robot's path beyond the
  slow zone and within 4 m asks for `F=W` after three scans. The read-only front bypass
  bypasses it. No walls, no scene.
- Wall heading (2026-11-14): `H` may come from the long-baseline fit when it agrees with the
  near fit; WL/WR never do. The Pi learns the LiDAR mounting error from lateral drift
  (`RasPi/wall_heading_offset.py`, at most 0.1 deg per 3 m stretch, +-3 deg) and takes it out
  of `H` only. It is heading evidence, never clearance.
- Phone control (owner, 2026-11-14, `RasPi/cloud_control.py`,
  `docs/phone-control-headless-2026-11-15.md`): an operator request in
  `devices/<id>/commands/operator` is claimed in a transaction, passed through the SAME
  `operator_control.request` gate as the monitor's buttons, and answered with the executor's
  own acknowledgement. At most once: a request claimed by a process that restarted ends
  `unconfirmed`, never replayed. A stop is applied up to 120 s old; any other action older
  than 20 s is refused. The status mirror and the leased map frames are telemetry. None of it
  is path evidence or grants GO, and the phone's stop is a convenience, not a safety device.
- Route policy (owner, 2026-11-19 evening, `RasPi/route_policy.py`): "Go" (the manual start,
  A -> B) only from the remembered Base with the executor IDLE; "Return to Base" from the remembered
  Collection area (executor IDLE: `[RESET:<id>:B]`; OUTBOUND COMPLETE: `[RESET:<id>]`); both need
  the link up, the stop released and nothing pending. The Pi refuses others with plain reasons
  (phone codes `at_collection_area`, `stopped_on_the_way`, `place_unknown`, `already_at_base`,
  `robot_not_ready`) and publishes `operator.route` {place, canGo, goBlocked, canReturn,
  returnBlocked, canSetPlace, setPlaceBlocked}. The Developer's `DEV_PLACE_BASE`/
  `DEV_PLACE_COLLECTION` set the place by hand whenever no route moves (source `OPERATOR`), and
  `DEV_ROUTE_TO_COLLECTION`/`DEV_ROUTE_TO_BASE` set the start place and run that route through
  the ordinary start paths. Request gating only: never motion permission. The executor's own
  load/gas automatic start is not place-aware: after a power cycle with the stop released it
  could start A -> B from anywhere (unchanged; the Pi re-latches its stored stop at every start).
- Route place (owner, 2026-11-19, `docs/checks-on-location-2026-11-19.md`):
  `RasPi/route_place.py` saves the last route-confirmed A/B/In-transit record in
  `~/.local/state/garby/route-place.json` (`GARBY_ROUTE_PLACE_FILE`). Shutdown/restart,
  reconnect, IDLE, tests and faults preserve it; route starts set In transit. Explicit
  completion alone records A/B; a reverse completion needs this session's reverse LEG
  identity. First installation adopts the database record without overwriting it with
  UNKNOWN on a read failure. Display/history only, never localization, readiness or GO.
- `[HEALTH:1:UUUUU]` reports internet/cloud/LiDAR/bin sensors/thermal U/D/X.
  It is low-priority, coalesced and age/session checked, never readiness or
  path evidence. Firebase failure alone is not proof of internet loss.
- The persistent modem worker owns its UART. Motion/parser/Tk callbacks only
  enqueue bounded notices. Preserve category priority, transition pairing,
  deduplication and attempt budgets even when a queue entry is replaced or
  telemetry becomes unknown. An uncertain post-Ctrl-Z result must not replay.
  `+CMGS` with final `OK` confirms network submission, not handset delivery.
- `[MCU READY]` means a controller restart: the bridge ends its segment/turn notices
  and the executor restarts its own route frame; the bridge heading continues.
  `[MCU ALIVE]` is the recovery ping during a route and changes nothing. A BLE outage
  must not end the heading stream. Missing walls remove centring, not MPU heading hold.
- The LiDAR and sensor board are found by their data (`RasPi/port_detection.py`), never by port
  number or USB name. Probing only listens, and must never open a port the other role holds.
  A missing LiDAR is "searching", not a failure (owner, 2026-11-18): looked for every 2 s
  without backoff or a restart, and again at once when its device disappears. The boot
  service checks only the Pi itself (owner, 2026-11-18): `check_runtime.py` reports a missing
  LiDAR, sensor board or Bluetooth power as `WAIT` (`--require-devices` for a strict bench
  check); missing software still fails it. Without scans nothing moves. A device that has just
  appeared (a re-plug is a new device) is listened to again every 3 s for its first 20 s, then
  every 30 s (owner, 2026-11-19: a just-plugged LiDAR still spinning up waited ~30 s).
- General status (owner, 2026-11-19, `docs/status-logs-2026-11-19.md`): the operator mirror's
  `parts` (`RasPi/part_status.py`) names RasPi parts (LiDAR, level and gas sensor) and MCU parts
  (SIM module, MPU, motor drivers, load cell) for the app's Activity tab, from the executor's
  `[PARTS SIM=R|N|X|? MOT=0|1 LOAD=0|1]` status line, `[TEST DATA:M=..]` and the S3's
  `[BRIDGE MPU|DIAG ..]`. Display only, like the rest of the mirror: never path evidence,
  readiness or permission. Motor drivers have no feedback wire: "ready" means the executor's step
  outputs started. A down link shows the MCU parts unknown, never last known as current.
- Phone log (owner, 2026-11-19): the Pi keeps its log buffer in headless runs too and writes the
  newest 200 lines to fixed slots `devices/<id>/logs/lines/0..199` (`cloud_control.LogPublisher`)
  only while the app's Logs tab renews `commands/logs`. Only those slot paths and
  `logs/updatedAt` are written (the coalescing writer must never hold a parent and child path).
  Telemetry only; the full log stays in `~/garby-logs`. The app's Copy and Clear (owner,
  2026-11-19, `docs/warnings-rundown-2026-11-19.md`) act on that phone only: Clear hides lines up
  to a (Pi run `startedAt`, line number) mark and never writes the slots or the Pi's log.
- Motor movement is open loop. Step-counter progress cannot prove wheel motion
  or detect slip. Do not change calibrated routes/wiring/orientation by guess.
- A rising step count means forward. The user's November 9 report says the November 7
  `true/false` DIR pair still drove backward; the current pair is `false/true` in
  `MAIN_EXECUTOR_CODE.h`. Preserve route signs and turn angles. Which motor is the left
  wheel is not measured: the first MPU turn checks the guess and swaps it, and steering
  uses the proven side. Do not flip the DIR pair again without new evidence. `tests/firmware/test_motor_direction.cpp` models the reported forward
  levels and keeps motor-side assumptions explicit. Historical November 7 reports
  remain dated evidence and are superseded for the current direction settings.
- The user's October 31 correction supersedes the previous inspection-only
  LiDAR interlock. Front/back read-only controls bypass only the selected group's
  distance thresholds while readings continue. They must not globally block
  motion or manual start, or cancel pending starts. Missing/stale scan evidence,
  side clearance, emergency stop and MPU/nearest steering-clearance gates remain.
  Owner, 2026-11-16 ("let me decide when will it move", `docs/operator-decides-2026-11-16.md`):
  changing any read-only group while a route runs latches the operator stop, and so does a
  Pi process that finds a route already running at its first state report (not a Bluetooth
  reconnect); the operator then chooses Continue run, Reverse to start or Release stop.
  Sides read-only (owner, 2026-11-16: "add read only for sides too, so that the motor can
  be tested and run", `docs/side-read-only-2026-11-16.md`) is the third group: it bypasses
  the side sector limits and the side bands beside both halves of the body for F/B/R, off
  at every start; front/back read-only still never bypass a side, the spin sweep stays with
  the front/back groups, and missing/stale scans, readings, zones and steering vetoes stay.
  Confirmed SONAR_OFF likewise permits operation with its local gate bypassed
  and servo parked at DEFAULT_VIEW. Do not reinstate an extra motion interlock
  without a new user request.
- Developer tests (owner, 2026-11-15, `docs/developer-tests-start-hold-2026-11-15.md`) are
  a deliberate exception to the side-band and heading-feedback rules above: a single
  confirmed `[TEST:..]` from stationary IDLE may leave out LiDAR clearance (all zones and
  scan freshness), MPU supervision and/or obstacle sonar for that test only. It is capped at
  400 steps forward or backward, 100 on one motor or a 1..15 degree / exactly 90 degree
  MPU-measured turn. Owner's latest speed request (2026-11-16/17,
  `docs/developer-turn-speed-2026-11-17.md`) sets the finite-test speed to 2351 steps/s,
  nominally 30 cm/s; ramps, short moves, motor-side checks and turn braking can be slower.
  Small tests have 8 s, exactly 90 degrees has 30 s, and both need a live 800 ms KEEP
  lease. Measured developer turns require fresh stationary MPU confirmation and a final
  1 degree tolerance. MPU scale is provisionally 100/90 from the owner's approximate
  physical 100-degree observation for a reported 90, pending measured floor acceptance;
  do not apply that correction twice or change the degree targets. Backward (2026-11-16,
  `docs/backward-test-2026-11-16.md`) runs inside the reverse-parking rear scope: with LiDAR
  selected only `GO:BACK` moves it. Remote control (owner, 2026-11-16,
  `docs/remote-control-2026-11-16.md`): the Developer window's held arrows (`W/S/A/D`, mask 0,
  2351 or 4702 steps/s, nominally 30/60 cm/s) have no step value, no time limit and no sensor gates by the owner's
  choice; they run only while the Pi keeps a 500 ms lease alive from a window that still
  shows the arrow pressed, and `[TEST END]` ends the drive. A phone tap lasts `PHONE_NUDGE_S`
  (0.6 s). A phone hold uses a separate owner-bound Firebase lease with an absolute expiry.
  The Pi checks that expiry before GATT writes, ends the drive on release or expiry, and
  requires a new press after a stop. RunStart (owner,
  2026-11-16, `docs/runstart-2026-11-16.md`): the Developer window's own list of up to 20 steps
  (`P`: F/B/L/R/C, 1..650000 steps each, max speed 2351..10000 steps/s, acceleration
  100..8500 steps/s²) runs with no sensor gates and no time limit by the owner's choice, under
  the 800 ms KEEP lease. The executor keeps the list and its exact wheel place after it ends or
  stops; `C` continues it to its end and `U` undoes it back to its start, each a new confirmed
  request from IDLE with no latched stop (the monitor releases the stop first through the
  operator gate). The phone may build and start a list too (`DEV_RUN_START`, owner 2026-11-18):
  the same `request_run`, ranges and part-way lock, never another path. Any other motion, a new list or `[RUN CLEAR]` forgets it. The emergency stop
  and link/protocol stops still end every test. Once its wheels have moved, any hold ends the test with the cause named; it never
  restarts them (2026-11-16: lifted turns stop-started loudly). It never creates GO evidence,
  never starts or resumes a route, discards the route
  checkpoint and ends at IDLE needing a new deliberate start. Do not let these overrides reach
  routes or persist after the test.
- The current 2D LiDAR reports generic returns in its scan plane; it cannot
  recognise people. The "likely person" marker (owner, 2026-11-14) is a size-and-motion
  guess for the map and the log, and must be described as that. Do not label legacy `H`
  packets as human recognition or claim injury prevention without a separately validated
  people sensor and physical stopping-distance evidence.
- Pi PATH snapshots retain their LiDAR acquisition deadline through the bounded
  BLE queue and are revalidated before GATT write. This does not replace an
  end-to-end timestamp/age check in the controllers; never describe it as one.

## Verification and handoff

Run relevant tests from this directory. Standard software commands are:

```bash
python3 -B -m unittest discover -s tests/pi -p 'test_*.py'
python3 -B tools/run_firmware_tests.py
python3 -B tools/source_sanity.py .
```

Tk tests need a working display; explicitly report skips. Firmware host tests
execute production algorithms with substituted peripherals. Their task stub does
not run `xTaskCreate` workers automatically: exercise the actual worker service
and UART response parser for modem changes. Host tests include source into one
translation unit and can miss private-symbol/export mistakes; compile each
affected actual ESP32 target using the verified configuration and an external
build path. Never upload as part of a verification command.

Record exact checks, source/binary hashes and remaining physical limits in a
dated artifact directory. Preserve historical reports as dated evidence. Update
architecture/release/deployment notes for changed behavior. README.md only says what
GARBY is for and how to use it (owner, 2026-11-12): change it when usage changes, never
with change logs; history belongs in RELEASE_NOTES.md and dated docs/. Distinguish
source implemented, software tested, firmware uploaded and physically accepted;
never treat one as proof of the next.
