# GARBY system architecture

Continue run update (2026-11-14, build `CONTINUE-20261114`,
`docs/continue-run-sonar-range-2026-11-14.md`): after a confirmed emergency stop the operator
may Release (route ends at IDLE, as before) or Continue: the same confirmed release, into the
interrupted route from the executor's RAM checkpoint (`RouteResume.h`; routes are step lists in
`pointsRun.ino`). The continued route passes every motion gate again; a new S3 heading
reference since the stop needs two agreeing wall scans on the route's right-angle grid. The
obstacle sonar reads only to 110 cm, and a forward stop beyond 25 cm needs two consecutive
echoes inside 60 cm.

Turn recovery update (2026-11-14, build `RECONNECT-20261114`): BLE-session resets invalidate
path/steering freshness while retaining the executor's turn scope. After bridge boot, a
running executor's `[MCU ALIVE]` does not prove straight mode. GO is withheld until an
authoritative `[TURN:START]` or `[TURN:END]` arrives. The executor replays its complete turn
scope, including stopped holds, before status readiness; repeated START is idempotent.
An explicit controller `[MCU READY]` or confirmed operator RELEASE establishes idle mode.
Occupied, stale or absent `T=` continues to stop an interrupted turn after reconnection.

Reverse parking (2026-11-16, build `PARK-20261116`, all three parts): each route's last
step backs the robot into its parking spot (`RouteOp::BACKING`) instead of driving at it and
spinning 180 degrees beside it. Between `[BACK:START]` and `[BACK:END]` the bridge grants
`GO:BACK` only on the Pi's rear-travel code `R=C` and `B=C` (the front group is not
consulted); the executor backs only on `GO:BACK`, so an older bridge holds it. The scope is
replayed in every status report like the turn scope and is unknown after a bridge reboot
until replayed. See `docs/reverse-parking-2026-11-16.md`.

Release: 2026-10-04. Software builds and behavioral tests are documented in
`VALIDATION_RESULTS.md`; physical acceptance remains hardware-unverified.
This file describes the active source. Older audit reports are historical.

## Components and ownership

| Component | Active source | Responsibility |
| --- | --- | --- |
| Raspberry Pi | `RasPi/final_w_serial.py`, `bridge_core.py`, `ble_support.py`, `runtime_support.py` | ROS 2 LiDAR safety, wall geometry, BLE central, exclusive runtime ownership, sensor serial input, asynchronous Firebase telemetry and correlated return relay |
| BLE ESP32-S3 | `BLE_Receiver-Final/BLE_Receiver-Final.ino`, `MpuHeading.h`, `SteeringAssist.h` | BLE GATT server, path validation and STOP latch, MPU/rate feedback, confirmed LiDAR centering, controller UART transport |
| Main ESP32 | `MAIN_EXECUTOR_CODE.ino/.cpp/.h`, `pointsRun.ino` | Motor targets, local sonar protection, bin and load dispatch, route state, modem/SMS worker |
| Android | [separate Android repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App) | Authenticated Firebase dashboard, confirmed manual-disposal intent, explicit return request and matching completion |

The separately maintained Android project contains no Pi code (its old compatibility launcher was
removed on 2026-11-14; run `RasPi/final_w_serial.py`). Since 2026-11-16 the deployable folders
hold only runtime files; the Pi simulator (`tests/pi/final_w_serial-simulator.py`, a manual test
producer), the tests and the bench sketches (`tests/sketches/Test/Test.ino`, serial-only) are in `tests/`.

```text
LaserScan -> Pi path + clearance + wall line fit -> BLE ESP32-S3 -> UART -> main ESP32 -> motors
MPU6050 -> BLE ESP32-S3 continuous heading (M, 50 Hz) + wall fits (W) -> main ESP32 fusion and steering
Sensor board -> Pi -> gas and bin telemetry on the dashboard
Bin echoes, gas readings and idle-at-Base eligibility -> Pi -> bridge -> main ESP32 threshold alarm and automatic run
Main ESP32 load/state -> bridge notifications -> Pi -> Firebase -> Android
Android return intent -> Firebase -> Pi -> bridge -> main ESP32
Android confirmed disposal intent -> Firebase claim -> Pi START -> bridge -> main ESP32
Main ESP32 matching outcome -> bridge -> Pi -> Firebase -> Android
```

Motion remains gated independently of the app, Firebase, GUI, and SMS.
FastAccelStepper executes commanded steps without wheel encoders: it is open
loop motor control. The MPU6050 supplies relative heading for MPU-measured turns
and continuous straight-line steering; LiDAR wall line fits measure the hallway
direction and lateral offset (2026-11-11, `docs/navigation-2026-11-11.md`), and
LiDAR also handles obstacles/path clearance. Wheel pulse counts do not prove motion.

## Intended complete cycle

1. Boot stationary. The main MCU initializes peripherals and sends `[MCU READY]`
   before the background modem starts. HX711 initialization, taring and reads run in their
   own worker and cannot delay readiness. The bridge starts fail closed.
2. The Pi obtains usable scans and sends fresh path packets. Two clear packets
   release the bridge latch; the MCU needs two GO commands. A fully latched
   recovery therefore needs at least three Pi packets across both layers.
3. At remembered Base with fresh controller readiness and IDLE, the Pi offers automatic
   disposal. A fresh 10 s span at the bin, gas or weight threshold qualifies the source.
   After the 4 s buzzer warning the executor can start the outbound route. An operator
   can also request a manual start. Every segment needs live path permission.
4. `runStart()` executes the calibrated route. An obstacle or link loss brakes
   the motors and enters a monitoring wait. Local sonar and LiDAR continue to
   be serviced. Fresh clearance resumes the **original absolute wheel targets**,
   rather than replaying the full segment or restarting the whole route.
5. Only completed targets produce `[OUTBOUND COMPLETE]`. The robot remains
   stationary at the destination, and the Pi publishes readiness to the app.
6. An explicit operator return request with a unique ID starts `returnToPointB()`.
   The return uses the same motion gates and obstacle recovery.
7. A completed return calls `fullReset(true)`, emits `[IDLE]` then `[RETURN COMPLETE]`,
   and reports a matching DONE. Ordinary `fullReset()` does not report station arrival.
   A failed segment latches a stationary route fault and reports FAILED.

An ordinary obstacle wait is recoverable. A rejected motor command or incomplete
route is a fault requiring supervised physical recovery. These conditions must
not be treated as equivalent.

## Safety and freshness

- Startup, absent scans, invalid geometry, missing sectors, stale path packets,
  sequence violations, communication loss, and uncertain ingress produce STOP.
- Only a validated path packet can produce GO. Telemetry cannot authorize motion.
- Steering must match the latest accepted path sequence and is suppressed in STOP.
- Freshness limits are fixed; CPU throttling does not extend permission to drive
  on older data. BLE retries can be patient while the robot stays stopped.
- A STOP UART line ends the current receive batch so subsequent queued GO lines
  cannot erase it before the moving loop brakes.
- MCU GO confirmations need at least 80 ms between them; a buffered burst cannot
  supply both confirmations. A GO after an expired gap starts a new streak.
- Oversized or non-printable UART input invalidates path permission immediately
  and discards the damaged line; queued GO cannot bypass new confirmation.
  Both LF and CRLF delimiters are accepted; embedded carriage returns are rejected.
- BLE/LiDAR loss never starts an automatic return.
- GUI All-front/All-back toggles keep numeric readings live and bypass the
  selected group's distance thresholds. Either or both may be read only without
  adding a global motion/Start interlock or cancelling a pending Start. Missing
  or stale coverage, the 22 cm side envelope, emergency stop and MPU/nearest
  steering-clearance gates remain authoritative. Both toggles default to checks on
  when the Pi process starts.
- Sides read-only (2026-11-16, owner's request, Pi `SIDES-20261116`): a third toggle
  (`side_disabled`, monitor "Sides", headless key `l`) makes `_side_status()` clear and
  drops the bands beside the rear half from `R=`, so something right beside the body no
  longer holds F, B or R. Zones and readings stay listed and drawn; the spin sweep `T=`
  still follows the front/back groups; missing or stale scans are still `S`. Front/back
  toggles still never bypass a side. Off when the Pi process starts. Not on the phone.
- The operator decides when GARBY moves (2026-11-16, owner; Pi `DECIDE-20261116`):
  `safety_checks_changed()` logs every read-only change, and a change while the robot is in a
  route state latches the operator stop (`pause_route_for_operator`). The first known state
  of a Pi process that is a route state does the same, so a route left running by an earlier
  monitor never drives on by itself when the LiDAR clears it; a reconnect within one process
  does not. The reason is shown above the monitor's tabs and as the phone's operator message;
  Continue run, Reverse to start and Release stop are unchanged.
- The BLE writer converts a queued path to STOP when its Pi-side LiDAR evidence
  deadline has expired. This check happens before the GATT write; the wire
  protocol does not carry source acquisition time end to end.
- LiDAR and sonar report generic range obstacles, not human identity. A person
  is only detected if a valid return intersects the LiDAR scan plane and meets
  current coverage/range rules. No person classifier or guaranteed stopping
  distance is established by software tests.
- Manual start changes IDLE to the normal outbound route without granting GO.
  The bridge requires Pi readiness, MCU readiness and a healthy UART. The executor
  independently requires its current connection handshake, IDLE and no route fault.
- A new return is accepted only after a completed outbound route. Return from
  an interrupted outbound or fault is rejected, rather than driving from an
  unknown physical position.

| Parameter | Value |
| --- | ---: |
| Pi scan stale limit | 0.8 s |
| Periodic path/steering production | 0.25 s; requests may refresh sooner |
| Pi BLE mailbox | 12 entries; latest path/steering/telemetry; monotonic path replacement |
| Bridge path watchdog | 850 ms |
| Bridge ingress path age | 650 ms |
| Bridge steering age | 500 ms |
| Bridge sensor age | 2000 ms |
| Initial BLE setup / established silence watchdog | 45 s before first valid write / 10 s afterwards; never motion freshness limits |
| Pi discovery / connection / notification / write deadlines | 12 s / 30 s / 8 s / 2 s |
| Inactive advertising retry / MCU state query | 2 s / 5 s |
| Repeated stale STOP | 500 ms |
| Main path watchdog | 800 ms |
| Minimum MCU GO confirmation interval | 80 ms |
| Movement gate | 900 ms, then continuously monitored clearance wait |
| Status request throttle | 80 ms |
| Bridge control queue | 8 frames; overflow clears uncertain backlog and asserts STOP |
| MCU ACK timeout / backlog cap | 3000 ms / 8 ordinary commands |
| Manual-start readiness/state age / outgoing queue age / ACK deadline | 7.5 s / 2 s / 5 s |

Individual watchdogs are not a proof of total stopping time. Sensor age,
transport delay, receive scheduling, braking, wheel slip, and load must be
included in physical measurements.

## LiDAR

Software angles are FRONT | 0°, FRONT_LEFT 45°, LEFT 90°, BACK_LEFT 135°,
BACK 180°, BACK_RIGHT 225°, RIGHT 270°, FRONT_RIGHT 315°.
`GARBY_LIDAR_YAW_OFFSET_DEG` corrects the physical mount; default 0 is
hardware-unverified. Verify it before floor operation.

For the owner's reported reversed lateral readings, the Pi defaults
`GARBY_LIDAR_REFLECT_LEFT_RIGHT=1`. Raw rays are first rotated by the yaw
offset, then reflected: `robot_angle = -(raw_angle + yaw_offset)`.
The same transform supplies safety sectors, wall estimates, nearest CL/CR and
the circular map. Reflection preserves forward distance and exchanges left/right,
including diagonals; it does not change motor commands or gyro signs. Set the
variable to `0` only for an installation verified to need the earlier orientation.
The ROS driver settings and generic scan-partition coordinate convention remain.

Collision processing covers the full circle with nearest 45° sectors, using the
closest valid return. Steering uses median estimates in centered 22° slices,
falling back to the wider sector when the slice is sparse. Positive infinity
means no return within `range_max`; NaN/negative infinity are invalid.
At least three samples must exist in each front, rear, and side sector.
An invalid side sector blocks both directions. Invalid angular/range metadata
cannot crash the ROS callback or become CLEAR.

**Lone ghost returns (2026-11-21, `RasPi/scan_speckle.py`,
[report](docs/ghost-rear-bumps-2026-11-21.md)).** Owner: a green dot in front of GARBY on the
phone map with nothing there, "a window reflection". The floor log of that afternoon held the
long hallway run for minutes on FRONT stops of ONE ray (0.62-0.76 m at +19 deg standing, then
0.13-0.85 m at +4..+14 deg driving). The X3 triangulates, and bright light in its camera gives a
return at a false range; it stands alone and does not stay put. Right after the scan is converted,
before any consumer (sectors, zones, prediction, hallway objects, walls, the station mask, both
maps), the scan is cut into segments (`motion_tracker.segment_scan`): a segment of one return
counts once each of the two scans before had a return within 6 cm of it (after the robot's own
motion from `[DRIVE]`, half of it allowed as error; any spin up to 120 deg/s and 75 cm/s without
a report), two returns once the scan before did, three or more at once. A return that does not
count reads NaN (as a ray with no return) and is not drawn. No history (the first scan, a gap over
0.6 s) keeps everything; a fault keeps everything. Logged once a minute as `LiDAR ghost returns:
N lone return(s) within 2 m left out ... nearest X m at Y deg`. Cost: a thin thing returning one
ray (narrower than ~1.4 cm at 1 m) holds two scans (~0.35 s) later, two rays one scan later; a
ghost that stays put three scans is not told from a thin rod. On 977 recorded scans of real
scenes it took out 0.004-0.45 % of the returns within 2 m and no FRONT stop; a turn-sweep
return came one scan late twice (the first scan of an object entering the circle).

The monitor also receives an optional immutable `LidarMapSnapshot` from
`RasPi/lidar_map.py`, containing at most 360 measured endpoints in robot-relative
forward/left coordinates. It retains the nearest finite hit in each 1° bin at
that hit's original angle; infinity and invalid ranges produce no plotted wall.
It uses the same mounting yaw offset and acquisition-age deadline as the scan
processor. This current circular scan has no localization or accumulated map.
The eight safety sectors and all BLE/UART path fields remain unchanged.
Since 2026-11-12 this map is the monitor's only LiDAR view: a radar scope with the
eight sector distances written on their own sides, stop distances drawn as arcs,
and, without a live scan, a radar sweep while the LiDAR is found and started or the
supervisor's reported reason ("LiDAR not available"). The supervisor's phase reaches
the monitor through `read_health()["lidar_driver"]`; it is presentation only and
never path evidence (`docs/lidar-map-2026-11-12.md`).
Map construction runs after urgent path dispatch, outside the history lock, and
is skipped in headless operation. A bounded angle cache and reused Canvas items
limit work and memory; hidden views defer drawing. Legacy five/six-field display
frames remain accepted. Production supplies the optional map as field six and
the acquisition time independently as field seven, so a geometry failure cannot
renew the summaries' age at dequeue. Explicit invalid source times stay unavailable.
Summaries omit sectors without usable current coverage while retaining the
underlying smoothing history. Processing errors reuse stale-scan invalidation:
health and old evidence are cleared and the watchdog queues STOP once per
unavailable interval. A new valid acquisition restores normal processing.

| Envelope | Threshold |
| --- | ---: |
| Front sector | 95 cm |
| Front-left and front-right sectors | 60 cm |
| Rear sectors | 35 cm, shown only: forward segments never hold on them (2026-11-14) |
| Rear box (reverse parking only, `R=`) | 35 cm behind the rear edge, corridor width (2026-11-16) |
| Side hard envelope | 22 cm, blocks both travel directions |

Chassis zones (`RasPi/hallway_geometry.py`, 2026-11-11) are evaluated on the same
scan and only add evidence. Frame: x forward from the LiDAR, y left from the
centreline; outline from `GARBY_CHASSIS_*` (default 44 cm wide as the owner measured it, 30 cm ahead of and
22 cm behind the LiDAR, both unmeasured). Returns inside the outline are treated as the robot itself.

| Zone | Region | Effect |
| --- | --- | --- |
| Front box | ahead of the front edge to 95 cm, body width + 5 cm each side (10 cm until 2026-12-24) | `F=O` (front-group bypass applies) |
| Slow zone | 95-160 cm, body width + 10 cm each side | `F=W` -> `GO:SLOW` (caution speed) |
| Side band | beside the body from the spin centre to the front edge, within 2 cm of its sides | both directions blocked, never bypassed; the rear half is left behind by a forward move (2026-11-14) |
| Spin sweep | within half diagonal + 8 cm of the spin centre | `T=O`; halves follow the front/back bypass |

Wall line fits (`WL`, `WR`, `H` in the S frame) use returns 32-300 cm to each side
within 80 cm behind to 160 cm ahead; a fit needs 15 inliers within 3 cm over 60 cm,
rms <= 2.5 cm, no bow over 1.5 cm and an angle within 20 degrees. Walls that disagree
by more than 3 degrees keep only the stronger one. Changes in the active zones are
logged and shown in the monitor footer; the eight sector readings do not show them.
A zone that appears is logged at once; one that clears is logged after 2 s without
another line, so an object on a zone boundary cannot print a line per scan.

The front diagonals stop the robot at 60 cm, counting only their returns in the lane the
body sweeps forward: the body width plus the front box's 5 cm each side
(`hallway_geometry.front_diagonal_lane_cm`, owner 2026-11-21: "if the person was not on its
pathway make still run"). Counting the whole sector, the limit reached 12-25 cm beside the
front corners: everyone passing in the owner's 1.85 m hallway, and a wall that near, which held
the robot for good once stand-still centring was gone (2026-11-19). In the first 30 cm ahead of
the LiDAR, beside the FRONT sector and inside the assumed (unmeasured) outline where the front
box does not look, the lane limit is the only stop, so it stays. Beside the lane the side bands
(2 cm) and the 22 cm side limit hold, and the whole diagonal sectors still feed CL/CR, which
veto steering toward that side. If the lane cannot be computed, the whole sectors hold.
`Front stop: nearest return 0.72 m at +8 deg (+ = left), 3 ray(s) there` is logged once per
FRONT sector stop (diagnostic only; "inside the assumed body outline" when it is).

One sensor-data subscription with depth 1 avoids a backlog of old scans.
Scan history and path snapshots share a lock. Periodic and urgent path messages
share one mailbox; an older clear packet cannot overwrite a newer STOP, including
across uint32 sequence wrap. No unbounded urgent-write futures are spawned.

### Moving-object prediction (2026-11-12)

`RasPi/motion_tracker.py` runs on every acquisition after the sectors and zones (≈2.3 ms on
the Pi 5). It segments the scan (adaptive breakpoint), ignores segments over 90 cm
(structure), Kalman-tracks the rest with **ground** velocity (the executor's `[DRIVE:..]`
lines remove the robot's own motion; without them the robot speed is taken as anywhere in
0-75 cm/s and only objects closing faster than 1 m/s count), and calls a track moving only after 3 measured updates (2 above 1.5 m/s) with a
significant speed and ≥20 cm of real travel. `[DRIVE:F]` is the executor's step rate over its
calculated 78.4 steps/cm; the Pi takes it as floor speed with the floor's measured 147 steps/cm
(`GARBY_FLOOR_STEPS_PER_CM`, 2026-11-21): taken as reported, every still object seemed to move
along with the robot at nearly half the reported speed. Time to contact with the path: the
body grown by 20 cm ahead, 10 cm each side and 10 cm behind, plus the object's
radius. Near-only since 2026-11-21 (owner: "Make the collision/obstacle break near like
1meter"); gaps are from the object's near edge to the body outline (to the spin circle for
`T=O`):

| Prediction | Path code | Bypassed by the read-only front group |
| --- | --- | --- |
| contact ≤2.0 s and within 1 m of the body | `F=O` (`BLOCKED{MOVING}`) | yes |
| contact ≤4.0 s and within 2 m of the body | `F=W` | yes |
| reaching the spin circle ≤2.0 s and within 1 m of it | `T=O` | yes |

Until 2026-11-21 a walker was stopped for about 3.6 m away, the 15 cm side margin took in
everyone passing in a 1.85 m hallway, and any mover closing within 2.5 m slowed the robot. The
cost of 1 m: a walker closing at 1.8 m/s is stopped for about 0.5 s before reaching the robot,
a runner at 5 m/s 0-0.2 s before; the robot stops, a person who walks on can still walk into it.

It only adds evidence, held 0.6 s (STOP) / 1.0 s (slow) after the last positive scan; a fault
in it resets it and leaves the sectors and zones in charge. Things already abeam or moving off
are not contacts. Behind the spin centre (owner, 2026-11-21: "only consider that one that goes
towards garby", "only the one who walks fast"; `REAR_MOVER_MIN_CLOSING_CM_S`): a mover stops or
slows GARBY only on a course into the body itself (not the path's 10 cm margins) while closing on
it at 1 m/s or faster relative to GARBY, and holds a turn only while closing that fast on the spin
circle; the 1 m / 2 m gaps still apply. Followers at GARBY's pace, slow walkers and people passing
close beside never hold it; a fast walker straight at its back now does (until then nothing
catching up from behind ever held a forward or standing robot). A route's parking step keeps the
backing rule below for the whole step (`MotionTracker.parking`, from the fresh `[LEG:..:K]`). The LiDAR on top of the bin sees
torsos, nothing below its plane. Logged as
`Moving-object prediction: ...`; zones `MOVING_STOP`, `MOVING_SLOW`, `MOVING_TURN` in the footer.

Since 2026-11-14 (`docs/objects-station-reverse-2026-11-14.md`):

- The scan is converted to robot-frame points once (`RasPi/scan_frame.py`) for the zones and
  walls, the tracker and the hallway scene. The eight safety sectors keep their own pass.
- The robot's own **rotation** is removed: the wall heading `H` of each scan turns the tracks
  back about the spin centre, trail positions are kept in a ground frame, and sideways motion
  that a rotation rate of 1.5 deg/s (walls in view) or 8 deg/s (no walls, or `H` jumped more
  than 3 degrees between scans) could explain is not counted as movement. Radial motion is
  never explained by rotation.
- A track is a **likely person** when it is moving, 15-75 cm across, not flat (a panel 35 cm
  or wider within 4 m lying within 1.2 cm of a line in 60 % of its sightings is flat), at
  0.25-4.5 m/s, with 40 cm of net ground travel over at least 0.9 s and five sightings. The
  label is latched for the track's life and is display/report only.

### Hallway objects (2026-11-14)

`RasPi/scene_objects.py` classes every return of a scan against that scan's own wall fits:
wall (within 6 cm of a wall line), beyond the wall, or interior. Interior returns are grouped
in ray order into objects with distance ahead, lateral offset, width and free width to each
wall; a group within 25 cm of a wall reaching in at most 45 cm is a fixture, one spanning 70 %
of the hallway width its end wall. Objects are reported only in a real hallway (both walls
fitted, 120-450 cm apart). `SceneMonitor` asks for `F=W` (zone `OBJECT_AHEAD`) when an object
overlaps the swept corridor between the slow zone (160 cm) and 400 cm for three consecutive
scans, held 1 s; the read-only front bypass removes it. `scene_markers()` joins objects and
tracks into the map markers (`person`, `moving`, `object`, `door`) carried on the `LidarMapSnapshot`.

Open door leaves (owner, 2026-12-03): an interior group within the fixture gap (25 cm) of a wall that is
straight (at most 3 cm across its principal axis, 8+ points), 45-120 cm long and at least 15
degrees off the hallway axis is kind `door`. `SceneAssessment.door_edges()` sets bit 1 (left)
or 2 (right) for a leaf from behind the rear edge to 250 cm ahead of the front edge;
`SceneMonitor` holds each side 1 s. The scan callback ORs those bits into the hallway `E` mask,
so the executor's existing nudge keeps 10 cm away on the long hallway leg and recentres after.
A door leaf in the path beyond the slow zone also asks for `F=W` like any object. Cloud marker
kind 4; the status mirror's object count leaves doors out.

### Station steps (2026-11-14)

`RasPi/station_mode.py` holds the executor's latest `[LEG:..]` notice. While it names a step
flagged `STEP_STATION`, is under 3.5 s old, the link is up and the robot state is a route, the
scan callback takes the station's wall returns out before any consumer runs: those rays read
`+inf` (a valid clear ray for the sectors) and leave the converted frame. A wall return is a
point of a straight piece at least 60 cm long (split at corners over 5 cm, line RMS at most
2.5 cm), of a straight piece at least 10 cm long joined to such a wall within 150 cm (no
return more than 0.8 cm off its line, up to three rounded-corner returns at each end), or of
a leftover of at most 8 cm between two wall pieces. The map still draws every return.
`GARBY_STATION_WALL_MIN_GAP_CM` (default 0) keeps a wall that close ahead of the front edge.

The centre-led straight uses the executor's low optical clearance in addition
to the Pi's leaving-step checks. The optical travel envelope ends at the
planned stop plus 25 cm and uses the wheel position at acquisition.
[Route optical sweep](docs/route-optical-sweep-2026-12-02.md)

Movers-only steps (owner, 2026-11-19 evening, `docs/janitor-run-2026-11-19.md`): on the leaving
steps, both route turns and the backing step of a forward run (fresh `[LEG:..]`, link up, route
running, `[DRIVE]` agreeing) only a predicted mover, the spin sweep `T=` for a spin, missing/stale
scans and, while leaving, a return within `LEAVING_CONTACT_CM` (25) ahead of the front edge hold
GARBY; sector limits, zones, hallway objects and side/rear bands do not. Zones
`LEAVING_MOVERS_ONLY`, `TURN_MOVERS_ONLY`, `PARKING_MOVERS_ONLY`. It widens the earlier rule of
that afternoon, kept here as history. The centre turn (2026-11-19): the station rule ends with the leaving straight, so at the centre
the far hallway wall inside the 95 cm front box held the turn (floor log 14:55:11, until the
operator stopped the route). The executor now adds `STEP_CENTRE_TURN` (8) to the notice of the
turn right after a route's leaving steps (`[LEG:OF:2/7:L:8]`, `[LEG:RF:2/7:L:8]`). While that
notice is fresh, the link is up, a route runs and the latest `[DRIVE]` says stopped or spinning,
`_front_status()` holds only on a moving object predicted to reach the footprint
(`BLOCKED{MOVING}`); the front sectors, the front box and the slow zone do not hold the spin,
and the zone list showed `CENTRE_TURN_FRONT_IGNORED` (now `TURN_MOVERS_ONLY`). The spin sweep `T=` is computed on the
whole scan, walls included, so a wall inside the 50.4 cm circle still holds the turn; so did
side clearance and the sonar's spin-circle survey then (neither holds a route turn since the
evening of 2026-11-19), and missing or stale scans still do. A straight drive
(`[DRIVE:F]`), a lost or stale notice or missing `[DRIVE]` restores the ordinary limits.

### Leaving straight to the hallway centre (2026-11-20)

Owner: "instead of having the step for it with 8200 let's just make the lidar work for it. Make
use of lidar to make sure that garby was center of the hallway for best accuracy. Keep the long
hallway run as is, make the parking as is" (`docs/leaving-centre-2026-11-20.md`). Each route's
leaving straight carries `STEP_TO_CENTRE` (16; notice `[LEG:OF:1/7:S:21]`, `[LEG:RF:1/7:S:21]`).
While that notice is fresh (forward run, op `S`), the Pi fits the wall ahead like the rear wall
(`rear_wall.fit_front_wall`, unmasked scan) and sends `CX`, the travel of the spin centre still
to the midpoint between the wall ahead and the wall behind (`crossing_centre_cm`: both walls,
parallel within 3 degrees, 120-450 cm apart; `(FD - RD) / (2 cos skew) - GARBY_ROTATION_X_CM`).
The bridge forwards it as a `C` line with its total age, an explicit `valid 0` on scans without
it. The executor (`driveToHallwayCentre`, `driveStraight`, `HeadingControl::CentreGuide`) pairs
each fresh scan's CX with the wheels' mean position at the scan's time and fits a straight line:
where CX is zero is the centre in wheel steps and the slope the floor's steps per cm (147 until
the scans span 8 cm, kept within 0.45-2.0 x 147). A scan more than 6 cm off the line is left out,
three in a row start it again. Two agreeing scans confirm the centre: it looks for them standing
still for at most 1.5 s, then keeps looking while it drives. It drives at route speed, the last
10 cm at 1200 steps/s, and the scans keep moving the stop, also in the final ramp, never closer
than the wheels can brake and never beyond the step's 8200 steps. No centre confirmed: the whole
8200 steps, as before. Log: `[HEADING CENTRE end=LIDAR|LIMIT|NO_WALLS steps= of= left_cm= cx= spc=
views= rejected= reseeds=]`. CX supplies the stop position used by the optical
envelope and grants no path permission. Reverse to start drives back what each completed step really
covered (`RouteResume::Point::shortBy`, also kept through Continue), not its amount.

### Reverse parking (2026-11-16)

Both routes end by backing into their parking spot (`RouteOp::BACKING`, op `K` in the leg
notice): the last turn faces away from the spot at the same place, and the robot reverses
its calibrated travel (10100 steps on both 7-step routes since the owner's 2026-11-18
edit), at `BACKING_SPEED` (2000 steps/s, ~25 cm/s), both wheels the same remaining steps.
Travel counts remain calibrated; parking orientation comes from the rear wall as follows.
Both routes turn left twice (2026-11-18): the robot leaves its spot forward, so B -> A
retraces A -> B with the same turns; the return's backing is a station step.

The Pi fits the original rear returns before station masking (`RasPi/rear_wall.py`),
using the existing mount rotation/reflection. A rear plane must span at least 80 cm
(or chassis width + 20 cm), cross the centreline with support on both rear halves,
and have continuous central support. Side-wall `H` and its learned mounting correction
do not enter this fit. `RD`/`RH` in S become checksummed `D` lines carrying the same
acquisition and total source age. Unavailable fits explicitly withdraw old rear evidence;
duplicates cannot refresh it. A new Pi session resets rear scan numbering in the executor
without resetting the continuous heading.

Before any backing travel, two stationary scans must agree within 1 degree and 3 cm;
alignment must be within 1 degree. A correction is at most 15 degrees (8 until
2026-11-18, when a ~100-degree floor turn left the wall ~10 degrees off and the robot
froze beside its spot) and uses full turn clearance/sonar plus MPU supervision, with
another fresh pair AFTER the turn gate and after the correction. Up to four completed
corrections are tried; after them 1.5 degrees is accepted, and anything larger held in
low power and got a fresh measured attempt every 5 s (until the evening of 2026-11-19: now
the robot backs on the heading the turn gave, below). A wall more than 15 degrees off
is never taken. The final approach turn skips side-wall alignment on both routes. Until the
evening of 2026-11-19, during backing, missing/stale rear fits or more than 2 degrees of
rear-relative drift braked the robot and rechecked it outside the backing scope, preserving
remaining mean travel (now: the MPU drift limit and the contact guard, below).
There is no final gyro-only spin. The gyro timestamps/supervises movement; the rear
plane chooses the parking direction.

The parking wall itself does not hold the backing (owner, 2026-11-18): during a route's
backing step (fresh `[LEG:..:K]`, link up, route running) the Pi leaves returns within
4 cm of the fitted rear-wall line out of the rear box and, since 2026-11-19, out of the
bands beside the rear half (`parking_wall_points`, `rear_band_hits`); anything else in the
box or the bands, side clearance and movers still hold. Since the evening of 2026-11-19 a
route's backing step is a movers-only step (above) while its `[DRIVE]` report agrees; this
rule remains for a missing or disagreeing report.

Parking since the evening of 2026-11-19 (owner: "just reverse it 8200 steps too without
hesitation if the condition were met such as no person nearby and don't mind the wall", build
`JANITOR-20261120`, `docs/janitor-run-2026-11-19.md`; it replaces that day's measured creep to
1.5 cm and the extra 300 steps, kept in `docs/park-close-centre-turn-2026-11-19.md` and
`docs/checks-on-location-2026-11-19.md` as history):

1. The turn before parking is led by the parking wall (`TurnLead::REAR`): its last 25 degrees run
   at `TURN_LIDAR_SPEED_HZ` and each fresh `D` scan moves the stop to square.
2. `alignRearForParking()` squares the rear from two still scans (up to 15 degrees, 4 passes,
   then 1.5 degrees accepted). A wall not measured within `PARK_SQUARE_WAIT_MS` (4 s) or more
   than 15 degrees off leaves the heading the turn gave (`[PARK rear=NO_WALL|UNCONFIRMED]`).
   Time the gate holds a correction spin (a mover near the spot) does not count against the
   4 s (2026-11-20: a 6 s hold had left the model backing 6 degrees off square).
3. One backing move at `BACKING_SPEED`, both wheels the same steps, behind GO:BACK. How far
   (2026-11-21, owner: "Park near the wall and not 1 foot away", both routes): the route step is
   `PARK_BACK_MAX_STEPS` (12000). With the wall measured at the turn spot (the squaring pair, or
   a still pair on a Continue) and within that reach, it backs until the contact guard below ends
   it, at most the measured travel to the guard + `PARK_BACK_SLIP` (7%) + `PARK_BACK_EXTRA_CM`
   (1 cm); a wall beyond reach, or none, gives `PARK_BACK_BLIND_STEPS` (8200, the owner's figure;
   a continued step keeps that total). Since the leaving straight stops at the hallway centre
   (2026-11-20) the return's turn spot can stand ~92 cm from A's wall, which 8200 steps did not
   reach. A hold (GO:BACK withdrawn, path
   data or heading lost) brakes and resumes the rest (`PARK:HELD`); wheels that will not move
   fault after three tries. A Continue part-way in skips step 2 (no spin beside the wall).
4. Contact guard, the one deviation from "don't mind the wall": the four complete floor
   parkings of 2026-11-19 reached the wall after 6340-6610 steps from the turn spot, so the full
   8200 would push the rear 11-13 cm into it. A fresh `D` scan predicting the nearer rear corner
   (LiDAR distance less `PARK_REAR_EDGE_CM` x cos(skew) and `PARK_HALF_WIDTH_CM` x sin(skew))
   within `PARK_CONTACT_GUARD_CM` (0.5 cm) of the wall once braked (scan age and
   `PARK_BRAKE_STEPS` at `PARK_FLOOR_STEPS_PER_CM` = 147, the floor's) ends the same move there
   (`[PARK back=WALL_GUARD gap=.. left=..]`). A negative value switches it off.
   Since 2026-12-24 a parking that ends by its step limit looks at the wall again at rest, up to
   `PARK_FINISH_LOOKS` (2) times, and backs the rest when more than `PARK_FINISH_CM` (1 cm) is missing
   (`[PARK back=FINISH steps=.. wall=..]`).
5. More than `PARK_BACK_MAX_DRIFT_DEG` (6) of MPU turn while backing stops it where it stands
   (`[PARK back=DRIFTED]`). Lines: `[PARK back=START steps=<planned> of=<left of the step>
   wall=<cm, -1 none> square=WALL|TURN_NO_WALL|TURN_OFF_WALL|CONTINUED]`,
   `[HEADING BACK steps=<planned> err=.. mpu=.. left=..]`.

During a route's backing step the Pi holds `R=` only for a mover predicted to reach the body
(movers-only steps, below). `PARK_REAR_EDGE_CM` (22) must match `GARBY_CHASSIS_REAR_CM`; both
decide where the guard really stops. 22 since 2026-11-21 is the most the station recording
allows (2026-11-14: the robot sat with the wall 22.1-22.3 cm behind the LiDAR); the 30 cm before
stopped it 8 cm or more short. Not tape-measured: a nearer real edge parks it that much further
off, never into the wall.

The Pi computes the rear-travel code `R=` for every scan, whatever the robot is doing:
`S` without a current scan; `O` for side clearance, a return within 2 cm beside the rear
half (rear edge to spin centre, never bypassed), a return in the corridor-wide box up to
`backing_stop_cm` (35 cm) behind the rear edge, or a mover predicted to reach the body
(while backing, a mover catching up from behind counts, and a route's parking step keeps that
rule while it stands between moves); `C` otherwise. A read-only back
group bypasses the box and the mover. Returns inside the body outline are the robot itself.
The back sectors' 35 cm limit is not part of `R=`. Station mode applies on the return's
backing step (it is a station step), so the station wall behind the robot does not hold it;
the calibrated step count decides where it stops, as the forward approach did.

The bridge holds the backing scope like the turn scope: `R=C` and `B=C` give `GO:BACK`;
`F` is not consulted; a packet without `R` is `STOP:BACK_UNKNOWN`. The executor counts only
`GO:BACK` while backing, and never counts `GO:BACK` outside it. While backing the sonar
does not hold or slow the move (it faces away); nothing low behind the robot is seen.

## BLE and UART protocol

BLE name: `GarbyESP32`.

Discovery diagnostics observe the existing active scan, without adding a scan or
relaxing identity/pinned-address matching. On timeout they distinguish no callback
events, unmatched events and GARBY candidates rejected by the strict pin, with
adapter/pin selection and bounded evidence. No matching event alone does not prove
the S3 is unpowered or not advertising. Standalone-supply faults remain separate
from GATT/readiness failures; see `docs/ble-establish-2026-11-09.md`.
Service: `4fafc201-1fb5-459e-8fcc-c5c9c331914b`.
Write: `beb5483e-36e1-4688-b7f5-ea07361b26a8`.
Notify: `beb5483e-36e1-4688-b7f5-ea07361b26a9`.
Requested connection interval: 30–50 ms, supervision timeout 4 s. The bridge
requests it only after Pi readiness and at least 1 s after connection.
Advertising interval: 100–150 ms; scan response enabled. Advertising restarts
automatically on disconnect, with a 2 s retry if it remains inactive.

The Pi scans actively by configured address (strict match) or service UUID/exact
name and passes the scanned BLEDevice to the client. `GARBY_BLE_ADAPTER` selects
the Linux adapter; an unset address permits discovery. UUID overrides are
validated. It explicitly requests BlueZ StartNotify, including compatibility
with Bleak 3.0.0/3.0.1. A session becomes ready only after subscription and an
acknowledged `[RASPI READY]` write. Failures clean up the candidate and retry
with backoff; callbacks belong to their session. Shutdown cancels setup and
waits for bounded disconnect cleanup. Disconnect/write failure publishes
UNKNOWN readiness. The 45 s setup grace cannot release path STOP.
See `BLE_CONNECTION_GUIDE.md` and `RasPi/check_ble.py` for isolated diagnosis.

```text
Pi -> bridge:
P:<uint32-seq>|F=<C|W|O|H|S>|B=<C|O|H|S>|T=<C|O|S>|R=<C|O|S>
   (W: clear to the stop, caution zone ahead; T: spin-sweep clearance, gated only in turns;
    R: rear-travel clearance, gated only while backing: rear box, bands beside the rear
    half, side clearance, a mover predicted to reach the body; 2026-11-16)
S:<same-seq>|L=..|R=..|F=..|B=..|FL=..|FR=..|BL=..|BR=..|CF=..|CL=..|CR=..|A=<uint32>[|WL=..][|WR=..][|H=..][|RD=..|RH=..][|CX=..]|G=<ms>|T=..
   (WL/WR: wall distances from the centreline, cm; H: heading vs walls, deg, + = left;
    CX: leaving straight only, travel still to the hallway centre, cm, - = past it;
    G: scan age refreshed immediately before the Pi's GATT write, ms; T: legacy tilt, ignored)
S:<same-seq>|STABLE
SENSOR:US=<confirmed distance cm or 999>|AUTO=<0|1>[|GAS=1][|ARM=1]|Q=<bin><gas>   (about 1 Hz in every state)
[HEALTH:1:UUUUU]
[RASPI READY]
[RESET:<requestedAt-ms>]
[START:<request-id-ms>]
[START STATUS:<request-id-ms>]
[OP:<id>:ESTOP|RELEASE|CONTINUE|REVERSE|SONAR_OFF|SONAR_ON|REBOOT]
[OP STATUS]

Bridge -> main, newline-delimited UART at 115200 baud:
STOP[:reason]            (reasons include MPU, TURN, TURN_UNKNOWN, BACK, BACK_UNKNOWN, STALE, LINK, OPERATOR, ...)
GO | GO:SLOW | GO:BACK   (GO:BACK only between [BACK:START]/[BACK:END]; the only GO a backing move counts)
M,<seq>,<heading cdeg>,<rate cdeg/s>,<epoch>,<allow bits>*<xor hex>   (50 Hz, no ACK)
MPU:FAULT                                                            (no valid heading)
W,<acq>,<age ms>,<flags>,<left mm>,<right mm>,<H cdeg>*<xor hex>      (per LiDAR scan, no ACK)
D,<acq>,<age ms>,<valid 0|1>,<rear mm>,<rear H cdeg>*<xor hex>       (rear alignment only, no ACK; never GO)
C,<acq>,<age ms>,<valid 0|1>,<to centre mm>*<xor hex>                (leaving straight's centre, 2026-11-20; no ACK; never GO)
SENSOR:US=<confirmed distance cm or 999>|AUTO=<0|1>[|GAS=1][|ARM=1]|Q=<bin><gas>   (about 1 Hz in every state)
[HEALTH:1:UUUUU]
[BLE CONNECTION ESTABLISHED]
[ROBOT STATUS]
[RESET:<requestedAt-ms>]
[START:<request-id-ms>]
[START STATUS:<request-id-ms>]
[OP:<id>:ESTOP|RELEASE|CONTINUE|REVERSE|SONAR_OFF|SONAR_ON|REBOOT]
[OP STATUS]

Main -> bridge only (local UART, not relayed to the Pi):
[HEADING:START:<route error cdeg>] / [HEADING:END]   (straight segment; logged, never re-zeroes)
[TURN:START] / [TURN:END]   (bridge requires T=C and fresh confirmations in between)
[BACK:START] / [BACK:END]   (reverse parking: bridge requires R=C and B=C, ignores F, sends GO:BACK)
[MCU ALIVE]   (recovery ping during a route; changes nothing. [MCU READY] = restart)
State lines [IDLE]/[OUTBOUND COMPLETE]/[ROUTE FAULT] vs [RUNNING]/[RETURNING] also
gate the bridge's gyro-bias refresh; they are still relayed to the Pi.

Main -> Pi through bridge notifications:
[MCU READY], [RUNNING], [OUTBOUND COMPLETE], [RETURNING], [ROUTE FAULT], [IDLE]
[AUTO DISPOSAL:BIN_LEVEL] / [AUTO DISPOSAL:LOAD_CELL] / [AUTO DISPOSAL:GAS]
[AUTO ALARM:<NONE|WEIGHT|BIN|GAS joined by +>]   (qualified thresholds latched for the buzzer)
[AUTO WAIT:<NONE|EMERGENCY_STOP|NOT_IDLE|RESTARTING|ROUTE_FAULT|MOTORS_UNAVAILABLE|MOVING|
            MOVED_BY_HAND|SENT_BACK|NOT_CONNECTED|NOT_OFFERED|HEADING>]   (why no automatic run)
[AUTO START]                       (the 4 s warning before an automatic run is sounding)
[LOAD RAW=<counts> ZERO=<counts> KG=<kg> STATE=<OK|ZEROING|SATURATED|STUCK|NEGATIVE|HEAVY|NO_CONVERTER>]
                                   (on change and once per Bluetooth session; telemetry only)
[BRIDGE BUILD:<id>], [BRIDGE BOOT:<reset>], [BRIDGE DIAG fw=... reset=... up_s=... drops=... last_drop=0x... ...]
[RESET ACK:<id>], [RESET DONE:<id>], [RESET FAILED:<id>]
[SYSTEM READY]
[START ACK:<id>], [START FAILED:<id>:<reason>]
[OP ACK:<id>:<action>], [OP FAILED:<id>:<reason>]
[OP STATUS:1:ESTOP=<0|1>:SONAR=<0|1>:RESUME=<0|1>:REV=<0|1>]   (RESUME and REV since 2026-11-14; the Pi also accepts them absent)
[ROUTE CONTINUE:<step>/<steps>]   (a continued route's first step)
[ROUTE REVERSE:<step>/<steps>]    (Reverse to start: the step the way back begins in)
[REVERSING] / [REVERSE COMPLETE]  (executor state while driving back; its end)
[LEG:<O|R><F|B>:<step>/<steps>:<B|S|H|L|R|K>:<flags>] / [LEG:0]
                                  (route step in progress, every 2 s; K = backing into the parking
                                   spot; flags bit0 = station step, bit1/bit2 = station wall ahead
                                   forward / on the way back, bit3 = the centre turn after the
                                   leaving steps, notice only, 2026-11-19)
[TRIP:<O|R><F|B>:<step>:<0..999>]  (route position estimate from wheel steps, at leg start and
                                   once per second during it. A reverse leg stays above zero.)
[PARK back=START steps=<n> square=<how>]   (the single backing move, 2026-11-19 evening)
[PARK back=WALL_GUARD gap=<cm> left=<steps>] / [PARK back=DRIFTED err=<deg> left=<steps>]
[PARK rear=SKEWED err=<deg> gap=<cm>] / [PARK rear=NEAR_WALL_LOST last_gap=<cm> left=<steps>]
                                  (beside the wall: parked where it stands, no spin)
[HEADING BACK steps=<n> err=<deg> mpu=<0|1>]   (after a backing move; a spin squares it up
                                   if the error is over 1 degree)
[MOTION:<CLEAR|WAITING_FOR_PATH|CONFIRMING_CLEARANCE|LOCAL_OBSTACLE|MOTORS_UNAVAILABLE|ROUTE_FAULT|STOP[:reason]>]
[BRIDGE MPU VALID|INVALID bias=.. tilt=.. refresh=.. epoch=.. walls=..]
[HEADING TURN ...], [HEADING STRAIGHT ...], [HEADING FUSE ...], [HEADING LOST ...], [HEADING ROUTE:...],
[HEADING CONTINUE verify=...]
LOAD_CELL:<kg>
[REQUEST-STATUS]

Notification wire framing (each ATT payload up to the negotiated MTU less 3 bytes, at most
244; 20 before the MTU exchange; since TOFFIX-20261203):
~<first part>
+<continuation part>...\n
```

`C` = clear, `O` = obstacle, `H` = legacy human-tagged obstacle, `S` = stale/unknown.
`H` is a backward-compatible stop code only; the production LiDAR does not
classify people.
Strict path fields reject duplicates, unknown fields, uint32 overflow, and
trailing delimiters. Old or duplicate path sequences assert `STOP:SEQUENCE`.
Legacy combined `PATH:` input remains isolated for old bench tools; production
and the sequenced simulator use `P:`/`S:` only.

Each Pi-to-bridge GATT payload is a single printable line, maximum 244 bytes. Embedded NUL,
newline, or control bytes are rejected, so SENSOR cannot inject UART commands.
All Pi writes share one asyncio lock; path, readiness, manual start, and correlated return
writes are acknowledged. Steering/telemetry exceeding the characteristic's
negotiated write-without-response limit also use acknowledged writes; this
handles a 20-byte limit during MTU negotiation or on older BlueZ. Failed safety
writes request a fresh snapshot.
The P and S mailbox entries retain the same acquisition deadline. After waiting
for the writer lock, an expired P becomes STOP and an expired S becomes STABLE;
otherwise S.G is recomputed from that deadline. Age-field growth beyond the
244-byte limit also produces STABLE. The bridge adds its actual mailbox wait and
the 30 ms transit estimate. Steering permission expires at 500 ms acquisition age,
with none for absent age; walls retain their separate 900 ms forwarding limit.
Duplicate acquisitions refresh neither product. BlueZ/GATT delays after the
write begins are estimated, not measured end to end; P still has no
controller-checked source acquisition timestamp.
Bridge BLE callbacks validate framing and copy/post bounded data. A valid
operator ESTOP also asserts a protected stop latch immediately in the callback;
UART, notifications, navigation resets and connection-parameter work run in `loop()`.

Operator actions use canonical decimal IDs (1–20 digits, no leading zero).
The Pi reserves ID batches durably beside its stop-state file so a process
restart or wall-clock rollback cannot reuse an already transmitted ID. The
executor remembers the latest ID/action/result, rejects stale/reused IDs, and
never automatically repeats a release, sonar change, or reboot. A stale ESTOP
still asserts STOP conservatively. The Pi's dedicated operator mailbox takes
priority over ordinary scan/telemetry traffic; ESTOP is repeated until confirmed.
The bridge has a separate emergency mailbox and immediately rejects GO,
GO:SLOW, starts and legacy reset/return while the operator latch is set.

ESTOP force-stops both motor outputs, centers the servo, invalidates GO evidence,
and unwinds the route to stationary IDLE. RELEASE is accepted only when idle,
stopped and ready; the bridge unlocks only on the matched executor ACK with no
newer stop generation. Release requires a new manual start and never resumes
the aborted route or an automatic sensor trigger. Sonar changes also require
stationary IDLE and readiness. SONAR_OFF cancels pings, bypasses only the local
obstacle-sonar gate and locks the servo at DEFAULT_VIEW (70 degrees). SONAR_ON
requires fresh clear confirmations; it is the default on executor boot. Bin
level sensing is separate. Confirmed SONAR_OFF does not itself block motion or
manual start. LiDAR front/rear read-only controls independently bypass their
selected distance thresholds while retaining readings; since 2026-11-16 a sides
read-only does the same for the side checks. Stale-data, MPU,
nearest steering-clearance, emergency-stop and transport gates remain active, and side
checks stay on unless the sides group itself is read only.

REBOOT requires confirmed operator STOP. The executor commits a 750 ms delayed
software restart and acknowledges; the bridge commits a 1000 ms delayed restart
only after that matching ACK. The Pi waits two seconds after the matching
attempted command's ACK and requests `systemctl --no-ask-password reboot` in a
worker thread. No forced OS reboot, shell command or privilege change is used.
The bridge retires missing reboot correlation after five seconds while keeping
STOP. Pi action deadlines are two seconds to send and five seconds for ACK;
expired/disconnected actions cannot be written later. A lost ACK may result in
only the controllers restarting; the Pi never assumes an unconfirmed reboot.
Pi OS permission failures remain visible with STOP latched. Both MCUs retain
validated no-init RTC stop markers across software restart; the Pi stop file
persists across OS/process restart. Cold power loss follows ordinary fail-closed
startup, and a retained Pi stop is reapplied. The bin/gas board has no supplied
reset endpoint and is excluded. This protocol requires both firmware updates
and the complete updated Pi directory; old firmware shows unknown/unavailable
operator status. The GUI is a software command path, not an independent physical
emergency-stop circuit.

Bridge-to-Pi notifications use bounded default-MTU-safe chunks: `~` starts a
message, `+` continues it, and newline ends it. Pi reassembly is capped at 256
bytes; a new start discards an incomplete older message. Legacy unframed
notifications remain readable. New bridge framing requires the complete new Pi
directory, including `ble_support.py`. The bridge queries MCU state every 5 s
after Pi/MCU readiness; correlated return retries recover lost completion.
The bridge announces the connection to the executor only after `[RASPI READY]`.
The updated executor reports `[SYSTEM READY]` alongside its state on handshake
and each status query, proving the round trip independently of scale/bin data.
The Pi requires both this heartbeat and IDLE to be at most 7.5 seconds old to
enable manual start. MCU READY or BLE loss invalidates pending starts. Starts
share the ordered control queue and existing session/ingress age checks; the Pi
also checks its 2-second queue deadline after acquiring the GATT write lock.
No layer automatically retries a start. After one attempted GATT write, the Pi
queries `[START STATUS:<same-id>]` at most once per second within the existing
5-second ACK deadline. The query is checked again at the GATT write boundary,
belongs to the same pending request/session, and cannot consume a request ID,
refresh path permission or start a route. An executor returns its remembered
outcome or `NOT_RECEIVED`, followed by current state and motion diagnostics.
Query transport failure is nonterminal: the bridge must not invent a rejection
for an original start it might already have delivered. A missing application
ACK expires at 5 seconds, after which new state evidence is required before
another request.
The executor remembers the latest outcome across `fullReset()` and rejects
older request numbers, preventing a duplicate/reordered start from launching
another cycle. IDs are positive, strictly increasing decimal values of at most
16 digits. Failures identify NOT_READY, NOT_IDLE, ROUTE_FAULT, STALE_REQUEST,
MOTORS_UNAVAILABLE, UART_BUSY or NOT_RECEIVED. New starts rejected by bridge UART
backpressure receive an explicit failure rather than being silently dropped.
The executor reports its motion hold on changes and status queries; this is
diagnostic only, never drive permission. The Pi displays holds after start
acceptance and logs executor state and correlated outcomes.
Executor setup does not wait for BLE: the normal loop services the existing
handshake retry with motors held fail-closed. The Pi paints the monitor before
workers start, begins BLE discovery before ROS setup, and reschedules GUI
refreshes after a snapshot/drawing exception.
Use the updated Pi and both firmware projects together for manual start.

### Confirmed manual disposal (2026-11-13)

The Pi monitor and Android dashboard label the threshold-bypassing action **Manual disposal**
and require confirmation. It dispatches the existing outbound route from IDLE, independently
of bin/gas/load readings. Automatic triggers and all motion gates retain their behavior.
The executor emits `[DISPOSAL READY:1]` with status only when its connection is ready, it is
IDLE, motor channels exist, and no stop/fault/reset/destination state prevents a new run.
The bridge suppresses that eligibility on an unready UART/BLE session or operator stop.
The Pi additionally requires fresh SYSTEM READY and IDLE (7.5 s) and no local operator stop.
It publishes `status/manualDisposalReady` and `manualDisposalUpdatedAt` on controller reports.
These are eligibility hints, never clearance; Android expires them after 15 s with 5 s future
tolerance and still requires a live Pi, cloud, phone internet, BLE and explicit IDLE.

`commands/dispose` is separate from return `commands/reset`. Android submits one version-1
pending command with a random 32-hex `requestId`, server `requestedAt`, and operator UID.
Its compare-and-set transaction refuses concurrent replacements or unresolved commands.
The Pi polls every 2 s in its own worker, rejects pending requests older than 30 s or over
5 s in the future, then transactionally records `dispatching`, `controllerRequestId` and
`claimedAt` **before** enqueueing one `[START:<id>]`. Claim I/O uses the same 2-second queue
budget; the GATT writer rechecks session, state and emergency stop. A restart or uncertain
claim can only recover with `[START STATUS:<id>]`, never resend START. After at most 15 s
without a matching result, the cloud result is `unconfirmed`. A matching START ACK alone
produces terminal `accepted`; rejection produces `failed`. Accepted means the executor
accepted the outbound route, not arrival or wheel movement. The ordinary robot state shows
arrival; return remains a separate explicit request. Identity-matched cloud transactions
preserve terminal results and newer requests. See `docs/manual-disposal-2026-11-13.md`.

The bench producer uses the same discovery/GATT/framing helpers and sequenced
mailbox, but its synthetic distances must not
replace the production LiDAR runtime.

Sensor-board UART into the Pi is **9600 baud**. The bridge UART runs at 115200.
The sensor-board firmware and calibration are unavailable in this source tree.
`ULTRASONIC:999` denotes no echo and gas `-1` denotes unavailable.

### Automatic disposal (2026-11-25)

The Pi assembles `SENSOR` immediately before the GATT write, about once a second in
every state. `AUTO=1` requires the Go policy (remembered Base, IDLE), fresh
controller readiness, no pending manual start, developer test or operator action,
and a released operator stop. It is an outbound offer even when the separate bin
sensor board is unavailable. `|ARM=1` follows for 5 s after the place is set to Base
by hand. The bridge relays the frame with its current-session and 2 s ingress checks.

Each source qualifies after at least 10 s of measured threshold evidence
(2026-11-27). The Pi sends `|Q=<bin><gas>`, one `0` or `1` digit per source. The Pi
checks fresh bin echoes of 40 cm or closer (owner, 2026-12-31; 90 cm from 2026-12-03) at three-second intervals. At least three
confirmations and a new check at least 10 s after the first are required. A missed echo or a single far
one neither counts nor resets the streak; the level does once it is beyond 40 cm, and so do more than
8 s without a near echo. At a regular three-second cadence,
the check at 12 s is the first to qualify. For gas, either one specific channel
sustains at least 700 or all three sustain their elevated thresholds together
(MQ4 400, MQ135 500 and MQ137 400). The gas thresholds use the board's reported
units. Only measurements after heater warm-up enter the hold. Lower, invalid or
stale readings reset the affected streak. Elapsed time is measured between
acquisitions using the monotonic clock.

`US` and `GAS` carry the existing alarm hysteresis. `US` is the bin's level: the middle of the echoes of
the last 15 s (30 s while the sensor misses), with three at least. Echoes from deeper than 110 cm count only when
nothing nearer answers, and the number stays the same while it lies among these echoes, their nearest and
farthest eighth left out, and within 10 cm of their middle. A full bin stays full until the level is beyond 40 cm and 5 cm deeper
than it was, until silence, or until the bounded 10 min no-echo hold expires. The gas latch can persist within 10% below
its threshold. Either state can maintain an existing alarm. A new alarm and
automatic dispatch require the corresponding `Q` digit. Frames from an older Pi
without `Q` can still offer the route for the executor's local weight trigger.

The executor keeps the newest frame for `PI_SENSOR_MAX_AGE_MS` (3.5 s) and discards
it on a new BLE session. It tracks weight from each HX711 conversion, counting
10 s at or above 4.00 kg. A lower or invalid conversion or a gap over 1 s resets
the weight streak. The displayed median and 3.85 kg alarm release retain their
filtering. Any qualified source sounds the threshold alarm in every state, the
emergency stop included. The alarm gives 10 beeps of 250 ms on and 150 ms off, then
three short beeps every 20 s while the alarm is latched and GARBY is idle. Two
short beeps at power-on prove the buzzer. An alarm ends after 3 s below its
release threshold or 15 s without evidence.

At IDLE the executor starts the outbound route by itself when a threshold still
qualifies, the Pi's `AUTO=1` offer is fresh (under 2 s at the
start), its handshake, motors and MPU heading are ready, and no operator stop is
latched. It first sounds the whole alarm as the warning (`[AUTO START]`), with
every gate still open at its end, then reports the first qualifying reason (bin,
gas, weight) and enters the normal outbound route. Existing path and segment gates
govern wheel motion. A confirmed Release leaves GARBY at IDLE, and a reached
threshold then starts it without a Start (owner: "it should bypass release stop and
all and run all by itself"). A latched emergency stop blocks it; pressed during the
warning it cancels the run. Since `TOFFIX-20261203` the executor reports
`[AUTO WAIT:EMERGENCY_STOP]` only when nothing else holds the run, and the Pi then
releases a stop that was latched before the alarm through the confirmed operator gate,
at Base, IDLE and ready, past the 60 s start-up hold and with no request pending
(owner: "disregard anything that was helding it to run"). A stop pressed during the
alarm stays until the alarm ends; the Pi does not keep that across its own restart.
Obstacle, ToF, MPU and moved-by-hand holds remain. A Developer test or arrow that drove the wheels holds
automatic runs until Go, Return to Base or `ARM=1`; after Reverse to start, also an
emptied bin re-arms them. `[AUTO WAIT:<reason>]` names what holds a reached
threshold; the Pi logs it in plain words (`RasPi/bin_alerts.py`) and adds an
`automation` object (`alarm`, `waiting`, `scale`) to the operator mirror. An armed
robot at Base can dispatch with the app closed.
[Threshold timing](docs/threshold-hold-2026-11-27.md) ·
[Threshold buzzer](docs/threshold-buzzer-2026-11-25.md) ·
[Gas calibration and load-cell commissioning](docs/automatic-disposal-2026-11-23.md)

## Finite developer tests (2026-11-15)

The owner explicitly requested sensor isolation and short motor tests. The Pi monitor's
Developer tests window (a tab until 2026-11-16; its own window since, opened from the main
header, with its own emergency stop; closing it during a test cancels the test, whose lease
then lapses within 800 ms) sends one confirmed test, separate from a route. No persistent bypass
setting is introduced. Current source identifies as `TURNSCALE-20261116` on Pi and both
controllers, including the 90-degree test extension below. The base panel needs fresh test
readiness; older controllers reject the new 90-degree amount and need the matching update.

```text
Pi -> bridge -> executor:
[TEST:<id>:<I|F|B|1|2|L|R|W|S|A|D>:<amount>:<mask>]
[TEST KEEP:<same-id>]
[TEST END:<same-id>]                 (remote control: the arrow was let go)

Executor -> Pi via bridge:
[TEST READY:1]
[TESTING]
[TEST ACK:<id>]
[TEST DATA:M=<0|1>:Y=<heading-cdeg>:W=<0|1>:H=<wall-cdeg>]
[TEST RESULT:<id>:D1=<steps>:D2=<steps>:M=<0|1>:Y=<change-cdeg>]
[TEST DONE:<id>] | [TEST FAILED:<id>:<reason>]
```

Mask bits select LiDAR clearance (1), MPU supervision (2) and obstacle sonar (4), initially
all selected (7). `I` inspects sensors without movement (amount 0). `F` requests at most
400 forward steps; `1` and `2` at most 100 steps on that motor; `L` and `R` accept 1..15
MPU-measured degrees or exactly 90 and require MPU selected. The monitor offers 400/100/10,
plus separate **Turn left 90°** / **Turn right 90°** buttons (owner, 2026-11-16).
The finite-test speed setting is 2351 steps/s, nominally 30 cm/s from 1600 steps/revolution
and 65 mm wheels, rounded up. Ramps, first-turn motor-side checks and endpoint braking
can be slower; short moves may not reach that speed. Ordinary finite tests have an absolute
eight seconds, including waits; the explicit 90-degree tests retain 30 seconds for readiness
and settling. The Pi, bridge and executor keep that same
scope; every finite test still needs its 800 ms KEEP lease. Limits never extend routes.
Measured-turn confirmations require GARBY on the floor with both wheels down. If the new
90-degree test's fresh MPU angle changes less than 0.5 degree while wheel counts exceed
three expected degrees plus 300 steps, it ends as `NO_ROTATION`. It cannot prove why the
chassis did not turn; the monitor explains lifted wheels and also checks on-floor grip/MPU.
Missing/lost MPU keeps its own hold/failure and connection advice. See
`docs/developer-90-turns-2026-11-16.md`.
Step geometry and physical travel remain unverified. These short tests use the production
motor targets and MPU turn code without hallway wall alignment. Raw wall-angle telemetry
does not require a valid gyro, allowing the two measurements to be examined independently.

`B` (2026-11-16, `BACKTEST-20261116`) requests at most 400 backward steps on both wheels, the
same bound as `F`. The executor runs it inside the reverse-parking scope (`[BACK:START]` ...
`[BACK:END]`), so with LiDAR selected only `GO:BACK` (the Pi's `R=C` with `B=C`) moves it and
a plain GO holds it; a hold names `HELD_REAR` when the rear check caused it. The forward sonar
faces away and does not hold it, as in parking. It does no rear-wall alignment (spins need
ground contact). The monitor's Live line also shows the Pi's latest rear-wall fit (`RD/RH`,
display only, at most 1 s old). With LiDAR deselected, a GO of the wrong kind is ignored like a
STOP; only the lease counts. See `docs/backward-test-2026-11-16.md`.

Remote control (2026-11-16, `REMOTE-20261116`, owner's choices): `W` forward, `S` backward,
`A` spin left, `D` spin right, amount = speed 2351..4702 steps/s (the monitor sends 2351 or 4702,
nominally 30 or 60 cm/s wheel speed),
mask must be 0. The drive runs while held: no step value, no time limit, no LiDAR, MPU or sonar
gate. The Pi renews it every 120 ms only while the window reports the arrow still pressed
(every 100 ms; 0.5 s without that stops the renewals); the executor's lease for these is
500 ms. Letting go sends `[TEST END:<id>]`: the bridge relays it for the last held drive's ID
whatever its own record, lease, age or a latched stop, and the executor brakes
(`activeBrakeStopMotors`) and reports DONE. Left/Right use the current left-wheel guess
(the first MPU-measured turn confirms or swaps it). See `docs/remote-control-2026-11-16.md`.

RunStart (2026-11-16, `RUNSTART-20261116B`, owner's request): the Developer window's own list
of steps, driven in order with no LiDAR, MPU or sonar gate and no time limit.

```text
Pi -> bridge -> executor:
[TEST:<id>:P:<speed 2351..10000>:<accel 100..8500>:<op><steps>,...]   op F|B|L|R|C, 1..650000, 1..20 entries
[TEST:<id>:C:<saved-id>]     Continue run: from where the saved list stands to its end
[TEST:<id>:U:<saved-id>]     Reverse to start: back to where the list began
[TEST KEEP:<same-id>]        every 200 ms; executor lease 800 ms, no time limit
[RUN CLEAR:<saved-id>]       Discard: forget the saved list (never moves anything)

Executor -> Pi via bridge (besides TEST ACK/RESULT/DONE/FAILED):
[RUN AT:<id>:<step>:<steps done in it>]                    every 250 ms and at each step
[RUN SAVED:<id>:<step>:<done>:<speed>:<accel>:<program>] | [RUN SAVED:0]   in every status
```

`F`/`B` move both wheels, `L`/`R` spin in place (left wheel back and right wheel forward for
`L`, by the current left-wheel guess), `C` goes forward in 100-step bumps with 300 ms pauses;
250 ms between steps. Every step's wheel targets are fixed when the list starts, relative to
the wheel positions then, so wherever a stop leaves it the executor knows the exact place:
`C` moves on to the end, `U` undoes the current step and then each earlier one in reverse
order (the same wheel steps the other way; bumps are undone in one move). The list stays saved
after it finishes or stops (an emergency stop, its lease, a link/protocol STOP, a reset) until
a new list, any other motion (a bench test, the remote, any route) or `RUN CLEAR` replaces it;
an executor restart loses it. `C`/`U` must name the saved list and, like every test, need
IDLE without a latched stop: the monitor's Continue/Reverse buttons release the emergency stop
first through the operator gate (the same confirmed release), then send the request. The
bridge relays the operator stop as `STOP:OPERATOR` just before `[OP:..:ESTOP]`; since this
build a test ended by it reports `EMERGENCY_STOP` (was `LINK_OR_STOP`). The bridge treats a
list as a developer test with mask 0 and no eight-second limit (KEEP age, session and stop
generation still bound it; no gyro-bias refresh meanwhile) and relays `RUN CLEAR` on its
control lane. See `docs/runstart-2026-11-16.md`.

The executor accepts a test only while stationary IDLE, ready, without stop, route fault,
pending reset or parked route. It reports TESTING so ordinary starts/configuration cannot
overlap it. The selected overrides apply only inside that test's stack; omitted LiDAR
clearance includes sides and stale/missing scans for this test. Operator emergency stop,
link/protocol failures, motor-command rejection, the eight-second limit and a live test
lease remain authoritative. MPU faults still hold a test that selected MPU feedback.
Successful completion restores normal path evidence and re-arms bypassed sonar; another
deliberate start is required. No route checkpoint or automatic continuation is created.

The Pi reserves durable test IDs separately from operator IDs, checks a two-second send
deadline again at the serialized GATT writer, attempts TEST once, and never retries an
uncertain movement request. KEEP is sent every 200 ms after that attempt; only a matching
currently pending/executing test can consume it. A missing ACK expires at five seconds.
Disconnect/restart/emergency stop ends the Pi lease. Late ACK, KEEP and duplicate/reordered
TEST cannot revive or replay travel. The executor requires KEEP within 800 ms. The bridge
also rejects KEEP delayed over 300 ms at ingress, scopes its optional MPU veto bypass to
the acknowledged matching test and fresh lease, and clears that scope on terminal/session/
stop changes. None of these messages creates ordinary route GO evidence.

The bridge inhibits stationary gyro-bias refresh throughout a pending/active test: an ignored
LiDAR STOP cannot prove its wheels are held. Normal readiness, path/turn-sweep confirmation,
nearest steering clearance and continuous heading behavior remain unchanged for routes.
Independent readings and valid result telemetry are diagnostics; software step counters
cannot prove that a motor physically moved. The normal motion-hold banner is reserved for
normal routes; the developer panel reports the test's own acknowledgement/result.

The latest hardware identification from the owner is ESP32-S3 N16R8 (16 MB flash, 8 MB octal
PSRAM) for the bridge; earlier 8 MB/no-PSRAM build examples are superseded for this board.
Procedure and evidence: `docs/developer-tests-start-hold-2026-11-15.md`.

## Pi process and serial ownership

Both Python install profiles require NumPy for chassis zones, walls and moving
object prediction. Runtime preflight reports its absence as a failed prerequisite.

Production, the bench simulator, and `check_ble.py --connect` share an OS lock
through `runtime_support.py`. Its default is `/tmp/garby-bridge.lock` on the Pi;
`GARBY_RUNTIME_LOCK_FILE` overrides it. Use the same path for all three programs.
A competing instance exits before connecting or launching a driver. Scanning
alone does not take this lock. Closing/exiting releases the lock; the file remains
and must not be deleted to bypass an active owner.

GARBY launches its LiDAR wrapper in a separate POSIX process group and terminates
only that owned group, including children after the wrapper exits. Failed or
cancelled startup cleans up its child. Startup, restart, and shutdown no longer
kill unrelated LiDAR/GPIO processes, stop the global ROS daemon, or erase DDS
shared-memory files. The LiDAR and sensor UART must resolve to distinct devices.

### Start-up, supply and clock (2026-11-27)

[Report](docs/startup-safety-2026-11-27.md). Log and display only, apart from the waits
listed here. None of them grants motion.

- `power_watch.py`: at start, the supply the firmware negotiated (`/proc/device-tree/chosen/power`:
  `max_current` 5000 mA = 5 V/5 A USB-PD and a 1.6 A shared USB limit, otherwise 600 mA
  unless `usb_max_current_enable`), the input voltage, and trips earlier in this boot. Every
  5 s the per-port `over_current_count` counters are read, and a new trip gives one WARNING. When a trip
  falls inside a LiDAR driver attempt, the supervisor waits 30 s before the next start,
  doubling per trip within 10 min up to 120 s (`LidarDriverSupervisor._restart_delay`).
- `run_record.py`: `~/.local/state/garby/run-record.json` (`GARBY_RUN_RECORD_FILE`), written
  atomically at start, every health minute and at an orderly stop. An unclosed record from
  another boot id is reported as a power loss or reset, one from the same boot as a kill or
  crash.
- `clock_state.py`: the Pi 5 has no clock battery. `NetworkTimeGate` holds phone requests other
  than ESTOP (operator relay, Go, Return to Base) pending and unjudged until
  `/run/systemd/timesync/synchronized` exists (or `timedatectl` reports the kernel clock
  synchronised). `GARBY_REQUIRE_NETWORK_TIME=0` turns the gate off. Firebase initialisation
  waits for it for up to 90 s. `ClockWatch` logs each step of the wall clock against the
  monotonic clock, and a stale scan stream within 3 s of a step is logged at INFO, with STOP
  unchanged.
- `startup_report.py`: the first readiness of the LiDAR, sensor board, controllers
  (`[SYSTEM READY]`), S3 heading (`[BRIDGE MPU VALID`), network time and cloud, and a summary
  at 90 s. It compares the firmware in `[BRIDGE DIAG fw=..]` and `[EXECUTOR BOOT:FW=..]` with
  `EXPECTED_BRIDGE_BUILD`/`EXPECTED_EXECUTOR_BUILD`, which a test keeps equal to the sketch IDs.
  A brownout, crash or watchdog restart is named once per controller boot (boot time
  estimated from `up_s`).
- Gas warm-up: `SensorTransitionTracker.link_opened()` at every sensor port open.
  `gas_alert()` stays false for `GAS_WARMUP_S` (180 s, `GARBY_GAS_WARMUP_S`).
- Automatic-run start-up hold: `automatic_run_blocker()` withholds `AUTO=1` for
  `AUTO_START_HOLD_S` (60 s, `GARBY_AUTO_START_HOLD_S`) after the Pi starts or `[MCU READY]`.
- Executor: `[EXECUTOR BOOT:FW=<id>:RESET=<label>:UP_S=<s>]` at `[BLE CONNECTION ESTABLISHED]`
  and once more on a status reply at least 5 s later; HX711 conversions are not used for
  `LOAD_POWER_UP_SETTLE_MS` (500 ms) after power-up; both STEP pins driven low first in
  `setup()`.

`port_detection.py` assigns both devices by their data: chained YDLIDAR packets at 115200 and
`LABEL:number` lines at 9600. It listens only, holds each role's port so the other search cannot
open it, and identifies a device by its USB device number, so re-plugging triggers a new search.
The driver takes no OS lock on its port, so this reservation is what keeps a probe off it. An
explicit `GARBY_LIDAR_PORT` or `GARBY_SENSOR_SERIAL_PORT` disables detection for that device.

## Load-cell availability

The lowest-priority HX711 worker owns converter initialization and reads. It
enables the library's fast-processor clock timing on the ESP32 and resets the
converter to channel A at gain 128. It polls DOUT for the first conversion in
the same worker loop used for later samples. By default it collects five
nonsaturated zero samples in a two-second attempt and retries in the background.
Boot with the bin empty for that tare. A commissioned
empty-bin count can be set in the executor header for loaded boots.
The worker subtracts the tare and divides by the scale factor in counts/kg.
It rejects saturated HX711 codes and weights outside the existing 0–20 kg
plausibility range. The median of three is used for the display. A load trigger
requires fresh conversions at or above 4.00 kg spanning at least 10 s. A lower
or invalid conversion or a gap over one second starts the count over. Up to
0.30 kg below the power-on zero reads 0 kg; 30 identical conversions (about 3 s)
mark a dead line (`STATE=STUCK`), and a zero read from a dead line is measured
again once the line lives (2026-11-25). The Pi remembers the last power-on zeros
(`~/.local/state/garby/scale-zero.json`) and warns when the scale was switched on
about 0.5 kg or more heavier than before.

The executor's shared UART poll reports the smoothed `LOAD_CELL:<kg>` about once
a second during idle, routes, obstacle holds, parking, faults and emergency stop.
It sends `LOAD_CELL:-1.00` for invalid or expired samples. Every status reply also
carries `[PARTS .. LOAD=0|1]` for the app's general status. The Pi publishes the
unavailable value with `updatedAt=0` for modern and legacy fields so Android shows
unavailable weight. A restored converter can finish taring and resume valid samples
in the background. HX711 calibration and the 20 kg limit require verification on
the actual scale.

## MPU heading, turns and hallway centring (2026-11-11)

Full design, calibration and acceptance: `docs/navigation-2026-11-11.md`.

| Parameter | Value |
| --- | ---: |
| Reader | MPU6050 6-axis, I2C 100 kHz, 25 ms bus timeout; yaw = gyro vector . measured up |
| Sample / maximum allowed gap | 10 ms / 100 ms |
| Range / low-pass filter | ±250°/s / 20 Hz |
| Scale | `GYRO_SCALE` 100/90, provisional (owner's estimate, `TURNSCALE-20261116`) |
| Bias | boot (2 s still); refreshed while held: ≤0.2°/s per 1.5 s window, ≤1°/s total |
| Heading stream | M line every 20 ms; one continuous reference, new epoch only on re-reference |
| Turn | MPU target with immediate wheel-queue abort, tolerance 1°, ≤5 passes, wrong-way swap once, step limit 1.5x |
| Turn wall alignment | 2 scans agreeing within 1.5°, within 15° of command or 14% of the turn when larger (25° for a 180° turn-around, since 2026-12-05; 8° until 2026-11-18), tolerance 0.75°, ≤2 passes |
| Straight respin | a straight starting or resuming >20° off its route spins back in place under the turn gates first, ≤3 spins (2026-12-05) |
| Hallway axis filter | alpha 0.15 / beta 0.01 per scan, gate 4°, ≤15° from the route frame |
| Lateral | gain 0.5, gate 15 cm, dead reckoning ≤8 s between wall measurements |
| Centring | deadband 2 cm, engage 5 / release 2 cm, -atan(excess / 120 cm); ordinary bound 5°, 4°/s slew; after 3 agreeing scans, bound rises from 5° at 10 cm offset to 15° at 35 cm, strong slew 8°/s |
| Inner heading hold | 2.5/s on error + 0.28 s rate lead, ≤30% one-wheel cut, 1.5%/20 ms |
| Steering permission | none if CF/F ≤60 cm or a wall median ≤22 cm; per side ≤40 cm (CL/L/FL/BL) |

The executor anchors a route frame at route start (it refuses to start without a
confirmed heading stream). Each turn adds its angle, is driven to it by the gyro,
then checked against the walls; the measured hallway direction becomes the frame.
At the target, `spinToward()` immediately aborts both wheel queues using
`forceStopAndNewPosition(currentPosition)` through `emergencyStopMotors()`
(`TURNSTOP-20261116`, 2026-11-16). The endpoint uses the existing estimated heading
(MPU sample plus intervening wheel travel and sample-latency compensation), with
no early 0.3-degree stop allowance. The approach still slows before the target;
the 250 ms settled heading check and wall confirmation run with the wheels stopped.
Successful completion does not latch an operator stop. This shared endpoint also
serves measured correction spins; step-count RunStart turns use their own moves.
It removes commanded deceleration run-out, not MPU error, slip or physical inertia.
`TURNSCALE-20261116` applies the owner's approximate 100° physical / 90° reported
observation as `GYRO_SCALE = 100/90` in the bridge's MPU rate and integration. Targets
remain 90°; the same correction reaches every consumer through M lines and must not
be applied a second time in the executor. It is provisional pending measured floor
acceptance, and affects route heading as well as developer turns. Stationary drift
refresh still has its 0.2°/s per-window and 1°/s total bounds in corrected units.
Developer measured turns additionally require at least 200 ms of fresh samples with
rate at most 1°/s and heading change at most 0.2°, after a minimum 250 ms settling
period; missing data or continued rotation fails the test. Final error must be within
1°, including on the last allowed pass. Their approach profile updates at most 50 Hz;
stop, heading and lease checks continue every loop. Route settling/hold rules remain
as above. See `docs/developer-turn-speed-2026-11-17.md`.
The final parking approach is the exception: rear-wall confirmation owns its
alignment, as described in Reverse parking above.
On centring-enabled straights (`isNudgeEnabled`) each W line gives
`axis = gyro heading at the scan - H` and `lateral = (R - L)/2` (or one wall plus
the learned width). The steering target is `axis + centring`; between scans the
gyro carries the axis and step travel the lateral estimate. Without walls the
target is the route frame with step-based cross-track return. At the end of a
centred straight the measured axis becomes the route frame.

Checks-on refinement (owner, 2026-11-19, `CHECKSON-20261119`): CF is the minimum of the
front sector and every valid return ahead inside the chassis-width swept corridor. A wall
outside that corridor stays in CL/CR without suppressing all steering via a front diagonal.
All three front sectors still need current coverage; a geometry failure omits CF. Single
thin returns are kept, with the same three-acquisition minimum history. PATH distance limits
and all STOP/freshness gates are unchanged. On a width mismatch, the executor uses the
two-wall midpoint or the single-wall estimate nearest its current lateral estimate, keeping
the learned width. Enhanced centring needs three consecutive agreeing lateral updates;
rejects/reseeds do not authorize the stronger bound. It eases back as the offset shrinks.

An otherwise permitted straight that stops short restarts toward the same wheel targets
(or remaining mean distance for a steered straight), instead of immediately failing the
route. Three repeated restarts without progress fail. Rejected commands, operator stop,
reset, path/heading holds and developer-test termination keep their existing behavior.
`[HEADING STRAIGHT ... left=.. restarts=..]` distinguishes this condition in future logs.

Permission bits from the bridge only veto steering toward an unsafe side; with
none, both wheels run at base speed. A repeated acquisition A refreshes nothing.
Every motion start/resume requires heading readiness. Missing heading brakes
straights, plain/reverse moves and turns. An outage during an existing STOP/sonar
hold enters the same five-minute recovery deadline (low power after 10 s).
After at least 10 s with a new S3 reference, two independent fresh wall scans
agreeing within 1.5 degrees must confirm the route direction within 8 degrees of
its right-angle grid; only that residual is corrected. Missing/disagreeing walls
keep it stopped (`verify=WAIT_WALLS`) within that same budget, then the segment
fails. An off-grid measurement fails immediately. A pair spanning another heading
reference is discarded. Fresh GO and sonar clearance are still needed afterward.
Ordinary obstacle holds with continuous valid heading remain indefinite;
ordinary wall gaps do not trigger recovery verification. Turns never fall back
to step counting.

The long hallway run since the evening of 2026-11-19 (owner: "let's use the nudge to make it
center of the hallway"; the 2026-11-12 pre-run sidesteps, `centerBeforeLongRun()`, are gone):
`checkHallwayBeforeLongRun()` stands still once and faults the route when the robot faces more
than `HALLWAY_START_MAX_ERROR_DEG` (20) off its route or two agreeing wall scans lie more than
15 degrees off it (`[HEADING HALLWAY fault=FACING_OFF_ROUTE|WALLS_OFF_ROUTE]`), else adopts the
wall axis (`[HEADING HALLWAY ok walls=.. hdg=.. spins=..]`; no walls: `walls=NONE`, it drives
on the MPU). Since 2026-11-21 (owner: "make sure garby was straight on its pathway regardless if it
was centered", both routes) a robot more than `HALLWAY_STRAIGHT_DEG` (1) off that axis first
spins in place onto it (`[HEADING HALLWAY straightening hdg=..]`, full turn gates, a hold waits,
the walls re-measured after each spin, at most `HALLWAY_STRAIGHT_MAX_SPINS` = 3); it never moves
sideways. The route turn's own squaring gives up while anything holds the robot
(`align=HALTED`, the 2026-11-21 13:23 run started the hallway 1.5 degrees off); this one does not.
The straight's own centring then brings the robot onto the centre line while it drives. Route
turns are led by the walls (`TurnLead::HALLWAY`, `TURN_LIDAR_WINDOW_DEG` 25,
`TURN_LIDAR_SPEED_HZ` 650): each fresh `W` scan in the window moves the stop to square, at most
15 degrees from the command; `[HEADING TURN ... lidar=<scans>]` counts them. `[MCU ALIVE]` changes nothing and
`[MCU READY]` restarts only the executor's frame. Ultrasonic side steering stays
disabled (`ENABLE_ULTRASONIC_SIDE_NUDGE=0`). Model checks:
`tests/firmware/test_navigation.cpp` (kinematic, not physical).

## Front optical ranging and recovery

The executor uses the VL53L1X on the centre-led leaving straight and the long
hallway, including the hallway on reverse traversal. The range check is independent
of the Pi's LiDAR decisions. A guarded straight needs a fresh −50° to +50° sweep
while moving and while held. Positive readings project into the stop corridor
within ±7° of the bearing. The executor subtracts measured wheel travel since
the shot began. Leaving uses travel to the current planned centre stop, the
centre guide's floor scale and a 25 cm margin. The same horizon gates slowing,
stopping and resumption.

Required local clearance holds on missing coverage. A low in-path return within
60 cm holds at once. Its bearing must clear twice. The wait then requires three
usable optical observations over at least 160 ms, with fresh GO and heading
supervision. A bounded hallway nudge needs confirmed walls and optical clearance
on the side permitted by the bridge. The optical centring term is limited to 8°.
[Route optical sweep](docs/route-optical-sweep-2026-12-02.md)

Since `TOFSWEEP-20261203` the servo sweeps continuously at 250°/s (position 0-1023 written
through `map(position, 0, 1023, 0, 180)`) and the VL53L1X ranges back to back. Each result
gets the commanded bearing at mid-shot less `SERVO_LAG_MS`; a moving-sweep result whose shot
end is uncertain by more than 12 ms is dropped. The route sweep reaches ±60° so the ±50° hold
sectors have neighbours. `FrontRangeSweep::shape()` names a foreground run of at most 15 cm a
leg or foot (`THIN`, corridor widened 20 cm each side, `LOCAL_THIN`) and, on the leaving
straight, a still surface across every hold sector the far wall (`WALL`, holds within 25 cm).
In executor build `TOFSWEEP-20261203B`, both the sweep's sample update and its motion
check use the wider corridor of an active thin hold when newer readings leave the width unknown.
[Sweep and shapes](docs/tof-sweep-2026-12-03.md)

Since `TOFFIX-20261203`, Short-mode `OutOfBoundsFail`, `WrapTargetFail` and `SignalFail`
results mean "no target" (0). Before, they were unknown, so in an open hallway no sweep
completed and every route held at "Checking low front clearance". A `SigmaFail` counts as a
reading nearer than the 72 cm clear distance, is unknown to 1.3 m and is no target beyond.
An unknown shot breaks its bearing's clear streak but no longer erases the bearing's last
usable reading, which ages out as before. Parked, the first usable result of each 250 ms
interval is kept. A test without the ToF + servo parks it forward. The Developer sweep map
runs only while the confirmed emergency stop holds GARBY idle (executor, S3 relay, Pi and
app agree), and Release ends it. The phone Map shows the run's profile in its own ToF map
below the LiDAR map. [Fixes](docs/tof-fix-2026-12-03.md)

Since `TOFMAP-20261204`, a ToF hold (`haltRequiresLocal`) that keeps the wheels at rest on
the long hallway for 1.5 s, with the sweep still blocking and the heading ready, starts the
look (`serviceLook` in the executor,
`FrontRangeSweep::beginLook/recordLook/finishLook`).

- **Sweep.** The sensor takes its 4 x 4 window and sweeps two passes over ±70° at 90°/s,
  keeping the nearest usable return per degree. Runs at one distance are trimmed 3° a
  side, and 15 cm or narrower is a post.
- **Blocked.** A point, or a seat between posts on both sides of the corridor up to 90 cm
  apart, in the 38 cm corridor within 72 cm keeps the hold (`LOCAL_THIN`/`LOCAL_OBSTACLE`,
  next look in 5 s).
- **Moving.** A second-pass point near the path that the first pass did not see within
  8 cm is `LOCAL_MOVING`; the look repeats at once. Points within 6° of either end are
  not compared: one pass stops there and the other starts.
- **Clear.** The passes become the map: up to 24 floor points on odometry (wheel travel
  and the MPU heading from the route's). The map is forgotten at each straight, with the
  evidence and without heading.
- **Route shots.** A route shot the map explains (a mapped point within 14° of its
  bearing, at its distance within 6 cm or 8%) is judged at the mapped places, without
  the thin overhang. Other shots keep the ordinary rules. Mapped points in the corridor
  hold within 60 cm and, once holding or after a blocked look, until beyond 72 cm.
- **Nudge.** Mapped points and unexplained returns 30-58 cm from the centre line keep that
  side's nudge evidence until the rear has passed. [ToF map](docs/tof-map-2026-12-04.md)

Since `SIDEPASS-20261205` (owner: a person 0.5 m beside GARBY stopped it):

- **Thin overhang.** The 20 cm overhang beside the body corridor is judged at the shot's
  bearing (`pathDistanceCm(..., halfDeg = 0)`); the body corridor keeps the 7° allowance.
- **Map reach.** The look keeps points up to 90 cm from the centre line
  (`MAP_HALF_WIDTH_CM`, was 60), so route shots at feet it saw are explained.
- **After a clear look.** Until GARBY has driven 120 cm (`LOOKED_CLEAR_CM`), thin returns
  are judged by the body corridor (`overhangLifted`), unless fresh unexplained thin returns
  lie on both sides of the path (a seat could span it).
- **Log.** `[TOF LOOK verdict=.. points=.. nearest_left=.. ahead=..]` after every look; the
  Pi logs it. [Beside the path](docs/side-pass-2026-12-05.md)

Since `STEPNUDGE-20261205` (owner: "Nudge away just a little - tilt to run straight
forward - Nudge away just a little again if needed"; a person seated 0.35 m away must not
stop GARBY; the body is 44 cm wide):

- **Body.** `HALF_WIDTH_CM` and `PARK_HALF_WIDTH_CM` are 22. The ToF body corridor is
  30 cm from the centre line and the thin band 50 cm. The Pi's LiDAR outline is still
  60 cm.
- **Shapes.** `shape(i, now, path)` moves every cruise return to where GARBY stood for
  sector `i`'s shot (`seenFromCm`: wheel travel and the path heading's turn), sorts the
  returns by that bearing and grows the run over the same surface. A side is seen past
  only within 20° of the run's end; unknown is not past. A thin run is judged at its
  centre bearing.
- **Step nudge.** `driveStraight` keeps `nudgeOffsetCm`, held through holds. Each step
  sets the offset 10 cm from where GARBY stands, once it is within 3 cm of the last step
  and within 0.5° of `parallelHeading()`, up to 30 cm. Neither side or both sides near
  clear it. `HeadingControl` limits the nudge and the way back to 4°
  (`MAX_CLEARANCE_STEER_DEG`) while `nudged_`, which lasts until GARBY is within 10 cm of
  the centre line.
- **Heading.**
  - `parallelHeading()` is the walls' axis while they steer the straight, otherwise the
    route's. The respin and the look map's odometry use it.
  - The 15° wall window follows the tracked axis.
  - The learned drift may reach 1 deg/s.
  - A vetoed side stops steering toward it only past parallel; both sides vetoed means no
    steering. [Step nudge](docs/step-nudge-2026-12-05.md)

Since `POSTURE-20261205` (owner, 2026-12-05 night: "Maintain the posture of garby during the
whole run"; the nudge "looping and goes sideways again and again"):

- **Vetoes.** `serviceSteering` limits the command itself: `centerTargetDeg_` (or the
  cross-track return without walls) may point toward a vetoed side no further than parallel,
  and both vetoes make it 0, so GARBY steers to `parallelHeading()`. A released veto slews
  back at `CENTER_SLEW_DEG_PER_S`. The trim is not learned while a veto changes the command.
  STEPNUDGE dropped a cut toward a vetoed side, and with both sides vetoed GARBY kept any angle.
- **Kept sides.** `FrontRangeSweep::keepNudge()` keeps the side of a Pi edge bit near for
  `NUDGE_AHEAD_CM` of travel (`nudgeUntil_`, the same latch a low return sets until the rear
  passes). `nearEdge(.., kept = false)` is the evidence seen now. With both sides near,
  `nudgeOffsetCm` is kept; with neither it is 0.
- **Steps.** The first step is `max(0, lateral) + 10` cm in its direction; a further step needs
  `nearEdge(.., false)` on that side as well as the 3 cm / 0.5° conditions, up to 30 cm. The
  edge bit alone gives one step.
- **After a clear look.** `bodyAheadCm()` judges an unexplained return at its shot's bearing,
  without `PATH_HALF_DEG`, until `lookedClearUntil_`; the thin overhang is lifted as before
  unless `thinOnBothSides()`.
- **Parking.** `alignRearForParking` returns the last measured pair's distance and skew with
  `NO_WALL` when a later pair times out (`[PARK rear=NO_WALL passes=N wall=D]`), and
  `backingPlan` uses it.
- **Automatic runs.** `fullReset(true)` (a return that arrived) sets `operatorManualStartRequired`
  and `automaticHeldUntilClear`, as `finishReverseRun` does: `[AUTO WAIT:SENT_BACK]` until the
  thresholds read clear for `THRESHOLD_CLEAR_MS`, or Go, Return to Base or `ARM=1`.
  [Posture and parking](docs/posture-park-2026-12-05.md)

Since `SIDETILT-20261224` (owner, 2026-12-24: still things at the side, a dot on the map, "depending on
tilt of garby ... adjust its nudge intensity", the run after a return, parking):

- **Where a shot looked.** `SweepLag` measures the servo's lag at rest from what the left and right
  sweeps see (`[TOF LAG ms=..]`). `PATH_HALF_DEG` is 2.5 (was 7). `recordShot()` adds returns between
  `TOF_FAINT_MCPS` (0.5) and the driver's 1.5 MCPS within 80 cm when `FaintRun` finds them in neighbouring
  shots. The Developer sweep logs `[TOF SEES b= mm= signal= ambient=]`.
- **Beside or in the path.** A thin run is judged at its edge toward the path. `THIN_OVERHANG_CM` counts
  only with thin returns on both sides. Mapped points hold within `MAPPED_HALF_WIDTH_CM` (26).
- **The look.** 8 x 8 window at 130°/s, `LOOK_TRIM_DEG` 4.5, `LOOK_EDGE_DEG` 8. When it misses what held
  GARBY (`Look::UNSEEN`), `startLook(now, full=true)` repeats it with the 16 x 16 window and takes the
  window's own width off (`FULL_HALF_DEG`). A hold ends only after two passes looked where the hit was.
- **Steering.** The inner wheel may slow by more the further GARBY is off the heading it steers to: from
  `MAX_SPEED_CUT` at `TILT_FROM_DEG` (6) up to `TILT_SPEED_CUT` (0.60) at `STRAIGHT_RESPIN_DEG` (20),
  braking at `TILT_ACCELERATION`. Past `TILT_SLOW_DEG` (8) the straight takes the caution speed. Beyond
  20 degrees it stops and spins back under the turn gates. `applySpeeds()` starts from the wheels' real
  speeds and gives each wheel its own acceleration, so the steering holds from the first step.
  `rebaseCruise` keeps it across a change of speed, except on the centre-led leaving straight, which slows
  at once because its stopping point was computed for that. The final ramp brakes both wheels at `ACCELERATION`.
  `CENTER_LOOKAHEAD_CM` 90, `MAX_CLEARANCE_STEER_DEG` 6, `CENTER_SLEW_DEG_PER_S` 8.
- **LiDAR.** `width_cm` 44, `still_margin_cm` 5 for the front box, the lane and `CF`; movers, the slow zone
  and the rear box keep `corridor_margin_cm` (10). `scan_speckle.py` wants a lone one- or two-ray return
  nearer than 2 m to be solid or proven by GARBY's own travel.
- **Parking.** `backingMove()` counts `heading.meanPositionAt(scan)`, the wheels' travel since the scan.
  `backIntoPlace()` looks again at rest and finishes the rest (`[PARK back=FINISH steps=.. wall=..]`).
- **After a return.** `route_place.py` keeps `binToEmpty` in the place record.
  `automatic_run_blocker()` answers `SENT_BACK` until `_note_bin_emptied()` saw 10 s of a measured level
  beyond `BIN_FULL_CM` without a gas alert or an executor alarm. `bin_level()` ends the alarm once the
  level is beyond 40 cm and 5 cm deeper than the full bin.
- **Phone.** `trip.stepsCm` (each route step's length) and `launcher.boards` (each controller's firmware).
  [Side, tilt, dots and parking](docs/side-tilt-2026-12-24.md)

### Ultrasonic behavior before the VL53L1X

Owner scope, 2026-11-19 (`CHECKSON-20261119`): obstacle sonar holds and slows route motion
only within `safeMoveDistance(..., isNudgeEnabled=true, isADJ=false)`, the long hallway run
and its reverse-to-start traversal. Its scope encloses the movement gate and all waits.
Leaving steps, turns, parking (and calibration bumps, on no route since 2026-11-21) use LiDAR without
sonar holds, slowdowns or pre-spin surveys. Pings/sweep telemetry continue. Developer tests
keep their own selected sensor mask; SONAR_OFF still parks the servo. The sonar ranges and
confirmation counts below apply when sonar is selected for that motion. Earlier references
to a route turn's sonar spin survey are superseded by this owner scope.

Updated 2026-11-12 ([report](docs/obstacle-sweep-hold-2026-11-12.md)). Servo commands: right 0,
forward 70, left 140. The servo **sweeps** (`SonarSweep.h`); before 2026-11-12 it was only ever
commanded to the forward view. The servo settles before each ping; echo capture uses an
interrupt; a trigger waits while ECHO is still high; safety loops never call blocking scans.

| Robot state | Sweep |
| --- | --- |
| Driving straight | forward, +25, forward, -25 (forward every ~0.1 s in the host model) |
| Stopped inside a route (holds, gates, before turns) | forward between each of ±25, ±50, ±70 (forward every ~0.2 s) |
| Spinning, idle, parked | forward only (250 ms pings idle/parked) |
| Low-power hold | forward at 4 Hz, one full survey every 4 s |

| Parameter | Value |
| --- | ---: |
| Sonar range / echo listening window | 110 cm / 6613 µs (range + 200 µs; was 18000 µs, roughly 3.1 m); a further echo is clear |
| Ping period (forward only) | 40 ms |
| Fresh forward sample age | 600 ms (was 180 ms, forward only) |
| Slowdown / full-speed resume | 90 / 105 cm (forward, or ±25 bearing inside the corridor) |
| Forward close echo STOP | 2 consecutive ≤60 cm forward echoes (one raw echo until 2026-11-14) |
| Persistent obstacle confirmation | 2 blocked echoes (forward, or per side bearing) |
| Immediate emergency latch | ≤25 cm |
| Clear threshold / confirmation | ≥72 cm / 3 forward samples; 2 per side bearing |
| Spin circle (inside a turn) | 50 cm radius from the spin centre, surveyed before each spin |

An echo is placed at the beam edge nearest the path (±12°); side bearings count only if they
can be inside the 60 cm body + 8 cm corridor. A timeout/no echo means nothing within 110 cm (~3 m until 2026-11-14) and
is a **far clear reading** (until 2026-11-12 it was UNKNOWN, which could never release a hold
in an open hallway). Three complete surveys without an echo at any bearing report
`[SONAR:SILENT]` once (driving time never counts); a
stuck-high ECHO line reports `[SONAR:FAULT]`; neither holds the robot.

A blocked wait continues UART, watchdogs, sonar sampling and status requests, counts every new
sonar sample as clearance evidence and needs fresh LiDAR GO as well. It never ends the route:
`waitUntilMotionPermitted()` re-holds on any STOP. After 10 s without clearance evidence it
enters the low-power hold (CPU 80 MHz, 2.5 Hz polls, `[POWER:LOW]`); the first clear evidence
restores normal power. Five-second diagnostics show path state, sonar validity, distance,
confirmations and power.

## Motors and routes

Main step/direction pins: wheel 1 = 21/22; wheel 2 = 13/12.
Main UART: RX18/TX19. ESP32-S3 bridge UART: RX18/TX17, crossed TX-to-RX
with common ground. Bridge MPU: SDA8/SCL9, 3.3 V, +Z up; GPIO19/20 remain
available for native USB. Build the bridge for `esp32:esp32:esp32s3` and the
motor controller for `esp32:esp32:esp32`.
Servo23, sonar trig5/echo4, HX711 data33/clock32, buzzer25,
Air780 RX16/TX17/PWRKEY26. Verify electrical levels and boot-strapping pins.

A rising step count means forward everywhere: routes, spins and steering. Two constants
at the top of `MAIN_EXECUTOR_CODE.h`, `MOTOR1_DIR_HIGH_COUNTS_UP` (false) and
`MOTOR2_DIR_HIGH_COUNTS_UP` (true), alone connect that to the wheels. The owner's
November 9 report says the November 7 `true/false` build still drove backward;
the new pair follows that observation. Boot diagnostics identify the build
(`TURNTEST-20261116` for the executor) and both DIR values. Which motor is the left wheel is a guess
checked by the first MPU turn (swapped once if the spin starts the wrong way);
steering uses the proven side. See `docs/motor-direction-2026-11-09.md` and
`docs/navigation-2026-11-11.md`.

| Parameter | Value |
| --- | ---: |
| Normal / caution / turn speed | 8000 / 5000 / 3000 steps/s, 54 / 34 cm/s at the floor's 147 steps/cm (6160 / 3900 until 2026-12-05; normal 5600 until 2026-11-18) |
| Normal acceleration | 4800 steps/s² |
| Gentle / safety stop deceleration | 6500 / 14000 steps/s² |
| Wheel steps/rev / diameter / wheelbase | 1600 / 65 mm / 150 mm (unverified; 4900 steps per 90° implies otherwise, see navigation report) |
| Motor trim | 0% each, pending chassis calibration |

Both `moveTo()` results are checked. One rejected wheel command stops both
wheels; success is not guessed from immediate `isRunning()` state. Target moves
and turns poll safety continuously. Safety stops use controlled deceleration,
with hard force stop as a timeout fallback; no reverse braking pulse is used.
The reached heading target of a measured turn uses an immediate force stop, as
described above; obstacle holds and heading-loss/wrong-way/step-limit exits keep
their existing stop paths.

`pointsRun.ino` contains physically calibrated turn/distance sequences, including
long positive moves in outbound and return. Since 2026-11-21 (owner: "disregard the bump
calibrate ... remove on the actual run and preserve its function for future use") both routes
have 5 steps: leaving straight to the hallway centre, left turn, long hallway, left turn,
backing into place. The two calibration-bump steps are gone (the long hallway starts 500 steps,
~3.4 cm, earlier); `RouteOp::BUMPS`, `runCalibrationBumps` and RunStart's "Bump calibrate" stay. Signs and numbers were preserved,
including through the November 9 polarity correction. The physical route direction is hardware-unverified
and must not be inferred from function names. Wheel pulse counts cannot detect
lost steps or wheel slip.

## Firebase, app, and return identity

Firebase writes for telemetry are background, coalesced multi-location updates.
The Pi refreshes bin level, gas and steady weight roughly every 5 s while samples
are available. A weight change of at least 0.05 kg or a change in weight availability
is queued on the next report. These publications run across motion states. The Pi
heartbeat is every 30 s. The modem initializes and submits SMS from one persistent
background owner. Parser, motion and GUI paths only enqueue bounded notices.
No modem UART debug passthrough competes with its transactions.

### Bin sonar feedback (2026-11-23)

The Pi assembles newline-terminated sensor UART lines across read timeouts. It
discards overlong lines and partial lines that age past the existing eight-second
liveness window. A serial reconnect clears incomplete input.

An explicit `ULTRASONIC:999` line from the sensor board reports no echo; `-1`, `0` and values out of
range are missed echoes too. The phone gets the steady level that the thresholds use (2026-12-31). Without
three echoes in 30 s the Pi keeps the level value at `999` and adds `noEchoAt` equal to `updatedAt` on
`devices/<id>/sensors/level`. It publishes transitions immediately and refreshes
ongoing reports at the normal 5 s interval. A level, a disconnected board
or a quiet level stream over 8 s clears `noEchoAt`. Unavailable level data also
clears `updatedAt` in both the device and legacy records. The app shows **No echo** for
a fresh, matching timestamp and explains that the surface may be too close or
too far. Its distance bar spans roughly 100 cm. The legacy Firebase value retains `999` for unavailable distance.
The bin sensor also feeds automatic disposal through the same level and the near
echoes described above. The executor's obstacle sonar serves a dedicated motion role.

### Completed-route location telemetry (2026-11-17; persisted 2026-11-19)

Executor/Pi build `ARRIVAL-20261117` records route endpoints in
`devices/<id>/status`. `[OUTBOUND COMPLETE]` sets `location = POINT_B` (disposal area),
and `[RETURN COMPLETE]` received at IDLE sets `location = POINT_A` and `isAtStation = true`.
Boot, ordinary IDLE, stop/release, RESET ACK/DONE, faults and developer-test completion
cannot establish arrival at the station. The executor's RAM flag retains return completion
for `[ROBOT STATUS]` and reconnect replay, and is cleared before a new route/test/reverse
motion, by an ordinary reset or by controller boot. Continued returns use the same success
path and report arrival only after the remaining steps finish.

`locationUpdatedAt` is the Pi's confirmation time in epoch milliseconds. `lastArrival` is
`{point, name, confirmedAt, source}`, where source is `OUTBOUND_COMPLETE`, `RETURN_COMPLETE`
or `REVERSE_COMPLETE`. `RasPi/route_place.py` serializes it with the current point to
`~/.local/state/garby/route-place.json` (`GARBY_ROUTE_PLACE_FILE` overrides it), using an
atomic replacement. A failed save is retried on repeated evidence without renewing the
arrival time. Route states OUTBOUND/RETURNING/REVERSING record `IN_TRANSIT`; boot, IDLE,
disconnect, faults and developer tests preserve the last record. A reverse completion
identifies its start from that session's reverse LEG route (O -> A, R -> B); terminal or
unknown state invalidates an unfinished reverse identity. Repeated unchanged status never
refreshes the confirmation time. Last arrival remains available during later route travel.

With no local record, the Pi adopts the existing database place and timestamps. Failed reads
are retried every 30 s in the connection worker; UNKNOWN is omitted from writes during
recovery. Local route evidence always wins a racing database read. The current app's existing
fields are retained, so this change needs no APK update. All publications use the existing
asynchronous coalesced root updater and retries, never the command or GO paths. This is
route history, not localization: carrying GARBY or wheel slip cannot be detected by it.

The bridge's generic UART-to-BLE forwarding already carries `[RETURN COMPLETE]`; no bridge
source/firmware change is required for this telemetry addition. See
`docs/route-arrival-2026-11-17.md` for deployment, software evidence and physical limits.

### Phone control and the map (2026-11-15)

`RasPi/cloud_control.py` and `firebase_control_loop` (one thread, `firebase-phone-control`).
Once a second it reads `devices/<id>/commands` and hands `commands/operator` to
`OperatorRelay`: validate (version 1, 32-hex request ID, uid, server timestamp, a known
action), apply an emergency stop at once, claim by transaction, check the age again with the
time the claim took (a monotonic clock, so a slow transaction cannot act on an expired
request), then call `cloud_request_operator_action`, which is `operator_control.request` with
the monitor's own gates. The executor's `[OP ACK]`/`[OP FAILED]` for that request ID
(`OperatorControl.outcome`) finishes the cloud request as `accepted` or `failed`; 8 s without
one is `unconfirmed`, and so is a request found `claimed` by a process that no longer runs.
Front/back/side read-only requests set the same events as the monitor's toggles, only when
`ALLOW_RUNTIME_SAFETY_DISABLE` is true. Developer requests (`DEV_*`, 2026-11-18) go to
`cloud_developer_action`, which calls the Developer window's own functions and finishes the
request `accepted` when the Pi took it, or `failed` with the window's "Not available" reason.
Bench tests carry the request's `sensors` mask. Phone taps are Pi-timed nudges (`PHONE_NUDGE_S`).
Holding a phone arrow writes a short lease to `commands/nudge`. The Pi polls faster while the
lease is active and keeps one executor request alive at the chosen speed. The Pi checks the
lease's absolute expiry, the session and the stop state before continuing the drive. It ends
the drive on expiry or removal and consumes each press once. The controller's 500 ms lease
still applies if the Pi goes quiet. `DEV_CANCEL` calls `DeveloperTestControl.stop()`. RunStart Continue/Reverse
release a latched stop first, as the window's buttons do; `DEV_RUN_START` carries the phone's
list (`program` "F4000,L980", `speed`, `accel`), read by `parse_run_program`, checked by
`run_program` and refused while a list stands part-way, then sent by `request_run`. How each one went follows in the
mirror's `developerMessage`/`developerResult`/`developerRun`
(`docs/phone-controls-rundown-2026-11-18.md`).

`PI_REBOOT` / `PI_SHUTDOWN` (the phone, 2026-11-18, `RasPi/pi_power.py`) go to
`cloud_pi_power`: `sudo -n -l` must list a password-free root rule for
`/usr/bin/systemctl reboot|poweroff`, then
`OperatorControl.pi_power_request` commits: while the link is up, GARBY parked by the
controllers' fresh IDLE/AT_DESTINATION report with the stop released (2026-11-25), or the
stop latched and confirmed by the executor; without a link it latches and stores the stop
itself unless GARBY was last seen parked or unknown. The request is finished
`accepted` first; `sudo -n systemctl <verb>` runs 2 s later, after the outcome write even if
that write failed. Until a failure is reported (`pi_power_result`) no other operator action
is taken. Nothing is sent to the controllers. The mirror's `canPowerPi` is the Pi's rule and
`launcher.bootStart` says whether `garby-bridge.service` is enabled. Boot startup and the sudo
rule are installed by `RasPi/install_startup.py` (`docs/danger-tab-startup-2026-11-18.md`).

`build_operator_mirror()` writes `devices/<id>/operator` on change and every 10 s, and the
same document to the status file `run_headless.sh status` reads. While
`commands/map.leaseAt` is under 45 s old, `LidarDistanceReader.cloud_map_frame()` encodes the
current scan (before any station wall is taken out) and its markers to
`devices/<id>/map/frame`, at most every 0.5 s (1 s on a hot Pi), never from a scan older than
0.8 s. `RasPi/map_frame_golden.json` is also the Android decoder's test input. Details, rules
and first-use steps: `docs/phone-control-headless-2026-11-15.md`.

The executor reports the optical sweep as
`[TOF:2:<R|F|O>:<L|R|->:<15 base36 pairs>]`. The pairs cover −70° to +70° in
10° steps. `00` is no return, `--` is unknown, and positive values are centimetres.
The 42-byte line fits three default-MTU notifications. The bridge and Pi also
accept the seven-field `[TOF:1:...]` report. The Pi validates the report and
its freshness before writing `operator.frontRangeState`. The leased
`map/frame.frontRange` carries the receipt age, seven legacy `mm` values and the
optional fifteen-value `p` profile in millimetres. The Map connects neighboring
positive readings at similar depths. Activity and Map show sensor status even
without a live LiDAR frame. The reports grant no motion permission.

The look's map travels as `[TOFM:1:<forward>,<left>[p];...]`.

- **Sender.** The executor sends up to 8 points nearest the path's middle, in cm from
  the sensor, with `p` for a post. It sends every 0.5 s and on change while the link is
  up, and once empty after the map empties.
- **Relay.** The S3 forwards it as an ordinary executor line.
- **Pi.** `cloud_control.decode_front_range_map` checks the format and bounds. The map
  frame carries the points as `frontRange.o` (`[forward, left, post]`) while they are
  no more than 1.6 s old.
- **App.** The app draws them as cyan squares. They are display only.
- **Hold text.** The mirror's `motionHold` changes once a new value has lasted 1 s
  (`cloud_control.SettledText`), so the half-second checks at each straight's start no
  longer redraw the phone's cards. The status file uses the same mirror. The monitor
  and the logs show every change.

The phone’s stationary **Optical range sweep** test uses its own owner-bound
`commands/frontRangeMap` lease. The Pi admits it from linked IDLE with a synchronized
clock, fresh confirmation that the stop is released and front ranging is enabled,
and no pending operator action. It sends low-priority `[TM:<id>]` renewals. The bridge
validates their session and queue age. The executor independently checks stationary
IDLE, the operator stop and whether the sensor is enabled and initialized. It reports each settled
measurement as `[TR:<id>:<bin>:<mm>]`. The diagnostic profile uses a 20 ms Short-mode
shot, a 4 × 4 receive window and 4° servo steps. The bridge checks the bearing code and
limits the relay to one report per 40 ms. The Pi publishes fresh bearings using BLE
receipt times to `map/frontRange`, independently of LiDAR. The version 1 frame supplies
the 8° grid and carries the 4° grid in its optional `profile` member. The app traces the visible
surface at sensor height with fresh, adjacent returns at similar distances. The executor
parks on timeout and restores the full receive window at 20 ms Short mode before recording
fresh motion evidence. Developer session events and true ranging dropouts have distinct
log lines. [Sweep protocol and limits](docs/optical-surface-sweep-2026-12-01.md)

After an emergency stop, Home offers **Continue run** on a confirmed stop and
the Pi's `canContinue` permission. The command is `[OP:<id>:CONTINUE]` through
the same operator relay used by Controls. The executor starts at its RAM
checkpoint with fresh motion evidence. **Release stop** is the Home action
when there is no resumable route. [Diagnosis and checks](docs/front-range-phone-2026-11-30.md)

The Home trip tracker uses `operator.trip` from `RasPi/trip_progress.py`. Its `direction` matches
the executor's route and travel mode, `step` is zero-based, `count` is the number of legs, and
`op` names the leg. When `[TRIP]` matches the current route and leg, `position` holds thousandths
of the route from the original start and `reportedAt` holds the Pi's receipt time in epoch
milliseconds. On a hold, the wheel count stays at the stopped position. On a new leg, interrupted
trip or BLE outage, `current=false` marks a retained sample until another report arrives. A Pi
with older executor firmware can still report the leg. The phone expires the live position after
6 seconds. The estimate uses planned translation lengths and wheel travel. Turns contribute
no distance, and early LiDAR stops can shorten a leg. The marker reaches the arrival endpoint
on the existing route-completion evidence. The bridge relays the line through its existing
notification channel. The estimate is display data only.

General status and the phone log (owner, 2026-11-19, `docs/status-logs-2026-11-19.md`). The
mirror carries `parts = {pi: {lidar, sensors}, mcu: {link, sim, mpu, motors, loadCell}}`, each
`{state: ok|caution|fault|unknown, detail}`, from `RasPi/part_status.py`: the LiDAR supervisor's
phase and fresh scans, the sensor board's link and per-sensor validity, the executor's
`[PARTS SIM=R|N|X|? MOT=0|1 LOAD=0|1]` (sent in every status reply, about every 5 s; SIM R
registered, N answering without a network, X not answering, ? not tried yet; MOT both step
outputs created; LOAD a valid HX711 sample under `LOAD_SAMPLE_MAX_AGE_MS`), `[TEST DATA:M=..]`
(the heading stream at the executor) and the S3's `[BRIDGE MPU VALID|INVALID]` /
`[BRIDGE DIAG .. mpu=<problem>/..]`. A report older than 20 s, an `[MCU READY]` or a down link
reads unknown. Details carry no changing numbers, so they do not rewrite the mirror. The app's
Status tab shows it; the Developer tab keeps the raw numbers. While
`commands/logs.leaseAt` is under 45 s old, `cloud_control.LogPublisher` writes the run's log
buffer (`log_support.WindowLogHandler`, now kept in headless runs) to `devices/<id>/logs/lines/<seq
% 200>` = `{seq, level: I|W|E, text}`: every slot on a new lease (empty ones deleted), then only
new lines, at most every 2 s, plus `logs/updatedAt`. Both are display/telemetry only.

### Health notices and cellular SMS

The Pi's separate daemon checks HTTPS reachability independently of Firebase
every five seconds when its probes finish within that interval. Two-second
socket timeouts and bounded response reads do not block ROS, BLE or Tk; a
stalled/DNS-delayed probe causes expired status to become unknown. Recent
completed cloud operations can prove connectivity if public probe hosts are
filtered, but stale cloud success cannot hide a new outage. Cloud credential or
permission failure with working internet is reported as cloud failure, not as
internet loss. When internet is down, cloud state is unknown to avoid redundant
cloud-down notices. Optional Firebase SDK absence is intentionally disabled.

`[HEALTH:1:UUUUU]` is exactly 16 printable bytes, with Internet, cloud, LiDAR,
bin-sensor data and thermal/power states in that order. Each state is U/D/X for
healthy/fault/unknown. Pi snapshots expire after 15 s and are rechecked after
acquiring the GATT write lock. The Pi queue coalesces health packets. The bridge
validates the exact version/length/enums at ingress and dispatch, holds the latest
snapshot in its own one-slot mailbox, drains it after safety/steering/sensors,
and rejects stale or old-session frames. The executor validates again and ACKs
without `noteBridgeRx()`, path freshness, GO evidence, readiness or motion changes.
Unknown or missing snapshots reset continuous health confirmation; silence is
not evidence of internet loss or recovery.

The executor queues sustained faults after 30 s internet, 60 s cloud, 15 s LiDAR,
30 s bin sensors, 10 s thermal/power, or 10 s established controller-link loss.
Recovery needs continuous healthy evidence for 10 s (thermal/power 30 s), and is
paired with a fault submitted to the cellular network. Local emergency-stop,
route fault and actual route events also produce notices. Synthetic ESTOP route
unwind is not a separate route fault. A reset alone cannot claim return-to-base.
Obstacle holds have ten-minute reminders, and clearing an in-flight local fault
retains a guarded recovery only if the original fault submission succeeds.

The fixed ten-slot queue coalesces categories and applies priority at both
admission and dispatch: emergency first, then route faults, then other faults,
then routine/recovery. Notices use at most 140 single-septet GSM-default
characters. Attempts are at least 20 s apart with a rolling six-attempt cap per
ten minutes; failures/retries count too. Queued notices expire at ten minutes.
An explicit pre-body failure may retry once after 30 s. Failed/uncertain
post-Ctrl-Z results and exhausted retry budgets are terminal for that episode,
including across queue replacement or X/stale health gaps. A confirmed opposite
health interval can rearm a new episode. Exact `+CMGS` reference plus final `OK`
means network submission, never confirmed handset delivery. The worker retries
initialization/registration with backoff up to five minutes.

Cellular registration, SIM SMS service, antenna and power are still required.
Complete cellular/power loss cannot produce an immediate SMS. RAM queues do not
survive a controller restart and no reboot waits for SMS. See
[SMS operation and acceptance](docs/sms-notices-2026-10-30.md) for details.

The app writes `devices/garby-bin-01/commands/reset` with server `requestedAt`,
operator `requestedBy`, and status `pending`. The Pi polls every 2 s, accepts a
new pending request only within 120 s (future tolerance 30 s), and relays
`[RESET:<requestedAt>]`. The MCU validates and remembers the ID. Duplicate IDs
return the remembered outcome and do not brake/restart an active return.
Before ACK the Pi retries the same ID every 3 s; after ACK it queries every 10 s.
This recovers a lost completion notification through the MCU's remembered
outcome, including after BLE reconnect, without replaying the route.

ACK means the **MCU accepted** the return, not that the Pi queued a message.
DONE requires matching MCU completion after the route succeeds; uncorrelated
`[IDLE]` never completes an app command. Firmware/route failure yields matching
FAILED. Accepted returns have a 15-minute completion window; they are not
rejected at the 120-second acceptance limit mid-route. A timeout means completion
is unverified, and never implies physical arrival. The app uses the same
15-minute window, replacing its former 60-second timeout.

Firebase command transitions are conditional transactions on the expected ID;
an old completion cannot overwrite a newer operator request. The app tracks the
exact server-issued request timestamp, including successive requests by the
same operator. Structured status
is authoritative; the obsolete APP boolean cannot resurrect terminal commands.
The app requires a live connection, fresh heartbeat, BLE and LiDAR health, and
confirmed destination readiness (`isReadyToReturn`, and `robotState` AT_DESTINATION
when published) to enable return, and re-reads the server's status and command
immediately before writing: the Pi relays any fresh request, and one reaching the
executor mid-outbound latches a route fault. It shows the Pi's ACK, DONE and FAILED
with the failure reason. Cached sensor/status data becomes stale after 90 s, with
30 s future-clock tolerance.

Manual `[RESET]` is reserved for local supervised recovery: after a route fault,
physically reposition the robot to its known base, then issue it to clear state.
It must not be used to blindly return from an incomplete route. Correlated app
retries cannot enter this recovery branch. Deploy Pi and both ESP32s together;
old firmware cannot acknowledge the new correlated return workflow.

FCM receiving exists in the app (registered by Firebase Installation ID, published
at `devices/<id>/fcmInstallationId`), but this repository does not include a deployed
cloud notification sender or production RTDB authorization rules. Live Firebase
permissions, anonymous-auth configuration, push delivery, and SIM/SMS delivery
remain external acceptance items, not verified build results.

## Verification and release

Run `python -B tools/verify_project.py` for Python syntax/tests, executable firmware
behavioral tests, source audit, ESP32 target builds, Android tests/builds/lint.
Exports go to `artifacts/firmware/`; Android APKs remain in Gradle outputs.
`--host-only` explicitly skips target and Android builds.

Deployment order: main controller, BLE bridge, complete Pi `RasPi/` directory,
then Android. Follow `DEPLOYMENT_AND_ACCEPTANCE.md` with wheels lifted. A hardwired
emergency stop and measured stopping distance are required before claiming safe
operation around people. All changes to motion, protocol, or timing must update
this architecture and its maintainer reference copy in the same release.

## Route policy (2026-11-19 evening)

`RasPi/route_policy.py` decides from the remembered place (`route_place.py`) which route the
operator may start: Go (A -> B) only from the Base with the executor IDLE; Return to Base from the
Collection area, as `[RESET:<id>:B]` when the executor is IDLE there (after an emergency stop, a
release or a power cycle) or `[RESET:<id>]` over OUTBOUND COMPLETE. The executor turns
`[RESET:<id>:B]` into its parked-at-B state with the return queued, or answers
`[RESET FAILED:<id>]` with no side effect. The operator mirror carries `route`; the Developer's
`DEV_PLACE_*` set the place by hand and `DEV_ROUTE_TO_*` run a route from a place they set first.
Request gating only: it never grants motion.

