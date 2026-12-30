# GARBY release notes

## A steady bin level, full at 40 cm again — 2026-12-31

- The bin's level on the phone no longer jumps or vanishes. GARBY takes the middle of the echoes of the
  last 15 seconds instead of the last single one, and leaves out second bounces from twice the
  distance. One missed reading no longer clears the level.
- The bin is full when the trash is 40 cm or less below the sensor. The 90 cm of December 3 was almost
  the empty bin's floor (91-98 cm), so an almost empty bin counted as full.
- A full bin still sends GARBY off by itself after 10 seconds at the limit. A stray echo no longer starts
  those seconds again, so a full bin is not missed. An emptied bin and a silent sensor still do.
- Use `BINLEVEL-20261231` for the complete executor sketch and the entire `RasPi/` directory. The S3
  bridge stays on `TOFFIX-20261203`. The app's version 10 draws its "Full" line at 40 cm.
  [Behavior and limits](docs/bin-level-2026-12-31.md)

## Things at the side, dots, tilt recovery, parking and the self-started run — 2026-12-24

- A person, a chair or a bin that stands still beside GARBY no longer stops it. For still things the
  path is the 44 cm body plus 5 cm on each side. Something in the path still stops GARBY.
- The low ToF sensor places things more exactly. It measures its servo's lag, judges a thin foot at its
  edge, takes a second, stronger look before it calls the path clear, and also counts the weak
  returns of thin, dark feet.
- Single dots that flicker near GARBY on the LiDAR map are left out until they prove to be something.
- Steering follows the tilt. The further GARBY is turned off the hallway, the slower it drives and the
  sooner it corrects. Beyond 20 degrees it stops, spins back in place and drives on.
- Back at the Base with the bin still full, GARBY waits until the bin has been emptied, also after a
  restart.
- Parking takes a last still look at the wall and closes the gap that is left.
- The phone gets metres and time to go for each trip, and shows the LiDAR as working while it scans.
- Use `SIDETILT-20261224` for the complete executor sketch and the entire `RasPi/` directory. The S3
  bridge stays on `TOFFIX-20261203`. The app's new version shows the new values; older ones keep working.
  [Behavior and limits](docs/side-tilt-2026-12-24.md)

## Posture, the nudge, Collection parking and the run after a return — 2026-12-05

- GARBY keeps its posture on the long hallway. With something near on both sides it runs
  parallel to the hallway, and it never holds an angle toward a side it must keep away
  from. The zigzag of the 17:37 floor run is gone.
- A door-leaf sign from the LiDAR that comes and goes keeps one small step away (about
  10 cm) until GARBY has passed, instead of a new step at every flicker. More steps, up to
  30 cm, come only for a low thing the ToF sensor still sees beside the path.
- After a clear look, the same object beside the path no longer stops GARBY again.
- Parking at the Collection area reaches the wall even when someone behind GARBY delays
  the squaring: the wall it already measured sets the backing.
- Back at the Base with the bin not emptied, GARBY no longer sets off to the Collection
  area again by itself. Empty the bin (or press Go) to arm it again.
- Use `POSTURE-20261205` for the complete executor sketch and the entire `RasPi/`
  directory. The S3 bridge stays on `TOFFIX-20261203`; the app is unchanged.
  [Behavior and limits](docs/posture-park-2026-12-05.md)

## Step nudge, a seated person beside GARBY and the 44 cm body — 2026-12-05

- Nudging away from a person or object beside the path is gentle. GARBY moves 10 cm at a
  time at up to 4 degrees, runs straight, then steps again if needed, 30 cm at most. It
  returns to the hallway's centre once the side is free.
- GARBY no longer turns toward a wall after a long hold. The walls keep the hallway's
  direction even when the gyro drifts, and a side held by clearance no longer stops GARBY
  turning back to parallel.
- A person seated 35 cm or more beside the body no longer stops GARBY. The ToF sensor
  compares its readings where GARBY stood for each shot, and it judges a foot at the middle
  of what it saw.
- The ToF sensor and parking use the measured 44 cm body. The Pi's LiDAR outline keeps
  60 cm until it is checked.
- Use `STEPNUDGE-20261205` for the complete executor sketch and the entire `RasPi/`
  directory. The S3 bridge stays on `TOFFIX-20261203`; the app is unchanged.
  [Behavior and limits](docs/step-nudge-2026-12-05.md)

## A person beside GARBY, a tilted GARBY, Reverse to start and speed — 2026-12-05

- A person standing beside the path no longer stops GARBY. The ToF sensor's chair-arm
  allowance is judged where each shot pointed. After a look finds the path clear, feet
  beside it no longer start another look. Each look's result is written to the log.
- Turned far off its route while stopped (more than 20 degrees), GARBY spins back in
  place before it drives on.
- Reverse to start turns around square again: the walls may correct a long turn by up to
  14% of it, enough for the gyro's 10% over-read on the turn-around.
- Faster: 54 cm/s cruising (was 42) and 34 cm/s near things (was 27). Turns, parking and
  the leaving step keep their speeds.
- Use `SIDEPASS-20261205` for the complete executor sketch and the entire `RasPi/`
  directory. The S3 bridge stays on `TOFFIX-20261203`; the app is unchanged.
  [Behavior and limits](docs/side-pass-2026-12-05.md)

## ToF map, the look and nudging past still objects — 2026-12-04

- Held by something low on the long hallway, GARBY now stops and looks. After 1.5 s
  the ToF sensor sweeps the area twice, slowly and with a narrow window. A chair foot
  or a person's feet beside the path are mapped, and GARBY nudges away from them and
  passes. A foot or a chair seat in its path keeps it waiting. Something that moved
  between the two sweeps is looked at again.
- The nudge away from a still object close beside GARBY stays on until the robot's
  rear has passed it.
- The phone's map shows what the sensor mapped as cyan squares.
- The phone's cards keep their width. Short checks at each straight's start no longer
  flash a hold on the phone.
- Use `TOFMAP-20261204` for the complete executor sketch and the entire `RasPi/`
  directory, with the companion app update. The S3 bridge stays on `TOFFIX-20261203`.
  [Behavior and limits](docs/tof-map-2026-12-04.md)

## ToF fixes, sweep rule, bin threshold and threshold release — 2026-12-03

- Routes no longer hold at "Checking low front clearance" in an open hallway: the
  VL53L1X's out-of-range results count as "no target", and a missed shot no longer
  erases a bearing's reading. The phone Map shows the run's readings in a ToF map
  below the LiDAR map.
- The test switch and the supervisor toggle are called **ToF + servo**. The
  Developer sweep runs only while the emergency stop is on; Release ends it.
- The bin counts as full at 90 cm (was 40). A reached threshold at Base releases an
  emergency stop that was on before the alarm, then runs under every motion gate.
  A stop pressed during the alarm stays.
- The S3 sends MTU-sized notifications, which ends the Pi's "BLE write glitch ...
  INSUFFICIENT_RESOURCE". Small clock steps no longer drop LiDAR scans. A lost
  internet link is one warning and one recovery line instead of repeated errors.
- Use `TOFFIX-20261203` for the complete executor and S3 sketches and the entire
  `RasPi/` directory, with the companion app update.
  [Behavior and limits](docs/tof-fix-2026-12-03.md)

## Front optical sweep, shapes and doors — 2026-12-03

- The VL53L1X servo sweeps without stopping at 250°/s while the sensor ranges
  back to back, about three times as many readings as before. The servo is
  written through `map(position, 0, 1023, 0, 180)`. Routes sweep ±60°, the spin
  survey ±70° and the Developer map ±64°.
- A thin return (a possible chair leg or foot, 15 cm or less) uses 20 cm of
  extra clearance on each side for possible overhang. An active thin hold
  keeps that corridor through a missed width reading. A wider return uses
  the body corridor. On the leaving straight the still far wall holds only
  within 25 cm.
- A recognized outward-opening door leaf can trigger a small offset away from
  the leaf, followed by a return to centre after passing. The phone Map and the
  monitor show it as a violet square.
- Use `TOFSWEEP-20261203B` for the complete executor sketch and the entire
  `RasPi/` directory, `TOFSWEEP-20261203` for the complete S3 bridge sketch
  and the companion app update for door markers.
  [Behavior and limits](docs/tof-sweep-2026-12-03.md)

## Route optical clearance — 2026-12-02

- The VL53L1X checks low obstacles from the parking spot to the LiDAR-measured
  hallway centre and along the long hallway. The leaving range accounts for
  the planned turn, measured floor scale and wheel travel since acquisition.
- The executor uses 20 ms Short-mode shots at 10° spacing. A confirmed edge
  correction in the hallway has an 8° bound and needs clearance to steer away.
- The phone Map connects nearby optical returns at similar depths through the
  new 15-value profile. Logs distinguish Developer sweeps from sensor dropouts.
- Use both complete sketches and the entire `RasPi/` directory from
  `TOFROUTE-20261202`. The full contour uses the companion app update.
  [Behavior and limits](docs/route-optical-sweep-2026-12-02.md)

## Optical surface sweep — 2026-12-01

- The stationary Developer sweep advances after each completed VL53L1X shot.
  A 20 ms Short-mode budget and a 4 × 4 receive window sample 33 bearings at
  4° spacing for nearby surfaces.
- The Android radar traces neighboring returns at similar depths and offers a
  50 cm scale for objects such as a chair leg at sensor height.
- Deploy `RasPi/`, upload both full sketches from build `TOFSURFACE-20261201`
  and install the companion app update for the detailed profile.
  [Timing and bench checks](docs/optical-surface-sweep-2026-12-01.md)

## Optical range sweep repair — 2026-11-30

- The Android Developer screen requests a stationary sweep and draws the executor's live
  bearings with their own scale and freshness, even without a LiDAR scan.
- The Pi checks confirmed IDLE, front distance enabled and the released stop before relaying a
  sweep. The executor parks immediately on a ranging timeout and waits for sensor initialization
  before accepting another sweep.
- Deploy `RasPi/` and upload the complete `MAIN_EXECUTOR_CODE` sketch (`TOFMAPFIX-20261130`).
  The bridge uses its existing `TOFMAP-20261130` firmware. Merge the two sweep rules for the
  updated Android app. [Optical range sweep](docs/developer-front-range-map-2026-11-30.md)

## Optical range sweep introduced — 2026-11-30

- The companion app has an **Optical range sweep** radar in Developer.
  Start a stationary test to plot fresh, individual distance returns without a LiDAR scan.
- The test uses 17 servo bearings spaced 8° apart, a narrower 8 × 8 receive window
  and the existing 50 ms measurement budget. The Pi publishes up to four updates per second.
- Use the paired `TOFMAP-20261130` sketches, the complete `RasPi/` directory and the
  updated Android app and Firebase rules. [Optical range sweep](docs/developer-front-range-map-2026-11-30.md)

## Mobile front-range status and Continue run — 2026-11-30

- The companion Android app shows VL53L1X status on Activity and Map, including
  when readings are unavailable or the sensor is disabled.
- Home offers **Continue run** when the executor confirms an emergency stop
  and has an interrupted route it can resume. The operator confirms the request
  and the executor resumes through its existing motion checks.
- The Pi startup report now expects both sketches' front-range build,
  `TOF-20261130`. Deploy all of `RasPi/`. This follow-up requires no new MCU
  upload. An older robot installation needs both complete `TOF-20261130` sketches
  to supply the sensor data. [Diagnosis and checks](docs/front-range-phone-2026-11-30.md)

## Ten-second automatic disposal thresholds — 2026-11-27

- Weight, bin level and gas can each qualify the outbound route after at least 10 s of
  fresh readings at threshold. The Pi checks bin echoes at three-second intervals.
  The gas heater warm-up and the executor's 4 s warning also apply.
- A reading below the trigger, invalid data or silence breaks that source's
  qualification. The bin's no-echo hold and gas and weight hysteresis can keep an
  existing alarm active while dispatch waits for a qualifying source.
- The executor can dispatch by itself at armed idle at Base with the app closed.
  Emergency stop, startup and route gates still apply.
- Deploy the entire `RasPi/` directory and upload the entire `MAIN_EXECUTOR_CODE`
  sketch, both build `HOLD10-20261127`. **MCU upload requirement is Executor only.**
  [Report](docs/threshold-hold-2026-11-27.md)

## Start-up and power-pull safety — 2026-11-27

- USB power trips are now in GARBY's own log. The Pi 5 shares one current limit across all
  its USB ports, so the LiDAR and the sensor board lost power together. The log names each
  trip and says what to do. At every start it names the supply and the USB limit. After a trip
  the LiDAR driver waits 30-120 s before it starts again, instead of tripping the limit again
  every few seconds.
- A run that ended without its shutdown (a power cut, a reset, a crash) is reported at the next
  start, with the last voltage and throttling it saw.
- Phone requests other than the emergency stop wait until a time server has set the Pi's clock
  (it has no clock battery), so a Go or Return tapped while GARBY was off cannot start it
  minutes later. The cloud connection waits for the network time too, and a clock step is no
  longer logged as a LiDAR fault.
- Gas counts toward its threshold after a 3 min heater warm-up. No automatic run starts in the
  first minute after GARBY or the executor starts. The alarm still sounds at once.
- The log lists when each part became ready. It checks the firmware the boards report, and
  names a controller restart after a brownout or a crash. The executor reports its build and
  last reset, and its scale no longer takes its zero from the HX711's unsettled first readings.
- Deploy the entire `RasPi/` directory and upload the entire `MAIN_EXECUTOR_CODE` sketch, both
  build `STARTUP-20261127` (it includes `BUZZER-20261125`). **MCU upload requirement is
  Executor only.** [Report](docs/startup-safety-2026-11-27.md)

## Threshold buzzer and automatic run — 2026-11-25

- A reached weight (4.00 kg), bin level (40 cm) or gas threshold sounds a 4 s buzzer alarm
  in every state, the emergency stop included, with three reminder beeps every 20 s while
  idle. Two short beeps at power-on prove the buzzer.
- At Base a reached threshold starts the outbound run by itself after the alarm, also after
  Release stop, with no Start. A latched emergency stop holds it, pressing it during the
  warning cancels the run, and every route motion gate still applies. A Developer test that
  moved the wheels, and Reverse to start, hold automatic runs until Go or the place is set to
  Base.
- The Pi sends bin and gas evidence in every state, with hysteresis, and logs each threshold,
  why a run waits, the scale's raw counts and sensor-board lines it cannot use. The Danger
  tab can shut down or reboot a parked GARBY without the emergency stop.
- The scale reads up to 0.30 kg below its power-on zero as 0 kg and names a stuck HX711.
- Upload the entire `MAIN_EXECUTOR_CODE` sketch and deploy the entire `RasPi/` directory,
  both build `BUZZER-20261125`. **MCU upload requirement is Executor only.**
  [Report](docs/threshold-buzzer-2026-11-25.md)

## Automatic disposal triggers — 2026-11-25

- From armed idle at Base, two confirmed 4.00 kg load readings, three confirmed
  bin echoes at 40 cm or less, or the restored bin gas rule independently request
  the normal outbound route. The Pi uses three fresh serial readings per
  qualifying gas channel.
- Emergency Stop holds the wheels. Release leaves GARBY idle for a deliberate
  Start. Once a route is accepted, ordinary obstacle holds resume automatically
  on fresh clearance.
- Upload the entire `MAIN_EXECUTOR_CODE` sketch, build `DISPOSAL-20261125`, then
  activate the entire matching `RasPi/` directory. **MCU upload requirement is
  Executor only.** This build includes the earlier bin feedback and HX711 fixes.
  [Verification report](docs/verification/2026-11-25-automatic-disposal/change-manifest.md)

## Bin sensor feedback — 2026-11-25

- The Pi assembles complete serial lines across read timeouts so split bin
  readings and explicit no-echo reports reach the dashboard. Missing bin reports
  clear their freshness while gas readings continue independently.
- The Executor enables the HX711 clock timing for fast processors and can retry
  tare when the converter is quiet at startup. The existing weight and bin
  confirmation thresholds still apply.
- Deploy the entire `RasPi/` directory and upload the complete
  `MAIN_EXECUTOR_CODE` sketch, build `SENSORS-20261125`. **MCU upload requirement is Executor only.**
  [Investigation and verification](docs/verification/2026-11-25-bin-sensor-feedback/change-manifest.md)

## Automatic disposal by bin level or weight — 2026-11-23

- At idle at Base, three fresh bin echoes at 40 cm or closer or two load
  conversions at 4.00 kg or heavier request the normal outbound route.
  Emergency Stop and the deliberate Start after Release remain in effect.
- Weight uses an explicit raw-count tare and a three-reading median. The previous
  extra 10 g subtraction is removed. HX711 initialization stays in the background.
- Gas readings remain available for monitoring. The gas research records separate
  warning references and the calibration needed for each sensor. [Investigation](docs/automatic-disposal-2026-11-23.md)
- Deploy the entire `RasPi/` folder and upload the whole `MAIN_EXECUTOR_CODE`
  sketch, build `DISPOSAL-20261123`. **MCU upload requirement is Executor only.**

## Dashboard sensor updates throughout a run — 2026-11-23

- Weight updates during driving, obstacle holds, parking and emergency stop.
  Live weight refreshes roughly every 5 seconds, alongside bin level and gas readings.
- Deploy the entire `RasPi/` folder and upload the whole `MAIN_EXECUTOR_CODE` sketch,
  build `SENSORS-20261123`. **MCU upload requirement is Executor only.**

## Bin sonar feedback — 2026-11-23

- The Bin card shows **No echo** for a fresh timeout from the sensor board. Its
  distance bar uses the owner's approximate 100 cm bin span.
- Deploy `RasPi/` and update the [Android app](https://github.com/YAKITORIHOSHI/Garby-Mobile-App).
  **MCU upload requirement: None.**

## Developer remote drive and RunStart — 2026-11-23

- Phone arrows support hold-to-drive with an expiring cloud lease. A tap gives a short nudge.
- RunStart accepts 10,000 steps/s, 8,500 steps/s² and 650,000 steps per entry on the Pi and both controllers.
- The coordinated update uses build `RUNSTART-20261123` on the Pi, BLE bridge and executor.
  Deploy the matching Pi folder and both sketches with the updated app and Firebase rules.

## Live route progress on Home — 2026-11-22

- The executor reports wheel travel and the Pi adds it to the operator status for Home. The route
  bar advances along the hallway, pauses during holds and completes after a confirmed arrival.
- The app's Home confirmations share an aligned layout. Activity keeps return reports and
  readiness checks. Home offers Return to Base. The shutdown confirmation is red.
- Pi and executor build `TRIP-20261122` supply the tracker. MCU upload is **Executor only**.
  Deploy the entire `RasPi/` folder and use the updated
  [Android app](https://github.com/YAKITORIHOSHI/Garby-Mobile-App).

## No more ghost dots, rear holds only for someone coming at GARBY fast, no calibration bumps — 2026-11-21 (afternoon)

- **Ghost dots:** a single LiDAR return that was not in the scans just before (sunlight from a
  window on the LiDAR's camera) no longer shows on the map or stops GARBY. On the afternoon run
  73 of the 115 front stops were a single return; one at the same spot held GARBY in the long
  hallway for over a minute. A thin thing that is really there is still seen, about a third of a second later.
- **Behind GARBY:** people walking along at its pace, walking slowly, or passing close beside it
  no longer stop it or hold its turns. Someone coming straight at its back fast (1 m/s or faster
  relative to GARBY) stops it within 1 m. Parking is unchanged.
- **Routes:** the calibration bumps are off both routes (5 steps now: out to the hallway centre,
  turn, hallway, turn, back into place). "Bump calibrate" stays in RunStart on the phone and the
  monitor.
- Executor and Pi `GHOST-20261121`; bridge unchanged. **MCU upload: Executor only**; deploy the
  whole RasPi/ (new `scan_speckle.py`). Each part also works with the other's previous build.

## LiDAR holds only for what is on the path and near; straight start, parking at the wall — 2026-11-21

- **Moving people:** GARBY stops for a moving person or object only when it is on GARBY's path
  and within 1 m of it (slows within 2 m). Someone walking past beside it, or still far away,
  no longer stops or slows it. Someone walking up behind it holds it only while it backs into
  its spot or is about to turn, and only within 1 m. Before, a walker 3-4 m away stopped it.
- **Still things counted as moving:** the Pi took the motors' reported speed as nearly twice the
  real floor speed, so every still thing seemed to move along with GARBY. It now uses the
  floor's measured 147 steps per cm.
- **Beside the front corners:** the 60 cm front-diagonal limit now counts only what is in front
  of the body (its width plus 10 cm each side); a person or wall beside it no longer stops it.
- **Log:** every front stop names what it saw (`Front stop: nearest return ...`).
- **Straight before the hallway run** (both routes): after the turn onto the hallway GARBY turns
  in place until the LiDAR walls say it is straight (within 1 degree), whether or not it is
  centred, and never moves sideways; the centring happens while it drives. Already straight, it
  does not move. A person nearby only pauses it.
- **Parking near the wall** (both routes): GARBY now backs until its rear is at the wall, also
  from a turn spot on the hallway centre line (about 92 cm from A's wall, which the fixed 8200
  steps did not reach). The rear edge it stops by is 22 cm behind the LiDAR (it was 30), the most
  the station recording allows; a measured value parks it nearer still. With no wall in view it
  still backs the 8200 steps.
- The fixed 95 cm front stop, the side limits and the spin sweep are unchanged. Executor and Pi
  `STRAIGHT-20261121` (the Pi part includes `NEAR-20261121`); **MCU upload: Executor only**;
  deploy the whole RasPi/.

## Leaving straight stops at the hallway centre the LiDAR measures — 2026-11-20

- **Going to the centre:** the straight out of a parking spot no longer drives a fixed 8200 steps
  (2-21 cm past the centre on the 2026-11-19 floor runs). The Pi measures the wall ahead and the
  wall behind and GARBY stops midway between them, slowing for the last 10 cm. Its own wheel slip
  is measured from the scans on the way. 8200 steps remain the limit, and what it drives with no
  walls in view.
- **Reverse to start** drives back what the leaving straight really covered.
- Long hallway run and parking unchanged.
- Build `CENTRE-20261120` on all three parts; **MCU upload: Both** (the bridge forwards the new
  measurement) + RasPi/.

## Location-aware Go/Return, LiDAR-led turns, one-move parking, movers-only holds — 2026-11-19 evening

- **Where GARBY is:** Go to the Collection area only from the remembered Base; Return to Base from
  the remembered Collection area, also when GARBY is idle there after an emergency stop, a release
  or a power cycle (`[RESET:<id>:B]`, `RasPi/route_policy.py`). Developer: set the place by hand,
  test A -> B and B -> A.
- **No more stand-still centring:** the nudge centres GARBY while it drives the long hallway; a
  robot facing far off its route, or seeing its walls far off it, stops instead of driving.
- **Turns** end where the LiDAR walls say square (the parking wall for the turn before parking).
- **Parking:** square once, then one 8200-step reverse, stopping at the wall if it gets there
  first (the floor's wall is about 6400 steps behind the turn spot). A person passing while it
  squares up only pauses it: it still squares before backing (fixed 2026-11-20).
- **Holds:** leaving a spot, turning and parking, only moving objects (and, leaving, anything
  within 25 cm of the front) stop GARBY; the long hallway keeps every check. Sonar: long hallway
  only (since `CHECKSON-20261119`).
- **App:** Home for janitors (where, what, one action), an **i** guide, regrouped Controls,
  Developer place and route tests.
- Build `JANITOR-20261120` (the evening's `JANITOR-20261119` plus two parking fixes from the final
  review on 2026-11-20); Executor only + RasPi/ + APK + rules.

## Checks-on steering, persistent parking place, extra backing — 2026-11-19

- **Checks-on steering:** front steering clearance covers the swept path instead of treating
  a side wall in a diagonal as an obstacle directly ahead. Side vetoes, distance STOPs,
  thin objects and missing/stale evidence remain. Confirmed wall offsets progressively allow
  stronger centring, up to 15 degrees near a wall; doorways do not invent a new hallway width.
- **Runs:** an unexpected wheel-ramp stop short of a straight's target resumes only the missing
  travel behind the existing gates. Repeated stops without progress fault; rejected commands,
  operator stops and heading failures retain their rules. Logs now show travel left/restarts.
- **Parking:** 300 additional backward steps at creep speed after the previous finish, once
  across holds/Continue. The contact guard may shorten them. Both final route budgets grow by
  300; earlier route distances, turns and motor directions retain their calibration.
- **Sonar:** obstacle holds/slowdown only during long hallway route travel; turns, centring,
  leaving and parking use LiDAR. Developer tests keep their selected sensors.
- **Location:** the Pi saves the last route-confirmed place across shutdowns and republishes
  existing database fields, including reverse completion. No app rebuild is needed.
- **MCU upload requirement: Executor only**, whole `MAIN_EXECUTOR_CODE` sketch, build
  `CHECKSON-20261119`; deploy the whole `RasPi/` folder with the same ID. This incorporates prior
  pending executor changes. No upload or service restart was performed by this software task.
  Evidence and limits: `docs/checks-on-location-2026-11-19.md`.

## Parking against the wall, the centre turn, phone alerts — 2026-11-19 (evening)

- **Parking ends almost touching the wall:** about 1.5–2.5 cm off it in the model, against the
  12–14 cm of today's floor runs. The robot backs in as before to about 6 cm off the wall, then
  stands, measures the wall and creeps the rest with the travel per step it measured itself (the
  wheels cover about half the distance the code assumed). Beside the wall it never spins: a
  robot more than 2 degrees off square, or one that loses sight of the wall, parks where it
  stands instead of waiting for good. The real gap depends on the LiDAR-to-rear-edge distance
  (30 cm assumed, never measured).
- **The turn at the hallway centre** after leaving a spot is no longer held by the far wall in
  front. During that turn only a moving object or anything inside the circle the robot sweeps
  holds it.
- **People who stop for GARBY:** checked; it already goes on about a second after they stand
  still, unless they stand in its way. No change.
- **Phone app (prepared, not built):** the route line reads "Collection point → Base" while
  returning, with an arrow marker; alerts for a blocked route, arrivals, the emergency stop, a
  route fault and lost reports.
- **MCU upload requirement: Executor only** (`PARKCLOSE-20261119`); the S3 is unchanged. Pi
  `RasPi/` deployed by a service restart. Details: `docs/park-close-centre-turn-2026-11-19.md`.

## Warnings rundown; Logs tab Copy, Clear and glass; Controls on the marble — 2026-11-19 (later)

- **No warnings left in GARBY's own code** on any checked build: both ESP32 sketches, the host
  firmware tests with MSVC (13 conversion/deprecation warnings written out or removed), Python
  with all warnings on, and the app (Kotlin, Gradle, Lint). The robot's compiled machine code is
  unchanged. Two motor/servo libraries still warn; see the report.
- **App:** the Logs lines sit in a white liquid-glass container, with **Copy** and **Clear** in
  its top bar. Clear only hides lines on that phone; the Pi's log is unchanged. Controls now uses
  the same marble background as the other tabs.
- **MCU upload requirement: None** for this change (executor `STATUS-20261119` still awaits its
  own upload). No Pi deployment; a new APK. Details: `docs/warnings-rundown-2026-11-19.md`.

## Activity-tab general status, phone logs, faster LiDAR plug-in — 2026-11-19

- **The Activity tab ends with a general status:** RasPi (LiDAR, level and gas sensor) and MCU
  (SIM module, MPU, motor drivers, load cell), each OK / Check / Problem / Unknown with the Pi's
  own words, e.g. "Not connected: plug in its USB cable and power; it starts by itself". Home's
  Robot link, LiDAR and Sensor board tiles were removed as duplicates. Display only.
- **A Logs tab** shows the Pi's newest 200 log lines (All / Warnings / Errors), sent only while
  the tab is open. The tabs are now Home · Controls · Map · Activity · Logs.
- **A just-plugged LiDAR starts within seconds:** a port that is still silent when it appears is
  checked again every 3 s for 20 s (it used to wait 30 s).
- **MCU upload requirement: Executor only** (`STATUS-20261119`, includes the unflashed
  `PARKTURN-20261118`). Pi `STATUS-20261119`; new APK and database rules. Details:
  `docs/status-logs-2026-11-19.md`.

## GARBY starts at boot without the LiDAR plugged in — 2026-11-18 (late)

- **The boot service checks only the Pi itself.** Its pre-start check used to fail while the
  LiDAR, the sensor board or Bluetooth power was missing, so GARBY did not start, the phone
  saw "GARBY's Pi is not reporting" and the Danger tab's Reboot / Shut down stayed grey. Those
  three are now `WAIT` lines: GARBY starts, reports to the phone, and finds each one when it is
  plugged in and powered. Missing software (Python packages, the ROS LiDAR package) still
  stops the start. Without scans nothing moves, as before. `--check-runtime --require-devices`
  keeps the strict check for the bench.
- **MCU upload requirement: None.** Pi only: `RasPi/check_runtime.py`. The installed service
  picked it up by itself at 23:59 with nothing plugged in; no reinstall or sudo step.
  Details: `docs/boot-start-without-devices-2026-11-18.md`.

## Danger tab, start at boot, parking checked — 2026-11-18

- **The app's Danger section** reboots or shuts down the Raspberry Pi (`sudo systemctl
  reboot|poweroff`), and holds **Restart Pi and controllers**, moved from Controls. Each asks
  first, needs the emergency stop on (confirmed by the controllers while they are connected)
  and leaves it on. Shut down, then wait about 20 s before switching the power off. The
  controllers and the bin/gas board are not restarted by the Pi-only buttons.
- **GARBY starts at boot with one command:** `sudo python3 RasPi/install_startup.py`. It runs
  headless, with its log in `~/garby-logs`, and also allows exactly the two power commands
  without a password. `--remove` undoes both. The settings file is optional now.
- **Parking and the A <-> B run were checked:** both routes turn left twice; parking squares
  to the wall, watches the gap and stops 5 cm short. Those fixes are in the executor build
  `PARKTURN-20261118`, which is still not on the board. One case can still hold GARBY at B
  (an interruption in the last ~20 cm with more than 1 degree of drift); a fix is proposed,
  not made.
- **The LiDAR is found without a restart.** If it is not plugged in or not powered, GARBY keeps
  looking every 2 s and starts it as soon as it streams; unplugged mid-run, it looks again at
  once. The map and log say "no restart needed" instead of "failed" and an error per attempt.
- **Heat and resets leave evidence now.** Today's records show a light load (3 % during the
  floor run), a working fan, no kernel under-voltage message and one abrupt reset (14:05:55),
  but the floor run kept no log. Every headless run now keeps `~/garby-logs/bridge.log`, with a
  `Pi health` line every minute (temperature, CPU clock, fan, load, input voltage, throttling)
  and a warning at 70/75/80/85 C or a new throttle state. The installer adds the robot account
  to `video` so those readings work when GARBY is started by hand. Builds and checks on the Pi
  run at low priority on two cores. Details: `docs/pi-heat-resets-2026-11-18.md`.
- **MCU upload requirement for this change: None.** Deploy the entire `RasPi/` directory
  (`DANGER-20261118`) and install the new APK; merge the example database rules (two new
  actions). Still pending from earlier today: **Executor only** (`PARKTURN-20261118`). Nothing
  was installed, uploaded or run on the robot. Details: `docs/danger-tab-startup-2026-11-18.md`.

## Parking at both ends, 100-degree turns, first leg, +10% speed — 2026-11-18

- **B -> A turns left twice**, like A -> B. GARBY leaves B driving forward, so retracing the
  way it came takes the same turns. With two right turns it went the wrong way down the
  hallway, or arrived facing the station wall. Its final reverse is a station step again.
- **Parking squares itself to the wall after a long turn.** A turn of about 100 degrees left
  the parking wall 10 degrees off. That was past the 8-degree limit, so GARBY stood frozen with
  its back to its spot. Corrections now go up to 15 degrees over 4 measured passes. A result
  within 1.5 degrees is accepted after that, and larger ones are retried every 5 s. The walls
  square ordinary turns and the pre-run centring up to 15 degrees too.
- **The wall behind a parking spot no longer stops the reverse.** During a route's backing
  step, the Pi leaves the fitted parking wall out of the rear box. The executor stops 5 cm
  short of that wall if the calibrated steps would go further. Anything else behind still holds.
- **The first leg is not stopped by the far wall.** On the steps leaving a spot, the forward
  sonar holds only inside the travel left before the turn (+25 cm; 25 cm always holds).
- **Maximum route speed 6160 steps/s** (was 5600). Steering scales with it. Other speeds are
  unchanged.
- **MCU upload requirement for this change: Executor only** (`PARKTURN-20261118`). Also deploy
  the entire `RasPi/` directory (`PARKTURN-20261118`). The bridge is unchanged. Nothing was
  uploaded or run on the robot. Details: `docs/parking-turns-2026-11-18.md`.

## Executor builds on the Windows flasher — 2026-11-18

- The executor compiles as C++11 again, which is how the flasher's PlatformIO builds it on
  Windows. A default value on the route step's `flags` made every route table entry an error
  there. Behaviour is unchanged.
- The firmware test runner now parses both sketches as C++11 before its host tests.
  Evidence: `artifacts/cxx11-build-fix-2026-11-18/VERIFICATION.md`.

## Phone controls checked one by one — 2026-11-18

- The phone's RunStart Continue/Reverse/Discard, its arrows and their Stop now reach the robot.
  The Pi's phone handler called four functions that did not exist; each request crashed the
  relay after its claim and ended "unconfirmed".
- Phone arrows are **nudges** (owner's choice): each tap drives 0.6 s, timed and ended by the
  Pi with the window's own `[TEST END]`, about 18 cm Normal / 36 cm Fast nominal. A slow link
  delays a nudge but cannot lengthen it. No sensor gates, as for the window's arrows.
- The phone offers Developer controls exactly when the Pi's Developer window does, and Stop
  test ends a running test or list (the fastest way available). Refusals carry the window's
  reason; the mirror adds `developerMessage`, `developerBlocked` and `developerRun`.
- The phone has the RunStart tab's editor too: rows (what each step does, how many steps),
  Max speed, Acceleration and Start run (`DEV_RUN_START`), checked with the window's own rules
  and sent through its `request_run`. The rows lock while a list moves or stands part-way.
- Ordinary Controls-tab requests no longer carry `sensors`/`fast`, which field-checking
  database rules refuse. The app repository's example rules now list all 32 actions and the
  Start run fields; they still have to be published in the Firebase console.
- **MCU upload requirement for this change: None.** Deploy the entire `RasPi/` directory,
  build `PHONEDEV-20261118`, and a new app APK. Earlier firmware awaiting upload is separate.
  Nothing was run on the robot or a phone. Details: `docs/phone-controls-rundown-2026-11-18.md`.

## Completed-route locations in Firebase — 2026-11-17

- Outbound completion publishes `status/location = POINT_B` (disposal area). A successful
  return publishes `POINT_A` (station) and `isAtStation = true`; a generic IDLE, boot,
  operator release, developer test or reset acknowledgement cannot claim station arrival.
- The executor retains `[RETURN COMPLETE]` for status/reconnect replay until a new motion,
  reset or controller restart. Continued returns report it only after their remaining route
  completes. The existing bridge transports the new telemetry without source changes.
- Motion publishes `IN_TRANSIT`; a controller/link uncertainty or fault publishes `UNKNOWN`.
  `lastArrival` retains the most recently confirmed route endpoint through later state
  changes. These are executor completion reports, not measured physical localization.
- **MCU upload requirement for this change: Executor only**, complete `MAIN_EXECUTOR_CODE`
  sketch, plus the entire `RasPi/` directory, both `ARRIVAL-20261117`. Earlier bridge changes
  may still await upload independently. No hardware upload or live database change was
  performed here. Details: `docs/route-arrival-2026-11-17.md`.

## MPU turn correction, developer speed and map space — 2026-11-17

- The owner's estimated 100° physical turn for a reported 90° gives MPU scale `100/90`.
  The bridge applies it to yaw rate and integration; turn targets stay in degrees.
  This estimate needs measured floor acceptance in both directions.
- Developer measured turns wait for fresh, steady MPU samples after queue cancellation
  and enforce the 1° final tolerance. Rotation that does not settle, stale MPU and emergency
  stop cannot produce successful completion. Approach updates are limited to 50 Hz.
- Developer speed settings start at 2351 steps/s, nominally 30 cm/s. Remote Slow/Fast are
  about 30/60 cm/s; RunStart accepts 2351..8000 and defaults to 2351. Acceleration, short
  moves, motor-side confirmation and turn braking may be slower.
- The map fills its panel. State/notices, scan status, range, captions, hits and geometry
  details move into the scrollable bin-sensor sidebar; other tabs retain header notices.
  The main button is **Developer**.
- **MCU upload requirement: Both**, complete bridge/executor sketches, plus the entire
  `RasPi/` directory, build `TURNSCALE-20261116`. Compilation and tests do not establish
  installation or floor acceptance. Details: `docs/developer-turn-speed-2026-11-17.md`.

## Developer 90-degree floor turns — 2026-11-16

- The Developer tests window adds **Turn left 90°** and **Turn right 90°**. Each asks you to
  confirm GARBY is on the floor with its wheels down: the MPU measures the robot turning,
  so spinning lifted wheels cannot validate the angle. A no-rotation result explains this;
  missing/lost MPU messages also name the floor requirement and the sensor connection.
- The tests use the immediate turn endpoint stop below. They keep the 400 steps/s speed,
  selected sensor checks and 800 ms live lease. Only 90° gets up to 30 seconds; small tests
  retain 8 seconds. An unchanged MPU angle ends a 90° test promptly as `NO_ROTATION`.
- **MCU upload requirement: Both**, whole bridge and executor sketches, plus the whole
  `RasPi/` directory, all `TURNTEST-20261116`. This contains the earlier turn-stop and
  `RUNSTART-20261116B` changes; do not install the intermediate turn-stop image separately.
  Installation and physical acceptance are unverified. Details:
  `docs/developer-90-turns-2026-11-16.md`.

## Immediate stop at a turn target — 2026-11-16

- Left/right MPU-measured turns immediately cancel both wheel pulse queues at the
  estimated target heading, including 90-degree turns. They no longer request a normal
  decelerating stop at the endpoint. The 0.3-degree early allowance is removed; approach
  speed reduction, heading supervision, safety holds and wall alignment remain.
- **MCU upload requirement: Executor only**, whole `MAIN_EXECUTOR_CODE` sketch,
  build `TURNSTOP-20261116`. No additional bridge flash or Pi deployment for this change.
  Earlier `RUNSTART-20261116B` bridge/Pi updates retain their separate requirement;
  installation status is unverified. Exact physical turn angle still needs measurement.
  Details and evidence: `docs/turn-force-stop-2026-11-16.md`.

## RunStart: drive a list of steps — 2026-11-16

- **Max speed up to 8000 steps/s** (was 5600), as the owner asked. Routes keep their 5600.
  Build `RUNSTART-20261116B`: upload **both** sketches and deploy `RasPi/` again.
- The Developer tests window has a *RunStart* tab. Build a list of steps, each a dropdown
  (Forward, Backward, Turn left, Turn right, Bump calibrate) and a number of steps: **+** adds a
  row, the bin deletes one. Max speed and acceleration are set on the side. **Start run** drives
  the list in order, with no LiDAR, sonar or gyro checks, as the owner asked. The rows lock
  once it starts.
- **EMERGENCY STOP** stops it at once. GARBY remembers exactly where it stopped: **Continue
  run** finishes the list, **Reverse to start** drives it back to where it began (both release
  the emergency stop first, after you confirm). Reverse to start also works after a list
  finished. **Discard saved** forgets it and unlocks the rows.
- Like every developer test it needs the Pi in contact: if the window closes, the ssh session
  drops or the link is lost, it stops within 0.8 s and stays stopped until you choose.
- A test ended by the emergency stop now says so (it said "the link to the robot dropped").
- **MCU upload requirement: Both** (`RUNSTART-20261116`), and deploy the whole `RasPi/`
  folder. Details: `docs/runstart-2026-11-16.md`.

## You decide when it moves — 2026-11-16

- The owner saw GARBY start by itself when a LiDAR read-only switch was turned on. The log
  showed why: a Manual disposal route held on the bench stayed alive when the monitor was
  closed, and drove on by itself as soon as the LiDAR cleared it (once on the station rule
  after a restart, once when read-only was switched on).
- Now a read-only change during a route, and a monitor that finds a route still running when
  it starts, both latch the emergency stop and say why above the tabs (and on the phone). You
  choose Continue run, Reverse to start, or Release stop and then Manual disposal. A Bluetooth
  reconnect mid-route still carries on. Every read-only change is logged.
- The LiDAR driver's own info lines are no longer shown as warnings.
- **MCU upload requirement: None** (Pi only, `DECIDE-20261116`); both boards stay at
  `REMOTE-20261116`. Details: `docs/operator-decides-2026-11-16.md`.

## Sides read-only — 2026-11-16

- The Controls tab has a third LiDAR read-only toggle, **Sides**, next to Front and Back (the
  owner: "so that the motor can be tested and run"). It stops the side checks — something
  right beside GARBY, including beside the rear half while parking — from holding the motors.
  Readings and zones stay on the map. A spin still needs Front/Back read only, missing or
  stale scans still stop GARBY, and it is off whenever the monitor starts. Headless key `l`.
- **MCU upload requirement: None** for this change (Pi only, `SIDES-20261116`). Still pending:
  both boards at `REMOTE-20261116`. Details: `docs/side-read-only-2026-11-16.md`.

## Remote control: drive while an arrow is held — 2026-11-16

- The Developer tests window has a *Remote control* tab: ▲ forward, ▼ backward, ◀ ▶ spin in
  place, a Slow/Fast switch (about 5 or 25 cm/s). It drives only while an arrow is held and
  stops when it is let go; no step value, no time limit and, by the owner's choice, no sensor
  checks. A closed or frozen window, a lost link and EMERGENCY STOP also stop it.
- **MCU upload requirement: Both** complete sketches plus the whole `RasPi/` folder, all
  `REMOTE-20261116`. This includes the Backward test, the rear-wall parking and the two-window
  monitor, which were still waiting. Details: `docs/remote-control-2026-11-16.md`.

## Two windows, logs in the monitor, controls that explain themselves — 2026-11-16

- Developer tests open in their own window (button in the main header), with their own
  emergency stop; closing it stops a running test. The main window keeps the real controls.
- A greyed-out control now says why when clicked. A Manual disposal that "did nothing" was a
  route already running and held by something within the side limit on the bench; the
  message now says exactly that and how to end the route. Holds are shown in plain words.
- The Pi's log is on a new *Log* tab and saved in `~/garby-logs/bridge.log`; the terminal
  only says where. The LiDAR driver's errors and the ROS node's lines go there too.
- Restart from an ssh session needs a one-time rule (`RasPi/49-garby-reboot.rules`); a
  refusal now says so.
- **MCU upload requirement: None** for this change; deploy the whole `RasPi/` folder
  (`CONTROLS-20261116`). The executor's `BACKTEST-20261116` is still waiting to be flashed.
  Details: `docs/gui-controls-2026-11-16.md`.

## Backward developer test, live rear-wall reading — 2026-11-16

- The owner found that backward "was not working at all" on the bench. With the wheels
  lifted nothing could reverse: there was no backward test, and a lifted route ends at its
  first turn, long before the parking step. The Developer tests tab now has **Backward ~5 cm**
  (400 steps, the same limits as Forward). It runs under the same rear LiDAR check as reverse
  parking (`GO:BACK` only on a clear rear) and names that check when it holds.
- The Developer tab's Live line also shows the rear wall that parking squares up to: its
  distance and angle (0 = square). It is display only.
- Codex's rear-wall parking was reviewed and is unchanged. Points to check on the floor are
  listed in `docs/backward-test-2026-11-16.md`.
- **MCU upload requirement: Both** complete sketches plus the whole `RasPi/` folder, all
  `BACKTEST-20261116` (includes `REARPARK-20261116`).

## Rear-wall parking alignment — 2026-11-16

- Both final parking steps use two fresh scans of the wall behind GARBY before
  reversing. The final approach turn leaves alignment to that rear wall; side-wall
  heading does not choose the parking direction. MPU supervision remains active.
- Rear fits are measured before station-wall filtering and retain their acquisition
  age through Pi, bridge and executor. Missing, stale or disagreeing evidence holds
  parking; lost rear fits or drift during the approach brakes and rechecks it. Holds
  preserve the remaining calibrated travel. The final gyro-only spin is removed.
- Controls, developer-test behavior and nudge tuning are unchanged. Independent
  hallway-model checks support retaining the working nudge deadband.
- **MCU upload requirement: Both**, complete `BLE_Receiver-Final` and
  `MAIN_EXECUTOR_CODE` sketches, plus the entire `RasPi/` folder, all
  `REARPARK-20261116`. This supersedes the earlier source build `PARK-20261116`;
  installed firmware identity remains unverified. See
  `docs/rear-wall-parking-2026-11-16.md` for verification and acceptance limits.

## Reverse parking, fewer false red dots while moving — 2026-11-16

- GARBY parks by reversing at both ends of its route (owner's request). Each route used to
  end by driving at the parking spot and spinning 180 degrees beside it; now its last turn
  faces away from the spot and it backs in slowly by the same travel, so it ends in the same
  place facing the same way, without the spin beside the wall.
- While it backs, only the LiDAR watches behind it: the Pi sends a rear-travel clearance
  with every path packet, and the bridge lets the executor reverse only on that clearance
  (`GO:BACK`). A bridge or Pi without it holds the robot instead. The sonar faces away and
  does not hold a backing move. Nothing below the LiDAR's height behind the robot is seen.
- A likely-person red dot now also needs the object to move relative to the other tracked
  objects when they all drift together along GARBY's travel direction. With the wheels
  lifted on the bench (or slipping), still posts and bins had been marked red. Stops, slow
  downs and every other rule are unchanged.
- **MCU upload requirement: Both** (`PARK-20261116` on the executor and on the bridge), plus
  the whole `RasPi/` folder (`PARK-20261116`). Deploy all three together. This includes the
  executor's quiet developer turns (`DEVTEST-20261116`), which were never installed. Details:
  `docs/reverse-parking-2026-11-16.md`.

## Quiet developer turns, clearer Developer tab, deployment-only folders — 2026-11-16

- After the owner's first bench run, a developer test never restarts its wheels after a hold:
  a lifted turn with every sensor selected had stop-started loudly on flickering LiDAR/sonar
  clearance. The test now ends at once and names the cause (LiDAR, sonar, gyro, or "no
  rotation" for lifted wheels). Routes keep their hold-and-resume behaviour.
- The Developer tests tab always says why it is unavailable and what to do, uses plain labels
  and shows the last result in words.
- An orderly shutdown no longer logs a LiDAR "stream stale" ERROR (the STOP is still sent).
- `RasPi/` and both sketch folders now contain only what runs on the robot; tests, the Pi
  simulator and bench sketches are in `tests/`, the monitor preview in `tools/`.
- **MCU upload requirement: Executor only** (`DEVTEST-20261116`); the bridge stays on
  `DEVTEST-20261115`. Deploy the whole `RasPi/` folder. Details:
  `docs/developer-tests-start-hold-2026-11-15.md`.

## Developer tests, explicit motion holds, fewer false person labels — 2026-11-15

- The recent stopped start was an accepted outbound route held by LiDAR side clearance.
  Fresh scans reproduce `LEFT_BAND` even with station-wall filtering; front/rear read-only
  cannot bypass that production gate. The monitor now displays the actual hold above every
  tab and gives the same detailed reason to the status mirror.
- The owner requested developer controls to isolate sensors. The monitor now offers
  short, confirmed forward/single-motor/MPU-turn tests with per-test LiDAR, MPU and sonar
  selections, independent gyro/wall readings, a live connection lease and hard duration/
  speed/travel limits. They cannot start or continue a normal route with those overrides.
- Likely-person markers require repeated rounded-profile evidence. Moving box corners
  remain objects, and a label is retired when its track inherits a different/flat outline.
  Generic obstacle and moving-object decisions are unchanged. A similarly shaped mover
  can still be labelled; this is no proof of human identity.
- **MCU upload requirement: Both** complete sketches (`DEVTEST-20261115`), plus the whole
  matching `RasPi/` directory. Bridge hardware confirmed by the owner: ESP32-S3 N16R8
  (16 MB flash / 8 MB octal PSRAM). Software/build evidence and physical limits are in
  `docs/developer-tests-start-hold-2026-11-15.md`. No firmware upload or live motor test
  was performed for this change.

## Phone control, map on the phone, headless launcher — 2026-11-15

- **Headless.** `bash RasPi/run_headless.sh start|stop|status|logs|doctor` runs GARBY without a
  screen, with a saved daily log. The boot service uses it.
- **Phone control.** The app can send every action of the monitor's Controls tab (emergency
  stop, Release, Continue, Reverse to start, sonar, read-only, restart). The Pi passes each
  through the monitor's own gate, acts on it at most once and reports the controller's answer.
- **Map on the phone.** The LiDAR scan with its markers, published only while a phone has the
  map open.
- **Heat.** `tools/thermal_profile.py` measures where the load is. On an isolated bench the Pi
  software used about 0.5 % of one core headless and 1 % with the monitor; a real run still has
  to be measured before blaming the software.
- **At most once, and fresh when acted on.** A phone request whose database claim took so long
  that it expired meanwhile is refused instead of acted on (fixed 2026-11-15, before any
  deployment).
- **One release package.** At the owner's request the `Most Latest` release carries one
  package, `GarbyMostLatest.zip`, in place of the Test1 and Test2 ZIPs.
- **MCU upload requirement: None** for this part (Pi software `PHONE-20261114`; the controllers
  stay on `REVERSE-20261114`). **Pi deployment: entire RasPi/**. Needs the database rules and
  operator list described in `docs/phone-control-headless-2026-11-15.md`.

## Likely people, hallway objects, station steps, reverse run — 2026-11-14

- **Map.** A red dot marks a likely person (person-sized, not flat, proven to move over the
  ground), an amber dot a moving object, an orange square an object standing between the
  hallway walls. GARBY's own rotation is now removed from the tracks, so heading corrections
  no longer make still things look like movers (6 to 90 false movers a minute in the model
  before). The label is for the map and the log; stop and slow rules treat all objects alike.
- **Caution speed** for an object standing in GARBY's own path between the walls within 4 m.
- **Station steps.** Leaving the station and parking, the station's own walls no longer hold
  the robot; anything that is not wall still does. The executor names each route step
  (`[LEG:..]`), shown under the state and logged.
- **Reverse to start** beside Release stop and Continue run: after an emergency stop GARBY
  turns around, drives forward back along the route and faces its starting direction.
- **Straighter runs.** A longer wall fit supplies the heading, and the Pi learns the LiDAR's
  mounting angle from sideways drift and takes it out of the heading it sends.
- **MCU upload requirement: Both**, complete sketches, build `REVERSE-20261114` (it includes
  `CONTINUE-20261114`). **Pi deployment: entire RasPi/**. Not uploaded here. Details and bench
  steps: `docs/objects-station-reverse-2026-11-14.md`; evidence: `artifacts/work-2026-11-14/`.

## Continue run, sonar range, stop-and-go — 2026-11-14

- The monitor's *Controls* tab adds **Continue run** beside **Release stop**. After a
  confirmed emergency stop it lets GARBY finish the stopped route from where it stopped
  (the rest of a straight or turn, or parked again at the destination), behind fresh path
  clearance and every motion gate. Release still ends the route at idle. A new S3 heading
  reference since the stop needs two agreeing wall scans first. The saved point is in RAM.
- Routes are step lists (same calibrated steps, angles and order) so a route can resume.
- The obstacle sonar reads only to 110 cm (ping 6.6 ms, was 18 ms / ~3 m); a further echo is
  clear. One stray forward echo inside 60 cm no longer brakes the robot: two consecutive ones
  do (within 25 cm one still does). The owner's stop-and-go observation is recorded; its
  field cause is not established without run logs.
- **MCU upload requirement: Both**, complete sketches, build `CONTINUE-20261114`.
  **Pi deployment: entire RasPi/** (it must understand the new status line). Not uploaded
  here. Details: `docs/continue-run-sonar-range-2026-11-14.md`; evidence:
  `artifacts/continue-run-2026-11-14/`.

## Forward-only starts from base — 2026-11-14

- A live manual disposal was accepted but held for ever at base: the wall 22.5 cm behind
  the LiDAR and a wall step beside the rear corner sat in the never-bypassed side bands,
  and the wall was inside the 35 cm rear limit. Every route segment drives forward, so
  back-sector distances no longer hold motion and the side band covers the body from the
  spin centre forward. Front, side and spin-sweep (turn) protection are unchanged;
  missing/stale data still holds. 15 real scans of the base spot are a unit test.
- **MCU upload requirement: None.** **Pi deployment: entire RasPi/.** Evidence:
  `artifacts/manual-disposal-hold-2026-11-14/`.

## Test2 integration review — 2026-11-14

- Android manual-disposal outcomes reconcile late reports by request identity in either
  callback order. A timeout notice cannot hide a matching server acceptance/rejection.
  Windows verification passed 64 unit tests, lint, optimized and unsigned release assembly.
- Bridge BLE-session reset now preserves the executor's turn scope. After bridge restart,
  GO stays blocked until that scope is known; executor status replays TURN:START/END before
  readiness, and repeated turn reports do not restart clearance confirmations. Original
  production code failed reconnect and missing-replay regressions before repair.
- **MCU upload requirement: Both**, complete bridge/executor sketches, build
  `RECONNECT-20261114`. No upload was performed here; installed identity remains unknown.
  This follow-up changes only a Pi test; prior manual-disposal Pi deployment remains required.
- Robot Test1/Test2 ZIPs preserve the previous robot workspace and the new candidate.
  Full review, Windows Pi-suite limitations and exact sibling patch are in
  `docs/robot-review-2026-11-14.md` and its verification directory.

## Confirmed manual disposal — 2026-11-13

- Pi monitor and Android dashboard offer **Manual disposal**, with an explicit confirmation,
  for a school-day-end outbound run before bin/gas/load thresholds are reached. The normal
  path, heading, obstacle and emergency-stop gates still control every movement.
- The executor advertises fresh idle eligibility; the bridge filters it against readiness
  and operator stop. The Pi atomically claims short-lived cloud requests before sending one
  START, matches the executor result and only queries after uncertainty or restart. The app
  separates sent, accepted, failed and unconfirmed; arrival uses ordinary robot state.
- The app reuses static glass controls, its bounded background dispatcher and lifecycle-owned
  conflated listeners. No new library, bitmap, thread pool, animation or polling timer is
  introduced on the phone. Android tests/build/lint and device performance are prepared for
  Windows and not executed in this task.
- **MCU upload requirement: Both** complete sketches, ID `DISPOSAL-20261113`.
  **Pi deployment: entire RasPi/**. Android versionCode 6 and a disposal-only rules example
  are prepared. No hardware or cloud deployment was performed; installed revisions and
  earlier pending firmware remain unknown. Design and acceptance:
  `docs/manual-disposal-2026-11-13.md`; exact checks and hashes:
  `artifacts/verification/2026-11-13-manual-disposal/`.

## Local testing copy — 2026-11-13, findings review repairs

- All motion resumes require heading readiness, including STOP:MPU and an outage
  during an existing obstacle/sonar hold. Plain/reverse moves also brake on lost
  heading. A long outage with a new reference needs two fresh agreeing wall scans;
  missing walls hold within the original five-minute recovery budget. Ordinary
  obstacle holds and continuous-heading wall gaps retain their existing behavior.
- Pi P/S snapshots retain acquisition deadlines through coalescing. S.G is
  recomputed after the BLE writer lock; expired/oversized steering becomes STABLE.
  Bridge permission expires at 500 ms acquisition age including its mailbox wait
  and the existing 30 ms transit estimate. Wall age limits remain separate. This
  is not end-to-end source-age validation for PATH.
- NumPy is required by both install profiles and preflight. The unresolved map
  test was reproduced with a frozen host clock and given explicit independent
  source stamps; duplicate-source rejection remains required. Details:
  `docs/review-fixes-2026-11-13.md`.
- **MCU upload requirement: Both**, complete bridge/executor sketches, build
  `REVIEW-20261113`. **Pi deployment: entire RasPi/** plus requirements.
  No upload/deployment was performed. Installed revisions and earlier pending
  firmware remain unknown. Changes remain local for owner comparison; no remote
  repository update is included.

## 2026-11-14 — Android 2.0.1: device-wide rendering and memory performance

- No live blur source layers or continuous decorative animations on any device; the glass styling
  and operator controls remain. Smaller images/concurrency limits use RAM, heap class and CPU
  capacity, with no brand/model special cases.
- One shared background coroutine dispatcher view (one/two concurrent CPU tasks by profile),
  latest-snapshot decoding queues, shared connection/status listeners, and sampled background
  bitmap decoding with a bounded cache. Firebase's internal thread pools are unchanged.
- Added a signed local `benchmark` variant with release optimizations. The exact final APK was
  installed and measured: median scrolling frame time 300 → 26 ms, process PSS 200.6 → 58.5 MiB,
  including debug-to-optimized build differences. Some jank remains; other physical devices were
  not measured. All 43 tests, lint, static checks and APK builds passed.
  See `Garby_MobileApp/docs/2026-11-14-low-end-performance.md` and
  `artifacts/android-low-end-2026-11-14/` for evidence, checks and the exact file manifest.
- **MCU upload: None. Pi deployment: None.** Android-only changes; return gates and wire contracts
  are unchanged. This creates no additional firmware upload requirement.

## 2026-11-13 — Android app 2.0.0: glass redesign, robot state, return progress (Android only)

- New glass UI (start, dashboard, return) over the marble backdrop; Haze blur on Android 12+.
- Shows the robot state the Pi already publishes (`status/robotState`) with a route track, and
  heartbeat-based presence; bin and gas cards use the executor's thresholds (4 kg trigger, MQ135
  four bands, gas danger rule) instead of stale ones.
- Return to base: readiness checklist, a server re-read of status and command immediately before
  the write (a request reaching the executor mid-outbound latches a route fault), the Pi's
  ACK/DONE/FAILED with the failure reason in words, and tracking that survives leaving the app.
- FCM uses Firebase Installation IDs (`devices/<id>/fcmInstallationId`); registration tokens are
  deprecated. Toolchain: AGP 9.5.1, Gradle 9.9.1, Kotlin 2.4.21, Compose BOM 2026.09.00, Firebase
  BoM 35.2.0, compileSdk 37.2, targetSdk 37.
- 2026-11-14 cleanup: `Garby_MobileApp/README.md` added; the Android-folder Pi launcher
  `Garby_MobileApp/final_w_serial.py` removed (`tools/verify_project.py` no longer compiles it);
  old app reports moved to `Garby_MobileApp/docs/history/`.
- Firebase paths, statuses and the return protocol are unchanged. **MCU upload: none**; no Pi
  change. Install the new APK. Details: `Garby_MobileApp/PATCH_NOTES.md`; evidence:
  `artifacts/android-glass-2026-11-13/`. Not tested on a phone or against live Firebase.

## 2026-11-12 (B) — holds that resume, sonar sweep, moving-object prediction (NAV-20261112 executor + Pi)

- Never stuck forever: a sonar ping with no echo is a far clear reading (an open hallway could
  never release a hold before); every segment re-holds on a STOP instead of latching a route
  fault; the heading limit is 5 min (an S3 restart outlasted the old 10 s), with a wall check
  of the route direction after a long outage. Holds drop to low power after 10 s (CPU 80 MHz,
  slower polls/pings) and restore normal power on the first clear evidence.
- Obstacle sonar servo sweeps (`SonarSweep.h`): ±25 fan while driving, ±70 survey while stopped,
  spin-circle check at floor level before every spin. It was never moved before.
- Pi `motion_tracker.py`: moving-object tracking with time to contact; STOP at ≤2 s (a walker
  4.8 m away, a runner 4.9 m in the model), caution speed at ≤4 s or a mover closing within
  2.5 m, turn held for a mover reaching the spin circle. Adds evidence only; generic codes; the
  read-only front bypass bypasses it. Real-LiDAR bench recording: no false holds.
- Pre-run centring before both long hallway runs (`runLongHallway`), with a learned wheel
  distance scale and a wrong-way stop. Model: long-run centring command 0.00° (was 1.67°).
- Buzzer task: beep every 1.2 s while driving a route, double chirp while held, sparse in
  low power. New telemetry: `[DRIVE:..]`, `[POWER:..]`, `[SONAR:..]`, `[HEADING CENTER ..]`.
- Upload: **Executor only** (`MAIN_EXECUTOR_CODE`, NAV-20261112); bridge source unchanged
  (NAV-20261111, still pending upload if the S3 is older). Deploy the complete `RasPi/`.
  Report: `docs/obstacle-sweep-hold-2026-11-12.md`; evidence:
  `artifacts/obstacle-sweep-hold-2026-11-12/`. Not uploaded or floor tested.

## 2026-11-12 — LiDAR radar map, full X3 scans, quieter startup log (Pi only)

- LiDAR: the YDLIDAR SDK's fixed resolution cut 4-11 points off every X3 scan
  (`Real points 694..701 > fixed points 690`, hidden by the suppressed driver output).
  The driver now runs with `fixed_resolution:=false`; valid returns per scan rose from
  557 to 578 on the bench. `GARBY_LIDAR_FIXED_RESOLUTION=1` restores the old setting.
- Monitor: one radar-style map replaces the eight number cards. All eight sectors,
  including front left/right and rear left/right, are written around the scope in whole
  centimetres. Stop distances are arcs, and a close sector reads "close" in red. Without a
  scan: a green radar sweep while the LiDAR is found and started, or "LiDAR not available"
  with the supervisor's reason.
- Log: no startup ERROR before the first scan (INFO "Waiting for the first LiDAR scan";
  STOP unchanged); chassis-zone lines no longer repeat every scan on a zone boundary.
- Hardware findings (not fixed by software): the S3 was not advertising; the sensor board
  was not on any port (GPIO UART off). See [the report](docs/lidar-map-2026-11-12.md).
- Software tested (Pi 416 OK with Tk on Xvfb; firmware host and sanity checks pass).
  **No MCU upload.** Deploy the complete `RasPi/` directory.

## 2026-11-11 — hallway navigation redesign (NAV-20261111, both boards + Pi)

- Root cause of off-centre driving: the held heading was gyro-only and re-zeroed per
  segment, so its start error and gyro drift became lateral error that the tap-based
  LiDAR check could not remove. See [the report](docs/navigation-2026-11-11.md).
- Pi: wall line fits (`WL`, `WR`, `H`, scan age `G`) per scan; chassis-sized zones add a
  front box, a caution zone (`F=W`), a side band and a spin sweep (`T=`). The existing
  sector limits are unchanged. Zone changes are logged and shown in the monitor footer.
- Bridge: one continuous tilt-compensated heading streamed at 50 Hz; bias re-measured while
  held; per-side steering permission; wall fits forwarded to the executor; `GO:SLOW`,
  `STOP:TURN`; `STOP:MPU` whenever the heading is invalid; `H` console command. Taps removed.
- Executor: gyro/LiDAR fusion steers to the measured hallway direction and centre
  (bounded, deadband and hysteresis); MPU turns checked and corrected against the walls
  with commanded-vs-achieved logs; no motion without heading.
- Software tested (Pi 396 OK + 53 Tk on Xvfb; firmware host 522 checks) and compiled for
  both targets. Not uploaded, not floor tested. Flash both boards and deploy `RasPi/` together.

## 2026-11-09 — accurate BLE discovery diagnostics

Pi-only: distinguish no scan events, unmatched advertisements and GARBY candidates
excluded by a pinned address. Keep strict identity matching, scan deadlines,
backoff, readiness and motion gates unchanged. Deploy complete `RasPi/`; no MCU
upload. The owner's USB-success/battery-failure comparison points to standalone
power/startup conditions; no physical repair or reconnection is claimed. See
[the investigation](docs/ble-establish-2026-11-09.md).

## 2026-11-09 — correct reported LiDAR left/right readings

- Reflect the robot-frame lateral scan coordinate after the existing mounting yaw.
  Map, summaries, wall estimates and nearest-object CL/CR share the correction;
  front/back distances retain their meaning. Default `GARBY_LIDAR_REFLECT_LEFT_RIGHT=1`;
  `0` retains the earlier orientation for an alternate verified installation.
- Preserve GUI layout/caches, acquisition freshness, thresholds, bypasses and
  all motor/turn/nudge algorithms. The user clarified nudging was not tested.
- Pi-only change: deploy the complete `RasPi/` directory, with no new MCU upload.
  See [the report](docs/lidar-left-right-2026-11-09.md).

## 2026-11-09 follow-up — apply integration fixes while preserving GUI optimization

Pi source changes in `final_w_serial.py` and `monitor_ui.py`; deploy the complete
`RasPi/` directory. The motor `false/true` correction and compiled executor image
are unchanged. See the [summarized review](docs/front-direction-circular-review-2026-11-09.md).

- Preserve acquisition time independently of optional circular geometry. A failed
  plot build or malformed source timestamp cannot make delayed summaries look fresh.
- Show unavailable for sectors without current coverage instead of reusing an old
  distance under a new scan timestamp. Valid-sector smoothing history is preserved.
- Scan-processing exceptions immediately clear health/evidence and queue STOP,
  using the existing watchdog and normal fresh-scan recovery.
- Preserve the GUI layout, 150 ms polling, Canvas reuse, hidden-view optimization,
  cached setters, route calibration, nudging, selected bypasses and operator controls.

## 2026-11-09 — front direction and circular LiDAR readings

Deploy the complete `RasPi/` directory and compile/flash the executor separately
when hardware deployment is authorized. The S3 source is unchanged. See the
[direction report](docs/motor-direction-2026-11-09.md),
[circular scan report](docs/circular-lidar-2026-11-09.md) and dated validation artifacts.

- The owner confirms that the November 7 build still drove backward. DIR polarity
  is now motor 1 `false`, motor 2 `true`, with build and polarity boot diagnostics.
  Route values, turn targets and nudge-wheel selection are preserved. The latest
  report establishes forward reversal only; named turns/nudges need physical checking.
- The LiDAR monitor can show up to 360 measured angular bins on a circular view,
  with range rings, front-up orientation and mounting offset. The existing eight
  distance summaries remain accessible. This view does not track robot position.
- Rendering and snapshot sizes are bounded, immutable geometry is cached, headless
  operation skips scan-display work, and hidden views defer Canvas updates.
- Obstacle thresholds, read-only bypass scope, sonar-off behavior, emergency stop,
  path freshness, centering reference and BLE/UART contracts are preserved.

## 2026-11-07 (C) — motor direction reversed

Executor sketch only: flash `MAIN_EXECUTOR_CODE`. The S3 sketch stays `CENTER-20261107B`, and the Pi needs no change. Source
implemented and software tested. **Not flashed, not physically tested.** See the [report](docs/motor-direction-2026-11-07.md)
and `artifacts/motor-direction-2026-11-07/`.

- Forward, backward, left, right and both nudges were all reversed on the floor. They are corrected by swapping the two
  DIR polarities in `MAIN_EXECUTOR_CODE.h`. No GPIO changed, and route, turn and nudge code stay as they were.
- The old nudge looked reversed because slowing a wheel steers the opposite way while rolling backward. In the hallway
  model, the old polarity behaves like the 03:44 floor run: every tap adds to the deviation, and the robot ends at the wall stop.
- **Before a floor run, check which way the LiDAR faces.** The robot now travels the opposite way, and the Pi's limit is
  95 cm in front but only 35 cm behind. The route is also rotated 180 degrees about its start.

## 2026-11-07 (B) — centering to the requested rules

Bridge ID `CENTER-20261107B`. S3 sketch only: flash `BLE_Receiver-Final`. Executor sources are unchanged and the Pi needs
no change. Source implemented and software tested against a hallway model. **Not flashed, not floor tested.** See the
[report](docs/centering-spec-2026-11-07.md) and `artifacts/centering-spec-2026-11-07/`.

- A centered robot gets no LiDAR action at all: 8 cm deadband, 3 cm hysteresis, two off-center scans in a row to start.
- Each correction is one sidestep of +/-5 degrees from a reference that never moves, ended on where the robot will land.
- The tap now aims at the target instead of stopping 0.5 degrees short. That leftover heading was the main cause of the zigzag.
- A correction that does not improve the error is never repeated, and the log says `CHECK STEERING SIGN`.
- A rescan every 3 s, only near the reference. One invalid or very large reading skips that cycle.
- **Cost:** reference trim is gone, so in the model a start misaligned by about 2.5 degrees or more, or gyro drift of about
  0.05 deg/s or more, ends at the wall stop. Read the report's first section before a floor run.

## 2026-11-07 — LiDAR and MPU hallway centering

Bridge ID `CENTER-20261107`. S3 sketch only: flash `BLE_Receiver-Final`. Executor sources are unchanged and the Pi needs
no change. Source implemented and software tested against a hallway model. **Not flashed, not floor tested.** See the
[report](docs/lidar-mpu-centering-2026-11-07.md) and `artifacts/lidar-mpu-centering-2026-11-07/`.

- LiDAR no longer steers on every scan. Every 5 s it checks a 5-scan median and may move a heading target, which the
  MPU holds with the existing bounded taps.
- Heading band is now 1/0.5 degrees, and taps release from a physical coast estimate, so one tap covers most of an error.
- LiDAR drift and held yaw together correct a reference that is not parallel to the walls, within +/-8 degrees.
- Corrections end on where the robot will be, using its yaw, instead of on a lagging median.
- New: a yaw step over 20 degrees faults as `JUMP`. `CHECK STEERING SIGN` and `BIASED REFERENCE?` report in the log.
- Decisions reach the Pi log as `[BRIDGE CENTER ...]`. Debug prints skip rather than block the gyro loop.

## 2026-11-05 — stop reading hallway walls as obstacles

Pi only: restart the bridge. No firmware flash. Evidence is in
`artifacts/hallway-lidar-stop-2026-11-05/`.

- The front-left and front-right stop limit is now 60 cm instead of 95 cm. The
  diagonals also see hallway walls, so 95 cm stopped the robot beside a post even
  when centered (82/82 cm), and left only 7 cm of room in the 95/95 cm hallway.
  The robot now stops when a wall is closer than about 55 cm.
- The straight-ahead limit stays 95 cm, as do the rear 35 cm and side 22 cm limits.
- The monitor shows the new limit and no longer marks a diagonal reading between
  60 and 95 cm as "Close obstacle".
- Not yet measured on the robot: stopping distance, chassis width against the
  22 cm envelope, and an object entering from the side, which is now seen later
  on a diagonal.

## 2026-11-04 — keep steering and motion through link and sensor glitches

Bridge ID `LINKFIX-20261104C`. Flash both sketches and deploy `RasPi/` together: an older bridge
ignores the new `[MCU ALIVE]` ping. See the [review](docs/ble-nudge-review-2026-11-04.md).

- An MPU fault or failed boot calibration no longer needs a USB console or a reset. The robot holds
  `STOP:MPU`, recalibrates while still with unchanged limits, and resumes. `mpu=` in `[BRIDGE DIAG]` names the cause.
- The Pi closes a dropped BLE session before reconnecting. Each reconnect used to add a duplicate of
  every notification and corrupt lines over two frames.
- `[BRIDGE DIAG]` waits 2 s after readiness: inside the connect burst it could make NimBLE reject a Pi write.
- A BLE outage over 3 s no longer ends MPU steering for the rest of the segment.
- A side with no wall return (doorway, open space) removes centering, not heading correction.
- One bad gyro read is skipped; 100 ms without good data still faults.
- Lost UART lines can no longer accumulate into a permanent `STOP:MCU_LINK`.
- Status replies are capped at one per 150 ms, and parked polling is 2 Hz. Urgent STOP is unchanged.
- Undervoltage is now visible without the `video` group, and health is logged without Firebase.
- `[BRIDGE DIAG]` and link-loss lines record the reset cause and drop reason in the Pi log.
- Status and scan threads survive unexpected exceptions and fail closed.
- The LiDAR and sensor board are detected from their data on any port, in either order, and after
  re-plugging. No port setting is needed; `~/.config/garby/lidar-port` is no longer read.

## 2026-10-31 — restore requested obstacle bypass behavior

- Removed the extra global motion/Start interlock added on October 30. Front
  and rear LiDAR read-only controls again bypass only their selected distance
  thresholds, retain live readings and preserve pending Start/status queries.
- Confirmed obstacle-sonar disable remains independent: operation can continue
  with that gate bypassed and the servo parked at DEFAULT_VIEW. Changing sonar
  mode still requires stationary IDLE; re-enabling needs fresh clear samples.
- Preserved urgent STOP ordering, Pi path expiry, side-clearance checks,
  missing/stale-data stops, MPU/nearest nudge-clearance gates and latched ESTOP.
- Corrected the operating docs and maintenance guidance to preserve the user's
  requested bypass scope. See the [bypass and workload report](docs/bypass-performance-2026-10-31.md)
  for verification, measurements and deployment status.

## 2026-10-30 — obstacle STOP priority and LiDAR read-only interlock

The read-only motion interlock below is historical and was removed by the
October 31 correction above; queue priority and path-expiry changes remain.

- Fixed a Pi BLE-mailbox defect where a newer blocked PATH snapshot could be
  appended behind sensor/health traffic after replacing an urgent STOP. Blocked,
  stale and malformed path states now retain urgent priority through coalescing;
  queued operator ESTOP remains first and cannot be evicted by PATH traffic.
- Carries each fresh path's monotonic LiDAR evidence deadline into the writer.
  If it expires while queued or waiting for the writer lock, the Pi sends a
  fail-closed STOP instead of the old CLEAR.
- LiDAR read-only controls now preserve live measurements but force STOP and
  block manual start until both threshold checks are re-enabled.
- Recorded the current sensing limit in the UI and docs: generic LiDAR returns
  are not human classification, and software tests do not prove coverage or
  stopping distance. No hardware motion or upload was part of this change.

See [obstacle STOP review and evidence](docs/obstacle-stop-priority-2026-10-30.md).

## 2026-10-30 — BLE Clear logs and live inspection

- Added Clear logs to the BLE/messages tab; displayed history clears while
  incoming messages, connection state and saved runtime logs remain available.
- Retains the newest 250 displayed BLE lines and removes component focus
  outlines while retaining keyboard activation and colored status borders.
- Passed 32 focused Tk tests with no skips. Applied the change to the running
  monitor while preserving its stop latch. See
  [live observations and evidence](docs/live-check-and-ble-clear-2026-10-30.md).

## 2026-10-30 — MPU/LiDAR steering stability

- Added gyro-rate early release to reduce correction overshoot. Prediction can
  cancel/suppress a tap; actual heading retains direction ownership.
- Confirmed corridor targets require independent scans and change gradually.
  Repeated scans cannot earn confidence or advance startup grace/ramp;
  reversing corrections retain confirmation and cooldown.
- Added separate CF/CL/CR nearest-object steering vetoes alongside wall medians,
  with strict acquisition identifier A. Missing fields suppress nudging. PATH
  stops, emergency latch, sonar and executor route/endpoint calibration remain.
- Updated descriptions and project maintenance guidance. See the
  [design, evidence and physical acceptance procedure](docs/nudging-2026-10-30.md).

Deploy the complete updated Pi directory with the S3 sketch and both headers.
Bridge ID is `STRAIGHT-20261030`; dated builds/evidence are in
`artifacts/nudging-2026-10-30/`. Keep the current matching executor firmware;
its source is unchanged by this revision. Software validation does not imply
firmware upload, runtime restart or physical route acceptance.

## 2026-10-30 — operator controls and important SMS notices

- Split the Pi monitor into LiDAR, BLE/messages and Controls tabs. Emergency stop
  remains accessible on every tab; controls use acknowledged state rather than
  treating queued requests as success.
- Added latched emergency stop/release, obstacle-sonar enable/disable with servo
  default-view lock, and confirmed-stop reboot of the Pi, BLE bridge and executor.
  Release does not resume a route; a new manual start is required. The separate
  bin/gas board has no reset endpoint and is excluded from coordinated reboot.
- Added distinct internet/cloud, LiDAR/bin-sensor, thermal/power and established
  controller-link fault/recovery SMS, plus accurate emergency and route notices.
  Health telemetry is coalesced, strict, low-priority and cannot refresh motion
  clearance. Unknown data cannot manufacture a fault recovery.
- Replaced drop-if-busy SMS sending with a ten-slot priority queue and a single
  modem owner. Added spacing, rolling attempt cap, expiry, bounded pre-body
  retries and terminal uncertain-send handling. Recovery pairing covers local
  faults that clear while their text is already in flight. Removed raw modem
  console passthrough to prevent AT command collisions.
- Kept the configured SMS recipient. Texts require cellular registration and
  SIM service; modem submission confirmation is not proof of handset delivery.
- Updated README, architecture, deployment notes and project-local agent/skill
  guidance. See [operator-control results](docs/gui-operator-controls-2026-10-30.md)
  and [SMS notices and current evidence](docs/sms-notices-2026-10-30.md).

Deploy the complete updated `RasPi/` directory and both matching firmware
sketches. SMS build artifacts supersede earlier operator-only images. No new
Android APK is required for these local GUI/firmware changes. Compilation and
host tests do not establish physical stop behavior or live SMS delivery; no
firmware upload, live text or robot reboot was part of this validation.

## Historical coordinated repair — 2026-10-04

This is a coordinated reliability repair for the Pi, BLE ESP32, main ESP32,
and Android app. See `PROJECT_RUNDOWN.md` for findings and
`VALIDATION_RESULTS.md` for verified results.

## Continued full review

- MCU GO confirmations now need 80 ms between them, preventing queued bursts
  from releasing STOP. Corrupt/oversized UART frames invalidate permission.
- HX711 taring and reads run in one background worker. Weight stays unavailable
  until taring succeeds; invalid or older-than-one-second readings reset load
  confirmation. Restored valid samples recover without blocking control.
- Unavailable weight uses `LOAD_CELL:-1.00`, zero Firebase freshness, and an
  unavailable dashboard message.
- Production, the simulator, and the BLE connection probe share an OS lock.
  LiDAR cleanup only terminates GARBY's owned process group, including orphaned
  children. Host-wide process killing and ROS/DDS cleanup were removed.
- LiDAR and sensor UART cannot resolve to the same serial device.

## BLE connection follow-up

The second review addresses the reported Pi/ESP32 connection failure. Discovery
uses the scanned BLEDevice, exact service/name matching, optional strict address,
and explicit Linux adapter selection. Deadlines are 12 s discovery, 30 s GATT
connection, 8 s subscription, and 2 s writes. Subscription and acknowledged
readiness must succeed before reporting connected. Failed candidates and shutdown
are cleaned up; stale callbacks cannot change a replacement session.

StartNotify is explicit for BlueZ/Bleak compatibility. The bridge has 45 s for
initial setup before its first valid write, retains the 10 s established-link
silence limit, and continues the independent 850 ms path STOP watchdog. Advertising
uses explicit scan response, 100–150 ms intervals, automatic disconnect restart,
and a 2 s inactive-advertising retry. Parameter tuning waits for Pi readiness.

Notifications now use default-MTU-safe 20-byte chunks with bounded Pi reassembly,
preserving long return IDs. MCU state queries every 5 s recover missing readiness
notifications. The manual bench producer uses the same discovery/GATT/framing
helpers and shared sequenced mailbox. Pi preflight checks UUID configuration and
BlueZ adapter power; the service starts after `bluetooth.service`.

`RasPi/check_ble.py` isolates discovery, GATT, subscription, readiness write, and
notification receipt without ROS/Firebase. Follow `BLE_CONNECTION_GUIDE.md`.
Deploy **both** bridge firmware and the complete Pi directory, including
`ble_support.py`; an old Pi receiver cannot read the new notification framing.

The review also preserves invalid LiDAR range metadata for fail-closed validation
and removes a remaining redundant adjustment acceptance check. New executable
firmware tests run the entire outbound/return route and the next load/gas cycle
with simulated peripherals. Live connection and physical motion remain unverified.

## Motion and recovery

- Normal obstacles keep the controller in a monitoring wait, servicing UART,
  sonar, watchdogs, and status requests. Recovery resumes the original wheel
  targets after fresh LiDAR permission and, when locally blocked, three distinct
  valid clear echoes.
- Sonar detects a close raw echo immediately, preserves the obstacle latch
  through missing echoes, and uses an 18000 µs listening window. Periodic HALT
  diagnostics identify which clearance condition is missing.
- Both wheel-target command results are checked; one rejection stops both.
  Start acceptance no longer depends on an immediately updated `isRunning()`.
- STOP cannot be erased within the same UART batch. A GO after a stale gap
  restarts confirmation. Timing tolerance cannot authorize motion on old scans.
- Selected avoidance direction determines the nudge command; duration math
  cannot underflow. Confirmation/cooldown waits preserve the active tap.
  Requested taps now match the controller's 260 ms cap.

## BLE, Pi, and parsing

- BLE callbacks post bounded state/data. Loop context owns navigation reset,
  UART, notifications, and connection-parameter changes.
- Overflow, malformed framing, duplicate/old path sequences, and trailing
  delimiters assert STOP. Telemetry cannot inject newline-separated commands.
- One serialized Pi mailbox handles urgent and periodic paths. Older clear
  snapshots cannot replace newer STOP across sequence wrap.
- GATT writes use acknowledgement for path/control and whenever a steering or
  telemetry frame exceeds the negotiated no-response size.
- Old-client disconnect callbacks cannot tear down a replacement connection.
  Failed temporary connections are cleaned up. Scan subscription depth is one.
- Invalid configuration/scan metadata fails closed; an explicitly missing
  LiDAR port no longer falls back to the unrelated sensor device.

## App and return protocol

- Return uses `[RESET:<server-request-timestamp>]` with matching MCU
  ACK/DONE/FAILED. Duplicate IDs do not restart or brake an accepted return.
  Periodic queries of the same ID recover completion notifications lost during
  BLE reconnection.
- An interrupted outbound route cannot trigger a blind return. Route faults
  stay stationary and require local supervised recovery after repositioning.
- The Pi uses conditional Firebase transactions. The app tracks the exact
  request ID, including multiple requests from the same operator.
- Generic IDLE and an obsolete APP boolean cannot produce false completion.
  Accepted returns use a 15-minute completion window; new requests have a
  separate 120-second acceptance window.
- Return requires destination readiness, live Firebase, BLE/LiDAR health, and
  a fresh heartbeat. Cached app data expires after 90 seconds.
- Anonymous-auth waiting is bounded, and startup cancellation/timeout handling
  distinguishes best-effort prewarming from an actual cancelled operation.

## Deployment and compatibility

Update the main ESP32, BLE ESP32, complete Pi directory, then Android with wheels
lifted. Mixed old/new return implementations cannot complete the new request
workflow. UUIDs, UART pins/baud, calibrated route distances/signs, and motor
speed/trim settings are retained.

`Garby_MobileApp/final_w_serial.py` delegates to the authoritative Pi runtime.
`tools/verify_project.py` exports firmware and repeats the software checks.
`RasPi/check_runtime.py`, the launcher, and service/environment examples make
ROS overlay and serial prerequisites explicit.

Physical radio behavior, steering calibration, stopping distances, route
directions, sonar clearance, and deployed Firebase/SIM/FCM services remain
acceptance items. Compilation and host simulation do not establish those results.
