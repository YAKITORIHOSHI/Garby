# GARBY — autonomous waste-collection robot

GARBY is an indoor waste-collection robot built for a thesis project. It carries a trash
bin along a calibrated route through a school hallway to a collection point, waits there,
and returns to its base on request. On the way it keeps to the centre of the hallway,
stops for people and obstacles, and resumes on its own when the path is clear.

## What it does

- **Starts an outbound run automatically from armed idle at Base.** Weight at or above
  4.00 kg, trash 40 cm or less below the bin's sensor, or gas readings at the configured threshold can
  each request the route after 10 seconds of fresh readings at threshold. The Pi checks
  the bin level at three-second intervals. A qualified threshold sounds a 4 s buzzer alarm
  (also with the emergency stop on). GARBY then starts the route by itself, including
  after **Release stop**. At Base it also releases an emergency stop that was on before the
  alarm; a stop pressed during the alarm holds it. The log says
  which threshold was reached and, when nothing starts, why. **Manual disposal** on the
  monitor and **Go to the Collection area** in the Android app also work at Base.
  [Automatic disposal and thresholds](SYSTEM_ARCHITECTURE.md#automatic-disposal-2026-11-25)
- **Follows a calibrated route.** Turns are measured with an MPU6050 gyro and end where the
  hallway walls seen by the LiDAR say GARBY is square. The long hallway run steers itself onto the
  centre line while it drives; before it starts, GARBY only checks, standing still, that it is
  lined up with its hallway (if not, it stops with a route fault instead of driving).
- **Checks for obstacles.** The LiDAR watches the path and tracks objects moving toward it.
  A low VL53L1X sensor sweeps for returns near floor level while leaving a parking spot
  and along the long hallway. GARBY waits through an in-path obstacle and resumes after
  fresh clearance. Something that stands still beside its path does not stop it. Beside a low
  obstacle in the hallway it can make a small steering correction when the opposite side is clear.
  Turned off its line, it slows with the tilt and steers back to the centre.
- **Lets people know it is coming** with a short beep while driving.
- **Reports its state** on the Raspberry Pi monitor, to an Android app through Firebase, and by
  SMS for important events (blocked for a long time, route fault, emergency stop, outages).
- **Fails safe.** Missing or stale path/heading data stops the wheels. App requests never
  bypass the robot's motion safety checks.

## How it is built

| Part | Hardware | Source | Role |
| --- | --- | --- | --- |
| Supervisor | Raspberry Pi 5, YDLIDAR X3, ROS 2 | `RasPi/` | Reads the LiDAR, decides whether the path is clear, fits the hallway walls, predicts moving objects, runs the monitor, talks to the bridge over Bluetooth LE, publishes to Firebase |
| Bridge | ESP32-S3 with an MPU6050 | `BLE_Receiver-Final/` | Receives path decisions over BLE, streams the robot's heading, forwards wall measurements, relays commands to the executor over UART |
| Executor | ESP32, two stepper drivers, VL53L1X on a servo, buzzer, HX711 load cell, Air780E modem | `MAIN_EXECUTOR_CODE/` | Drives the routes and turns, steers, enforces every stop, starts runs, sends SMS |
| App | Android phone | [Garby-Mobile-App](https://github.com/YAKITORIHOSHI/Garby-Mobile-App) | Dashboard, operator controls, LiDAR map, Optical range sweep, confirmed manual disposal and return-to-base requests |

A separate sensor board (bin fill ultrasonic, MQ4/MQ135/MQ137 gas sensors) connects to the Pi
by serial. Wiring for every pin: [`MAIN_EXECUTOR_CODE/PINOUTS.txt`](MAIN_EXECUTOR_CODE/PINOUTS.txt).

## Repository layout

The single **Most Latest** release contains one package, `GarbyMostLatest.zip`. Download the
Android APK separately from
[Garby-Mobile-App](https://github.com/YAKITORIHOSHI/Garby-Mobile-App/releases/tag/most-latest).

| Folder | Contents |
| --- | --- |
| `RasPi/` | Pi runtime only (`final_w_serial.py` is the entry point), monitor, launch scripts: deploy this folder |
| `BLE_Receiver-Final/` | ESP32-S3 bridge sketch |
| `MAIN_EXECUTOR_CODE/` | ESP32 executor sketch; route steps are in `pointsRun.ino`, tunables at the top of the headers |
| External [Garby-Mobile-App](https://github.com/YAKITORIHOSHI/Garby-Mobile-App) repository | Android app, built and released separately |
| `tests/` | Everything that is not deployed: Pi tests (`tests/pi`), firmware host tests (`tests/firmware`), bench sketches (`tests/sketches`) |
| `tools/` | Project verification and the desktop monitor preview |
| `docs/` | Design and investigation reports |

## Requirements

- **Pi:** Raspberry Pi OS or Ubuntu with ROS 2 (Jazzy or Humble) and the YDLIDAR ROS 2 driver
  built in `~/ros2_ws`; Python 3 with `RasPi/requirements-firebase.txt` (or the lean
  `RasPi/requirements.txt` without cloud features); `python3-tk` for the monitor window.
- **Firmware:** Arduino IDE or `arduino-cli` with the ESP32 core 3.3, and the libraries
  ESP32Servo, FastAccelStepper, HX711, NimBLE-Arduino and Pololu VL53L1X.
- **App:** Android Studio with a JDK (see the separate [app repository](https://github.com/YAKITORIHOSHI/Garby-Mobile-App)).
- **Firebase:** a project with a Realtime Database. The Pi needs a Firebase Admin service-account
  key; never commit it.

## Set up

### 1. Flash the two controllers

Flash both sketches from the same version of this repository; the messages between them must
match.

```bash
arduino-cli compile --upload -p <S3 port> --fqbn esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi BLE_Receiver-Final
arduino-cli compile --upload -p <ESP32 port> --fqbn esp32:esp32:esp32:FlashSize=4M,PSRAM=disabled MAIN_EXECUTOR_CODE
```

Each board prints its build on its USB console at boot (`[EXECUTOR BUILD:...]`,
`[BRIDGE] Firmware ...`). Keep the robot still and level for the first seconds after power-on
while the gyro calibrates.
The bridge is the owner's ESP32-S3 **N16R8**: 16 MB flash and 8 MB octal PSRAM.

### 2. Install the Pi software

Copy the whole `RasPi/` directory to the Pi (it needs all of its helper files and contains no
tests), then:

```bash
python3 -m pip install -r RasPi/requirements-firebase.txt
sudo python3 RasPi/install_startup.py      # start GARBY at every boot; phone may shut down/reboot the Pi
# optional, only to change a default (paths, chassis settings):
sudo install -m 600 RasPi/garby-bridge.env.example /etc/default/garby-bridge
sudoedit /etc/default/garby-bridge
```

Put the Firebase Admin key (a `.json` file) in `RasPi/Firebase/`, or point
`GARBY_FIREBASE_CREDENTIALS` at it. The LiDAR and the sensor board are found automatically by
the data they send. The chassis size and LiDAR mounting are set in the environment file; see
[`RasPi/README.md`](RasPi/README.md) for every option. `install_startup.py` makes the Pi start
GARBY headless at every boot (the phone app is then its monitor) and lets the robot account run
`sudo systemctl poweroff` / `reboot` for the app's **Danger** tab; `--remove` undoes both. To use
the monitor window instead: `sudo systemctl stop garby-bridge`, then `bash RasPi/run_bridge.sh`.

### 3. Check, then run

```bash
set -a; source /etc/default/garby-bridge; set +a              # load the settings
bash RasPi/run_bridge.sh --check-runtime --require-firebase   # dependencies and devices
bash RasPi/run_bridge.sh --check-ble                          # finds the bridge (no motion)
bash RasPi/run_bridge.sh                                      # run with the monitor window
bash RasPi/run_bridge.sh --headless                           # run without a screen
```

The monitor keeps its log in its own *Log* tab and in `~/garby-logs/bridge.log` (one file per
day, 14 days kept); the terminal only says where. Send that file with any report.
To look at the monitor without any robot hardware: `python3 tools/preview_ui.py`.

## Use

- **Monitor.** The *LiDAR readings* tab shows a radar map around the robot, front at the top:
  the distance in each direction, each direction's stop distance, the hallway walls and any
  zone or moving object that is holding the robot. A **red dot** is a likely person (person-sized
  and seen moving), an amber dot another moving object, an orange square an object standing
  between the hallway walls. The *BLE/messages* tab shows the link and the
  robot's reports. The *Controls* tab has **Manual disposal** (with confirmation), **Release stop**,
  **Continue run**, **Reverse to start**,
  LiDAR read-only for the front, back and sides, obstacle sonar on/off and **Restart Pi +
  bridge + executor**. Read only keeps the readings but stops that group holding the motors:
  Sides lets GARBY move with something right beside it (a spin also needs Front/Back read
  only). Everything is back on when the monitor restarts. Changing a read-only switch during a
  route or opening the monitor while a route is still running latches Emergency Stop until you
  choose Continue run, Reverse to start or Release stop. After Release stop a full bin at
  Base starts the run by itself after its alarm. After a Developer test that moved the wheels,
  or Reverse to start, it waits for Go or for the place to be set to Base (after a reverse
  also for the bin to be emptied). A greyed-out button explains why it is
  unavailable when clicked. A hold names
  where the obstacle is. On the map, state/notices, scan status, range, hit count and map
  captions are in the right sidebar with the bin sensors; scroll it for more details. The
  map fills the space beside it. Other tabs keep state/notices in their header. The *Log*
  tab shows the Pi's log. **EMERGENCY STOP** is always visible.
- **Restart over ssh.** Ubuntu lets only the user at the Pi's own screen reboot it. To let the
  monitor restart the Pi from an `ssh -Y` session, run once `sudo python3 RasPi/install_startup.py`
  (or, for the restart alone, `sudo install -m 644 RasPi/49-garby-reboot.rules /etc/polkit-1/rules.d/`).
- **Developer tests.** The **Developer** button opens them in their own window, with its
  own EMERGENCY STOP; closing it stops a running test. Its *Remote control* tab has four
  arrows: hold one to drive forward, backward or spin left/right, let go to stop. Slow is
  about 30 cm/s and Fast about 60 cm/s at the wheel rim, using nominal wheel geometry.
  The phone also supports holding an arrow at the selected speed and releasing it to stop.
  A phone tap gives a short nudge.
  The arrows use no sensor checks, so watch GARBY while driving. The *RunStart* tab drives a
  list of steps you build (Forward, Backward, Turn left/right, Bump calibrate, each a number of
  steps; **+** adds a row, the bin deletes one) at the max speed and acceleration you set, with
  no sensor checks. The list supports 20 entries of up to 650,000 steps each. Speed ranges from
  2,351 to 10,000 steps/s and acceleration from 100 to 8,500 steps/s². Short moves may finish
  before reaching the selected speed.
  The rows lock once it starts. After EMERGENCY STOP, **Continue run** finishes
  the list and **Reverse to start** takes it back. The bench tests can read the gyro and LiDAR wall
  angle separately (and the rear wall that parking squares up to), move forward or backward
  about 5 cm, pulse either motor, or make an MPU-measured 10° or 90° turn left or right.
  Measured turns must be done on the floor with both wheels down; their confirmation says
  so. Lifted wheels cannot rotate the robot for the MPU to measure. Backward obeys the same
  rear LiDAR check as reverse parking. Select LiDAR clearance, MPU heading and obstacle sonar for each test, then confirm
  the movement. Ordinary tests expire after at most 8 seconds; 90° turns have up to 30 seconds
  with the same 30 cm/s speed setting and a slower turn approach. A measured turn waits for
  steady, fresh MPU readings after stopping. The MPU scale currently uses the owner's
  approximate 100° floor observation for 90° reported; verify the settled angle in both
  directions. A lost connection lease stops either, and normal route checks return
  afterward. Supervise every test: forward/backward and individual-motor checks can be done
  with wheels lifted first; MPU turns need the floor. Setup and limits:
  [`docs/developer-90-turns-2026-11-16.md`](docs/developer-90-turns-2026-11-16.md),
  [`docs/developer-turn-speed-2026-11-17.md`](docs/developer-turn-speed-2026-11-17.md),
  [`docs/developer-tests-start-hold-2026-11-15.md`](docs/developer-tests-start-hold-2026-11-15.md);
  Backward: [`docs/backward-test-2026-11-16.md`](docs/backward-test-2026-11-16.md);
  RunStart: [`docs/runstart-2026-11-16.md`](docs/runstart-2026-11-16.md).
- **Without a screen.** `bash RasPi/run_headless.sh start` runs GARBY in the background with a
  saved log; `status`, `logs`, `stop` and `doctor` do what they say. The Android app is then the
  monitor and the controls: its **Controls** tab has the same actions as the monitor's, its
  **Map** tab shows the LiDAR map, and an **EMERGENCY STOP** button sits under every screen.
  The phone’s **Developer** section has **Optical range sweep** below Bench status. Use **Start sweep**
  from stationary IDLE to view the low front sensor’s horizontal surface profile, even without a LiDAR scan.
  Select **50 cm** or **1 m** for a close view of a chair leg or similar object at sensor height.
  The regular **Map** also shows low optical returns and connects nearby measurements at
  similar depths. [Optical surface sweep](docs/optical-surface-sweep-2026-12-01.md) ·
  [Route optical ranging](docs/route-optical-sweep-2026-12-02.md)
  Its **Danger** section reboots or shuts down the Raspberry Pi (`sudo systemctl`), or restarts
  the Pi and both controllers. Each needs the emergency stop on, confirmed by the controllers
  while they are connected, and leaves it on. Shut down, then wait about 20 s before switching
  the robot's power off.
  The phone's stop travels over the internet: keep a way to stop the robot at the robot.
  Setup: [`docs/phone-control-headless-2026-11-15.md`](docs/phone-control-headless-2026-11-15.md).
- **Manual disposal after school.** With GARBY idle at base, press **Manual disposal** on
  the monitor or app, then confirm **Start manual disposal?**. Bin level and weight
  thresholds may be below their automatic trigger values or unavailable. GARBY uses the
  usual outbound route; obstacles, stale path/heading evidence and emergency stop still
  hold the motors. The app shows whether GARBY accepted the request; acceptance is not
  arrival. At the collection point, dispose of the trash and request return as usual.
  App setup and Windows build steps: [`docs/manual-disposal-2026-11-13.md`](docs/manual-disposal-2026-11-13.md).
- **A run.** Once started, GARBY drives the outbound route and beeps every 1.2 s. If something
  blocks it, it stops, chirps twice every 2 s, and continues by itself when the path is clear; a
  long wait switches to low power. Leaving a spot, the LiDAR checks moving objects and
  near-front contact. The low optical sweep also checks for obstacles through the planned
  approach to the turn. The route turns and backing keep their LiDAR checks.
  The long hallway uses both sensors. Leaving a spot it drives straight out and stops at the centre of the hallway, where
  the LiDAR measures it midway between the wall ahead and the wall behind (it slows for the last
  few centimetres; with no walls in view it drives its usual 8200 steps). The turns end where the
  LiDAR walls say it is square; on the hallway it steers itself onto the centre line while it
  drives. It parks by reversing: at the end of each route it turns
  its back to the parking spot, squares to the wall behind it if it sees one, and backs in slowly
  in one move (8200 steps), stopping at the wall if it gets there first. While backing only the
  LiDAR watches behind it, and nothing below the LiDAR's height is seen there: keep the parking
  spots clear of low objects. At the destination it stays put until a return is requested.
  The Pi and database remember the last route-confirmed place across shutdowns: Base or
  Collection area while parked, In transit after a route starts. On the app's **Home** tab, the
  trip tracker uses wheel travel to estimate where GARBY is along the route. The bar completes
  when GARBY reports arrival. Home offers **Go to the Collection area** at the Base and
  **Return to Base** at the Collection area, also after a shutdown there (release the stop first).
  After carrying GARBY, set its place in the app's Developer tab under **Where GARBY is**.
- **Emergency stop** stops both controllers and stays latched through reconnects and restarts.
  **Release stop** returns GARBY to idle; it then needs a new Start. **Continue run** (with
  confirmation) instead lets GARBY finish the stopped route from where it stopped, once the
  path is clear. **Reverse to start** (with confirmation) sends GARBY back along the route to
  where it began, for another calibration attempt: it turns around, drives forward (it drives
  out of a parking spot forward as well) and faces its starting direction again. Use either only if GARBY has not been moved by hand; after a
  controller restart they are not available.
- **Route fault.** If a route cannot be completed (for example a turn that cannot finish), GARBY
  stops where it is and sends an SMS. Move it back to its base by hand, then clear the fault with
  the supervised reset described in [`DEPLOYMENT_AND_ACCEPTANCE.md`](DEPLOYMENT_AND_ACCEPTANCE.md).

## Before running on the floor

Follow [`DEPLOYMENT_AND_ACCEPTANCE.md`](DEPLOYMENT_AND_ACCEPTANCE.md). With the wheels lifted,
check wheel direction, the gyro's turn direction, the LiDAR orientation and the sonar sweep;
then calibrate (gyro scale, steps per degree and per centimetre, LiDAR mounting) as described
in [`docs/navigation-2026-11-11.md`](docs/navigation-2026-11-11.md); then run short supervised
legs before the full route. Keep a hardwired emergency stop within reach.

## Verify the software

From the repository root:

```bash
python3 -B tools/verify_project.py --host-only            # all host checks
python3 -B -m unittest discover -s tests/pi -p 'test_*.py' # Pi tests
python3 -B tools/run_firmware_tests.py                     # firmware logic tests
```

`python3 -B tools/verify_project.py` without `--host-only` also builds both ESP32 sketches. To include a separately cloned app, pass
`--mobile-repo <absolute-path-to-Garby-Mobile-App>`; this never copies the app into this repository. No verification command uploads firmware.

## Safety notes

- The LiDAR sits on top of the bin, so it sees what crosses its plane at about chest height.
  It cannot tell a person from an object, and it does not see children, chairs or bins below
  that plane. The low front VL53L1X covers the area ahead at its mounting height.
- The wheels are driven open loop (no encoders): slip is not detected, and stopping distance
  must be measured on the real floor with the real payload.
- Test with someone in charge of the emergency stop until the robot has been accepted on the floor.

## Documentation

- [`SYSTEM_ARCHITECTURE.md`](SYSTEM_ARCHITECTURE.md): protocols, timing, parameters, ownership
- [`DEPLOYMENT_AND_ACCEPTANCE.md`](DEPLOYMENT_AND_ACCEPTANCE.md): flashing, Pi configuration, acceptance tests
- [`RasPi/README.md`](RasPi/README.md): Pi runtime, monitor and environment variables
- [`BLE_CONNECTION_GUIDE.md`](BLE_CONNECTION_GUIDE.md): diagnosing the Pi-to-bridge Bluetooth link
- [`MAIN_EXECUTOR_CODE/PINOUTS.txt`](MAIN_EXECUTOR_CODE/PINOUTS.txt): wiring
- [`docs/`](docs/): design and investigation reports
