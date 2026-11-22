# Danger tab, start at boot, and a check of parking and the A <-> B run — 2026-11-18

Pi build `DANGER-20261118`. App: Danger section on the Controls screen. No firmware change.

## What the owner asked

> Mobile App:
> - Danger TAB: Consist of ShutDown RasPi and Reboot RasPi -> 'sudo systemctl'
> - Move the reset MCU on the danger TAB or anything related.
>
> RasPi:
> - Add a startup function that will start the app on start/startup.
> - Add a function that will process the shutdown/reboot via mobile app.
> - Double check the parking function, as well as the Point A <-> B run.

## Phone: the Danger section

The Controls screen has a third section, **Danger** (amber), beside Controls and Developer:

| Button | Request | What happens |
| --- | --- | --- |
| Reboot Raspberry Pi | `PI_REBOOT` | `sudo -n /usr/bin/systemctl reboot` on the Pi |
| Shut down Raspberry Pi | `PI_SHUTDOWN` | `sudo -n /usr/bin/systemctl poweroff` on the Pi |
| Restart Pi and controllers | `REBOOT` (moved from Controls → System) | unchanged: bridge and executor restart, then the Pi reboots |

Each asks first. The panel above them shows the emergency stop, the controller link, whether
GARBY starts at boot, the robot software and the Pi's last message. The Reboot confirmation
says whether the robot software comes back by itself (the Pi reports `launcher.bootStart`).
Controls → System keeps the software and phone-ID lines and says where restarts went.

When a button is offered is the Pi's rule (`canPowerPi` in the status mirror). The phone only
explains a refusal: "Apply the emergency stop first; the controllers must confirm it",
"Waiting for the controllers to confirm the emergency stop", "The Pi is still finishing the
last action", the Pi's own storage message, or, from older Pi software without the field,
"Update GARBY's robot software...". Unlike every other request it does not need the
controller link: see below.

## Pi: the power requests (`RasPi/pi_power.py`)

- **Gate** (`OperatorControl.pi_power_request`, `can_power_pi`). The emergency stop latched,
  confirmed by the executor while the controllers are connected (the same requirement as the
  coordinated restart). With no controller link nothing reaches the wheels (no path packets
  reach the bridge), so the request is allowed and latches and stores the stop itself; it is
  sent to the executor when the link comes back after the restart. A stop that cannot be stored
  refuses the request.
- **Permission first.** The Pi reads sudo's listing (`sudo -n -l`, in English) for a
  password-free rule, run as root, naming exactly `/usr/bin/systemctl <verb>` (or `ALL`),
  without running anything. Without it the phone gets "not set up" with the one-time command
  instead of an "accepted" that did nothing. (First version asked `sudo -n -l <command>`; once
  the rule was installed that said "allowed" for `halt` and `/bin/true` too, because Ubuntu's
  `%sudo ALL` permits them with a password. A refused command would still only have failed and
  been reported, but the phone would first have heard "accepted".)
- **Order.** Accepted is written to the phone first; `sudo systemctl` runs 2 s later. A lost
  outcome write does not cancel a committed request. While it is committed no other operator
  action (Release, Continue, restart...) is taken; an emergency stop still latches. If the OS
  refuses, the Pi says why ("Pi shutdown failed: ...; STOP remains latched") and the controls
  free up again.
- **Stays latched.** After a reboot or power-on the stop is still on, as after the coordinated
  restart. Release it and start again.
- **Not restarted:** the motor controllers and the bin/gas board. Restart Pi and controllers
  restarts the controllers too.
- **Tests cannot power the Pi off.** `tests/pi/raspi_path.py` sets `GARBY_PI_POWER_DRY_RUN=1`;
  the real `sudo systemctl` and `systemctl --no-ask-password` refuse to run while it is set.
  While writing these tests the earlier `pi_power` bound `subprocess.run` at import, so a test
  that patched it would still have run the real `sudo`; once the rule is installed that would
  have rebooted the Pi mid-test. Both are fixed.

The coordinated restart (`reboot_pi`) now tries the same sudo rule first, then the earlier
`systemctl --no-ask-password reboot` (Pi's own screen or `49-garby-reboot.rules`).

## Pi: start at boot (`RasPi/install_startup.py`)

```bash
sudo python3 RasPi/install_startup.py          # boot service + phone power permission
sudo python3 RasPi/install_startup.py --remove # undo both
```

- The service runs `run_headless.sh run` from this checkout, as the robot account: headless,
  daily log `~/garby-logs/bridge.log`, the phone as monitor and controls. It never starts a
  route. Enabled for the next boot, not started; `sudo systemctl start garby-bridge` starts it now.
- `/etc/default/garby-bridge` is optional now (`EnvironmentFile=-`). The example forced ROS
  Humble; this Pi has Jazzy, which `run_bridge.sh` finds by itself.
- It installs `/etc/sudoers.d/garby-power` (`garby-power.sudoers`, checked by `visudo -cf`,
  mode 440): exactly `systemctl poweroff` and `systemctl reboot` without a password.
  `--no-power` leaves it out.
- A monitor started over `ssh -Y` while the service runs now says so and how to stop it,
  instead of the bare lock error. The service itself, failing on a lock someone else holds,
  does not blame itself (its own cgroup is checked).

The owner ran the installer at 23:2x the same evening. Checked afterwards without sudo:
`systemctl is-enabled garby-bridge` = `enabled` (not started: `inactive` until the next boot),
`sudo -n -l` lists `(root) NOPASSWD: /usr/bin/systemctl poweroff, /usr/bin/systemctl reboot`,
`pi_power.permitted()` is true for both and `boot_start()` true, `garby` is in `video` (from
the next login), and with `GARBY_PI_POWER_DRY_RUN=1` the real `subprocess.run` refuses to run
even `/bin/true`. No power command was run.

## Also in this build: the LiDAR is found without a restart

Owner, the same evening: "there will be a continuous scanning for LiDar if was not connected so
that restart wont be needed". The driver supervisor did retry for ever, but treated a LiDAR that
is not plugged in as a driver failure: the map and phone said "failed", the log had an ERROR on
every attempt, and the wait grew to 30 s, so a restart looked necessary. Now
(`LidarDriverSupervisor`, `RasPi/final_w_serial.py`):

- Not found is "searching", not "failed": one WARNING ("GARBY keeps looking ... no restart
  needed"), "Still looking for the LiDAR (N min)" every 5 minutes, "LiDAR found on ..." when it
  appears. It looks every 2 s: a new or re-plugged serial device is probed at once, a silent one
  again every 30 s as before. Driver failures keep their ERROR and backoff.
- Unplugged while running: the driver is restarted and the search begins at once, instead of
  after the 30 s start grace plus 15 s without scans.
- The map says "No LiDAR found for N s / Plug in its USB cable and power: it starts by itself,
  no restart needed".
- Unchanged: no scans, no motion. The LiDAR is still found by its data, never by port name.

## Parking and the A <-> B run: what was checked

Source checked: `MAIN_EXECUTOR_CODE/pointsRun.ino` (7-step routes), `backIntoPlace` /
`alignRearForParking` / `measureRearPair` in `MAIN_EXECUTOR_CODE.cpp`, `HeadingControl.h`
constants, the Pi's `rear_wall.py` and the spin sweep in `hallway_geometry.py`. The executor
source is byte-identical to the compiled `PARKTURN-20261118` image (hashes in
`artifacts/parking-turns-2026-11-18/VERIFICATION.md`), which is **still not flashed**: the two
floor faults of this afternoon are fixed only in that image.

- **Turns.** With A's wall behind the robot facing "north": A -> B leaves north, turns left
  (west), runs the hallway, turns left (south) and backs north into B. B -> A leaves south,
  turns left (east), runs back, turns left (north) and backs south into A. Both routes turn
  left twice; right turns would send the return the wrong way (the floor fault). Correct.
- **Distances.** Each route leaves its spot by 8,700 steps (~111 cm) and backs into the other
  by 10,100 (~129 cm). The model's loop A -> B -> A ends 10.9 cm closer to A's wall than it
  started. On the floor the pre-run centring puts both hallway runs on the centre line and the
  5 cm wall stop ends a backing that would go further, so that difference ends at the wall
  stop, not in the wall.
- **Parking.** Two agreeing stationary rear-wall scans; corrections up to 15 degrees in 4
  measured passes (the ~100-degree turn leaves ~10 degrees), 1.5 degrees accepted after that,
  retried every 5 s; re-measured after every clearance wait; backing at 2000 steps/s with the
  wall gap watched on every fresh scan (brake 5 cm short; travel since the scan and the braking
  distance are subtracted); lost wall or more than 2 degrees drift brakes and re-measures.
  The rear-wall fit reaches 300 cm and +-20 degrees, so the centre line (about 164 cm from the
  wall) is inside it. The sonar holds nothing while backing (`backingActive`); the
  `movingForward` flag there is telemetry only. Station flags: the return's first two steps and
  its backing into A; the outbound's backing into B is not a station step, as intended.
- **Host checks.** `tools/run_firmware_tests.py` passes, including the A -> B -> A model,
  Continue run, Reverse to start from five stop points and the 5 cm wall stop (6.8 cm in the
  model).

### One case that can still hold the robot at B (not changed; owner's decision)

If the backing into **B** is interrupted in its last ~20 cm (a STOP, or the rear wall not
seen for 0.9 s) and the heading has drifted more than 1 degree, the next pass wants a
correction spin before backing on. The Pi's spin sweep is a 50.4 cm circle (body corner +
8 cm) and the wall is then inside it, so `T=` holds the spin and the robot waits beside its
spot until the operator acts (a hold never ends a route). At A the station rule leaves that
wall out, so A is not affected. A 2-degree turn moves a rear corner about 1 cm, so the spin
itself would be harmless; the sweep cannot know that.

Proposed fix, not made: after the backing has begun, back on without a correction spin when
the drift is within the 2 degrees the backing already tolerates while moving; a larger drift
near the wall keeps holding. That is an executor change and would ride on the pending
`PARKTURN-20261118` upload. It needs the owner's go-ahead because it changes when parking
squares itself.

## Verification

- `python3 -B -m unittest discover -s tests/pi`: 728 tests OK, 52 Tk tests skipped (no display),
  including the new `tests/pi/test_pi_power.py` (21 tests: sudo commands, the gate with and
  without a controller link, the relay order, a lost outcome write, old requests, old robot
  software, the mirror, the runtime path, a failed systemctl, a stopping bridge, the unit, the
  sudo rule, `--output`, and the dry-run guard).
- `tools/run_firmware_tests.py`: PASS (unchanged firmware).
- App: `tools/static_quality_check.py` PASS. Kotlin was **not compiled or unit-tested** here
  (no JDK on this Pi); `OperatorModelsTest` has the new checks. Wire names, the Pi's action
  lists and the example rules' regex were cross-checked by script: no differences.
- `visudo -cf RasPi/garby-power.sudoers`: parsed OK. `systemd-analyze verify` of the generated
  unit: OK.

## Not established

- No sudo rule or service was installed, nothing was rebooted or shut down, and no request was
  sent from a phone. The database rules were not published.
- The app has not been built; an APK from the app repository is needed.
- Whether a Pi 5 shut down by `systemctl poweroff` stays safe to switch off at the robot's
  power switch after 20 s is the usual Pi guidance, not measured on this robot.
