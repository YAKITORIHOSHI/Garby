# Boot start without the LiDAR plugged in — 2026-11-18 (late)

Owner: "why was the shutdown raspi or reboot not active on the mobile app?", then "I want this
to run on start without needing my authorization", "The service only checks for the RasPi
uptime itself".

## What was wrong

- The phone's Reboot / Shut down are answered only by the running GARBY bridge. None had run
  since 16:17 (`PHONEDEV-20261118`, before the Danger tab, no `canPowerPi`), so the app showed
  "update the robot software" and later "GARBY's Pi is not reporting".
- The boot service was installed at 23:23, after the 22:42 boot; the installer enables it for
  the next boot and does not start it.
- Started by hand (`sudo systemctl start garby-bridge`), it failed: its `ExecStartPre`
  (`run_bridge.sh --check-runtime`) failed with `Preflight failed: LiDAR, Sensor board`.
  With nothing plugged in it would never have started, at boot or later, and the Danger tab
  stays grey exactly when hardware is missing. `run_headless.sh start` had the same check.
  A bridge started with plain `bash RasPi/run_bridge.sh` skips that check and was not affected.

## Change (Pi only, `RasPi/check_runtime.py`)

- The LiDAR, the sensor board, an explicit `GARBY_LIDAR_PORT`/`GARBY_SENSOR_SERIAL_PORT` path
  that does not exist yet, and an unpowered Bluetooth adapter are `WAIT` lines: they never fail
  the preflight. The running bridge looks for each of them (LiDAR every 2 s, sensor serial with
  backoff, BLE discovery retries).
- Still failures: Python packages, the YDLIDAR ROS package, malformed BLE UUIDs, an explicit
  device that exists but cannot be opened, LiDAR and sensor on one port, `--require-firebase`.
- `--require-devices` restores the strict device check for a bench run.
- Motion is unchanged: without fresh scans the bridge holds STOP (fail-closed).

The installed unit did not need changing; it re-runs the script on every 10 s retry and
started GARBY at 23:59:00. Evidence: `artifacts/boot-start-without-devices-2026-11-18/VERIFICATION.md`.

## Using it

- GARBY now runs at every boot without anyone logging in or typing a password.
- While the service runs, the phone is the monitor. A second bridge started by hand (the
  desktop monitor window) cannot take the runtime lock and exits; stop the service first with
  `sudo systemctl stop garby-bridge` (asks for the password) and start it again afterwards.
- Danger tab: with the controllers not connected, Reboot / Shut down are available at once;
  with them connected, press the emergency stop first (unchanged rule).

MCU upload requirement: **None**. Earlier firmware still awaiting upload: **Executor only**
(`PARKTURN-20261118`).
