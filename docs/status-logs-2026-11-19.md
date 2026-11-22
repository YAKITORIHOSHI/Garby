# LiDAR plug-in, general status and phone logs — 2026-11-19

## What the owner asked

1. After rebooting the Pi: "please check if the run start was already working".
2. "When lidar usb/port were missing please make sure that a thread on a poll will still
   watch or monitor the USB port waiting for the lidar connection so restart won't be needed."
3. "Regardless of it was missing the lidar, app should start, why? so that raspi can report on
   mobile app that there was something missing, on Activity TAB please add a section at the
   bottom for the general status with breakdown: RasPi - LiDar - Level and Gas Sensor; MCU -
   Sim Module - MPU - Motor Drivers - Load Cell ... and remove the others that may cause
   redundancy."
4. "If headless mode, could we move the logs to the mobile app? Add a logs tab on the app -
   please make sure the map tab was on the center -> TAB TAB MAP TAB TAB".

## 1. Boot start after the reboot (checked, nothing changed)

- 00:04:06 the phone's Danger tab asked for a shutdown; `sudo systemctl poweroff` ran at
  00:04:08. The Pi was powered on again at 00:04:41.
- 00:05:05 `garby-bridge.service` started GARBY `DANGER-20261118` by itself: preflight PASS with
  the LiDAR and sensor board as `WAIT`; cloud Connected, `canPowerPi: true`, no ERROR line,
  39 °C, 5.12 V.
- No USB device at all (no LiDAR, no sensor board) and no GarbyESP32 advert, so the Developer
  tests and RunStart stayed blocked ("Robot not connected. Wait for the Bluetooth link."). The
  boards' firmware could not be read. RunStart needs only the Bluetooth link, not the LiDAR.

## 2. Waiting for the LiDAR without a restart

The supervisor thread (`LidarDriverSupervisor`, 2026-11-18) already looks every 2 s and starts
the driver when a port streams LiDAR packets. A hot-plug simulation (real supervisor thread,
real `PortDetector`, real pyserial reads from a pty; only the ROS launch and USB listing faked,
`artifacts/status-logs-2026-11-19/hotplug_sim.py`) measured:

| Case | Before | After |
|---|---|---|
| absent 6 s, then plugged in streaming | 0.0 s | 0.0 s |
| unplugged while running, re-plugged 5 s later | 0.1 s | 0.1 s |
| plugged in silent (spinning up), streams 3 s later | **32.3 s** | **4.3 s** |

The slow case was the 30 s quiet period for a silent port (it protects boards whose control
lines pulse when the port is opened). Now a device that has just appeared (a re-plug is a new
device) is retried every 3 s for its first 20 s, then every 30 s (`FRESH_DEVICE_S`,
`FRESH_RETRY_S` in `RasPi/port_detection.py`). A LiDAR whose USB adapter was already enumerated
and that is powered much later still waits up to 30 s.

## 3. General status on the Activity tab

- Pi: `RasPi/part_status.py` decides each part's state (`ok`, `caution`, `fault`, `unknown`) and
  words; the operator mirror carries them as `parts`. The app only shows them.
- RasPi: LiDAR (supervisor phase + fresh scans: "Not connected: plug in its USB cable and
  power; it starts by itself, no restart needed"), level and gas sensor (link + which of
  level/MQ-4/MQ-137/MQ-135 has no valid reading).
- MCU, known only through the Bluetooth link (down: all unknown):
  - SIM module and load cell from the new executor line `[PARTS SIM=R|N|X|? MOT=0|1 LOAD=0|1]`,
    sent in every status reply (about every 5 s).
  - MPU from `[TEST DATA:M=..]` (heading reaching the executor) and the S3's
    `[BRIDGE MPU VALID|INVALID]` / `[BRIDGE DIAG .. mpu=<problem>/..]` (named: no MPU on I2C,
    bus did not start, settings refused).
  - Motor drivers from `MOT` (both step outputs created), or `[MOTION:MOTORS_UNAVAILABLE]` from
    an older executor. No driver feedback is wired, so "ready" is not proof that a wheel turns.
  - An executor older than `STATUS-20261119` shows SIM and load cell as "Not reported", never as
    broken.
- Removed as duplicates from Home's System section: Robot link, LiDAR, Sensor board. Home keeps
  Pi heartbeat, Cloud, Phone internet, Pi temperature and Pi power. The Activity tab's
  "Before sending" checks stay: they explain why Send back is disabled.

## 4. Logs tab, map in the centre

- Tabs: Home · Controls · **Map** · Activity · Logs.
- The Pi keeps its log buffer in headless runs too. While the Logs tab renews a lease in
  `devices/<id>/commands/logs` (every 20 s; the Pi drops it after 45 s), `cloud_control.LogPublisher`
  writes the newest 200 lines to `devices/<id>/logs/lines/<seq % 200>` = `{seq, level, text}`:
  every slot on a new lease, then only new lines, at most every 2 s. Only fixed slot paths are
  written, so a cloud outage cannot build an unbounded backlog, and the coalescing writer never
  holds a parent and child path at once.
- The tab shows All / Warnings / Errors, follows new lines unless scrolled up, and says when the
  Pi is not reporting or the phone is not an operator. Rules: `commands/logs` writable by
  operators (like the map lease), `logs` readable by operators only.

## Upload and deployment

- **MCU upload requirement: Executor only** (`STATUS-20261119`: the `[PARTS ...]` line). The S3
  bridge forwards it unchanged; no bridge change. `PARKTURN-20261118` (Executor only) was also
  never flashed; this build includes it.
- Pi: deploy `RasPi/` (`STATUS-20261119`). The boot service picks it up at its next start.
- App: new APK (Kotlin not built on this Pi: no Android SDK). Publish the `logs` rules.

## Verification

See `artifacts/status-logs-2026-11-19/CHECKS.md`. Not physically tested: no LiDAR, sensor board
or controller was connected during this work. A real LiDAR plug-in, a real `[PARTS]` report and
the phone screens remain to be seen on the robot.
