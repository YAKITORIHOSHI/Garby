# Pi heat, throttling and resets — 2026-11-18

Pi build `DANGER-20261118` (the same deploy as the Danger tab). No firmware change.

> "when I test everything earlier, the raspi experiencing throttling that cause overheats not
> working fine the ends up resetting it everytime. Could you please optimize it further"

## What this Pi's own records say (read 2026-11-18, 23:00)

- **Boots.** 12 boots since 2026-11-17 17:15. Eleven ended with an ordinary `poweroff` or
  `reboot` (the shell history has `sudo shutdown -h now` and `sudo reboot`). One ended
  abruptly: boot -8 at **14:05:55**, about 5 minutes after it started, during ordinary desktop
  activity, with no shutdown sequence and no warning before it. That is what a cut or
  collapsing supply looks like; heat on a Pi 5 throttles the clock first and shuts down in
  order at 110 C, it does not reset.
- **Kernel.** No "Undervoltage detected", over-current or thermal message in any of the 12
  boots. The Pi 5's critical trip is 110 C; its fan steps are 50/60/67.5/75 C.
- **Load.** sysstat's 10-minute CPU averages (all four cores): 3.05 % during the 16:04-16:17
  floor run, at most 14.3 % all day (17:40, a firmware build on this Pi), mostly under 2 %. The
  Pi software alone measured 0.5-1 % of one core on 2026-11-15 and about 6 ms per scan.
- **Cooling.** The fan is fitted and turning (1,819-1,843 rpm on its first step). Tonight's
  test runs took the Pi to about 51 C.
- **No record of the floor run.** It ran headless (`PHONEDEV-20261118`, started 16:04:53) and
  left only its status file: started without a display and without `--log-dir`, the bridge
  wrote no log file. And started by hand, the bridge cannot read the firmware's throttle bits
  at all (`/dev/vcio` belongs to the `video` group, which `garby` is not in); only the
  under-voltage alarm.

So nothing on record shows the Pi software overheating the Pi, and the one reset looks like
power. Without a log of the run that throttled, neither can be proved. The changes below make
the next one leave that proof.

## Changes

- **Every headless run keeps its daily log** (`~/garby-logs/bridge.log`, 14 days), however it
  is started (`run_bridge.sh` with no display, `--headless`, the boot service).
- **A health line every minute** (`RasPi/pi_health_log.py`), and at once on heat or a new
  throttle state:
  `Pi health: 52.3 C, CPU 1500 MHz, fan 1819 rpm, load 0.42, input 5.08 V, throttling: none`.
  A WARNING when the Pi reaches 70, 75, 80 or 85 C (again after cooling 2 C below a step),
  when a throttle bit is set now, or when the throttle state becomes unreadable; "Pi cooled
  down" below 68 C. The input voltage is the Pi 5's own 5 V reading (`vcgencmd pmic_read_adc
  EXT5V_V`), so the last lines before a reset say whether the supply sagged or the Pi was hot.
  Telemetry only: no motion rule uses it.
- **`install_startup.py` adds the robot account to `video`** (`--no-video` to skip), as the
  boot service already has, so a monitor started by hand also logs throttle bits and the
  input voltage.
- **Builds and test runs on this Pi yield to GARBY**: `tools/verify_project.py` and
  `tools/run_firmware_tests.py` run at nice 10, and each ESP32 build uses two cores
  (`GARBY_BUILD_JOBS`, default 2; 0 = all). A full check heats the Pi less and cannot starve a
  running bridge.
- The bench-isolation recipe in the maintenance skill now sends its log to `/tmp/bench-logs`.

What was not changed: perception, scan rate and every motion gate. Shedding GARBY's own work
when hot would save little (it is a small load) and the scans are safety evidence.

## What to do

1. Once: `sudo python3 RasPi/install_startup.py` (boot service, power permission, `video`).
2. After the next throttle or reset: `grep -E "Pi (health|hot|throttle|cooled)" ~/garby-logs/bridge.log | tail -20`.
   "input" falling well below 5 V, or `undervoltage` in throttling, points at the supply;
   70-85 C with "throttled"/"soft-temp-limit" at heat.
3. A Pi 5 wants a 5 V / 5 A supply. If it is fed from the robot's 5 V buck, measure 5 V at the
   Pi while the wheels drive.
4. Do not build firmware, run the full checks or other heavy work on the robot's Pi while it
   drives: those were the largest loads on record today.

## Verification

- `tests/pi/test_pi_health_log.py` (8 tests: start line and minute period, heat steps and
  re-arming, throttle and supply changes, fan/clock/voltage readers, the headless log file,
  the minute line in the runtime, the `video` group step); `test_runtime`'s throttle-log test
  now expects the start line too. Full Pi suite and host checks: see
  `artifacts/danger-tab-2026-11-18/VERIFICATION.md`.

## Not established

- What the Pi's temperature, clock and input voltage were during today's runs: no record
  exists. Nothing was installed; the `video` group change needs the installer (sudo).
- Whether the 14:05:55 reset was the supply: consistent with it, not proven.
