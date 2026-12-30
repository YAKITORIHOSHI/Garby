# Start-up and power-pull safety — 2026-11-27

Owner, 2026-11-27: "I nead you to investigate and do a optimization for the preparation and
startup for each one of every components for safety measures. If I miss something such as
logging or any cause of the power pull just do it for me, provide safety measures and all.
Maintenance and Optimization." Earlier the same day the owner's notes on USB over-current and
undervoltage were diagnosed from the logs only (no code change then). That diagnosis is
recorded here too, because it is the main "power pull" evidence.

Build `STARTUP-20261127` on the Pi and the executor. The S3 bridge is unchanged. Checks and
hashes: [artifacts/startup-safety-2026-11-27/VERIFICATION.md](../artifacts/startup-safety-2026-11-27/VERIFICATION.md).

## What the evidence showed, part by part

### Raspberry Pi and its supply

- **USB over-current (Nov 23-27).** The journal holds 7,472 over-current lines, 98% of them in
  five storms. Every trip flags all four root ports at once: the Pi 5 has one current limit
  for all USB ports together, 600 mA, or 1.6 A from a 5 V/5 A USB-PD supply. Trips needed
  both the CH340 sensor board on USB (first opened Nov 23 14:15) and the weaker supply (input
  4.81-5.05 V in the bridge's `Pi health` lines). With the LiDAR alone on that supply there
  were none. With both on the 5.10-5.14 V supply there were none either. The trips came 3.4-3.9 s
  after USB power-up, before any software touched the ports, and at every LiDAR driver start,
  about 30 ms after the driver opened its port. Both adapters dropped, the driver exited about
  14 s later, and the bridge restarted it 2 s after that, which tripped the limit again: 3-4
  rounds per boot until a reboot. **GARBY's own log never mentioned a trip**: they were only
  in the kernel journal. The current boot reads a 5 V/5 A USB-PD supply (`max_current` 5000,
  `usb_max_current_enable=1`), `throttled=0x0` and no over-current.
- **No clock battery.** At power-on the Pi 5's RTC reads 1970 (`rpi-rtc: setting system clock
  to 1970-01-01`). systemd-timesyncd restores the time it last saved, often the last
  shutdown, and a time server sets the real time later. In the boot of 16:57 GARBY started at
  "16:57:18". The clock jumped to 18:06:12 a few seconds later (`Initial clock synchronization
  to Fri 2026-11-27 18:06:12`): the Pi had been off for about 69 minutes. Before the jump:
  - Google refused the cloud key: `invalid_grant: Invalid JWT: Token must be a short-lived
    token (60 minutes) and in a reasonable timeframe. Check your iat and exp values`. The
    phone bridge logged a 30-line ERROR traceback, and `Firebase write failed` followed;
  - a phone request's age is the Pi's clock minus its `requestedAt`. With the clock D seconds
    slow, the Pi accepted a request whose real age lay within D-5..D+20 s (Release, Continue,
    Reverse, Developer), D-5..D+30 s (Go) or D-30..D+120 s (Return to Base). Fresh requests
    looked like ones from the future and were refused. **After a short power cut, though, a Go or
    a Return tapped while GARBY was off could pass as fresh and start a run minutes after the
    tap.** `artifacts/.../evidence/baseline_behaviour.txt` shows the unchanged phone loop
    carrying out such a Release.
  - At the jump itself the scans in flight, stamped with the old clock, were dropped as old.
    The bridge logged `[ERROR] LiDAR stream stale for > 0.8 s; issuing fail-closed STOP` at
    18:06:12. The STOP was right. The ERROR was not: this was a clock change, not a sensor
    fault.
- **A power cut leaves no last line.** The log simply stops. The next boot's journal says only
  that it was not closed cleanly (the 16:44:41 power-off on Nov 27). Nothing said whether
  GARBY had been running, or what the supply read just before.

### LiDAR (YDLIDAR X3, CP2102 adapter)

- Its driver start was the moment the shared USB limit tripped on the weaker supply. The
  kernel raises DTR and RTS on every port open. With `support_motor_dtr:=false` the SDK clears
  DTR only in `startMotor()` (`YDlidarDriver::startMotor`), so the line is asserted between the
  open and that call. If the X3 adapter wires DTR to its motor control (the X2 datasheet: 0 V
  = full motor speed, 300-500 mA at start-up), the open briefly speeds the motor up. That is
  the likeliest mechanism, but it is **not verified**: nothing records the X3 adapter's wiring.
- Restart policy: 2 s, then 4, 8, 16 and 30 s, whatever ended the driver, a USB trip included.

### Sensor board (CH340, MQ-4/MQ-135/MQ-137 and the bin ultrasonic)

- It takes its power from the Pi's USB, so **every Pi start and every USB trip cold-starts the
  MQ heaters**. MQ sensors read high until their heaters are warm (their datasheets ask for a
  preheat before readings are used). The Pi counted gas toward the threshold from the third
  reading after the port opened. Since `BUZZER-20261125`, that reading sounds the gas alarm
  and, idle at the Base, starts the automatic run (`baseline_behaviour.txt`: `GAS=1` 11 s
  after the port opened).
- Each port open resets the board: its boot banner (`>>> TRIG PIN: 9`, `>>> MQ4 PIN: 14`)
  follows every `Opened sensor serial` line. That is harmless.
- At 16:57:26, 5 s after the port opened, the bin level read 2.0 cm and the threshold was
  reached. Whether something really stood 2 cm from the sensor on the bench is not known.

### S3 bridge (BLE, MPU)

- It reports `reset=` and `up_s=` in `[BRIDGE DIAG ..]` at every link. It runs
  `RUNSTART-20261123`, its source's ID. Earlier brownouts (Nov 4, `reset=BROWNOUT`) reached the
  log only as raw lines.
- The MPU calibrates for 2 s after boot and retries if the chassis moves. The executor's servo
  centres about 0.45 s after power-on. No change was needed there.

### Executor (motors, servo, sonar, buzzer, load cell, Air780E)

- **Its firmware ID and reset reason never reached the Pi.** It printed
  `[EXECUTOR BUILD:..]` on its USB console only, which nothing reads on the robot. The log
  could not say whether it had been flashed, nor show that it had restarted after a brownout.
- **The scale's zero came from unsettled data.** The worker powers the HX711 down and up, then
  averaged the first five conversions as the zero. The HX711 needs 400 ms to settle after
  power-up at 10 samples/s (its datasheet: four conversion periods), so most of the zero was
  read before the output settled. A host test with 400 ms of unsettled counts put the zero at
  50 000 instead of 200 000: the empty bin weighed 1.5 kg. On the Nov 27 bench the scale reported
  a power-on zero of 171832 while it later read 112501-160090, and "about 2.2 kg heavier than
  before". That fits an unsettled zero, but is not proven to be it.
- **STEP inputs floated for about 0.35 s at boot.** The drivers have no enable line in this
  design, and the pins stayed inputs until FastAccelStepper took them after the UARTs and a
  250 ms delay. No unintended steps have been reported.
- The Air780E's power key is pulsed only after about 4.5 s of AT probing, well after the other
  boot loads, so the boot loads are already staggered. No change.

### The automatic run right after power-on

`BUZZER-20261125` starts the outbound route at IDLE at the Base when a threshold is reached,
after the 4 s alarm. Right after power-on someone is usually beside GARBY, and on the leaving
straight only moving objects, or something within 25 cm ahead of the front edge, hold it. A
cold gas reading, a still-settling scale or a bench object at the bin sensor could start it
seconds after the controllers connected.

## What changed

### Raspberry Pi (`RasPi/`)

1. **USB power trips are in GARBY's log** (`power_watch.py`). At start: one line with the
   supply the firmware negotiated, the shared USB limit and the input voltage, plus a warning
   when the firmware flagged an over-current at power-up or the kernel has already counted
   trips in this boot. Every 5 s the per-port `over_current_count` counters are read. A trip
   gives one WARNING naming the ports, the count and what to do: give the LiDAR and the
   sensor board's heaters their own 5 V supply with a common ground, or use a 5 V/5 A USB-PD
   supply. The minute health line adds `USB power trips since start: N`.
2. **The LiDAR driver waits after a trip.** When a trip falls inside the driver's start or
   run, its restart waits 30 s instead of 2 s, doubling for each further trip within 10 minutes,
   up to 120 s. The supply then recovers, and the sensor board keeps its power. It still
   starts by itself (the Nov 18 rule: no restart needed). An unplugged LiDAR is searched for
   as before.
3. **A run that ended without its shutdown is reported** (`run_record.py`,
   `~/.local/state/garby/run-record.json`, written atomically). Each run records when it
   started and the boot id, and once a minute what it last saw: input voltage, throttling, USB
   trips and robot state. An orderly stop closes the record. At the next start, an unclosed
   record from another boot gives *"The Pi lost power or reset while GARBY was running ... Last
   seen: input 4.86 V ..."*. One from the same boot gives *"... killed or crashed, and the boot
   service started it again"*.
4. **The clock** (`clock_state.py`):
   - the cloud connection waits for the network time, at most 90 s, so the key is not refused
     at boot. The robot itself never waits for the cloud;
   - **phone requests other than the emergency stop wait for the network time.** Go, Return to
     Base, Release, Continue, Reverse, the read-only toggles, Developer requests and the Pi's
     power requests stay pending and unjudged until a time server has set the clock. They are
     then judged by their real age, and a stale one is refused. The emergency stop is carried
     out at once, as before. If the time is still not set after 120 s, a WARNING says that
     phone requests are not carried out and why. Set `GARBY_REQUIRE_NETWORK_TIME=0` where no
     time server can be reached and the clock is known to be right. The phone's held arrows
     needed no change: their lease must start and expire within a few seconds of the Pi's clock,
     so a wrong clock already refuses them;
   - a clock step is logged once (*"The system clock was set +1 h 8 min 54 s ... Log times before
     this line are off by that much"*);
   - scans dropped across a clock step are logged at INFO, with the fail-closed STOP unchanged.
5. **Gas sensors warm up first.** Gas counts toward the threshold 180 s after the Pi opens the
   sensor board's port (`GAS_WARMUP_S`, `GARBY_GAS_WARMUP_S`, 0 disables). The readings are
   still shown and published meanwhile. The bin level counts at once. The log says when the
   warm-up starts and ends.
6. **No automatic run in the first minute after a start.** For 60 s after the Pi starts, or
   after the executor reports `[MCU READY]` (a controller restart), the Pi does not offer the
   automatic run (`AUTO=0`). The threshold alarm still sounds at once, and the log and the
   phone say *"GARBY has just started: an automatic run waits 60 s after start-up, so whoever
   switched it on can step away."* A Go from the phone or the monitor is not held.
   `GARBY_AUTO_START_HOLD_S` sets the time, and 0 removes the hold.
7. **A start-up checklist** (`startup_report.py`). The first time each part is ready (LiDAR scans,
   sensor board, controllers, S3 gyro heading, network time, cloud), it is logged with the
   seconds since start. After 90 s a summary names what is still missing, and once everything is
   ready one line says so. The same module checks the firmware the boards report against the
   builds this `RasPi/` was made with (`EXPECTED_BRIDGE_BUILD`, `EXPECTED_EXECUTOR_BUILD`, kept
   equal to the sketches' IDs by a test). A mismatch gives *"Upload the whole ... sketch"*, and
   an executor older than this change gives *"has not reported its firmware"*. A restart after a
   brownout, a crash or a watchdog is named once per controller boot, with what to check. The
   status file and `bash RasPi/run_headless.sh status` show the firmware IDs.
8. **Preflight** (`check_runtime.py`, the boot service's `ExecStartPre`) adds ADVISE lines for
   the 600 mA USB limit, trips earlier in this boot and an unset clock. None of them fails the
   start.

### Executor (`MAIN_EXECUTOR_CODE`)

1. `[EXECUTOR BOOT:FW=STARTUP-20261127:RESET=<POWERON|BROWNOUT|PANIC|..>:UP_S=<s>]` when a
   Bluetooth session starts, and once more with a status reply 5 s later in case the first
   was lost in the connection burst. The S3 forwards it unchanged. Older Pi software ignores it.
2. The HX711 is read but not used for 500 ms after power-up (`LOAD_POWER_UP_SETTLE_MS`).
   Neither the zero nor a weight comes from unsettled data.
3. Both STEP pins are driven low as the first statement of `setup()`. FastAccelStepper does
   the same itself later, so this only shortens the floating window.

### S3 bridge

Unchanged. The board already runs its source's `RUNSTART-20261123`.

## What only hardware can fix (owner)

1. **USB power.** Keep the 5 V/5 A USB-PD supply, or power the LiDAR and the sensor board's
   heaters from the robot's 5 V buck (common ground) and leave only the data lines on the
   Pi's USB. Do not just set `usb_max_current_enable=1` on the weaker supply: at 4.81 V it already
   raised undervoltage alarms, so the fault would move to the Pi itself. On the robot supply,
   first run `vcgencmd get_config usb_max_current_enable` and
   `od -An -tu4 --endian=big /proc/device-tree/chosen/power/max_current` (5000: 1.6 A for USB;
   less: 600 mA). GARBY now logs both at every start.
2. **The clock battery.** The Pi 5 has a battery connector for its RTC (J5, BAT). With the
   official rechargeable RTC battery fitted (and its charging enabled in `config.txt`, as the
   Raspberry Pi documentation describes), the clock survives power-off and phone requests no
   longer wait for a time server after a start.
3. **Executor supply.** Earlier reports measured nothing at the S3 or the executor under motor
   load (`docs/s3-standalone-power-2026-10-30.md`). The new boot line now says when either
   restarted after a brownout. Measure the 5 V at both boards while the motors start, and give
   the S3 its own short branch from the buck if it browns out.
4. **STEP lines.** External pull-downs on STEP (and a driver enable line, if the drivers have
   one) would hold the inputs during the ROM bootloader, which software cannot reach.

## After deploying

- **Pi:** the boot service runs from this tree (`/home/garby/SharedGarby/.../RasPi`), so the
  change takes effect at its next start: a Pi reboot, or `sudo systemctl restart garby-bridge`.
  Nothing restarted it here.
- **MCU upload: Executor only** (whole `MAIN_EXECUTOR_CODE` sketch, build `STARTUP-20261127`; it
  contains `BUZZER-20261125`). The BLE bridge needs no upload.
- The robot's executor already runs `BUZZER-20261125`: the Nov 27 log has its `[LOAD RAW=..]`
  scale lines (`Scale: ...`), which only that build sends. So the threshold alarm and the
  automatic run are live now. At 16:57 the bin level read 2.0 cm ("bin full") 5 s after the
  sensor board connected. At the Base with the stop released, that alone starts a run once the
  60 s start-up hold ends. Check the bin sensor, and test with the wheels lifted or the stop
  latched.
- What the log should show after the restart: `Pi supply: ...`; `Start-up: LiDAR scans ready
  after N s` and the other parts; `Start-up complete`, or the summary after 90 s; the gas
  warm-up start and end; `The system clock was set ...` when a time server answers; and, until
  the executor is flashed, `The executor has not reported its firmware ... Upload the whole
  MAIN_EXECUTOR_CODE sketch`. After flashing: `Executor firmware STARTUP-20261127 (last start:
  POWERON, up N s)`.
- Bench checks (wheels lifted): with a threshold reached at the Base, the alarm sounds at once
  and the automatic run waits 60 s after power-on. Cut the Pi's power once while GARBY runs
  and power it on again: the log names the lost run. A phone Go sent while the Pi is booting
  stays pending until the clock is set, and is then refused as expired if it was old.
