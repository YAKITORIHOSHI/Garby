# Threshold buzzer and automatic run — 2026-11-25 (finished 2026-11-27)

Owner, 2026-11-25: "I don't hear a buzzer sound when a certain threshold of load cell, gas,
or bin level has reached. Please do a rundown pms and fix everything from here and out."
Earlier the same afternoon, to Codex (15:05): "when load cell reach the weight on the code
which was 4kg it should bypass release stop and all and run all by itself - that is why this
is an automation, same goes for gas and bin level". The phone's cloud reconnect after the
screen was off was diagnosed by reading only: the owner asked for no app compile.

The work began on Nov 25 in a work copy under `/tmp`. The Pi was switched off before the
work was copied into the tree, and the copy was lost. On Nov 27 every recorded edit was
replayed from the session transcript onto the unchanged tree (its hashes matched
`artifacts/threshold-buzzer-2026-11-25/before/source.sha256`), and every check was run again.

## What was wrong

1. **No alarm existed.** The executor's buzzer knew four patterns (driving, held, low
   power, silent) and one ready chirp. No code sounded it for a threshold. A host test that
   runs the real buzzer task and watches GPIO25 measured 0 ms HIGH for 4.3 kg with the stop
   on, 4.3 kg idle away from Base, a 38 cm bin level with the stop on, and gas idle
   (`proof/test_buzzer_before.cpp` in the artifact).
2. **Bin and gas never reached the executor unless a run was allowed.** The Pi sent
   `SENSOR:US=999|AUTO=0` whenever GARBY could not start, so the executor heard no bin
   level or gas evidence with the stop on, away from Base or on the way.
3. **Release still needed a Start.** Codex's `DISPOSAL-20261125` kept "Release leaves GARBY
   idle until a deliberate Start". On the floor log the owner pressed Release at 15:03:52 and
   Start at 15:03:59. With 4.3 kg on the scale at Base and every gate open after Release, the
   unchanged executor stayed IDLE for 12 s (`manual start required=1`).
4. **A phone shutdown kept the stop on through the next power-on.** The Danger tab's shut
   down needed the emergency stop latched, and the Pi re-latches its stored stop at start-up.
   After every phone shutdown nothing could start by itself until someone pressed Release.
5. **The scale.** It takes whatever stands on it at power-on as 0 kg, so trash in the bin
   at boot is never counted. A reading a little below that zero (the frame does not settle
   back exactly) showed as "no data". An HX711 line that repeats one value was weighed as a
   real 0 kg.
6. **The bin level.** At 15:38 on Nov 25 the database showed gas readings (52-53) but the
   level at its 999 "no reading" value. Nothing said whether the sensor board sent no
   `ULTRASONIC` line or one that could not be used. A missed echo also restarted the
   three-echo confirmation, although the owner noted on Nov 23 that "no data" means the trash
   is too close.

## What changed

### Executor (`MAIN_EXECUTOR_CODE`, build `BUZZER-20261125`)

- **Threshold alarm, in every state, the emergency stop included:** 10 beeps, 250 ms on and
  150 ms off (4 s), within 0.4 s of the weight being reached. It needs no Pi and no Bluetooth
  for the weight. Bin level and gas come from the Pi's `SENSOR` frame. While a threshold stays
  reached and GARBY is idle, three short beeps repeat every 20 s. No reminders sound while
  driving, parked at the Collection area or in a Developer test. A more important sound is
  never cut short by a lesser one.
- **Two short beeps at power-on** prove the buzzer and its wire (GPIO25, active high).
- **Hysteresis.** The weight alarm ends below 3.85 kg (`LOAD_RELEASE_KG`) after 3 s.
  Evidence that stops arriving ends it after 15 s. A weight resting on 4 kg does not switch it
  on and off.
- **Automatic run without Release+Start.** After a confirmed Release GARBY stands at IDLE. A
  reached threshold then starts the outbound route by itself, with no Start, when all of
  these hold: the Pi offers it (`AUTO=1`: remembered Base, IDLE, controllers ready, no pending
  command), the offer is under 2 s old, the heading is valid, the motors are ready and the
  threshold evidence is still arriving. First the whole 4 s alarm sounds as the warning, with
  every gate still open at its end. Then the ordinary route runs behind all its motion gates
  (fresh GO for every segment, LiDAR, sonar on the long hallway, MPU).
- **What still stops it.** A **latched emergency stop** is the one thing a threshold cannot
  undo: GO, the Pi's offer and all three thresholds together cannot release it. Pressed
  during the warning, the stop cancels the run, and the next attempt sounds the whole
  warning again. After a Developer test or arrow that moved the wheels, GARBY may no longer
  stand at the Base: no threshold starts it until Go, Return to Base or "set place to Base"
  (`ARM=1`). After "Reverse to start" the same full bin does not set it off again until the
  bin is emptied, Go is pressed or the place is set to Base.
- **Lines for the Pi:** `[AUTO ALARM:WEIGHT+BIN+GAS|NONE]`, `[AUTO WAIT:<reason>]`,
  `[AUTO START]`, and `[LOAD RAW=.. ZERO=.. KG=.. STATE=OK|ZEROING|SATURATED|STUCK|NEGATIVE|HEAVY|NO_CONVERTER]`
  when the scale changes and once per Bluetooth session. A status reply repeats the alarm.
- **Scale:** up to 0.30 kg below the power-on zero reads 0 kg (`LOAD_ZERO_BAND_KG`). 30
  identical conversions (about 3 s) are a dead line, not a weight. A zero read from a dead
  line is measured again once the line lives.

### Pi (`RasPi/`, build `BUZZER-20261125`)

- The `SENSOR` frame carries bin level and gas in every state:
  `SENSOR:US=<cm|999>|AUTO=<0|1>[|GAS=1][|ARM=1]`. `AUTO=1` alone is the idle-at-Base offer.
  `ARM=1` is sent for 5 s after the place is set to Base by hand.
- Bin full from three echoes at 40 cm or nearer until three beyond 45 cm. A missed echo no
  longer restarts the confirmation, and after a full level a report without an echo (999)
  still counts as full for up to 10 min. A board that goes silent ends it. Gas stays high
  until the readings fall 10% below the thresholds that raised it.
- `RasPi/bin_alerts.py` turns the executor's lines into plain log lines for the Logs tab
  ("Buzzer alarm: weight threshold reached (4.31 kg)", "Automatic run waits: the emergency
  stop is on…", "Scale: …"). It adds a Controls message and an `automation` object
  (`alarm`, `waiting`, `scale`) to the operator mirror. The app does not read that object
  yet. The Pi keeps the last power-on zeros (`~/.local/state/garby/scale-zero.json`,
  `GARBY_SCALE_ZERO_FILE`) and warns when the scale was switched on about 0.5 kg or more
  heavier than before.
- `SensorLineMonitor` (`bridge_core.py`) logs a sensor-board line that cannot be used, or a
  sensor whose line stops while the others arrive. The Activity tab's sensor board then says
  which.
- **Danger tab without the emergency stop when parked.** Shut down and Reboot Pi are allowed
  when the controllers' own fresh report says IDLE or parked at the destination with the stop
  released. A latched stop stays latched. With the link down, the stop is latched only when
  GARBY was last seen on its way. A Pi that finds a running route at start-up still latches
  the stop, as before.

### Not changed

- BLE bridge (`BLE_Receiver-Final`): it relays the `SENSOR` frame and the executor's lines
  unchanged. The integration test runs both through the real bridge source.
- Android app: no source change and no build (owner's request).

## Phone: cloud lost after the screen was off (read-only findings, for later)

No phone log was available, so these are likely causes to confirm with `adb logcat`
(tags `GarbyRTDB`, `NetworkConnectivity`, `GarbyAlerts`) before changing anything:

1. **The shared cloud-connection stream can stop for good.** `GarbyRealtimeDb.connectionState`
   is one `shareIn(WhileSubscribed(0))` stream (`realtime/GarbyRealtimeDb.kt`,
   `observeConnectionState`). After 8 transient failures (`retryTransientWithJitter`) or one
   other failure, `.catch` emits `Disconnected` and the stream ends. A shared stream restarts
   only when its subscriber count falls to zero and rises again. `RobotAlertWatcher` subscribes
   for the app process's whole life (`notifications/RobotAlertWatcher.kt`, started in
   `GarbyApplication`), so the count never falls to zero. The dashboard, Controls and Return
   screens then keep showing "not connected" until the app is closed. Fix: let the connection
   stream retry indefinitely with a capped delay instead of ending (as `RobotAlertWatcher`'s own
   `retrying` does), or restart it on foreground.
2. **No reconnect kick on wake.** Nothing calls `FirebaseDatabase.goOffline()/goOnline()` when
   the app returns to the foreground or Android reports a validated network again. After a
   long screen-off the SDK reconnects on its own back-off schedule. Calling `goOnline()`
   after `goOffline()` from a `ProcessLifecycleOwner` `ON_START` observer, and from
   `NetworkConnectivityManager.onCapabilitiesChanged` when the network becomes validated again,
   reconnects without waiting.
3. **Battery optimisation.** Android Doze blocks the app's network while the screen is off. The
   phone needs no fix for that, but the app should treat the first seconds after wake as
   "reconnecting", not "cloud unavailable".

## Checks

See [`artifacts/threshold-buzzer-2026-11-25/VERIFICATION.md`](../artifacts/threshold-buzzer-2026-11-25/VERIFICATION.md).
Host checks only: no board was flashed, the Pi service was not restarted, and nothing was
written to the database.

## Deployment

**MCU upload: Executor only.** Upload the whole `MAIN_EXECUTOR_CODE` sketch (`BUZZER-20261125`)
and deploy the whole `RasPi/` folder (`BUZZER-20261125`), then restart the Pi service. The
bridge stays on `RUNSTART-20261123`. Mixed versions fail safe: an old executor rejects a frame
with `ARM=1` or evidence with `AUTO=0` as no offer. A new executor with the old Pi sounds the
weight alarm but hears no bin or gas evidence away from an offer.

Acceptance, with the wheels lifted or the route clear:

1. Power on: two short beeps.
2. 4 kg on the scale with the emergency stop on: the 4 s alarm, no motion, and on the Logs tab
   "Automatic run waits: the emergency stop is on".
3. Release at Base: the alarm again, then the outbound run starts by itself about 4 s later.
4. The same with only the bin level (trash within 40 cm), and with only gas.
5. Emergency stop during the 4 s warning: no run.
6. Take the weight off: three reminder beeps stop, and `Buzzer alarm ended: weight`.

Physical limits: buzzer loudness and wiring, the HX711 calibration (`LOAD_CELL_COUNTS_PER_KG`
100000) and the bin sensor line (missing on Nov 25) need checks on the robot.
