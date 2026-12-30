# Optical range sweep — 2026-11-30

In the Android app, unlock **Controls → Developer** and open **Optical range sweep**. Use **Start sweep**
while GARBY is idle, linked, with front distance sensing enabled and the emergency stop
released. The radar uses a 1, 2 or 4 m display scale and shows the nearest recent return.
The highlighted beam follows the last completed bearing. Stop the sweep with the card’s
button, by leaving Developer or by backgrounding the app.

The servo starts at 0° relative to the front and sweeps between −64° and +64° in
8° steps. Positive angles face left. Each reading waits for the existing servo settle
timer and uses the existing 50 ms VL53L1X measurement budget. An 8 × 8 receive window
reduces the typical diagonal field of view from 27° to 20°. ST’s dark-room figures
also show that a narrower window reduces usable range, particularly on dark targets.
The dots show the measured distance at each commanded bearing. The arcs show the
approximate beam width and the display fades old readings. Each shot supplies one range
and estimates the visible profile at the sensor’s height. [VL53L1X datasheet, section 7.6](https://www.st.com/resource/en/datasheet/vl53l1x.pdf)

## Data path

The app renews `devices/<id>/commands/frontRangeMap` with an operator-owned session ID
and a 3.5 s absolute expiration. The Pi checks confirmed IDLE, a released stop, an enabled
sensor and a synchronized clock. While
the lease has enough time remaining it sends `[TM:<eight lowercase hex digits>]`, at most
twice per second. The Pi coalesces renewals and checks the deadline before GATT. The bridge
checks age and BLE session again before an unacknowledged UART write. The executor lease
lasts 1.5 s. Loss of IDLE, a BLE session change, a stop, disabling the sensor and lease
expiry end the test. A ranging timeout parks the servo immediately. The executor waits
for successful sensor initialization before it accepts another sweep. On exit full-field
ranging resumes before the executor records motion evidence.

The executor’s `[TR:<id>:<bin>:<mm>]` reports use bins `0–9` and `a–g` in right-to-left
order. `-1` is an unusable shot and `0` is no return. The BLE bridge validates and relays
the reports. The Pi timestamps their arrival and writes `devices/<id>/map/frontRange`
at most every 250 ms, or every 500 ms under thermal load. The version 1 document carries
the session ID, newest report time and bin, and rows of `[bin, millimetres, ageMs]`.
The phone drops the frame after 1.25 s without a new report and expires each bearing
after 4 s. The test draws on this feed even when the LiDAR is disconnected.

The sweep uses separate measurements from the executor’s `[TOF:1:...]` motion-sensor
status stream. Sweep points never enter an obstacle, readiness or wheel permission check.
The live test uses `TOFMAPFIX-20261130` on the executor, `TOFMAP-20261130` on the
bridge, the full `RasPi/` directory and the companion app’s Firebase rules.
[Deployment and bench checks](../DEPLOYMENT_AND_ACCEPTANCE.md#optical-range-sweep--2026-11-30)
