# Optical surface sweep — 2026-12-01

Open **Controls → Developer → Optical range sweep** while GARBY is idle,
linked, with front distance enabled and the emergency stop released.
**Start sweep** plots a horizontal slice at the height of the VL53L1X. Use the
**50 cm** or **1 m** scale for nearby objects. Adjacent readings form a surface
segment when both are fresh, arrive within 180 ms of each other, and differ in
range by at most the greater of 40 mm and the nominal angular spacing at that
distance. Gaps and larger depth changes break the line. Individual returns
remain visible as dots.

## Timing and resolution

The servo takes direct position commands at 50 Hz. After issuing one, the
executor allows one PWM period plus the existing estimate of 2 ms per degree
of travel. It starts a single shot with a 20 ms timing budget, collects the
result after the sensor signals readiness, and commands the next bearing
immediately. A 4° step uses 28 ms of modeled settling and a 20 ms timing budget.
One side-to-side pass in the host model took 1,536 ms for 33 bearings. The
previous 17-bearing pass took 1,600 ms in the same model. Actual servo travel
time and mounting angles still need a bench measurement.

The centred 4 × 4 receive window has a typical 15° diagonal field of view.
The 20 ms budget is the VL53L1X minimum in Short mode. The narrower field
reduces the light collected, especially from a thin or dark object. Each shot
measures one distance over this field of view at the sensor’s height, so a
chair foot must cross that plane and return enough light. Check the usable
distance with the actual material and room lighting.
[ST VL53L1X datasheet](https://www.st.com/resource/en/datasheet/vl53l1x.pdf) ·
[ST ROI application note](https://www.st.com/resource/en/application_note/an5191-using-the-programmable-region-of-interest-roi-with-the-vl53l1x-stmicroelectronics.pdf)

## Transport and session limits

The existing phone lease drives the executor’s 1.5 s lease through the
low-priority `[TM:<id>]` renewal. The executor verifies the conditions for
stationary ranging. It tags the completed shot with the commanded bearing.
Stop, link or session loss, loss of IDLE, disabled ranging, timeout and lease
expiry end the diagnostic sweep. Returning to ordinary ranging restores Long
mode, the 50 ms budget and full receive window before fresh scans can contribute
to motion permission.

`[TR:<id>:<code>:<mm>]` carries each result. From −64° (right) to +64° (left),
the codes are `0h1i2j3k4l5m6n7o8p9qarbsctduevfwg`. Codes `0–9` and `a–g`
retain their 8° bearings. `0` as a distance means no return and `-1` means
unusable. The bridge relays at most one report per 40 ms. The Pi keeps the
latest result per bearing and publishes at most every 250 ms, or 500 ms under
thermal load. The version 1 `map/frontRange` document supports older readers
with its original 8° fields and carries the detailed view in the optional
`profile` object. Its `at` is the newest BLE receipt time in epoch milliseconds,
`bin` is the newest 4° index, and `p` contains `[bin, mm, ageMs]` rows.
The phone uses the current server-adjusted clock as new frames arrive. It expires
the latest report after 1.25 s and each reading after 4 s.

[Deployment and bench procedure](../DEPLOYMENT_AND_ACCEPTANCE.md#optical-surface-sweep--2026-12-01)
