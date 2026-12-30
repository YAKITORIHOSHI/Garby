# Route optical clearance — 2026-12-02

In the Dec 1 log, the three outbound runs started their first straight at
17:08:36, 17:19:53 and 17:28:10. The owner requested emergency stop at
17:09:05, 17:20:06 and 17:28:13, before a later route leg appeared. The
`TOFSURFACE-20261201` executor bypassed front optical clearance on that
straight. Its dormant leaving envelope also used nominal wheel geometry
(78.4 steps/cm) and could extend beyond the LiDAR centre. A host test on
that code reproduced a 45 cm oblique return incorrectly holding the leaving
straight.

The 17:31 alternating availability and obstacle messages also occurred while
idle. A Developer sweep switching modes is a possible cause. The Dec 1 log
has no sweep-session records to confirm it. At 17:32:08, 17:32:31 and 17:32:53
the bridge reported `POWERON`. The Pi subsequently reported a loss of power
or reset. The electrical cause still needs measurements under load.

## Stop and resume

Both ordinary routes use the VL53L1X from the parking spot to the LiDAR centre
and on the long hallway. Reverse traversal uses it on the long hallway. The
executor's turn and rear scopes remain in force. `SONAR_OFF` parks the servo
and bypasses local optical clearance.

The turn approach uses the executor's current target clamped to the leaving
step limit. The centre guide uses 147 floor steps/cm until it learns the scale
from agreeing `CX` acquisitions. The envelope adds 25 cm to the travel remaining.
The estimate can update while the wheels are held. An out-of-envelope far-wall
return can still be drawn on the Map. The Pi's LiDAR, operator stop and heading
gates remain active throughout.

At the start of a guarded straight, the executor obtains a fresh reading or
completed no-return shot at each of the eleven cruising bearings. The same
sweep continues while moving and held. An in-path hit within 60 cm holds. The
path projection uses ±7° around the bearing and adjusts for forward wheel
travel since the shot began. A hold clears after two observations of
clearance at the blocking bearing and three usable observations spanning at
least 160 ms with fresh GO. Invalid or stale bearings cannot clear a hold.
A return near the corridor edge can request a hallway nudge up to 8°. The
opposite side needs fresh optical clearance, sufficient room from the fitted
walls and the bridge's existing steering permission.

## Sweep and map

Ordinary ranging uses 20 ms Short-mode shots and a 16 × 16 receive window.
The servo covers −50° to +50° in 10° steps while guarding a straight. A
stationary spin survey has 15 available bearings out to ±70°. The host timing
model uses one 20 ms PWM frame, 2 ms per degree of travel and a 20 ms shot.
After initial settling, a 10° step takes about 60 ms, or 16.7 shots/s. Each
endpoint can take 1.2 s to revisit. The executor's bearing-age limit is 1.45 s.
The stationary Developer sweep retains its 4° spacing and smaller 4 × 4
window.

The 42-byte `TOF:2` report fits three default-MTU BLE fragments. Its 15 values
hold centimetres in two base36 characters each. `--` means unknown and `00`
means no return. The executor projects recent hits to the current forward
wheel position, then bins the closest returns into the reporting grid. Only
sampled or projected bearings appear. The Pi adds a 15-value `p` profile in
millimetres to the leased `map/frame.frontRange` and retains the seven-value
`mm` interface for older app versions. The phone traces adjacent points at
similar depths and leaves gaps between missing readings and depth changes.

`[TOF MAP:START]`, `[TOF MAP:STOP]` and `[TOF MAP:EXPIRED]` record Developer
sweep activity. Ranging loss reports `[TOF LOST:<reason>]`. A successful retry
reports `[TOF READY]`. The Pi logs these events when linked.

## Physical acceptance

The sweep rate, acquisition position and corridor are software estimates.
The installation needs actual servo settling and return measurements for thin
dark chair legs, followed by stopping-distance checks with the robot's
payload and floor. The ±7° projection is an angular attribution rule. The
full receive window can see returns from elsewhere in its optical field.
[VL53L1X datasheet](https://www.st.com/resource/en/datasheet/vl53l1x.pdf)

[Deployment and bench checks](../DEPLOYMENT_AND_ACCEPTANCE.md#route-optical-clearance--2026-12-02) ·
[Software verification](../artifacts/tof-route-2026-12-02/VERIFICATION.md)
