# Leaving straight: stop at the hallway centre the LiDAR measures — 2026-11-20

Owner: "I want to change how garby works when going center, instead of having the step for it
with 8200 let's just make the lidar work for it. Make use of lidar to make sure that garby was
center of the hallway for best accuracy. Keep the long hallway run as is, make the parking as is
for now since it was not tested yet."

Build ID: **`CENTRE-20261120`** on all three parts (Pi `PI_SOFTWARE_ID`, executor
`EXECUTOR_BUILD_ID`, bridge `BRIDGE_FIRMWARE_ID`). Evidence:
`artifacts/leaving-centre-2026-11-20/VERIFICATION.md`.

## What it did before

Both 7-step routes leave their parking spot by 500 steps of calibration bumps and then a
**fixed 8200-step straight** across the hallway to its centre, where they turn onto the hallway.
On the 2026-11-19 floor runs that straight ended 2-21 cm past the centre line (`HEADING CENTER
pass=1 y=+1.9, -9.7, -7.8, -20.8`, hallway 183-189 cm wide). The parking spot is not always the
same distance from the wall (the parking contact guard stops at the wall after 6340-6610 steps),
and the wheels cover about half the header's distance per step on that floor, so no fixed step
count can end at the centre every time.

## What it does now

**The Pi** (`RasPi/rear_wall.py`, `final_w_serial.py`, `station_mode.py`). While the executor's
`[LEG:..]` notice names the leaving straight with the new `STEP_TO_CENTRE` bit (16; notices
`[LEG:OF:1/7:S:21]` and `[LEG:RF:1/7:S:21]`) and is fresh, every scan also fits the wall **ahead**,
exactly as the rear (parking) wall is fitted: a long straight line across the robot's path,
crossing its centreline, on the unmasked scan (the station mask would otherwise remove it). With
both walls fitted, parallel within 3 degrees and 120-450 cm apart, it sends

    CX = (FD - RD) / (2 cos skew) - GARBY_ROTATION_X_CM

in the S frame: how far the spin centre still has to travel along its heading to the midpoint
between the wall ahead (FD) and the wall behind (RD), negative once past it. On every other step
nothing changes (no extra fit, no extra bytes).

**The S3 bridge** (`SteeringAssist.h`, `BLE_Receiver-Final.ino`) forwards it to the executor as
`C,<acq>,<age ms>,<valid>,<to centre mm>*<xor>`, with the same total age (Pi scan age + bridge
queue + transit) as the W and D lines, and `valid 0` on scans without it.

**The executor** (`pointsRun.ino`, `MAIN_EXECUTOR_CODE.cpp`, `HeadingControl.h`). The leaving
straight runs through `driveToHallwayCentre(8200)`:

1. It looks for the centre standing still: two agreeing scans, at most 1.5 s. Without them it sets
   off anyway and keeps looking while it drives.
2. Each fresh C line is paired with the wheels' mean position at the moment the scan was taken
   (the 50 Hz heading history now also records the wheel positions). A straight line through
   those pairs gives where CX is zero, the **centre in wheel steps**, and its slope gives the
   floor's **steps per cm**, so wheel slip does not move the stop. Until the scans span 8 cm it
   uses 147 steps/cm (the floor's figure while backing on 2026-11-19); a learned figure is kept
   within 0.45-2.0 x 147. A scan more than 6 cm off the line is left out (a fixture or a person
   fitted instead of the far wall); three in a row start the line again.
3. It drives at route speed and slows to 1200 steps/s (about 8 cm/s on that floor) for the last
   10 cm, so each scan (about 1.4 cm apart) still moves the stop, even in the final ramp. The stop
   is never put closer than the wheels can brake from the speed they have (FastAccelStepper would
   otherwise drive them back), and never beyond the step's 8200 steps.
4. No centre confirmed during the whole straight: it drives all 8200 steps, as before.
5. It logs `[HEADING CENTRE end=LIDAR|LIMIT|NO_WALLS steps=<driven> of=8200 left_cm=<centre less
   the stop> cx=<last CX> spc=<steps/cm> views= rejected= reseeds=]`.

Unchanged: every hold of the leaving step (movers-only, the 25 cm contact guard, missing/stale
scans, the operator stop, heading feedback), the gates before motion, the calibration bumps, the
centre turn, the long hallway run and the parking (`PARK_BACK_STEPS` 8200 with its contact
guard), as the owner asked. CX is position evidence only: it never holds, releases or permits
motion.

**Reverse to start and Continue.** The leaving straight now ends short of its 8200 steps, so the
route record (`RouteResume`) keeps, for every finished step, how much of its amount was left
undriven (`shortBy`), and carries it through Continue and through a reverse run. Reverse to start
drives back what each step really covered. Without this, a reverse from the long hallway would
have driven back the full 8200 and ended about 19 cm behind its start, toward the station wall
(shown by the model with that one line put back). A Continue part-way into the leaving straight
again ends at the centre. The same record also makes a reverse from a parked robot drive back the
parking step's real travel when the contact guard ended it early (it used to drive back the full
8200); the parking itself is unchanged.

## Compatibility

* An executor before `CENTRE-20261120` ignores `C` lines (`[ESP] Ignored`, rate-limited) and its
  notices lack the bit, so a new Pi sends no CX to it. A bridge before it never forwards CX, so a
  new executor drives its 8200 steps (`end=NO_WALLS`). Nothing breaks in any combination, but
  only all three together stop at the centre.
* The Pi's leaving rules key on `STEP_STATION`, unchanged; notices with `S:21` and `S:5` behave the
  same for every hold.

## What only the floor can show

* Whether the far wall is fitted from the spot at both A and B (a door or furniture in front of
  it gives no fit, then the old 8200 steps). The log line says `end=NO_WALLS` when it was not.
* Where the robot really comes to rest: the model has no motor ramp and no slip during braking.
* The station's wall step: if the rear fit picks the recessed plane instead of the hallway wall
  beside it, the "centre" is off by half that step (the recorded station's step is 13 cm, so up to
  6.5 cm). The long hallway's centring corrects the rest while it drives.
* `GARBY_ROTATION_X_CM` (spin centre ahead of the LiDAR) is unmeasured; its default 0 puts the
  LiDAR on the centre line after the turn.

## Deployment

* **MCU upload: Both**: the whole `BLE_Receiver-Final` sketch (S3 N16R8,
  `esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi`) and the whole `MAIN_EXECUTOR_CODE` sketch
  (`esp32:esp32:esp32:FlashSize=4M,PSRAM=disabled`). The bridge forwards the new measurement; the
  executor uses it. The executor build includes the still-unflashed `JANITOR-20261120` changes.
* Pi: the whole `RasPi/` directory, then a service restart.
* App: no change.
* Nothing was uploaded, restarted or moved in this task.

## Verification

See `artifacts/leaving-centre-2026-11-20/VERIFICATION.md`.
