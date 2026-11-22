# Parking at A and B, 100-degree turns, the first leg and +10% speed — 2026-11-18

Build `PARKTURN-20261118` (executor and Pi). The S3 bridge is unchanged.

## What the owner reported

> Point A parking, the system parking was facing the wall when it should parking backwards
> [...] Point B parking, it should be parking backwards too but after a turn it never moves.
> The LiDAR reading on the first run (going center) have a issue where it detects the wall
> as an object wherein it stops [...] it will take a turn after going at the center so
> don't flag that as dangerous and please increase the maximum speed by 10% so as the nudge
> [...] When parking, please don't read the wall at the back as a problem since you will
> be close to that wall due to parking execution.

Answers to the follow-up questions:

- B: "the 90 degrees turn you mentioned was actually 100 degrees turn [...] on disposal
  area, the system was facing backward on its parking space which is correct and the thing
  left to do is move backward yet it does not doing that and it was frozen in the middle
  not parking. Make use of the lidar reading so that it can park aligned on the wall and
  not tilted."
- B -> A: "the right was actually left and vice versa. The labels and indicators on the
  app and GUI were correct, please double check. [...] Just like the Point B parking, use
  the Lidar on Point A parking too for aligned parking on the wall."
- Speed: "Just add speed and make sure nudge functions can keep up on these changes."
- Wall guard: "Yes, stop 5 cm short".

No log of the run exists. A bridge started at 16:04 and the Pi powered off at 16:17, and
nothing from that run reached `~/garby-logs/bridge.log`. The findings below come from the
code and the host models. Each one says which.

The flasher shows the boards that ran: executor built and uploaded at 15:56 (owner's clock)
from this tree (`ARRIVAL-20261117` plus the owner's 15:29 route edit), bridge at 15:36
(`TURNSCALE-20261116`, with `GYRO_SCALE` 100/90 and route turns that force-stop at their
target since `TURNSTOP-20261116`).

## Findings and changes

### 1. B -> A turned the wrong way: both turns are now left

The owner's 7-step routes (15:29 edit) made B -> A a mirror of A -> B: two right turns. The
robot parks at B backwards, so it leaves B driving forward along the way it backed in. To
retrace A -> B from there it must take the same turns, not mirrored ones. Mirroring is right
only for a path driven forward both ways. Left 90 from B's parked heading points back down
the hallway toward A. Left 90 at A then puts its back to the station. The 13-step return
before today also turned left onto the hallway and left before backing into the station.

In the hallway model (`tests/firmware/test_route_reverse.cpp`, A -> B then B -> A):

| Return turns | End of B -> A |
| --- | --- |
| right, right (before) | 15580 cm down the hallway (78 m past A), facing out |
| left, left (now) | at the station (y -0.2 cm, x -10.9 cm from the model's spin pivot), facing out |

The return's backing step is a station step again (`PARKING_AT_STATION`; today's edit had
dropped the flag), so the Pi leaves the station's walls out of its holds while it backs in.

About "the right was actually left": the S3 heading comes from the gyro projected on the
gravity direction measured at boot (`MpuHeading.h`), so positive is always counter-clockwise
seen from above, whatever way the board is mounted. An MPU-measured "right" turn spins
clockwise, and a spin that starts the wrong way is detected and swapped. The labels and the
spins agree. The route asked for the wrong direction.

### 2. B froze after its last turn: rear-wall correction now covers a 100-degree turn

A commanded 90 that lands near 100 leaves the parking wall about 10 degrees off. The rear-wall
parking corrected at most 8 degrees and at most 2 passes, then held `PARK:ALIGNMENT_UNCONFIRMED`
for good. That matches what the owner saw: back to its spot, frozen mid-hallway, never
reversing (host test: a 10-degree rear wall never backs on the old code). Now
(`HeadingControl.h`):

- `PARK_MAX_CORRECTION_DEG` 8 -> 15 (the Pi's rear-wall fit accepts at most 20).
- `PARK_MAX_PASSES` 4 measured correction spins; after them `PARK_ACCEPT_DEG` 1.5 is taken.
  Anything larger holds in low power and gets a fresh, measured attempt every
  `PARK_RETRY_MS` (5 s) instead of freezing. A wall more than 15 degrees off is never taken.

The same parking code serves A (the station), so A is squared to its wall the same way.

### 3. The same 8-degree limit after every ordinary turn: now 15

The walls square every route turn, but only within 8 degrees of the gyro's target. With
~100-degree turns the walls read ~10 off, so the alignment rejected them
(`align=INCONSISTENT`) and the pre-run centring skipped (`WALLS_OFF_ROUTE`). The robot then
started the long hallway about 10 degrees skewed. `TURN_ALIGN_MAX_CORRECTION_DEG` = 15 now
covers both. The 8-degree grid check after a long heading outage is unchanged. Model: a gyro
reading 10% low (100 for 90) is squared to within 1.2 degrees, and so is the next turn.
Walls 18 degrees off are still not followed.

### 4. 100-degree turns: no second gyro correction without a measurement

Route turns already stop the wheels immediately at the target angle (`TURNSTOP-20261116`,
in the executor flashed today), and the S3 already applies the owner's 100/90 estimate
(`TURNSCALE-20261116`). If a Developer **Turn left 90** on today's boards still measures
about 100 degrees on the floor, the next scale is 100/90 x 100/90 (about 1.235) in
`BLE_Receiver-Final/MpuHeading.h`, a bridge-only upload. That was not applied here: it
would double the earlier correction on an estimate. The walls (sections 2 and 3) now take
out a 10-degree miss either way.

### 5. The first leg stopped at the far wall: sonar horizon on leaving steps

On the steps leaving a spot (both routes' bumps and first straight, flagged
`LEAVING_STATION`), the Pi already leaves long straight walls out of every LiDAR hold. A
probe of the real scan pipeline shows `F=C` all the way to the centre in 220 and 280 cm
hallways with the step notice. Without the notice, a 220 cm hallway reads `F=O` at 86 cm.

The forward sonar had no such rule. It stops at two echoes inside 60 cm, so in a hallway
narrower than about 2.3 m it stops the robot just short of the centre. It now holds a
confirmed echo on those steps only inside the travel left before the turn, plus 25 cm
(`LEAVING_SONAR_MARGIN_CM`) plus the travel since that echo at full speed, and never beyond
60 cm. The 25 cm emergency echo always holds, and the turn still surveys its own spin
circle. The +/-25 fan bearings use the same horizon. Other steps and the reverse run keep
their rules.

If it still stops on the first leg, the Log tab names the cause. `SONIC:BLOCKED` is the
sonar. `Front clearance blocked (...)` is the LiDAR: a far side that is not a long flat
wall (doors, cabinets) is not left out by the station rule.

### 6. The parking wall no longer holds the backing; stop 5 cm short of it

During a route's backing step (fresh `[LEG:..:K]` notice, link up, route running), the Pi
leaves returns within 4 cm of the fitted rear-wall line out of the 35 cm rear box
(`rear_wall.parking_wall_points`). The zone list then shows `PARKING_WALL_IGNORED`. A bin, a
person or a box in front of the wall, the bands beside the rear half, side clearance and
movers still hold. So does the plain box during a Developer backward test, a lost notice or
any other move.

The executor now ends the backing as parked when the fitted wall would come within
`PARK_WALL_GAP_CM` (5 cm) of the rear edge. That allowance covers the scan's age at
`BACKING_SPEED` and the controlled stop. Model: a 102 cm backing toward a wall 30 cm behind
the rear edge ends with the rear edge 6.8 cm from the wall. The old code drove 23 cm
through it, because the model has no Pi rear box. Far from the wall, the 10100 calibrated
steps still end the parking.

`PARK_REAR_EDGE_CM` (30) is the LiDAR-to-rear-edge distance. It is the same unmeasured
default as the Pi's `GARBY_CHASSIS_REAR_CM`, and both must be measured and changed together.
Each route leaves its spot by 8700 steps (111 cm) and backs in by 10100 (129 cm). If both
spots are equally deep, the last 18 cm of backing is what the 5 cm stop cuts off.

### 7. Maximum speed +10%

`MAX_SPEED` 5600 -> 6160 steps/s (about 78.6 cm/s nominal). Caution 3900, turn 3000,
backing 2000 and the Developer speeds are unchanged. Steering is a fraction of the base
speed (at most a 30% one-wheel cut), and the centring and wall fusion run per scan and per
time, so they scale. The kinematic model at 6160, against 5600:

| Model run | 5600 | 6160 |
| --- | --- | --- |
| Fused straight: end y / max y | +2.5 / 3.5 cm | +0.9 / 2.7 cm |
| Whole route: end heading / last hallway y | +0.22 deg / +5.8 cm | +0.40 deg / +5.4 cm |

`FINISH_STEPS` grows from 3546 to 4260. Estimated stop from 6160 at the 14000 steps/s² safety
deceleration: about 17 cm, plus about 24 cm for 0.3 s of scan and link delay. That fits inside
the 65 cm between the front edge and the 95 cm LiDAR limit, and the slow zone (160 cm)
already drops to 3900. These are estimates, not measured braking.

## Verification

Evidence, commands and hashes: `artifacts/parking-turns-2026-11-18/VERIFICATION.md`. Each new
host check was run against the pre-change copies in `before/` and failed there. That covers
the B -> A end position, the 10-degree parking wall, the retried passes, the 1.3-degree
acceptance, the 5 cm wall stop, the leaving-step sonar, the 100-degree turn alignment and the
Pi's parking wall. The 17 checks left stale by the 15:29 route edit now describe the 7-step
routes.

## Upload and deployment

- **MCU upload requirement for this change: Executor only.** Upload the whole
  `MAIN_EXECUTOR_CODE` sketch (`PARKTURN-20261118`). The S3 bridge needs no new flash; the
  one installed at 15:36 stays.
- Deploy the entire `RasPi/` directory (`PARKTURN-20261118`). The parking-wall rule lives
  in the Pi. Without it, the rear box still holds the last 35 cm of backing at B.
- Nothing was uploaded, and nothing was run on the robot.

## Floor checks (supervised, emergency stop at hand)

Save the log (`bash RasPi/run_headless.sh start`, or the monitor's Log tab file).

1. Developer **Turn left 90** and **Turn right 90**, with a tape mark on the floor: measure
   the real angle. About 100 means the S3 scale needs the second correction in section 4.
2. A -> B: the first leg reaches the centre. The log shows `[HEADING TURN ... align=CORRECTED]`
   or `align=OK` after each turn, never `INCONSISTENT`, and at B `[PARK rear=ALIGNED ...]`.
   The robot then backs in. If it reaches the wall first: `[PARK rear=WALL_REACHED gap=...]`.
3. B -> A: after leaving B it turns **left** toward A, drives the hallway, turns **left**
   and backs into the station.
4. Measure the gap between the rear edge and each wall when parked, and the LiDAR-to-rear-edge
   distance. Then set `GARBY_CHASSIS_REAR_CM` and `PARK_REAR_EDGE_CM` together.
