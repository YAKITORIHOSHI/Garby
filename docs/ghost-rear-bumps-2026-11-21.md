# Ghost dot on the map, rear walkers, no calibration bumps — 2026-11-21 (afternoon)

Owner, after the 15:27 floor run (screenshot `Screenshots/GarbyApp_MAP.jpg`, 15:45):

> Can you handle this error on map reading? There was no one there yet it was actually nothing on
> there - it was a window reflection ... There was a 'Green Dot' in front of garby, there was
> nothing actually there.
>
> - The person was far from garby yet garby already stops.
> - Rear lidar reading should not consider those was moving slow and only the one who walks fast.
>   Some people was walking on the same phase as garby while others walks faster than garby.
>   Regardless, please work on the rear and it was okay if the person was near and only consider
>   that one that goes the going towards garby.
> - We can disregard the bump calibrate, and focus on executing the actual run. Just keep it on app
>   only remove on the actual run and preserve its function for future use.

Builds: Pi and executor `GHOST-20261121`; bridge unchanged (`CENTRE-20261120`). **MCU upload:
Executor only** (the route tables) + the whole RasPi/ (new `scan_speckle.py`). Not flashed and
not deployed: this task did no hardware action. Evidence: `artifacts/ghost-rear-bumps-2026-11-21/`.

## What the log shows

Running then: Pi `STRAIGHT-20261121` (started 15:11, 15:23, 15:36), executor `STRAIGHT-20261121`
(the flasher reports the COM4 upload at 15:20:33), bridge `CENTRE-20261120`.

**The green dot.** The map draws every return. The dot sits about 0.75 m ahead, 21 degrees left.
The log has the same return several times, and holds made of it:

| Time | Robot | `Front stop:` |
| --- | --- | --- |
| 15:28:50-15:30:11 | standing in the long hallway | 30 holds, all **one ray**, 0.62-0.76 m at +19 deg |
| 15:30:35-15:32:31 | driving the hallway | one ray each, 0.13-0.85 m at +4..+14 deg; 0.26 m "inside the assumed body outline" |
| 15:41:31, 15:55:17 | parked at B | 0.77 m +22 deg (3 rays), 0.83 m +21 deg (1 ray) |

Of the 115 front stops logged since the 15:11 start, 73 were one ray. The tracker also turned
such returns into "moving object 0.0 m from the robot, closing 0.3-0.4 m/s" STOPs (15:28:11,
15:29:21, 15:29:36) with nobody near. A one-ray return at 0.3-0.8 m is a thing under 1 cm wide,
or not a thing: the X3 measures range by triangulation (camera beside the laser), and bright light
in its camera, a sunlit window, gives a return at a false range in that direction. The returns
come and go and jump in range; a real thing stays put. A live read-only capture at 15:57 (228
scans, robot parked) no longer had it (`live-scans-2026-11-21-1557.pkl`, 0 front stops); no scan of
the ghost itself exists, so its cause is inferred from the log and the owner's observation.

**"The person was far from garby yet garby already stops."** Every moving-object STOP for a
person was within 1.0 m of the body (0.7-1.0 m: 15:21:41, 15:23:09, 15:27:05, 15:27:09, 15:27:21,
15:29:13, 15:35:37, 15:56:25), the owner's 1 m. The hallway objects rule slows (3900 of 6160
steps/s, not a stop) for something standing in the path 3-4 m ahead (15:28:01-15:28:06,
15:31:01-15:31:07). The stops with nobody near were the one-ray returns above; most likely those
are what was seen while a person stood further off. Nothing else was changed for this point.

**The rear.** Two rules made people behind or beside the rear hold GARBY: a mover that drew level
with the rear half inside the path's 10 cm margin counted as "closing" (its distance to the LiDAR
shrank as it overtook), and any mover heading for the spin circle held a turn, however slowly it
walked. A person walking straight at a standing or driving GARBY's back never held it.

## What changed

1. **Lone ghost returns are left out** (`RasPi/scan_speckle.py`, used first in
   `final_w_serial.scan_callback`). The scan is cut into segments of neighbouring returns
   (`motion_tracker.segment_scan`). One return counts once each of the two scans before had a
   return within 6 cm of it, after the robot's own motion between the scans (`[DRIVE]`; half of it
   allowed as error; with no report any spin up to 120 deg/s and 75 cm/s). Two returns count once
   the scan before did. Three or more count at once. A return that does not count reads NaN, as a
   ray with no return, for the sector limits, zones, prediction, hallway objects, walls, the
   station mask and both maps. The first scan, a scan after a gap over 0.6 s, or a fault in the
   filter keep every return. `LiDAR ghost returns: N lone return(s) within 2 m left out in the
   last 60 s ...; nearest X m at Y deg` is logged at most once a minute.
2. **Rear: only someone coming at GARBY fast** (`motion_tracker._decide`,
   `REAR_MOVER_MIN_CLOSING_CM_S` = 100). A mover behind the spin centre stops or slows GARBY only
   on a course into the body itself (not the path margins) while closing at 1 m/s or faster
   relative to GARBY, still only within 1 m (2 m for slowing). It holds a turn only while closing
   that fast on the spin circle. A follower at GARBY's pace, a slow walker, anyone passing close
   beside: nothing, near or not. 1 m/s relative is a person walking 1.4 m/s or faster behind GARBY
   at its 42 cm/s, or 1.0 m/s or faster at it while it stands. Parking keeps its rule for the
   whole parking step (`MotionTracker.parking`, from the fresh `[LEG:..:K]`): GARBY is the one
   closing in there, so a mover it backs toward holds it near, as before.
3. **No calibration bumps on the routes** (`MAIN_EXECUTOR_CODE/pointsRun.ino`). Both routes are 5
   steps: leaving straight to the hallway centre, left turn, long hallway, left turn, backing.
   `RouteOp::BUMPS`, `runCalibrationBumps` and RunStart's "Bump calibrate" (app and monitor) are
   unchanged. The leaving straight still ends at the LiDAR's centre and the parking still backs to
   its wall; the long hallway now starts 500 steps (~3.4 cm) earlier, so the turn before parking
   comes that much earlier.

## Measured

`speckle-replay.txt`: the filter run over 977 recorded X3 scans of real scenes (bench clutter,
station, hallway, today's 15:57), robot taken as standing (the strictest case): 0.004-0.45 % of
the returns within 2 m taken out; no scan lost a FRONT stop or a front box, slow zone, side band,
rear box or rear band. A turn-sweep return came one scan late twice in 440 bench scans: the
first scan of a thin edge entering the circle after four clear ones.

`rear_compare` (simulated hallway, tracker before/after):

| Walker | Before | After |
| --- | --- | --- |
| overtaking at 1.4 m/s, torso 2-12 cm off the side | STOP as it drew level | nothing |
| 0.62 m/s straight at, or 0.72 m/s diagonally toward, a standing GARBY's back | turn held | nothing |
| 0.95 m/s behind GARBY at 42 cm/s | turn held (matters only at a turn) | nothing |
| 1.6 m/s behind GARBY at 42 cm/s | nothing | STOP within 1 m |
| 1.2 m/s at a standing GARBY's back | turn held | STOP and turn held within 1 m |

## Costs, stated

- A thin thing that returns only one ray (narrower than ~1.4 cm at 1 m, ~0.7 cm at 0.5 m) is held
  for two scans later than before (~0.35 s, ~15 cm at 42 cm/s), two rays one scan later; a still
  one then stays held. A ghost that stays put for three scans running still holds: it cannot be
  told from a thin rod. If the dot comes back, record scans while it is there
  (`artifacts/lidar-near-range-2026-11-20/record_scans.py`).
- A fast walker coming straight at GARBY's back now stops it within 1 m; until today nothing
  behind ever did. Someone walking more slowly into it from behind is not held for, and a spin is
  then held only by the spin sweep (anything inside the circle).
- Removing the bumps moves the end of the long hallway ~3.4 cm earlier; the backing to the wall
  takes that up.

## Next floor run

Read `LiDAR ghost returns:` and `Front stop:` lines: one-ray stops should be rare. Watch a person
overtaking GARBY and one walking at its back. The route step notices now read "step N of 5".
