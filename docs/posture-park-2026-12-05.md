# Posture, the nudge, parking at the Collection area and the run after a return (2026-12-05 evening)

Build `POSTURE-20261205` on the executor and the Pi. The S3 bridge stays on `TOFFIX-20261203`.
**MCU upload: Executor only** (the whole `MAIN_EXECUTOR_CODE` sketch), plus the entire `RasPi/`.
Not flashed, not deployed. Evidence: [verification](../artifacts/posture-park-2026-12-05/VERIFICATION.md).

## The owner's findings

> - The nudging function/works of garby was not accurate, it goes sideways first before it
>   goes/return to center. Maintain the posture of garby during the whole run.
> - The little nudge away of garby from an object seems not working properly, it does not
>   goes/return center properly and it was kind of running on a little zigzag but it still
>   returns to the center but it was looping and goes sideways again and again.
> - This happens > Run garby to collection and the parking of garby was far from the wall
>   again(this is a loop problem). Then we return garby on the Base we see how it performs
>   going and back to the points and when garby returns to the base after going to collection
>   it automatically runs itself going to the collection again.
> - There was a trashbin at the side of the hallway and garby detects it then stop, improve
>   garby detection on ToF with detecting non-moving objects so that it won't stop time to time.

## What the floor log shows

The executor reported `STEPNUDGE-20261205` from 17:25:51 and the S3 `TOFFIX-20261203` from
17:26:58. Runs: outbound 17:36:50, Return to Base 17:39:37, an automatic outbound run 17:42:20,
the phone's emergency stop 17:42:51, Reverse to start 17:43:04. The Pi lost power at 17:43:19
during the reverse (its own report at 17:43:57); that was not looked into.

**The zigzag began with `STEPNUDGE`.** On the long hallway the `[HEADING FUSE ..]` lines show
GARBY's place across the hallway (`y`, cm left of centre) and the centring command (`ctr`):

| Run | Executor | `y` | `ctr` |
|---|---|---|---|
| 13:10 | TOFMAP | +4 to +8 cm, steady | -0.7 to -2.4 |
| 15:14 | SIDEPASS | +3 to +8 cm, steady | -0.5 to -2.9 |
| 17:37 | STEPNUDGE | +22, -12, +18, +1, +14 cm: a swing about every 30 s | pinned at +4.00 or -4.00 |

Two things in `STEPNUDGE` made it:

1. **Both sides near: no steering at all.** A side with something near it (the Pi's edge bit, a
   low return beside the path, or the bridge's clearance) vetoes steering toward that side. With
   both sides vetoed the executor did not steer at all, so GARBY kept whatever angle it had. At
   17:37:42 the Pi saw a door leaf on the left while a bin was latched on the right. From
   17:37:43 to 17:37:55 the heading stayed about 5 degrees to the right (`hdg=-3.92, -4.61,
   -5.09`) while the command went from -4 through 0 to +4, and GARBY crossed from 22 cm left
   to 12 cm right of the centre line. That was the overshoot: "it goes sideways first".
2. **Every flicker of the edge bit took a new step.** The Pi's door-leaf bit came and went
   (left at 17:37:42, gone 17:37:48, back 17:37:51, gone 17:37:53, and so on to 17:38:58). Each
   time it went, the nudge dropped its step and GARBY turned back toward the centre. Each time
   it came back, a new 10 cm step was taken from wherever GARBY stood. That was "looping and
   goes sideways again and again".

**Parking at the Collection area.** At 17:39:20 the rear wall was measured 1.5 degrees off
(`[PARK rear=CORRECTING err=-1.50]`). After the correction, the next pair of wall scans did not
come within the 4 s budget: a person stood behind GARBY (17:39:18, `Rear travel clearance
blocked (MOVING)`). The squaring gave up (`[PARK rear=NO_WALL passes=1]`) and dropped the wall
it had measured, so the backing ran the blind 8200 steps (56 cm, `wall=-1.0`). At the Base the
same parking measured the wall at 95.4 cm and backed 11617 steps to 0.5 cm from it. In the host
model the Collection case stops 16.9 cm short.

**The run after the return.** The bin sensor read 64 cm, past the 90 cm threshold, from 17:36:37,
and nobody emptied the bin at the Collection area. The return parked at 17:42:14. At 17:42:16
the threshold warning sounded, and at 17:42:20 GARBY left for the Collection area again
(`[AUTO DISPOSAL:BIN_LEVEL]`). Return to Base re-arms automatic runs, and nothing held them
afterwards.

**The trash bin.** GARBY stopped four times on the way out: 17:37:13 "Chair leg or foot near
the path", then a look (CLEAR, no points mapped). Then at 17:37:19 and 17:37:22-23 a "front
distance obstacle", followed by a second look (CLEAR, the bin at 33 cm right of GARBY's centre
line, 54 cm ahead). GARBY stood 12.4 cm left of centre at that moment, so the bin's edge was
about 21 cm right of the hallway's centre line. That is inside a centred GARBY's 22 cm
half-width: the bin reached into the path, and GARBY could pass only because the door-leaf
nudge had already moved it left. On the way back two more objects on the right (38-40 cm from
GARBY's centre line) each cost a stop and a look.

## Changes

Executor (`HeadingControl.h`, `MAIN_EXECUTOR_CODE.cpp`, `FrontRangeSweep.h`):

- **Posture.** A veto now limits where GARBY steers to: toward a vetoed side no further than
  parallel to the hallway. With both sides vetoed it steers to parallel. Until now a command
  toward a vetoed side was dropped, and the heading stayed wherever it was. A veto still never
  turns GARBY past parallel the other way. The trim is not learned while a veto changes the
  command. A turn already under way toward a vetoed side stops at once.
- **A side stays near until passed.** The Pi's edge bit keeps its side near until GARBY has
  driven 120 cm (`NUDGE_AHEAD_CM`) past the last bit, as a low return already kept it until the
  rear had passed it. With both sides near, GARBY keeps its step and runs parallel. With
  neither side near, it goes back to the centre line.
- **One step for the edge bit, more steps for low returns.** The first step goes 10 cm from
  where GARBY stands, and never from the near side of the centre line. A further step needs a
  low return still beside the path, as well as the existing conditions (within 3 cm of the last
  step, within 0.5 degrees of the hallway, at most 30 cm). The Pi's bit says only "on that side,
  up to 250 cm ahead", and the Pi's door rule asks for "about 10 cm" (`RasPi/scene_objects.py`).
- **After a clear look.** For 120 cm after a clear look, the overhang is already lifted. Now a
  return the look's map does not account for is also judged at its shot's bearing, without the
  7-degree allowance. A foot that steps into the path after the look still holds GARBY (host
  check: the sensor stopped 63.7 cm from it).
- **Parking.** A rear wall measured during the squaring still sets how far the backing goes when
  a later check does not come in time. The contact guard on fresh scans still ends the move at
  the wall. With no wall measured at all, the blind 8200 steps stay.
- **No second run with the same full bin.** A completed return to the Base holds automatic runs,
  as Reverse to start already did. Emptying the bin re-arms them (the thresholds read clear for
  3 s), and so do Go, Return to Base and setting the place to Base by hand. A bin emptied at the
  Collection area leaves them armed.

Pi:

- `RasPi/bin_alerts.py`: the `[AUTO WAIT:SENT_BACK]` text now reads "GARBY came back to the
  Base with the bin not emptied. Empty the bin, set the place to Base (Developer) or press Go".
- `PI_SOFTWARE_ID` and `EXPECTED_EXECUTOR_BUILD` are `POSTURE-20261205`.

## Evidence (host model)

Each new check fails on `STEPNUDGE-20261205` and passes on `POSTURE-20261205`:

| Check | STEPNUDGE | POSTURE |
|---|---|---|
| Aimed 10 degrees at a wall, both sides vetoed | ends +10.00 degrees, 88.6 cm across | ends -0.18 degrees, 13.3 cm across |
| No permission bits, wheels 0.4% unequal, 20 cm off centre | 1.47 degrees, moves to 26.6 cm | 0.30 degrees, stays at 21.3 cm |
| Edge bit on the right, steady, 11 m | steps to 27.5 cm | one step, 8.0 cm, kept, back to centre |
| Edge bit flickering 2 s on, 2 s off | 9 swings across the hallway | 1 swing, 8.1 cm |
| Wall measured, then the check after the correction missed | 8200 steps, 16.9 cm short | 10470 steps, 1.4 cm short |
| Back at the Base by a return with the bin still full | sets off again | waits; emptying the bin re-arms it |
| A still bin 11 cm beside the body (ray model, wide window) | 2 looks, 13.3 s held | 1 look, 5.8 s held |

The floor scenes in `evidence/floor-scenes.txt` add these results. A door-leaf bit flickering
along 14 m gave 13 swings before and 1 swing after. Both sides near with GARBY 4 degrees off
carried it 17-24 cm across before and 2.5 cm after. All 1364 firmware checks pass, the Pi
suite passes, and the executor builds for the ESP32.

## Limits

- **The trash bin still costs one stop and one look** when it stands within about 15 cm of the
  body's side. The route sweep's window is 19-27 degrees wide, and at 70 cm it cannot tell
  3 cm from 11 cm. Only the look's narrow window can.
- **A still object that reaches into the body's path** (as the floor's bin did for a centred
  GARBY) holds GARBY until it is moved. A nudge of 4 degrees moves GARBY about 4 cm in the 60 cm
  between the ToF's first sight (about 120 cm) and the stop distance, and a stopped GARBY cannot
  move sideways. The same is true when the look's narrow window cannot see a dark object at all:
  in the host model a look that reaches 60 cm or less leaves GARBY waiting beside a bin 11 cm
  from its body, with the wider 13.5-degree window. Both need a choice from the owner (below).
- These are host results. The beam model, the servo lag and the floor's slip are estimates.

## For the owner to decide

To pass a still object that partly blocks the path without the operator, GARBY would need one of:

1. **Creep closer to look again.** Held by something the look could not see, GARBY creeps
   forward at walking pace until it is 25 cm away or the look sees it. This lets it come
   nearer than the 60 cm stop distance.
2. **Back off and re-approach with the nudge set.** GARBY backs up about 40 cm on the long
   hallway (only the LiDAR watches behind) and drives on with the step already taken.
3. **A larger nudge angle while a still object is ahead** (8 degrees instead of 4). This is
   against "Maintain the posture".

## Floor checks

1. The long hallway with a door open on one side: `[HEADING FUSE ..]` should show `ctr` easing
   back to 0, not swinging between +4 and -4, and `y` should not cross the centre line more than
   once per object.
2. Stand on one side and have a second person on the other: GARBY should run straight between
   them, not angled.
3. Park at the Collection area with someone standing behind GARBY: `[PARK back=START ... wall=]`
   should show the measured wall, not `-1.0`.
4. Return to Base with the bin still full: no new run, the reminder beeps, and the phone shows
   "GARBY came back to the Base with the bin not emptied". Empty the bin: after about 6 s the
   next full bin starts a run.
5. A bin 30-50 cm from GARBY's side: no stop. A bin 10-15 cm away: one stop and one look, then
   GARBY passes without stopping again.
