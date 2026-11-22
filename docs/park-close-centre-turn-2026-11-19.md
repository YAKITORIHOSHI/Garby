# Parking against the wall, the centre turn, people who stop — 2026-11-19

Owner requests, in order:

1. "Garby was too far from the wall on parking, I need it close - as in close to the wall, like
   ALMOST touching the wall. Restart the service and app upon implementing and checking the
   changes."
2. "the lidar detects the wall as a problem when going center, please do double check if it will
   only detects human beside it to stop. The wall will be read as near since it will go center
   but please go on since it will turn and will not crash to the wall."
3. "how about continue if the human detected and any moving object stopped for 3 - 4 secs? Maybe
   they stop for garby's way? Or is there any way you can think to handle this?"
4. Phone app: the route line should read "Collection point → Base" when going back, the dot
   should become an arrow, and notifications for Blocked, reached points and other important
   matters. Then: "I don't have an android studio available now, so just prepare the app, apply
   the changes, and skip the checking". The app part is in its own repository's
   `PATCH_NOTES.md`; it is not built.
5. "Could you double check with max effort?"

Builds: executor and Pi `PARKCLOSE-20261119`. The S3 bridge is unchanged.

## What today's floor log showed

`~/garby-logs/bridge.log`, 14:48–15:01 (copy: `artifacts/park-close-2026-11-19/`):

- Both parkings ended on the executor's wall stop, with plenty of calibrated travel left:
  `[PARK rear=ALIGNED err=-0.63 distance=82.0]` then `[PARK rear=WALL_REACHED gap=0.9 left=4047]`
  at B (14:57), `distance=77.5` then `left=4823` at A (15:00). The executor running was
  `STATUS-20261119` (its `[PARTS ...]` line reached the status mirror), which has the Nov 18 wall
  stop.
- At 14:58 the executor's own centring measured the wheels: `[HEADING CENTER learn k=0.50]` and
  `k=0.52`, actual over assumed travel. The wheels cover about half the distance `STEPS_PER_CM`
  assumes (1600 steps/rev, 65 mm); 3200 steps/rev would give 0.50. This was the open question in
  `docs/navigation-2026-11-11.md`.
- With that, both parkings left the LiDAR about 42–44 cm from the wall. With the assumed 30 cm
  from LiDAR to rear edge, that is a 12–14 cm gap. The 5 cm stop also counted the travel since
  the last scan and the braking at the header's distance per step, twice the real one. The model
  with these numbers and the old code parks 11.0 cm (B) and 11.4 cm (A) off the wall.
- The centre turn: at 14:55:11 the leaving straight (8200 steps) ended at the hallway centre, and
  the station rule ended with that step. At 14:55:12 `Front clearance blocked (FRONT_BOX)` held
  the left turn: the far hallway wall was inside the 95 cm front box. It went to low power at
  14:55:22. At 14:55:23 a read-only change from the phone latched the operator stop, and after
  Continue at 14:55:31 the robot turned. The only hold on the leaving straight itself was 1 s of
  `FRONT` at 14:55:10.
- `MAIN_EXECUTOR_CODE/pointsRun.ino`, saved at 15:06:55, had a stray `s` on line 59 that broke
  every executor build. It is removed. The same save changed the long hallway from 610000 to
  615000 steps on both routes; that change is kept as the owner's.

## 1. Parking against the wall

Executor (`backIntoPlace`, constants in `HeadingControl.h`). Every gap is to the nearer rear
corner: the wall distance less `PARK_REAR_EDGE_CM` × cos(skew) and `PARK_HALF_WIDTH_CM` ×
sin(skew).

1. It backs at `BACKING_SPEED` as before, and brakes when a fresh scan shows the gap could be
   `PARK_APPROACH_GAP_CM` (6 cm) at the next stop. On this robot that leaves about 10–13 cm.
2. It stands, waits 250 ms, takes two agreeing still scans (their mean distance) and creeps 90%
   of the gap over `PARK_WALL_GAP_CM` (1.5 cm) at `PARK_CREEP_SPEED` (1000 steps/s). The creep is
   converted with the travel per step this parking measured: still-scan distances against wheel
   steps, from at least 5 cm of travel and 2 cm of wall. Then it measures again. It is parked
   within 0.7 cm of the target, after 5 creeps, or when the calibrated steps run out; the
   calibrated steps are still the limit.
3. Each creep needs `GO:BACK` and keeps the rear-wall loss/drift brake. A contact guard also
   brakes it when a scan shows the corner could reach 0.5 cm, counting 1.3 times the measured
   travel per step.
4. Beside the wall there is no correction spin: within the approach gap, or with the wall nearer
   the LiDAR than the Pi's 50.4 cm spin circle (`PARK_SPIN_CLEAR_CM`). That also covers a parking
   held part-way in or continued after a stop. Before this, such a spin waited for good on the
   spin sweep (the held case at B reported on 2026-11-18). More than 2 degrees off square ends
   the parking where it stands (`[PARK rear=SKEWED]`). A wall unseen for 5 s does the same
   (`[PARK rear=NEAR_WALL_LOST]`): never frozen beside the spot, never moved without the wall.

Pi: during a route's backing step, returns on the fitted parking wall no longer count in the
2 cm bands beside the rear half, as in the rear box since Nov 18. At 1.5 cm the wall's own
returns at the rear corners reach those bands, from range noise or a degree of skew, and would
have held the last creep. Any other return in a band still holds.

New lines: `[PARK rear=CLOSING gap=.. creep=..cm k=..]` per creep and
`[PARK rear=WALL_REACHED gap=.. left=.. k=.. creeps=..]` at the end. The motion status while
creeping is `PARK:CLOSING_IN`, shown as "Parking: closing in on the wall".

Model (`tests/firmware/test_rear_parking.cpp`: wall readings 250 ms late with 0.5 cm noise, rear
corners 30 cm behind the LiDAR):

| Case | Old code | New code |
| --- | --- | --- |
| B: wall 82 cm, k = 0.50 | 11.0 cm | 2.1 cm |
| A: wall 77.5 cm, k = 0.52 | 11.4 cm | 1.5 cm |
| k = 1.00 (header right) | 6.9 cm | 1.7 cm |
| k = 1.30 | 5.4 cm | 2.3 cm |
| deep spot, wall 120 cm, k = 0.50 | 12.3 cm | 1.2 cm |

Over 112 runs per setting (k 0.45–1.3, walls 55–100 cm), it ends 1.06–2.67 cm off the wall
(mean 1.67, never nearer than 1.06) with 0.5 cm noise per scan, and 0.79–2.83 cm with 1 cm. Even
a pessimistic 1.5 cm of noise came no nearer than 0.31 cm. Parking takes about 4–6 s longer.
These are model results, not floor results.

What decides "almost touching" on the floor: `PARK_REAR_EDGE_CM` (executor) and
`GARBY_CHASSIS_REAR_CM` (Pi), both 30 and never measured. If the rear edge is more than 30 cm
behind the LiDAR, the robot will touch the wall; if less, the gap is larger by the difference.
The LiDAR also has to fit the wall from about 31.5 cm: that needs about ±52 degrees of wall in
view, against ±43 degrees at the 43 cm where it worked today.

Unchanged: `STEPS_PER_CM`, the speeds, the route steps. Parking closer means the 8200-step
leaving straight ends about 10 cm before the centre; the pre-run centring sidesteps that, as it
did 20.8 cm today.

## 2. The centre turn

The executor adds `STEP_CENTRE_TURN` (8) to the step notice of a turn that comes right after a
route's leaving steps: `[LEG:OF:2/7:L:8]` and `[LEG:RF:2/7:L:8]`. It is computed from the route
table, so it is never in a table and also works after Continue run. The turn before parking
stays an ordinary turn.

While that notice is fresh, the link is up, a route runs and the executor reports it is stopped
or spinning, the Pi's front group holds only on a moving object predicted to reach the robot.
The front sectors, the front box and the slow zone do not hold the spin, and the zone list shows
`CENTRE_TURN_FRONT_IGNORED`. Still holding: the spin sweep `T=` over the whole scan (a wall
inside the 50.4 cm circle the body sweeps still holds the turn), side clearance, missing or
stale scans, and the sonar's survey of the spin circle. A straight drive, a lost notice or
missing `[DRIVE]` puts the ordinary limits back.

On "only detects human beside it to stop": during that turn, yes. It stops for moving things,
people included, and for anything inside the circle it would actually sweep. On the leaving
straight the station rule leaves the walls out, as before. A bin or box in front still stops it
there, because it would drive into it. With the closer parking the turn also comes about 10 cm
earlier, so the far wall is likely outside the 95 cm box anyway.

## 3. People who stop for GARBY

The Pi's real tracker, simulated with the robot standing still:

- A walker approaching head-on who stops 2 m away: the moving-object stop releases 0.83 s after
  they stop.
- One passing beside the path who stops: 0.78 s after.

So GARBY already goes on by itself about a second after someone stands still, sooner than 3–4 s.
Someone standing in its way still holds it, like any obstacle: in the front box, which reaches
65 cm ahead of the front edge, or inside the spin circle during a turn. The buzzer chirps while
it is held, which tells them to step aside. Wheels covering half the reported speed made no
false stops past still posts (3 seeds). No code change.

## 4. Phone app (prepared, not built)

The route line, the arrow, reverse to start drawn the way it really goes, and alerts.
`Garby_MobileApp/PATCH_NOTES.md` has the details. Nothing there was compiled or run.

## Verification

Commands, results and hashes: `artifacts/park-close-2026-11-19/VERIFICATION.md`. Each new check
was run against the pre-change copies in `artifacts/park-close-2026-11-19/before/` and failed
there.

## Upload and deployment

- **MCU upload requirement: Executor only.** Upload the whole `MAIN_EXECUTOR_CODE` sketch
  (`PARKCLOSE-20261119`). The S3 bridge is unchanged. Nothing was flashed.
- Pi: the whole `RasPi/` directory (`PARKCLOSE-20261119`), deployed by restarting
  `garby-bridge.service`. It works with the current executor: the centre-turn rule waits for
  the new executor's flag, and until the flash the parking is the old one.
- App: prepared in `Garby_MobileApp/`, to build on the Windows PC.

## Floor checks (supervised, emergency stop at hand)

1. Measure the distance from the LiDAR's centre to the robot's rearmost point. If it is not
   30 cm, set `PARK_REAR_EDGE_CM` (executor) and `GARBY_CHASSIS_REAR_CM` (Pi) to it, both
   together, before trusting "almost touching".
2. Park at B and at A. The log shows `[PARK rear=CLOSING ...]` lines, then
   `[PARK rear=WALL_REACHED gap=.. k=..]` with k about 0.5. Measure the real gap with a ruler;
   a difference from the logged gap is an error in step 1's distance.
3. Leaving a spot: at the centre the log shows `CENTRE_TURN_FRONT_IGNORED` and the turn starts
   without a `FRONT_BOX` hold.
4. Walk toward the robot and stop 2 m away, not in its way: it should carry on about a second
   after you stand still.
