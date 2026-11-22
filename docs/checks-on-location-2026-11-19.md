# Checks-on runs, location memory and final backing — 2026-11-19

The owner asked Claude to investigate why read-only ran better than checks-on, strengthen
nudging near a wall, retain Base/Collection point across shutdowns, restrict obstacle sonar
to long hallway runs, and back farther when parking. Codex resumed the interrupted edits.
The owner's follow-up specified **300 steps backwards** for the parking addition. No Android
change or rebuild is required for this task.

## What the checks-on rundown found

The saved floor log is
`artifacts/checks-on-location-2026-11-19/floor-2026-11-19-1450-1712.log`.

- Steering permission was independently vetoed even when a path was clear. CF used the
  nearest of FRONT and both front diagonals. A wall beside the robot can appear inside the
  bridge's 60 cm global steering veto, leaving no correction away from it. CF now covers
  FRONT and every valid return inside the chassis-width swept corridor ahead. CL/CR keep
  the same side veto. A single thin return is retained, and exact side-axis returns are
  excluded from the forward corridor despite floating-point angle residues.
- This changes steering permission, not path permission. A front-diagonal wall that
  genuinely trips the unchanged PATH distance limit still stops the route. Read-only
  intentionally bypasses the selected group's distance holds and therefore cannot be an
  equivalent acceptance test. Missing/stale data, side checks, the spin sweep and heading
  feedback retain their existing scopes. Changing read-only during a run deliberately
  latches the operator stop; the log's 14:55:23 stop is that expected action.
- Nudging was not absent throughout the run: the 16:45:02 summary says `hold=1`, MPU valid,
  407 wall scans and 405 fusion updates. The 14:58:38 report includes a lateral estimate
  `y=+38.4`, which by itself cannot establish the robot's physical offset. Doorway/post
  width changes could reseed lateral position from an inconsistent pair. The executor now
  retains the learned width and chooses the midpoint or single-wall estimate nearest its
  current position when the pair disagrees on width.
- The ordinary centring bound was always 5 degrees. It now grows progressively from
  5 degrees at 10 cm offset to 15 degrees at 35 cm, after three consecutive agreeing lateral
  scans. Rejected/missing lateral evidence and reseeding remove that extra permission.
  The 2 cm deadband, 5/2 cm hysteresis, independent scan IDs, inner wheel-cut bound and
  per-side steering vetoes stay. Missing walls still leave gyro heading hold.
- At 16:45:02 the route faulted at the long straight's end, in the same second that an
  object requested caution speed. The old exit condition rejected any nonzero remaining
  mean travel after the wheels stopped. Injected early ramp stops reproduce that failure;
  the straight and short moves now finish the original remaining travel behind the same
  motion gates, faulting after repeated restarts without progress. New summaries include
  `left` and `restarts`. Recovery refuses to drive a wheel backward if it stopped past its
  target. The coincidence does **not** prove a FastAccelStepper defect:
  Claude's corrected real-library ramp experiment completed all six sequences normally.
- Later diagnostics show bridge MPU `NOT_FRESH` faults (for example 17:02:34). Those are
  independent heading holds; this task does not diagnose or fix the sensor/power cause.

## Sonar scope

Obstacle sonar now holds/slows a route only while `safeMoveDistance` drives the long
hallway straight with nudging enabled. That scope includes its start gate and all holds,
and the reverse-to-start traversal of that hallway. Calibration bumps, leaving steps,
pre-run centring, turns and parking use LiDAR without sonar holds or pre-spin surveys.
Pings/sweep telemetry continue. Developer tests keep their explicitly selected sensors;
confirmed SONAR_OFF still cancels pings and parks the servo. Bin-level ultrasonic is
unaffected. Low objects outside the LiDAR plane are not covered on the excluded route moves.

## Location remembered through shutdown

`RasPi/route_place.py` persists the route place to
`~/.local/state/garby/route-place.json`, overridden by `GARBY_ROUTE_PLACE_FILE`. Preserve
that file and the runtime user when deploying.

| Evidence | Record |
| --- | --- |
| OUTBOUND COMPLETE | POINT_B, Disposal area |
| RETURN COMPLETE at IDLE | POINT_A, Station |
| REVERSE COMPLETE with that session's reverse LEG | Outbound reversed -> A; return reversed -> B |
| OUTBOUND / RETURNING / REVERSING | IN_TRANSIT, keeping lastArrival |
| Boot, reconnect, IDLE, faults, developer tests | Preserve existing record |

The existing `devices/<id>/status/location`, `isAtStation`, `locationUpdatedAt` and
`lastArrival` fields serve the current app. Atomic local replacement is serialized with
state changes; failed saves retry on duplicate evidence without renewing confirmation
time. With no local record, the Pi adopts the database place and original timestamps.
Failed first reads retry every 30 s in the connection worker without writing UNKNOWN over
the remote record; local route evidence wins a racing read. Reverse completion now reaches
the place consumer instead of returning immediately after log handling. Terminal/unknown
reports clear unfinished reverse identity so a delayed completion cannot invent arrival.
This is last route evidence, not measured localization; carrying the robot is not detected.

## The 300-step backward addition

Both routes' final backing budgets grow from 10100 to **10400** steps. The ordinary
rear-wall parking phase reserves 300 of those for one final adjustment at
`PARK_CREEP_SPEED` (1000 steps/s). It requests the 300 even when the ordinary wall finish
left unused calibrated travel, then ends; it does not repeatedly add another 300.

Every adjustment still requires GO:BACK and rear-wall/heading evidence. The predicted
0.5 cm rear-corner contact guard can shorten it. Rear loss or skew stops it without a
correction spin beside the wall. Holds retain the remaining adjustment; the RAM checkpoint
saves that count separately, so Continue cannot replay the ordinary parking or another
300. Logs identify `EXTRA_BACK steps=..`, `EXTRA_DONE steps=.. left=..`, and loss/skew exits.

The owner requested steps, so the assumed chassis outline was not recalibrated.
`PARK_REAR_EDGE_CM` and `GARBY_CHASSIS_REAR_CM` remain 30 cm, unmeasured. At the floor's
observed travel scale of about 0.5, 300 steps would be roughly 1.9 cm, before guards/ramps.
At set speed the adjustment lasts only 0.3 s; a 250 ms LiDAR delay plus a scan interval can
exceed that. Tests prove response to delivered evidence, not instant detection of a new
physical obstacle. Neither step counts nor simulated gaps establish physical clearance.

## Verification and deployment

Exact commands, results, before/after source hashes and the compiled executor image are
recorded in `artifacts/checks-on-location-2026-11-19-codex/VERIFICATION.md` and its manifests.
Final checks passed: 791 Pi tests (51 Tk/display and one optional Android check skipped),
1034 firmware host checks including C++11 parsing, source sanity and the actual ESP32
executor target (443638 bytes program storage, 30120 bytes globals).
The directory separates inherited interrupted edits, this continuation's snapshots,
failing regressions and final checks. An invalid reentrant scan mock is explicitly discarded.

**MCU upload requirement: Executor only**, the complete `MAIN_EXECUTOR_CODE` sketch,
build `CHECKSON-20261119`. **Pi deployment:** the whole `RasPi/` directory, same build ID,
including the new helper. Bridge source/protocol is unchanged. Earlier pending executor
work is included in this image; no separate intermediate executor flashes are needed.
Earlier bridge requirements and installed firmware identity remain separate historical
evidence. No upload, runtime restart, live robot command, SMS or database mutation was
performed by this software task. Runtime adoption/publication is tested with a substituted
database. Physical centring, braking, measured gap, app persistence and full floor routes
still need supervised acceptance after deployment.
