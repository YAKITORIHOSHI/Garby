# LiDAR near range (~0.2 m) — investigation, 2026-11-20

Owner: "Can you optimize the lidar? it seems like it was having a hard time reading what's
closer to it like .2 meters can't be read sometime. Please investigate the issue, if you cannot
do something about it then leave it as is."

Result: **no code changed.** The near-range gaps come from the sensor, and the software does not
lose them. One configuration item explains a second kind of "not read at 0.2 m"; it needs a tape
measure, not code. Evidence: `artifacts/lidar-near-range-2026-11-20/` (scripts, outputs, and 60
live scans recorded passively at 15:29 by a `/scan` subscriber; nothing was sent to the robot).

## What was checked

* **Driver settings** (`final_w_serial.py` launch): `range_min:=0.1`, `range_max:=8.0`,
  `sample_rate:=3`, `intensity:=false`, `fixed_resolution:=false`. Nothing between 0.1 and 8 m is
  dropped.
* **ROS node** (`ydlidar_ros2_driver_node.cpp`): writes every point at or above `range_min` into
  its angle bin; no filters are used.
* **SDK** (`~/.local/src/YDLidar-SDK`, `YDlidarDriver.cpp`/`CYdLidar.cpp`): a range becomes 0 only
  when the X3 itself reports distance 0, outside min/max, or for sun/glass flags, which apply only
  in an intensity mode the X3 is not run in. The triangle-LiDAR angle correction is applied (about
  -1.8 degrees at 0.2 m), which is correct.
* **Pi** (`scan_frame.build_scan_frame`, `bridge_core.partition_lidar_samples`): drops only
  returns below `range_min` (0.1 m).

## What the X3 does at 0.2 m (six recordings, 749 scans)

`near-dropouts.txt`: fraction of rays reading nothing *between* neighbours that read one surface.

| Surface distance | Rays missing |
|---|---|
| 0.15-0.35 m, flat (walls, the station, a box side) | 0.8-2.9% in four recordings |
| 0.35-8 m | 1.5-15% |
| ~0.2 m, small objects and edges (Nov 12 bench, today's bench) | 70-79% |

So the X3 reads close *flat* surfaces better than far ones. It is close *small* things and
*edges* where most rays come back empty: today a ~2 cm-wide object at 0.20-0.22 m returned 0-5 of
its ~16 rays per scan (13-49% per ray). This is the X3's triangulation optics: its camera sits
beside its laser, and at close range the edge of a small object hides the laser spot from the
camera. No setting changes that; the nearest valid returns in the recordings are 0.185-0.22 m.

## Does it reach the holds?

`near-persistence.txt`: per scan, is a close thing (< 0.35 m) seen at all in a direction?

* Within a hold-sized window (+-10 degrees), close things were seen in **every** scan in five of
  the six recordings; today's live scans missed **one** scan at most. The one longer gap (Nov 16
  bench, 7 scans) is a hand moving from 0.31 to 0.24 m across the window's edge, not a dropout.
  Narrow +-3-degree windows (one thin edge alone) do lose 2-8 scans in a row; the map shows that
  as a patchy, flickering object.
* The sector limits hold on the nearest return of the last 3 scans (`_quick_min`, about 0.5 s).
* The chassis zones are per scan, but a release needs the bridge's 2 clear packets and then the
  executor's 2 GO packets at least 80 ms apart, with the Pi sending at most one packet per 150 ms:
  3 clear packets over at least 300 ms, which always span two scans. One scan that misses an
  object cannot start the motors.

Software that remembered close points across scans (or drew them on the map) would add stop or
display evidence the scans do not support, and while driving it would hold on points the robot has
already passed. Not done: the measurements give it nothing to fix.

## The other "not read at 0.2 m": the body outline

The Pi treats every return inside the chassis outline as the robot itself, for the front box,
slow zone, side bands, rear box, leaving contact guard and spin sweep. The outline is unmeasured:
without `/etc/default/garby-bridge` (it does not exist on this Pi) the defaults put the LiDAR in
the middle of a 60 x 60 cm body, 30 cm from every edge. A real object 20 cm from the LiDAR is then
"inside the robot" for those zones (the sector limits and the map still use it).

The recorded station parking (`artifacts/manual-disposal-hold-2026-11-14/scans-base.npz`) shows the
wall 22.1-22.3 cm straight behind the LiDAR, with 230-244 returns per scan inside the default
outline. The robot cannot overlap its wall, so its **rear edge is at most ~22 cm behind the LiDAR,
not 30**. Anything between ~22 and 30 cm behind it is outside the body but ignored by the rear
zones. The front and the LiDAR's lateral offset are likely off too.

To fix this, measure from the LiDAR's spin axis to the front, rear, left and right edges, and set
`GARBY_CHASSIS_FRONT_CM`, `GARBY_CHASSIS_REAR_CM`, `GARBY_CHASSIS_WIDTH_CM`,
`GARBY_LIDAR_Y_OFFSET_CM` (and `GARBY_ROTATION_X_CM` for the axle) in `/etc/default/garby-bridge`
(`RasPi/garby-bridge.env.example`). `GARBY_CHASSIS_REAR_CM` must match the executor's
`PARK_REAR_EDGE_CM` (30 now), so changing the rear also changes where the parking contact guard
stops: if the rear edge really is 22 cm behind the LiDAR, today's guard stops with the rear about 8 cm short of the wall (an estimate from the guard's arithmetic, not a measurement). That is parking, which the
owner asked to keep as is for now, so it is left for the owner's decision with the measurements.
