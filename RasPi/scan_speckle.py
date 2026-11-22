"""Lone LiDAR returns that are not there: window glare and other speckle (2026-11-21).

Owner, 2026-11-21: "There was a 'Green Dot' in front of garby, there was nothing actually
there ... it was a window reflection" (phone map, 15:45). The floor log of that afternoon
(artifacts/ghost-rear-bumps-2026-11-21) held the long hallway run for minutes on FRONT stops
made of ONE ray: 0.62-0.76 m at +19 deg while it stood (15:28:50-15:30:11), then 0.13-0.85 m at
+4..+14 deg while it drove (15:30:35-15:32:31), some inside the robot's own outline, and it
tracked them as "moving objects 0.0 m from the robot". The map showed one at 0.8 m, +21 deg.
The X3 measures range by triangulation; bright light reaching its camera (a sunlit window)
gives a return at a false range in that direction. Such a return stands alone (no neighbouring
ray agrees with it) and does not stay where it was from one scan to the next. A real thing
does: a still robot sees a still return within 1-4 cm of where it was one scan before (p99,
today's live scans), and a driving robot sees it moved by its own travel.

The rule, for every consumer of a scan (sector limits, chassis zones, prediction, hallway
objects, walls, the map): the scan is cut into segments of neighbouring returns that join up
(``motion_tracker.segment_scan``, the tracker's own adaptive breakpoints). A segment of ONE
return counts once each of the two scans before it had a return where it is, after the robot's
own motion since then; a segment of TWO returns once the scan before did; three or more count
at once. A return that does not count is taken out: its ray reads NaN, as a ray with no return
does, and it is not drawn. With no history to compare (the first scan, a gap in the scans)
everything counts. Taking out a return only ever removes stop evidence the scan history does
not support; missing or stale scans hold exactly as before.

Cost (stated to the owner): a thin thing that returns only one ray (narrower than ~1.4 cm at
1 m, ~0.7 cm at 0.5 m) holds two scans (~0.35 s, ~15 cm at 42 cm/s) later than before, then
stays held while it is seen; two rays, one scan later. A thing that returns one ray only now and
then (a thin edge near the X3's 0.2 m limit) holds on the scans where it returns more, or one
ray three scans running. A ghost that stays put for three scans is not told from a thin rod.
"""
from collections import deque
from dataclasses import dataclass
import math
from typing import Any

try:  # numpy ships with ROS 2 on the Pi.
    import numpy as np
except ImportError:  # pragma: no cover - stripped install: nothing is taken out
    np = None

from motion_tracker import ROBOT_MAX_SPEED_CM_S, segment_scan
from scan_frame import ScanFrame

# Scans before a segment of this many returns counts (index: returns in the segment).
CONFIRM_SCANS = {1: 2, 2: 1}
MATCH_CM = 6.0                  # still: p99 1.3-3.6 cm, p99.9 5.4-8 cm on today's live scans
EGO_SLACK = 0.5                 # share of the robot's own motion allowed as error ([DRIVE] is wheel speed)
MAX_SCAN_GAP_S = 0.6            # the X3 scans every ~0.17 s; a longer gap starts the history again
UNKNOWN_SPEED_CM_S = ROBOT_MAX_SPEED_CM_S
UNKNOWN_TURN_DPS = 120.0        # no [DRIVE] report: any spin the executor could be making
LOG_RANGE_CM = 200.0            # taken-out returns nearer than this are counted for the log


@dataclass(frozen=True)
class SpeckleResult:
    ranges: Any                 # the scan's ranges, taken-out rays NaN (the input when none)
    frame: Any                  # ScanFrame without the taken-out returns
    dropped: int = 0            # returns taken out of this scan
    nearest: Any = None         # (range cm, bearing deg + = left) of the nearest taken out
    near: int = 0               # of them, nearer than LOG_RANGE_CM (for the log)


class SpeckleFilter:
    """Remembers the last two scans' returns; ``apply`` takes this scan's speckle out."""

    def __init__(self, rotation_x_cm=0.0, lidar_y_cm=0.0):
        self.rotation_x_cm = float(rotation_x_cm)
        self.lidar_y_cm = float(lidar_y_cm)
        self._history = deque(maxlen=max(CONFIRM_SCANS.values()))

    def reset(self):
        self._history.clear()

    def apply(self, ranges, frame, scan_time, ego=None, now=None):
        """SpeckleResult for one scan acquired at ``scan_time`` (monotonic s).

        ``ego`` is motion_tracker.EgoMotion (or None); ``now`` the monotonic time its freshness
        is judged at. Any failure keeps every return (the caller logs it)."""
        if np is None or frame is None:
            self.reset()
            return SpeckleResult(ranges, frame)
        scan_time = float(scan_time)
        if self._history and not (0.0 < scan_time - self._history[-1][0] <= MAX_SCAN_GAP_S):
            self._history.clear()   # a gap, or time going backwards: nothing to compare with
        history = list(self._history)
        self._history.append((scan_time, np.asarray(frame.xs, dtype=float).copy(),
                              np.asarray(frame.ys, dtype=float).copy()))
        if not history or not len(frame):
            return SpeckleResult(ranges, frame)
        keep = np.ones(len(frame), dtype=bool)
        motion = self._motion(ego, scan_time if now is None else now)
        for segment in segment_scan(frame.index, frame.xs, frame.ys, frame.rs,
                                    frame.angle_increment):
            needed = CONFIRM_SCANS.get(len(segment), 0)
            if not needed or len(history) < needed:
                continue
            if not all(self._seen_before(frame, segment, past, scan_time, motion)
                       for past in history[-needed:]):
                keep[segment] = False
        dropped = int(np.count_nonzero(~keep))
        if not dropped:
            return SpeckleResult(ranges, frame)
        cleared = list(ranges)
        for ray in frame.index[~keep].tolist():
            cleared[ray] = math.nan
        gone = np.nonzero(~keep)[0]
        k = int(gone[np.argmin(frame.rs[gone])])
        near = int(np.count_nonzero(frame.rs[gone] < LOG_RANGE_CM))
        nearest = (float(frame.rs[k]),
                   math.degrees(math.atan2(float(frame.ys[k]) - self.lidar_y_cm, float(frame.xs[k]))))
        return SpeckleResult(
            cleared, ScanFrame(frame.index[keep], frame.xs[keep], frame.ys[keep], frame.rs[keep],
                               frame.angle_increment, frame.ray_count),
            dropped, nearest, near)

    @staticmethod
    def _motion(ego, now):
        """(speed cm/s + forward, turn rad/s + left, known) of the robot."""
        if ego is not None and ego.fresh(now):
            if ego.mode == "F":
                return float(ego.speed_cm_s), 0.0, True
            if ego.mode == "T":
                return 0.0, math.radians(float(ego.turn_dps)), True
            return 0.0, 0.0, True
        return 0.0, 0.0, False

    def _seen_before(self, frame, segment, past, scan_time, motion):
        """A return of an earlier scan lies where one of this segment's returns is."""
        past_time, px, py = past
        if not len(px):
            return False
        dt = scan_time - past_time
        speed, turn, known = motion
        # Where the earlier returns would be now, had they stood still while the robot moved.
        x = px - speed * dt
        cx, cy = x - self.rotation_x_cm, py
        angle = -turn * dt
        c, s = math.cos(angle), math.sin(angle)
        x, y = self.rotation_x_cm + cx * c - cy * s, cx * s + cy * c
        for i in segment.tolist():
            qx, qy = float(frame.xs[i]), float(frame.ys[i])
            arm = math.hypot(qx - self.rotation_x_cm, qy)
            if known:
                tolerance = MATCH_CM + EGO_SLACK * (abs(speed) * dt + abs(turn) * dt * arm)
            else:
                tolerance = (MATCH_CM + UNKNOWN_SPEED_CM_S * dt
                             + math.radians(UNKNOWN_TURN_DPS) * dt * arm)
            if bool(np.any(np.hypot(x - qx, y - qy) <= tolerance)):
                return True
        return False
