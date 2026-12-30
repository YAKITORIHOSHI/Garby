"""Lone LiDAR returns that are not there: window glare and other speckle (2026-11-21, 2026-12-24).

Owner, 2026-11-21: "There was a 'Green Dot' in front of garby, there was nothing actually
there ... it was a window reflection". Owner, 2026-12-24: "it was just a random dot floating and
when we look for it there was nothing". The X3 measures range by triangulation; bright light
reaching its camera gives a return at a false range in that direction. The floor logs of
2026-11-21 to 2026-12-05 show them as FRONT stops of ONE or two rays, 0.1-0.95 m away, at one
bearing for minutes (+19 deg, +8..+13 deg) with a range that wanders. They stay with GARBY:
Dec 5 13:14:00-13:14:29, driving and standing, 0.76, 0.72, 0.73 and 0.59 m at +10..+13 deg.

The first rule (2026-11-21) let one ray count once the two scans before it had a return at its
place, give or take 6 cm and half of GARBY's own travel. At 54 cm/s that is 10.7 cm, more than
GARBY moves in a scan, so a dot travelling along with GARBY passed; so did one that hung in one
place while GARBY stood, and held it there.

The rule now. The scan is cut into segments of neighbouring returns that join up
(``motion_tracker.segment_scan``). Three returns or more count at once. One or two returns
nearer than LONE_RANGE_CM (under 2 cm wide at 0.7 m) count only as a real thing:

* SOLID: three or more returns within SOLID_CM at its place on one of the last SOLID_SCANS scans,
  joined up or not, as a chair leg (2.2 cm: two to four rays at 0.7 m) or a dark thing gives; or
* PROVEN: seen on PROOF_SIGHTINGS scans, each where GARBY's travel since the one before puts a
  thing standing on the floor, over PROOF_TRAVEL_CM of that travel. A dot that goes with GARBY,
  or wanders, never does that.

Once real it stays real while it keeps being seen, GARBY standing or not. Farther returns, which
hold nothing, and every return while GARBY's own motion is unknown keep the first rule. With no
scan to compare (the first, a gap in the scans) everything counts. A return that does not count is
taken out for every consumer: its ray reads NaN, as a ray with no return does, and it is not drawn.
Missing or stale scans hold exactly as before.

Cost: a thing narrower than about 2 cm that GARBY has not driven toward (a bare rod or wire put
down in front of it) holds only once GARBY has driven about 30-50 cm toward it.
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

# The first rule: scans before a segment of this many returns counts (index: its returns).
CONFIRM_SCANS = {1: 2, 2: 1}
MATCH_CM = 6.0                  # still: p99 1.3-3.6 cm, p99.9 5.4-8 cm on live scans
EGO_SLACK = 0.5                 # share of the robot's own motion allowed as error ([DRIVE] is wheel speed)
MAX_SCAN_GAP_S = 0.6            # the X3 scans every ~0.17 s; a longer gap starts the history again
UNKNOWN_SPEED_CM_S = ROBOT_MAX_SPEED_CM_S
UNKNOWN_TURN_DPS = 120.0        # no [DRIVE] report: any spin the executor could be making
LOG_RANGE_CM = 200.0            # taken-out returns nearer than this are counted for the log
# Lone returns nearer than this need proof; the farthest limit they could trip is 160 cm ahead.
LONE_RANGE_CM = 200.0
SOLID_CM = 8.0                  # a dark or shiny thing returns only some of its rays
SOLID_SCANS = 6                 # about 1 s
PROOF_SIGHTINGS = 6
PROOF_TRAVEL_CM = 25.0
PROOF_MATCH_CM = 4.0            # range noise and the [DRIVE] report's 4 cm/s steps over one scan
PROOF_EGO_ERROR = 0.2           # share of the travel: wheel speed against the floor


@dataclass(frozen=True)
class SpeckleResult:
    ranges: Any                 # the scan's ranges, taken-out rays NaN (the input when none)
    frame: Any                  # ScanFrame without the taken-out returns
    dropped: int = 0            # returns taken out of this scan
    nearest: Any = None         # (range cm, bearing deg + = left) of the nearest taken out
    near: int = 0               # of them, nearer than LOG_RANGE_CM (for the log)


class _Past:
    """An earlier scan's returns, kept where they would be now had they stood still."""

    def __init__(self, x, y, solid):
        self.x, self.y, self.solid = x, y, solid
        self.travel = self.turn = 0.0   # GARBY's since then: cm, rad (magnitudes)

    def has_return_near(self, qx, qy, tolerance, solid_only=False):
        if not len(self.x):
            return False
        near = np.hypot(self.x - qx, self.y - qy) <= tolerance
        return bool(np.any(near & self.solid if solid_only else near))


class _Lone:
    """One or two returns followed from scan to scan."""

    def __init__(self, x, y, real):
        self.x, self.y = x, y           # where it was last seen, carried with GARBY's motion
        self.start = (x, y)             # where its first sighting would be now had it stood still
        self.travel = self.step = 0.0   # cm GARBY's motion has carried it: since then, since last seen
        self.error = 0.0                # cm GARBY's changing speed leaves open since it was last seen
        self.sightings, self.missed = 1, 0
        self.real = real


class SpeckleFilter:
    """Remembers about a second of scans; ``apply`` takes this scan's speckle out."""

    def __init__(self, rotation_x_cm=0.0, lidar_y_cm=0.0):
        self.rotation_x_cm = float(rotation_x_cm)
        self.lidar_y_cm = float(lidar_y_cm)
        self._history = deque(maxlen=SOLID_SCANS)   # _Past, oldest first
        self._last_time = self._last_motion = None
        self._lone = []

    def reset(self):
        self._history.clear()
        self._last_time = self._last_motion = None
        self._lone = []

    def apply(self, ranges, frame, scan_time, ego=None, now=None):
        """SpeckleResult for one scan acquired at ``scan_time`` (monotonic s).

        ``ego`` is motion_tracker.EgoMotion (or None); ``now`` the monotonic time its freshness
        is judged at. Any failure keeps every return (the caller logs it)."""
        if np is None or frame is None:
            self.reset()
            return SpeckleResult(ranges, frame)
        scan_time = float(scan_time)
        if self._last_time is not None and not 0.0 < scan_time - self._last_time <= MAX_SCAN_GAP_S:
            self.reset()   # a gap, or time going backwards: nothing to compare with
        speed, turn, known = self._motion(ego, scan_time if now is None else now)
        if self._last_time is not None:
            self._carry(scan_time - self._last_time, speed, turn, known)
        self._last_time, self._last_motion = scan_time, (speed, turn) if known else None
        segments = segment_scan(frame.index, frame.xs, frame.ys, frame.rs, frame.angle_increment)
        solid = np.ones(len(frame), dtype=bool)
        lone = [segment for segment in segments if len(segment) in CONFIRM_SCANS]
        for segment in lone:
            k = segment[0]
            solid[segment] = np.count_nonzero(np.hypot(frame.xs - frame.xs[k], frame.ys - frame.ys[k])
                                              <= SOLID_CM) > max(CONFIRM_SCANS)
        keep = np.ones(len(frame), dtype=bool)
        if self._history:
            for segment in lone:
                keep[segment] = self._real(frame, segment, bool(solid[segment[0]]), known)
        self._lone = [lone for lone in self._lone if lone.missed <= (SOLID_SCANS if lone.real else 1)]
        self._history.append(_Past(np.asarray(frame.xs, dtype=float).copy(),
                                   np.asarray(frame.ys, dtype=float).copy(), solid))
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

    def _carry(self, dt, speed, turn, known):
        """Move everything remembered to where it would be now had it stood still."""
        # Speeding up or braking: the middle of the two reports, the rest as error.
        last_speed, last_turn = self._last_motion or (speed, turn)
        open_speed, open_turn = 0.5 * abs(speed - last_speed), 0.5 * abs(turn - last_turn)
        speed, turn = 0.5 * (speed + last_speed), 0.5 * (turn + last_turn)
        c, s = math.cos(-turn * dt), math.sin(-turn * dt)

        def moved(x, y):
            cx = x - speed * dt - self.rotation_x_cm
            return self.rotation_x_cm + cx * c - y * s, cx * s + y * c

        for past in self._history:
            past.x, past.y = moved(past.x, past.y)
            past.travel += abs(speed) * dt if known else UNKNOWN_SPEED_CM_S * dt
            past.turn += abs(turn) * dt if known else math.radians(UNKNOWN_TURN_DPS) * dt
        if not known:
            self._lone = []   # nothing can be proven against an unknown motion
        for lone in self._lone:
            x, y = moved(lone.x, lone.y)
            carried = math.hypot(x - lone.x, y - lone.y)
            lone.travel += carried
            lone.step += carried
            lone.error += (open_speed + open_turn * math.hypot(x - self.rotation_x_cm, y)) * dt
            lone.x, lone.y = x, y
            lone.start = moved(*lone.start)
            lone.missed += 1

    def _real(self, frame, segment, solid, known):
        """These one or two returns are a thing on the floor."""
        near = float(np.min(frame.rs[segment])) < LONE_RANGE_CM
        if not near or not known:
            needed = CONFIRM_SCANS[len(segment)]
            if len(self._history) < needed:
                return True
            slack = EGO_SLACK if known else 1.0
            return all(self._seen(frame, segment, past, slack)
                       for past in list(self._history)[-needed:])
        x, y = float(np.mean(frame.xs[segment])), float(np.mean(frame.ys[segment]))
        solid = solid or any(self._seen(frame, segment, past, PROOF_EGO_ERROR, solid_only=True)
                             for past in self._history)
        lone = self._follow(x, y)
        if lone is None:
            lone = _Lone(x, y, solid)
            self._lone.append(lone)
        lone.real = lone.real or solid
        if not lone.real and lone.sightings >= PROOF_SIGHTINGS and lone.travel >= PROOF_TRAVEL_CM:
            off = math.hypot(lone.start[0] - x, lone.start[1] - y)
            if off <= PROOF_MATCH_CM + PROOF_EGO_ERROR * lone.travel:
                lone.real = True
            else:   # it went along with GARBY: start again from here
                lone.start, lone.travel, lone.sightings = (x, y), 0.0, 1
        return lone.real

    def _follow(self, x, y):
        """The lone return seen before that this one continues, moved here; None for a new one."""
        best, best_cm = None, math.inf
        for lone in self._lone:
            if lone.missed == 0:
                continue   # already continued in this scan
            off = math.hypot(lone.x - x, lone.y - y)
            if off <= PROOF_MATCH_CM + PROOF_EGO_ERROR * lone.step + lone.error and off < best_cm:
                best, best_cm = lone, off
        if best is not None:
            best.x, best.y, best.step, best.error = x, y, 0.0, 0.0
            best.sightings, best.missed = best.sightings + 1, 0
        return best

    def _seen(self, frame, segment, past, slack, solid_only=False):
        """A return of an earlier scan lies where one of this segment's returns is."""
        for i in segment.tolist():
            qx, qy = float(frame.xs[i]), float(frame.ys[i])
            arm = math.hypot(qx - self.rotation_x_cm, qy)
            if past.has_return_near(qx, qy, MATCH_CM + slack * (past.travel + past.turn * arm), solid_only):
                return True
        return False
