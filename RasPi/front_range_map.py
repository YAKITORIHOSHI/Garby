"""Stationary Developer sweep. Neither its lease nor its returns are path evidence."""

import re
import threading


_SESSION = re.compile(r"[0-9a-f]{8}")
_RESULT = re.compile(r"\[TR:([0-9a-f]{8}):([0-9a-w]):(-1|0|[1-9][0-9]{0,3})\]")
# Right to left on the 4-degree grid. Even bins are also on the original 8-degree grid.
_BINS = "0h1i2j3k4l5m6n7o8p9qarbsctduevfwg"
_LEASE_MAX_MS = 4000
_CONTROLLER_LEASE_S = 1.5
_RELAY_ALLOWANCE_S = 0.25
_KEEP_PERIOD_S = 0.5
_MAP_PERIOD_S = 0.25
_LATEST_MAX_AGE_S = 1.25
_POINT_MAX_AGE_S = 4.0


def _lease(lease, now_ms):
    if not isinstance(lease, dict):
        return None, 0.0
    session, by, expires = (lease.get(key) for key in ("id", "by", "expiresAt"))
    if (not isinstance(session, str) or not _SESSION.fullmatch(session)
            or not isinstance(by, str) or not by.strip() or type(expires) is not int):
        return None, 0.0
    remaining = expires - now_ms
    if not 0 < remaining <= _LEASE_MAX_MS:
        return None, 0.0
    return session, remaining / 1000.0


def _readings(latest, points, now, now_ms):
    at = points[latest][1]
    return {
        "at": now_ms - round((now - at) * 1000), "bin": latest,
        "p": [[index, mm, round((at - stamp) * 1000)]
              for index, (mm, stamp) in points.items()],
    }


class FrontRangeMap:
    """One bounded set of servo bearings shared by the BLE and cloud workers."""

    def __init__(self):
        self._lock = threading.Lock()
        self._select(None)

    def _select(self, session):
        self._session = session
        self._points = {}
        self._latest = None
        self._latest_coarse = None
        self._dirty = False
        self._sent_keep = self._sent_frame = float("-inf")

    def reset(self):
        with self._lock:
            self._select(None)

    def accepts(self, session):
        with self._lock:
            return session == self._session

    def observe(self, line, now):
        match = _RESULT.fullmatch(line)
        if match is None:
            return
        session, code, distance = match.groups()
        bin_index, mm = _BINS.index(code), int(distance)
        if mm > 4000:
            return
        with self._lock:
            if session == self._session:
                self._points[bin_index] = (mm, now)
                self._latest = bin_index
                if bin_index % 2 == 0:
                    self._latest_coarse = bin_index
                self._dirty = True

    def poll(self, lease, *, enabled, now_ms, now, hot=False):
        """Return an optional BLE write with deadline and an optional Firebase frame."""
        session, remaining = _lease(lease, now_ms) if enabled else (None, 0.0)
        with self._lock:
            if session != self._session:
                self._select(session)
            if session is None:
                return None, None

            keep = None
            queue_time = min(_RELAY_ALLOWANCE_S,
                             remaining - _CONTROLLER_LEASE_S - _RELAY_ALLOWANCE_S)
            if queue_time > 0 and now - self._sent_keep >= _KEEP_PERIOD_S:
                keep = (f"[TM:{session}]", now + queue_time)
                self._sent_keep = now

            period = 2 * _MAP_PERIOD_S if hot else _MAP_PERIOD_S
            if not self._dirty or now - self._sent_frame < period:
                return keep, None
            at = self._points[self._latest][1]
            if now < at:  # a BLE callback may have arrived since poll took its clock sample
                return keep, None
            self._dirty = False
            if now - at >= _LATEST_MAX_AGE_S:
                return keep, None
            self._sent_frame = now
            points = {index: sample for index, sample in sorted(self._points.items())
                      if 0.0 <= now - sample[1] < _POINT_MAX_AGE_S}
            frame = {"v": 1, "id": session}
            if self._latest_coarse in points:
                coarse = {index // 2: sample for index, sample in points.items() if index % 2 == 0}
                frame.update(_readings(self._latest_coarse // 2, coarse, now, now_ms))
            if any(index % 2 != 0 for index in points):
                frame["profile"] = _readings(self._latest, points, now, now_ms)
            return keep, frame
