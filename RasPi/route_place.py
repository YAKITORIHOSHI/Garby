"""Where GARBY last stopped at the end of a route (owner, 2026-11-19).

"The database should always record the current location of garby: if garby was parked
successfully on the collection area it should remember it every time, and the same goes
for the base." The Raspberry Pi is shut down at the collection point while the bag is
changed, and the robot is switched off and on with it, so the place is kept in a small
file on the Pi as well as in the database, and nothing but route evidence changes it:

* the executor's [OUTBOUND COMPLETE] (state AT_DESTINATION): parked at the collection
  point, POINT_B;
* [RETURN COMPLETE] at IDLE: parked at the station, POINT_A;
* [REVERSE COMPLETE]: back where the reversed route began (outbound: POINT_A, return:
  POINT_B), from the route letter of that run's last [LEG:..] notice;
* a route that moves (OUTBOUND, RETURNING, REVERSING): IN_TRANSIT.

A Pi start, a lost Bluetooth link, an emergency stop, IDLE after a restart, a route fault
or a Developer test change nothing: until 2026-11-19 each of them wrote UNKNOWN over the
last arrival. Since the evening of 2026-11-19 the Developer may also set POINT_A or POINT_B
by hand (set_by_operator, source OPERATOR), and route_policy.py starts routes from it. This
is the record of the last confirmed arrival, never localization: a robot carried away by
hand is not noticed, and the record says so only through its source and time.
"""
import json
import logging
import os
import threading
import time
from pathlib import Path

logger = logging.getLogger("route_place")

POINT_A = "POINT_A"
POINT_B = "POINT_B"
IN_TRANSIT = "IN_TRANSIT"
UNKNOWN = "UNKNOWN"
POINTS = (POINT_A, POINT_B, IN_TRANSIT)
MOVING_STATES = ("OUTBOUND", "RETURNING", "REVERSING")
NAMES = {POINT_A: "Base", POINT_B: "Collection area"}  # the owner's names (2026-11-19 evening)


def default_path():
    configured = os.environ.get("GARBY_ROUTE_PLACE_FILE")
    if configured:
        return Path(configured).expanduser()
    return Path.home() / ".local" / "state" / "garby" / "route-place.json"


class RoutePlace:
    """Thread-safe last route place, saved on every change."""

    def __init__(self, path=None, *, clock=time.time):
        self.path = Path(path) if path is not None else default_path()
        self._clock = clock
        self._lock = threading.Lock()
        self._point = UNKNOWN
        self._source = ""
        self._at_ms = 0          # when the point last changed
        self._arrival = None     # {"point", "name", "confirmedAt", "source"} of POINT_A/B
        self._reverse_route = ""  # "O"/"R" of the reverse run in progress
        self._bin_to_empty = False  # back at the Base, the bin not seen emptied since
        self._dirty = False      # retry a failed disk save on repeated route evidence
        self._load()

    # ---- state ----
    @property
    def point(self):
        with self._lock:
            return self._point

    @property
    def bin_to_empty(self):
        """GARBY drove back to the Base and its bin has not been seen emptied since: no threshold
        may start the next run (owner, 2026-12-24: it "randomly runs again going to Collection").
        Kept here because the executor's own hold ends with its power or 18 s without the Pi."""
        with self._lock:
            return self._bin_to_empty

    def on_bin_emptied(self):
        with self._lock:
            if self._bin_to_empty:
                self._bin_to_empty = False
                self._save(self._record_locked())

    def snapshot(self):
        """(point, changed-at ms, last arrival dict or None)."""
        with self._lock:
            return self._point, self._at_ms, dict(self._arrival) if self._arrival else None

    # ---- evidence ----
    def note_leg(self, route, reverse):
        """A [LEG:..] notice: remember which route a reverse run drives back."""
        if reverse and route in ("O", "R"):
            with self._lock:
                self._reverse_route = route

    def on_state(self, state):
        """The executor's state. True when the place changed."""
        with self._lock:
            # Reverse completion is emitted before its terminal state. A stop,
            # reset, test or lost session must not leave an old reverse notice
            # available to invent an arrival on a later delayed completion.
            if state != "REVERSING":
                self._reverse_route = ""
            if state == "AT_DESTINATION":
                return self._set_locked(POINT_B, "OUTBOUND_COMPLETE")
            if state in MOVING_STATES:
                return self._set_locked(IN_TRANSIT, state)
        return False

    def on_return_complete(self):
        return self._set(POINT_A, "RETURN_COMPLETE")

    def on_reverse_complete(self):
        with self._lock:
            route, self._reverse_route = self._reverse_route, ""
            if route == "O":
                return self._set_locked(POINT_A, "REVERSE_COMPLETE")
            if route == "R":
                return self._set_locked(POINT_B, "REVERSE_COMPLETE")
        return False  # which route was reversed is not known: it stays in transit

    def set_by_operator(self, point):
        """The Developer's "GARBY is at the Base / Collection area" (owner, 2026-11-19
        evening: "so I can manually change it's location to Base and Collection Area"), after
        the robot was carried, or before a route test from that spot. True when the record now
        says ``point`` (already did, or changed); False for anything but POINT_A/POINT_B."""
        if point not in (POINT_A, POINT_B):
            return False
        with self._lock:
            self._reverse_route = ""
            if point != self._point:
                self._set_locked(point, "OPERATOR")
            elif self._dirty or self._bin_to_empty:
                self._bin_to_empty = False
                self._save(self._record_locked())
        return True

    def source(self):
        with self._lock:
            return self._source

    def adopt(self, point, arrival=None, *, changed_at_ms=None):
        """The database's record, taken only when this Pi has none of its own (the
        first start with this module). True when it was taken."""
        if point not in POINTS:
            return False
        with self._lock:
            if self._point != UNKNOWN:
                return False
            self._point = point
            self._source = "DATABASE"
            self._at_ms = (changed_at_ms if type(changed_at_ms) is int and changed_at_ms > 0
                           else int(self._clock() * 1000))
            if (isinstance(arrival, dict) and arrival.get("point") in (POINT_A, POINT_B)
                    and isinstance(arrival.get("confirmedAt"), int)):
                self._arrival = {"point": arrival["point"], "name": NAMES[arrival["point"]],
                                 "confirmedAt": arrival["confirmedAt"],
                                 "source": str(arrival.get("source") or "DATABASE")[:40]}
            self._dirty = True
            self._save(self._record_locked())
        return True

    # ---- internals ----
    def _set(self, point, source):
        with self._lock:
            return self._set_locked(point, source)

    def _set_locked(self, point, source):
        if point == self._point:
            if self._dirty:
                self._save(self._record_locked())
            return False
        now_ms = int(self._clock() * 1000)
        self._point, self._source, self._at_ms = point, source, now_ms
        self._bin_to_empty = self._came_back()
        if point in (POINT_A, POINT_B):
            self._arrival = {"point": point, "name": NAMES[point], "confirmedAt": now_ms,
                             "source": source}
        # Serialize the atomic disk replacement with the evidence change;
        # another callback must not save an older arrival after a newer move.
        self._dirty = True
        self._save(self._record_locked())
        return True

    def _came_back(self):
        return self._point == POINT_A and self._source in ("RETURN_COMPLETE", "REVERSE_COMPLETE")

    def _record_locked(self):
        return {"point": self._point, "source": self._source, "at": self._at_ms,
                "arrival": self._arrival, "binToEmpty": self._bin_to_empty}

    def _load(self):
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, ValueError) as exc:
            logger.warning("Route place file %s unreadable (%s); starting with no record",
                           self.path, exc)
            return
        if not isinstance(data, dict) or data.get("point") not in POINTS:
            logger.warning("Route place file %s has no usable record; starting with none",
                           self.path)
            return
        self._point = data["point"]
        self._source = str(data.get("source") or "")[:40]
        self._at_ms = data.get("at") if isinstance(data.get("at"), int) else 0
        self._bin_to_empty = data.get("binToEmpty", self._came_back()) is True
        arrival = data.get("arrival")
        if (isinstance(arrival, dict) and arrival.get("point") in (POINT_A, POINT_B)
                and isinstance(arrival.get("confirmedAt"), int)):
            self._arrival = {"point": arrival["point"], "name": NAMES[arrival["point"]],
                             "confirmedAt": arrival["confirmedAt"],
                             "source": str(arrival.get("source") or "")[:40]}

    def _save(self, record):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_name(self.path.name + ".tmp")
            with temporary.open("w", encoding="utf-8") as stream:
                json.dump(record, stream)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            self._dirty = False
        except OSError as exc:
            # The database still gets the place; only a later Pi start would miss it.
            logger.warning("Route place not saved to %s: %s", self.path, exc)
