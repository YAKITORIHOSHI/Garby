"""Which route the operator may start from where GARBY is (owner, 2026-11-19 evening).

"The app does not know where garby is; if garby was on the disposal/collection area, the
return to base was not available yet the status says that garby was at collection area."
Until then "Return to Base" needed the executor's own OUTBOUND COMPLETE, which an emergency
stop, a release or a power cycle at the collection area ends (the robot then reports IDLE),
while the Pi's route-place record (route_place.py) still said POINT_B. "Go" (the manual
disposal start, A -> B) was offered from anywhere: on 2026-11-19 at 16:46 it was started at
the end of the hallway after a route fault and drove into a wall.

Now both follow the remembered place:

* Go (A -> B) only from the Base: place POINT_A and the executor IDLE.
* Return (B -> A) from the Collection area: the executor's OUTBOUND COMPLETE (a plain
  ``[RESET:<id>]``) or, with the executor IDLE and place POINT_B, ``[RESET:<id>:B]``.
* Either needs the link up, the emergency stop released and nothing else pending.
* The Developer may set the place by hand (after carrying the robot) whenever no route is
  moving, and may run either route as a test from a place it sets first.

The place is the last route evidence, never measured localization: a robot carried away by
hand is not noticed until someone sets the place. Nothing here grants motion: the executor's
own gates and the Pi's path evidence still decide every move.
"""
from dataclasses import dataclass

POINT_A = "POINT_A"
POINT_B = "POINT_B"
IN_TRANSIT = "IN_TRANSIT"
UNKNOWN = "UNKNOWN"
PLACE_NAMES = {POINT_A: "Base", POINT_B: "Collection area", IN_TRANSIT: "On the way",
               UNKNOWN: "Not known"}
MOVING_STATES = ("OUTBOUND", "RETURNING", "REVERSING", "TESTING")

_STATE_BLOCKS = {
    "OUTBOUND": "GARBY is driving to the Collection area.",
    "RETURNING": "GARBY is returning to the Base.",
    "REVERSING": "GARBY is going back to where its route started.",
    "TESTING": "A Developer test is running.",
    "FAULT": ("GARBY stopped with a route fault. Press the emergency stop, then use Continue, "
              "Reverse to start or Release stop."),
    "UNKNOWN": "Waiting for GARBY to report.",
}
_ON_THE_WAY = ("GARBY stopped on the way. Use Continue or Reverse to start, or ask the "
               "supervisor to set where it is.")
_NOT_KNOWN = "Where GARBY is is not known. Ask the supervisor to set it (Developer)."


@dataclass(frozen=True)
class RouteOffer:
    place: str
    can_go: bool
    go_blocked: str
    can_return: bool
    return_blocked: str
    # Suffix of the return request: "" = [RESET:<id>] over OUTBOUND COMPLETE,
    # ":B" = [RESET:<id>:B] from IDLE at the remembered collection area, None = no return.
    return_suffix: object
    can_set_place: bool
    set_place_blocked: str

    def mirror(self, place_source="", place_at=0):
        """The operator mirror's ``route`` object (the app's contract)."""
        return {
            "place": self.place,
            "placeName": PLACE_NAMES.get(self.place, PLACE_NAMES[UNKNOWN]),
            "placeSource": str(place_source or "")[:40],
            "placeAt": place_at if type(place_at) is int and place_at > 0 else 0,
            "canGo": self.can_go,
            "goBlocked": self.go_blocked[:160],
            "canReturn": self.can_return,
            "returnBlocked": self.return_blocked[:160],
            "canSetPlace": self.can_set_place,
            "setPlaceBlocked": self.set_place_blocked[:160],
        }


def _common_block(robot_state, connected, stopped, busy):
    """Why no route may start now, whatever the place; "" when one may."""
    if not connected:
        return "GARBY is not connected. Wait for the Bluetooth link."
    if stopped:
        return "The emergency stop is on. Release it first."
    if busy:
        return "Another command is still being confirmed. Wait a moment."
    if robot_state not in ("IDLE", "AT_DESTINATION"):
        return _STATE_BLOCKS.get(robot_state, f"GARBY is busy ({robot_state}).")
    return ""


def route_offer(place, robot_state, *, connected, stopped, busy, place_check=True):
    """What may start now. place_check=False is the Developer's route test: the place it
    sets first is the one the route starts from."""
    place = place if place in PLACE_NAMES else UNKNOWN
    common = _common_block(robot_state, connected, stopped, busy)

    go_blocked = common
    if not go_blocked and robot_state != "IDLE":
        go_blocked = "GARBY is at the Collection area. Use Return to Base."
    if not go_blocked and place_check:
        if place == POINT_B:
            go_blocked = "GARBY is at the Collection area. Use Return to Base."
        elif place == IN_TRANSIT:
            go_blocked = _ON_THE_WAY
        elif place != POINT_A:
            go_blocked = _NOT_KNOWN

    return_blocked = common
    suffix = None
    if not return_blocked:
        if robot_state == "AT_DESTINATION":
            suffix = ""
        elif not place_check or place == POINT_B:
            suffix = ":B"
        elif place == POINT_A:
            return_blocked = "GARBY is already at the Base."
        elif place == IN_TRANSIT:
            return_blocked = _ON_THE_WAY
        else:
            return_blocked = _NOT_KNOWN

    set_blocked = ""
    if robot_state in MOVING_STATES:
        set_blocked = _STATE_BLOCKS[robot_state] + " Set the place when it has stopped."
    return RouteOffer(place, not go_blocked, go_blocked, suffix is not None, return_blocked,
                      suffix, not set_blocked, set_blocked)
