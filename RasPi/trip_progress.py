"""Read-only route position from the executor's wheel-step telemetry."""
import re
import time


_REPORT = re.compile(r"\[TRIP:([OR][FB]):([0-9]{1,3}):([0-9]{1,3})\]")
_ROUTE_STATE = {"OF": "OUTBOUND", "RF": "RETURNING", "OB": "REVERSING", "RB": "REVERSING"}


def _leg_fields(leg, robot_state):
    if not leg.route:
        return None
    direction = leg.route + ("B" if leg.reverse else "F")
    if _ROUTE_STATE.get(direction) != robot_state:
        return None
    return {"direction": direction, "step": leg.step, "count": leg.count, "op": leg.op}


class TripProgress:
    # Both routes' steps on the floor (pointsRun.ino at 147 steps/cm): leave, turn, hallway, turn,
    # park. The phone draws GARBY along them (owner, 2026-12-24).
    STEPS_CM = [56, 0, 4184, 0, 82]

    def __init__(self, clock=time.time):
        self._clock = clock
        self._sample = None

    def invalidate(self):
        self._sample = None

    def observe(self, line, leg, robot_state):
        match = _REPORT.fullmatch(line)
        fields = _leg_fields(leg, robot_state)
        if match is None or fields is None:
            return
        direction, step, position = match.groups()
        position = int(position)
        if (direction != fields["direction"] or int(step) != fields["step"]
                or (direction.endswith("B") and position == 0)):
            return
        self._sample = (fields, position, int(self._clock() * 1000))

    def mirror(self, leg, robot_state, *, connected, in_transit):
        fields = _leg_fields(leg, robot_state) if connected else None
        sample = self._sample
        if sample is not None:
            sampled_leg, position, reported_at = sample
            # Keep the last report while stopped or waiting for the next leg's first sample.
            same_trip = fields is not None and fields["direction"] == sampled_leg["direction"]
            if same_trip or (fields is None and in_transit):
                return {**sampled_leg, "position": position, "reportedAt": reported_at,
                        "current": fields == sampled_leg, "stepsCm": self.STEPS_CM}
        return {**fields, "current": True, "stepsCm": self.STEPS_CM} if fields is not None else None
