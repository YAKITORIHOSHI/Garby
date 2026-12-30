"""Bin thresholds on the Pi: what the log and the phone say about them (owner, 2026-11-25).

The owner: "I don't hear a buzzer sound when a certain threshold of load cell, gas, or bin
level has reached", and the automatic run should "bypass release stop and all and run all by
itself". The executor owns the buzzer alarm and the start (MAIN_EXECUTOR_CODE.cpp, "BIN
THRESHOLDS"); it measures the weight itself and takes bin level and gas from the Pi's SENSOR
frames (bridge_core.bin_level / gas_alert). This module turns its lines into plain log lines,
so the phone's Logs tab says which threshold was reached and, when nothing starts, why:

* ``[AUTO ALARM:WEIGHT+BIN]``  thresholds over now (``NONE``: ended); the buzzer alarms
* ``[AUTO WAIT:<REASON>]``     what keeps a reached threshold from starting the run
* ``[AUTO START]``             the warning before an automatic run is sounding
* ``[LOAD RAW=.. ZERO=.. KG=.. STATE=..]``  the scale: raw counts, power-on zero, state

Display only. Nothing here grants motion or changes a reading. The Pi's threshold release
(final_w_serial.release_stop_for_threshold, 2026-12-03) asks when the current alarm began.
"""
import json
import logging
import os
import re
import threading
import time
from pathlib import Path

CAUSES = ("WEIGHT", "BIN", "GAS")
NAMES = {"WEIGHT": "weight", "BIN": "bin level", "GAS": "gas"}

_ALARM = re.compile(r"\[AUTO ALARM:(NONE|(?:WEIGHT|BIN|GAS)(?:\+(?:BIN|GAS)){0,2})\]")
_WAIT = re.compile(r"\[AUTO WAIT:([A-Z_]{1,24})\]")
_LOAD = re.compile(r"\[LOAD RAW=(-?\d{1,8}) ZERO=(-?\d{1,8}) KG=(-?\d{1,3}\.\d{2}) STATE=([A-Z_]{1,16})\]")

# The executor's reasons. NOT_OFFERED is the Pi's own: its text is asked for at that moment.
WAIT_TEXT = {
    "EMERGENCY_STOP": "the emergency stop is on; GARBY releases it at the Base unless it was pressed during this alarm",
    "RESTARTING": "a controller restart is pending",
    "ROUTE_FAULT": "a route fault is being cleared",
    "MOTORS_UNAVAILABLE": "the motor outputs did not start",
    "MOVING": "the wheels are still moving",
    "NOT_CONNECTED": "the controllers are still connecting",
    "HEADING": "the gyro heading is not ready",
    "MOVED_BY_HAND": ("a Developer test or arrow moved GARBY. Set the place to Base (Developer) "
                      "or press Go once"),
    "SENT_BACK": ("GARBY came back to the Base with the bin not emptied. Empty the bin, set the "
                  "place to Base (Developer) or press Go"),
}
LOAD_TEXT = {
    "NO_CONVERTER": "no reading from the HX711: check its power and its DT/SCK wires",
    "ZEROING": "measuring the empty weight; keep the bin empty",
    "SATURATED": "the HX711 input is at its limit: check the load cell's E+/E-/A+/A- wires",
    "STUCK": "the HX711 repeats one value: check its power and its DT/SCK wires",
    "NEGATIVE": ("lighter than at power-on: the bin is off, or GARBY was switched on with trash "
                 "in it (restart it with the bin empty)"),
    "HEAVY": "more than the scale can weigh: check the load cell and its mounting",
}


# The executor's LOAD_CELL_COUNTS_PER_KG. The scale takes whatever stands on it at power-on as
# 0 kg, so switched on with trash inside it never reaches 4 kg (2026-11-25). The Pi remembers
# the last power-on zeros; one well above the lowest of them is named.
SCALE_COUNTS_PER_KG = 100_000
SCALE_LOADED_KG = 0.5
SCALE_ZEROS_KEPT = 10


def default_zero_path():
    configured = os.environ.get("GARBY_SCALE_ZERO_FILE")
    if configured:
        return Path(configured).expanduser()
    return Path.home() / ".local" / "state" / "garby" / "scale-zero.json"


class ScaleZeros:
    """The last power-on zeros of the scale, in a small file. Never changes a reading."""

    def __init__(self, path=None):
        self.path = Path(path) if path is not None else default_zero_path()
        self._zeros = []
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            zeros = data.get("zeros") if isinstance(data, dict) else None
            if isinstance(zeros, list):
                self._zeros = [int(z) for z in zeros if type(z) is int][-SCALE_ZEROS_KEPT:]
        except (OSError, ValueError):
            pass  # no history: the next zeros start one

    def note(self, zero):
        """A power-on zero. Returns how many kg it lies above the lowest remembered one."""
        lowest = min(self._zeros, default=zero)
        if not self._zeros or self._zeros[-1] != zero:
            self._zeros = (self._zeros + [zero])[-SCALE_ZEROS_KEPT:]
            self._save()
        return (zero - lowest) / SCALE_COUNTS_PER_KG

    def _save(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_name(self.path.name + ".tmp")
            temporary.write_text(json.dumps({"zeros": self._zeros}), encoding="utf-8")
            os.replace(temporary, self.path)
        except OSError:
            pass  # only the warning is lost


class BinAlerts:
    """Remembers what the executor last said about the thresholds. Thread-safe."""

    def __init__(self, pi_reason=lambda: "", log=None, zeros=None):
        self._pi_reason = pi_reason
        self._zeros = zeros
        self._last_zero = None
        self._log = log or logging.getLogger("combined_app")
        self._lock = threading.Lock()
        self._alarm = ()
        self._alarm_since = None  # this alarm's start; kept over a lost link (a stop pressed in it stays)
        self._wait = ""
        self._wait_text = ""
        self._weight = None
        self._scale_state = ""
        self._sensor_full = {}

    def disconnect(self):
        """No controller link: its alarm and reasons are no longer known."""
        with self._lock:
            self._alarm, self._wait, self._wait_text = (), "", ""

    def note_weight(self, kilograms):
        with self._lock:
            self._weight = kilograms if kilograms is not None and kilograms >= 0 else None

    def note_sensor(self, cause, over, detail):
        """Bin level or gas as the Pi itself judges it, with or without a controller link."""
        with self._lock:
            before = self._sensor_full.get(cause, False)
            self._sensor_full[cause] = bool(over)
        if bool(over) != before:
            if over:
                self._log.warning("Threshold reached: %s (%s)", NAMES[cause], detail)
            else:
                self._log.info("Threshold ended: %s (%s)", NAMES[cause], detail)

    def observe(self, line):
        """One controller line. True when it was one of these."""
        match = _ALARM.fullmatch(line)
        if match:
            self._observe_alarm(() if match.group(1) == "NONE" else tuple(match.group(1).split("+")))
            return True
        match = _WAIT.fullmatch(line)
        if match:
            self._observe_wait("" if match.group(1) == "NONE" else match.group(1))
            return True
        if line == "[AUTO START]":
            self._log.warning("Threshold reached at the Base: buzzer warning, then GARBY starts by itself. "
                              "Emergency stop cancels it")
            return True
        match = _LOAD.fullmatch(line)
        if match:
            self._observe_load(*match.groups())
            return True
        return False

    def _observe_alarm(self, alarm):
        with self._lock:
            before, self._alarm = self._alarm, alarm
            weight = self._weight
            if not alarm:
                self._alarm_since = None
            elif self._alarm_since is None:
                self._alarm_since = time.monotonic()
        for cause in alarm:
            if cause not in before:
                detail = f" ({weight:.2f} kg)" if cause == "WEIGHT" and weight is not None else ""
                self._log.warning("Buzzer alarm: %s threshold reached%s", NAMES[cause], detail)
        for cause in before:
            if cause not in alarm:
                self._log.info("Buzzer alarm ended: %s", NAMES[cause])

    def _observe_wait(self, reason):
        text = ""
        if reason == "NOT_OFFERED":
            text = self._pi_reason() or "GARBY is not ready for a run yet"
        elif reason:
            text = WAIT_TEXT.get(reason, reason.replace("_", " ").lower())
        with self._lock:
            # Status replies repeat the reason every few seconds: log only what changed.
            changed = (reason, text) != (self._wait, self._wait_text)
            self._wait, self._wait_text = reason, text
        if changed and reason:
            self._log.warning("Automatic run waits: %s", text[:1].upper() + text[1:])

    def _observe_load(self, raw, zero, kilograms, state):
        with self._lock:
            before, self._scale_state = self._scale_state, state
        counts = f"raw {raw}, zero {zero}"
        if state == "OK":
            self._log.info("Scale: %s kg (%s)", kilograms, counts)
            self._note_zero(int(zero))
        elif state == "ZEROING":
            self._log.info("Scale: %s (%s)", LOAD_TEXT[state], counts)
        else:
            level = logging.WARNING if state != before else logging.INFO
            self._log.log(level, "Scale: %s (%s)", LOAD_TEXT.get(state, state), counts)

    def _note_zero(self, zero):
        with self._lock:
            if self._zeros is None or zero == self._last_zero:
                return
            self._last_zero = zero
            above = self._zeros.note(zero)
        if above >= SCALE_LOADED_KG:
            self._log.warning(
                "Scale: at power-on it stood about %.1f kg heavier than before and took that as 0 kg. "
                "If trash was in the bin, empty it and restart GARBY: its weight is not counted", above)

    def message(self):
        """One line for the phone while a reached threshold waits, else ""."""
        with self._lock:
            if not self._alarm or not self._wait_text:
                return ""
            names = " and ".join(NAMES[cause] for cause in self._alarm)
            text, waiting = names[:1].upper() + names[1:], self._wait_text
        return f"{text} threshold reached. {waiting[:1].upper()}{waiting[1:].rstrip('.')}."[:160]

    def stop_holds_alarm_since(self):
        """When the current alarm began, while the executor says only the emergency stop holds
        its run ([AUTO WAIT:EMERGENCY_STOP]); else None."""
        with self._lock:
            return self._alarm_since if self._alarm and self._wait == "EMERGENCY_STOP" else None

    def mirror(self):
        """The operator mirror's ``automation`` object, for the app."""
        with self._lock:
            return {"alarm": ",".join(NAMES[cause] for cause in self._alarm),
                    "waiting": self._wait_text[:160], "scale": self._scale_state}
