"""Did the last GARBY run end normally, or did the power go? (2026-11-27)

The owner asked for "any cause of the power pull" to be logged. A cut supply leaves no last
line: the log simply stops, and the next boot's journal says only that it was not closed
cleanly. So each run keeps a small record in ~/.local/state/garby/run-record.json: when it
started, the Pi session (boot id), and once a minute what it last saw (input voltage,
throttling, robot state). An orderly shutdown marks it closed. At the next start an unclosed
record is reported:

* another boot id: the Pi lost power or reset while GARBY ran (a power cut, a pulled cable, a
  brownout reset). The last voltage and throttle state are the evidence;
* the same boot id: the process was killed or crashed, and the boot service restarted it.

Display and log only; nothing here changes a motion gate. Writes are atomic (temporary file,
fsync, rename), so a cut during a write leaves the previous record readable.
"""
import json
import logging
import os
import time
from datetime import datetime
from pathlib import Path

BOOT_ID_PATH = "/proc/sys/kernel/random/boot_id"


def default_path():
    configured = os.environ.get("GARBY_RUN_RECORD_FILE")
    if configured:
        return Path(configured).expanduser()
    return Path.home() / ".local" / "state" / "garby" / "run-record.json"


def boot_id(path=BOOT_ID_PATH):
    try:
        with open(path, "r", encoding="ascii") as handle:
            return handle.read().strip() or None
    except OSError:
        return None


def _clock_text(seconds):
    try:
        return datetime.fromtimestamp(float(seconds)).strftime("%Y-%m-%d %H:%M:%S")
    except (TypeError, ValueError, OverflowError, OSError):
        return "an unknown time"


class RunRecord:
    """start() -> what the previous run left; alive(**seen) once a minute; closed() at exit."""

    def __init__(self, path=None, boot=None, wall=time.time, log=None):
        self.path = Path(path) if path is not None else default_path()
        self._boot = boot if boot is not None else boot_id()
        self._wall = wall
        self._log = log or logging.getLogger("combined_app")
        self._record = None

    def start(self, software, pid=None):
        """Read the previous record, then begin this run's. Returns the previous record or None."""
        previous = None
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            previous = data if isinstance(data, dict) else None
        except (OSError, ValueError):
            pass
        now = self._wall()
        self._record = {"software": str(software), "pid": os.getpid() if pid is None else pid,
                        "bootId": self._boot, "startedAt": now, "aliveAt": now,
                        "closed": False, "seen": {}}
        self._save()
        return previous

    def alive(self, **seen):
        if self._record is None:
            return
        self._record["aliveAt"] = self._wall()
        self._record["seen"] = {key: value for key, value in seen.items() if value is not None}
        self._save()

    def closed(self):
        if self._record is None:
            return
        self._record["closed"] = True
        self._record["aliveAt"] = self._wall()
        self._save()

    def describe_previous(self, previous):
        """(level, text) for the log when the previous run did not end normally, else None."""
        if not isinstance(previous, dict) or previous.get("closed", True) is not False:
            return None
        seen = previous.get("seen") if isinstance(previous.get("seen"), dict) else {}
        details = []
        if isinstance(seen.get("inputV"), (int, float)):
            details.append(f"input {seen['inputV']:.2f} V")
        if seen.get("throttling"):
            details.append(f"throttling: {seen['throttling']}")
        if seen.get("usbTrips"):
            details.append(f"{seen['usbTrips']} USB power trip(s)")
        if seen.get("robot"):
            details.append(f"robot {seen['robot']}")
        last = (" Last seen: " + ", ".join(details) + ".") if details else ""
        when = (f"started {_clock_text(previous.get('startedAt'))}, last alive "
                f"{_clock_text(previous.get('aliveAt'))} (Pi clock)")
        software = str(previous.get("software") or "unknown")[:40]
        if previous.get("bootId") and self._boot and previous["bootId"] == self._boot:
            return (logging.WARNING,
                    f"The previous GARBY run ({software}, {when}) ended without its normal "
                    f"shutdown in this same Pi session: it was killed or crashed, and the boot "
                    f"service started it again.{last}")
        return (logging.WARNING,
                f"The Pi lost power or reset while GARBY was running ({software}, {when}): the "
                f"power was cut, a cable pulled, or the supply dipped. Check the Pi's supply "
                f"and its cable.{last}")

    def _save(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_name(self.path.name + ".tmp")
            with temporary.open("w", encoding="utf-8") as stream:
                json.dump(self._record, stream)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        except OSError as exc:
            self._log.debug("Run record not saved to %s: %s", self.path, exc)
