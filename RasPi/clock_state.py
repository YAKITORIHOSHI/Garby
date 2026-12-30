"""The Pi's clock at startup (2026-11-27).

This Pi 5 has no clock battery: at power-on its RTC reads 1970 and systemd-timesyncd restores
the time it last saved, often the last shutdown. The clock is right only after a time server
answers. On 2026-11-27 GARBY started at "16:57" and the clock jumped to 18:06 a few seconds
later. Before that moment:

* Google refused the cloud key ("invalid_grant: Invalid JWT ... iat and exp values"), and
  the phone bridge logged ERROR tracebacks;
* a phone request's age (the Pi's clock minus its ``requestedAt``) was wrong by the whole gap.
  A fresh request looked like one from the future and was refused. After a short power cut,
  though, a Go or Return to Base tapped while GARBY was off could still pass as fresh and
  start a run minutes after the tap;
* the jump itself dropped the scans in flight (the LiDAR stamps them with the wall clock), and
  the bridge logged "LiDAR stream stale" as an ERROR.

So phone requests other than the emergency stop wait for the network time (NetworkTimeGate).
Clock steps are named in the log (ClockWatch). Neither grants motion. A STOP is never
delayed.
"""
import logging
import os
import subprocess
import threading
import time

SYNC_FLAG = "/run/systemd/timesync/synchronized"   # timesyncd: set once per boot, after a sync
# timesyncd steps the clock for an offset over 0.4 s and slews smaller ones (at most 0.5 ms a
# second). The 2 s used until 2026-12-03 missed its sub-second steps at 15:58:35 and 15:59:08,
# which dropped LiDAR scans and logged "LiDAR stream stale" as an ERROR.
STEP_THRESHOLD_S = 0.25
GATE_ENV = "GARBY_REQUIRE_NETWORK_TIME"           # 0: phone requests do not wait for it
WAIT_NOTE_AFTER_S = 120.0
TIMEDATECTL_EVERY_S = 10.0


def network_time_set(flag=SYNC_FLAG, run=subprocess.run):
    """True once a time server has set the clock since boot, False if not yet, None if unknown.

    The timesyncd flag file first, then the kernel's sync state as timedatectl reports it
    (chrony and ntpd set that too). With run=None only the flag file is read.
    """
    if os.path.exists(flag):
        return True
    if run is None:
        return False
    try:
        result = run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"],
                     capture_output=True, text=True, timeout=2.0, check=False)
    except (OSError, subprocess.SubprocessError):
        return None
    value = (result.stdout or "").strip().lower()
    if result.returncode != 0 or value not in ("yes", "no"):
        return None
    return value == "yes"


def describe_step(seconds):
    """+1 h 8 min 54 s, -3.0 s."""
    sign = "+" if seconds >= 0 else "-"
    if abs(seconds) < 10:
        return f"{sign}{abs(seconds):.1f} s"
    total = int(round(abs(seconds)))
    hours, rest = divmod(total, 3600)
    minutes, secs = divmod(rest, 60)
    parts = ([f"{hours} h"] if hours else []) + ([f"{minutes} min"] if minutes else []) + \
            ([f"{secs} s"] if secs or not (hours or minutes) else [])
    return sign + " ".join(parts)


class ClockWatch:
    """Notices the wall clock being stepped (set by a time server, or by hand).

    The wall clock and the monotonic clock advance together. A change in their difference
    larger than STEP_THRESHOLD_S is a step. Thread-safe.
    """

    def __init__(self, wall=time.time, mono=time.monotonic, threshold_s=STEP_THRESHOLD_S):
        self._wall = wall
        self._mono = mono
        self._threshold = threshold_s
        self._lock = threading.Lock()
        self._offset = wall() - mono()
        self._last_step = None      # (monotonic time, seconds)
        self._unreported = []
        self._count = 0

    def poll(self):
        """The step in seconds when the clock was just stepped, else None."""
        offset = self._wall() - self._mono()
        with self._lock:
            step = offset - self._offset
            self._offset = offset
            if abs(step) < self._threshold:
                return None
            self._last_step = (self._mono(), step)
            self._unreported.append(step)
            self._count += 1
            return step

    def stepped_within(self, seconds):
        """True when a step was seen in the last `seconds` (polls first)."""
        self.poll()
        with self._lock:
            last = self._last_step
        return last is not None and self._mono() - last[0] <= seconds

    def steps(self):
        """How many steps were seen so far (polls first). A reader that keeps the last count
        notices every step, whoever polled first."""
        self.poll()
        with self._lock:
            return self._count

    def take_unreported(self):
        """Steps not logged yet, oldest first; each is returned once."""
        self.poll()
        with self._lock:
            steps, self._unreported = self._unreported, []
        return steps


class NetworkTimeGate:
    """Whether phone requests other than the emergency stop must wait for the network time.

    held() -> "" when requests may be judged, else the plain-words reason. Once the network
    time is set it stays set for this process. Checks are rate limited, so pollers can ask
    every second.
    """

    def __init__(self, log=None, check=None, clock=time.monotonic, enabled=None):
        """check(full) -> True/False/None; full=False reads only the cheap flag file."""
        self._log = log or logging.getLogger("combined_app")
        self._check = check or (lambda full: network_time_set(run=subprocess.run if full else None))
        self._clock = clock
        if enabled is None:
            enabled = os.environ.get(GATE_ENV, "1").strip().lower() not in ("0", "false", "no", "off")
        self.enabled = enabled
        self._lock = threading.Lock()
        self._set = False
        self._checked_at = None
        self._full_at = None
        self._waiting_since = None
        self._noted = False
        self._late_noted = False

    def is_set(self):
        """True once the network time is set (or cannot be known: no time service to ask)."""
        with self._lock:
            if self._set:
                return True
            now = self._clock()
            if self._checked_at is not None and now - self._checked_at < 1.0:
                return False
            self._checked_at = now
            full = self._full_at is None or now - self._full_at >= TIMEDATECTL_EVERY_S
            if full:
                self._full_at = now
        state = self._check(full)
        with self._lock:
            if state is None or state:
                if not self._set and self._waiting_since is not None:
                    self._log.info("The network time is set (after %.0f s): phone requests are "
                                   "carried out again.", self._clock() - self._waiting_since)
                self._set = True
                return True
            if self._waiting_since is None:
                self._waiting_since = self._clock()
            return False

    def must_wait(self):
        """True while the network time is awaited (never when the gate is switched off)."""
        return self.enabled and not self.is_set()

    def held(self):
        if not self.must_wait():
            return ""
        with self._lock:
            waited = self._clock() - (self._waiting_since or self._clock())
            note = not self._noted
            late = waited >= WAIT_NOTE_AFTER_S and not self._late_noted
            self._noted = True
            self._late_noted = self._late_noted or late
        reason = ("the Pi's clock is not set yet: it has no clock battery and waits for a time "
                  "server, so a request's age cannot be checked")
        if note:
            self._log.info("Phone requests wait: %s. The emergency stop still works at once.",
                           reason)
        if late:
            self._log.warning(
                "The network time is still not set after %.0f s: phone requests other than the "
                "emergency stop are not carried out. Check that the Pi can reach a time server "
                "(UDP port 123), or fit the Pi 5's clock battery.", waited)
        return reason
