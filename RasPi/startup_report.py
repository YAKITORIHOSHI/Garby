"""What GARBY's start-up looked like, part by part, in plain words (2026-11-27).

The owner asked for the preparation and start-up of every part to be checked and logged
(docs/startup-safety-2026-11-27.md). Before this, the log said when each piece of software
started, but not when each part became usable, which firmware the controllers run, or that a
controller had just restarted after a brownout:

* StartupChecklist: the first time each part is ready (LiDAR scans, sensor board, controllers,
  the S3's gyro heading, network time, cloud), with the seconds since start, a summary of what
  is still missing after SUMMARY_AFTER_S, and one line once everything is ready;
* the firmware check: the S3's ``[BRIDGE DIAG fw=..]`` and the executor's
  ``[EXECUTOR BOOT:FW=..]`` against the builds this RasPi/ was made with, so "was it flashed?"
  is answered by the log. An executor older than this change sends no boot line at all;
* restarts after a brownout or a crash (``reset=BROWNOUT``, ``RESET=PANIC``), once per
  controller boot, with what to check.

Display and log only: nothing here grants motion or changes a gate.
"""
import logging
import re
import threading
import time

# The builds of BLE_Receiver-Final and MAIN_EXECUTOR_CODE this RasPi/ was written with.
# tests/pi/test_startup_safety.py checks them against the sketches' own IDs.
EXPECTED_BRIDGE_BUILD = "TOFFIX-20261203"
EXPECTED_EXECUTOR_BUILD = "SIDETILT-20261224"

SUMMARY_AFTER_S = 90.0
EXECUTOR_REPORT_WAIT_S = 20.0
SAME_BOOT_S = 30.0

PARTS = (
    ("lidar", "LiDAR scans"),
    ("sensors", "sensor board"),
    ("controllers", "controllers"),
    ("heading", "S3 gyro heading"),
    ("clock", "network time"),
    ("cloud", "cloud"),
)

_DIAG = re.compile(r"\[BRIDGE DIAG fw=(\S{1,40}) reset=([A-Z_]{1,20}) up_s=(\d{1,10})\b")
_EXECUTOR = re.compile(r"\[EXECUTOR BOOT:FW=([A-Za-z0-9_.-]{1,40}):RESET=([A-Z_]{1,20}):UP_S=(\d{1,10})\]")

RESET_TEXT = {
    "BROWNOUT": ("restarted after a brownout: its supply dipped below what the chip needs, "
                 "often when the motors or the servo start. Measure the 5 V at the board under "
                 "load and check the wiring from the buck converter"),
    "PANIC": "restarted after a firmware crash (PANIC). A USB serial capture shows where",
    "INT_WATCHDOG": "restarted by its interrupt watchdog: the firmware stalled",
    "TASK_WATCHDOG": "restarted by its task watchdog: the firmware stalled",
    "WATCHDOG": "restarted by a watchdog: the firmware stalled",
}


class StartupChecklist:
    """Thread-safe. ready(part) from the parts' own code, observe(line) for controller lines,
    poll() about once a second for the timed lines."""

    def __init__(self, log=None, clock=time.monotonic, summary_after_s=SUMMARY_AFTER_S,
                 expected_bridge=EXPECTED_BRIDGE_BUILD, expected_executor=EXPECTED_EXECUTOR_BUILD):
        self._log = log or logging.getLogger("combined_app")
        self._clock = clock
        self._started = clock()
        self._summary_after = summary_after_s
        self._expected = {"S3 bridge": expected_bridge, "executor": expected_executor}
        self._lock = threading.Lock()
        self._ready = {}               # part -> seconds after start
        self._summary_done = False
        self._all_done = False
        self._firmware = {}            # board -> reported build
        self._mismatch_noted = set()
        self._boots = {}               # board -> estimated monotonic boot time last reported
        self._executor_talking_at = None
        self._executor_silence_noted = False

    def ready(self, part, detail=""):
        """The first time `part` is usable. Later calls change nothing."""
        names = dict(PARTS)
        if part not in names:
            return
        with self._lock:
            if part in self._ready:
                return
            elapsed = self._clock() - self._started
            self._ready[part] = elapsed
        self._log.info("Start-up: %s ready after %.0f s%s", names[part], elapsed,
                       f" ({detail})" if detail else "")
        self.poll()

    def is_ready(self, part):
        with self._lock:
            return part in self._ready

    def poll(self):
        now = self._clock()
        elapsed = now - self._started
        lines = []
        with self._lock:
            missing = [label for key, label in PARTS if key not in self._ready]
            if not missing and not self._all_done:
                self._all_done = True
                self._summary_done = True
                lines.append((logging.INFO, f"Start-up complete: every part ready after "
                                            f"{max(self._ready.values()):.0f} s"))
            elif missing and not self._summary_done and elapsed >= self._summary_after:
                self._summary_done = True
                ready = [label for key, label in PARTS if key in self._ready]
                lines.append((logging.INFO,
                              f"Start-up after {elapsed:.0f} s: still waiting for "
                              f"{', '.join(missing)}" +
                              (f"; ready: {', '.join(ready)}" if ready else "") +
                              ". Each is used as soon as it is there; without LiDAR scans and "
                              "controllers nothing moves"))
            talking = self._executor_talking_at
            if (talking is not None and "executor" not in self._firmware
                    and not self._executor_silence_noted
                    and now - talking >= EXECUTOR_REPORT_WAIT_S):
                self._executor_silence_noted = True
                lines.append((logging.WARNING,
                              "The executor has not reported its firmware: builds older than "
                              f"{self._expected['executor']} do not. Upload the whole "
                              "MAIN_EXECUTOR_CODE sketch if it was not flashed yet"))
        for level, text in lines:
            self._log.log(level, "%s", text)

    def controller_line(self):
        """Any line from the executor through the S3: it is talking."""
        with self._lock:
            if self._executor_talking_at is None:
                self._executor_talking_at = self._clock()

    def observe(self, line):
        """A controller line. True when it was the executor's boot report (consumed)."""
        match = _DIAG.match(line)
        if match:
            self._note_boot("S3 bridge", match.group(1), match.group(2), int(match.group(3)))
            return False   # the DIAG line itself is still logged as it is
        match = _EXECUTOR.fullmatch(line)
        if match:
            firmware, reset, up_s = match.group(1), match.group(2), int(match.group(3))
            self._note_boot("executor", firmware, reset, up_s,
                            f"Executor firmware {firmware} (last start: {reset}, up {up_s} s)")
            return True
        return False

    def firmware(self):
        with self._lock:
            return dict(self._firmware)

    def _note_boot(self, board, firmware, reset, up_s, info=""):
        """One report of `board`'s boot; `info` is logged once per boot of that board."""
        now = self._clock()
        boot_at = now - up_s
        lines = []
        with self._lock:
            self._firmware[board] = firmware
            expected = self._expected.get(board)
            if expected and firmware != expected and board not in self._mismatch_noted:
                self._mismatch_noted.add(board)
                sketch = "BLE_Receiver-Final" if board == "S3 bridge" else "MAIN_EXECUTOR_CODE"
                lines.append((logging.WARNING,
                              f"The {board} runs firmware {firmware}; this RasPi/ expects "
                              f"{expected}. Upload the whole {sketch} sketch"))
            previous = self._boots.get(board)
            new_boot = previous is None or abs(boot_at - previous) > SAME_BOOT_S
            self._boots[board] = boot_at
        if new_boot and info:
            lines.insert(0, (logging.INFO, info))
        if new_boot and reset in RESET_TEXT:
            lines.append((logging.WARNING, f"The {board} {RESET_TEXT[reset]} (up {up_s} s)"))
        for level, text in lines:
            self._log.log(level, "%s", text)
