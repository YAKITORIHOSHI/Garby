"""The parts list on the phone's Activity tab (owner, 2026-11-19).

The owner: "Regardless of it was missing the lidar, app should start, why? so that raspi
can report on mobile app that there was something missing", as one general status:

    RasPi: LiDAR, level and gas sensor
    MCU:   SIM module, MPU, motor drivers, load cell

Each part is ``{"state": ok|caution|fault|unknown, "detail": text}``. The Pi decides the
state and the words, so the phone only shows them (and Pi tests cover the decisions).

Display only. Nothing here is path evidence, readiness or permission; every motion gate
stays where it was. A part shown OK proves only what its report says: the motor drivers
have no feedback wire, so "ready" means the executor's step outputs started, not that a
wheel turns. Details carry no changing numbers, so the mirror is not rewritten for them.
"""
import re
import threading
import time

OK, CAUTION, FAULT, UNKNOWN = "ok", "caution", "fault", "unknown"

# The bridge asks the executor for its status every 5 s; three missed answers is stale.
REPORT_MAX_AGE_S = 20.0

_PARTS = re.compile(r"\[PARTS SIM=([RNX?]) MOT=([01]) LOAD=([01])\]")
_TEST_DATA = re.compile(r"\[TEST DATA:M=([01]):")
_BRIDGE_MPU = re.compile(r"\[BRIDGE MPU (VALID|INVALID)\b")
_DIAG_MPU = re.compile(r"\[BRIDGE DIAG .*\bmpu=([A-Za-z_]+)/")

MPU_PROBLEMS = {
    "BUS": "its I2C bus did not start",
    "NOT_FOUND": "no MPU answered on I2C",
    "SETUP": "it did not accept its settings",
    "NOT_STARTED": "still starting",
}
SENSOR_NAMES = {"ultrasonic": "level", "mq4": "MQ-4", "mq137": "MQ-137", "mq135": "MQ-135"}


def part(state, detail):
    return {"state": state, "detail": str(detail)[:120]}


def lidar_part(scanning, driver, blind=(), scanned_before=False):
    """From the LiDAR supervisor's phase (searching/starting/running/failed) and fresh scans.

    ``blind``: the directions whose scans keep coming back empty. Until 2026-12-24 one of them made
    a scanning LiDAR read "Starting; waiting for its first scan" (owner: "when I check the MAP it was
    reading just fine"). It keeps its warning, because motion waits for those directions."""
    driver = driver if isinstance(driver, dict) else {}
    phase, message = driver.get("phase"), str(driver.get("message") or "")
    if scanning and blind:
        where = ", ".join(str(side).lower().replace("_", " ") for side in blind)
        return part(CAUTION, f"Scanning, but blind at the {where}: something right against it, "
                             "or nothing within 8 m. GARBY waits")
    if scanning:
        return part(OK, "Scanning")
    if phase == "searching":
        return part(FAULT, "Not connected: plug in its USB cable and power; "
                           "it starts by itself, no restart needed")
    if phase == "failed":
        return part(FAULT, message or "Driver failed; retrying")
    if phase == "running" and scanned_before:
        return part(CAUTION, "Scans stopped arriving; GARBY waits for them and restarts the LiDAR itself")
    if phase in ("starting", "running"):
        return part(CAUTION, "Starting; waiting for its first scan")
    return part(UNKNOWN, "Not started yet")


def sensor_board_part(connected, readings, specs, problems=None):
    """The level (ultrasonic) and gas sensor board on the Pi's serial link.

    ``problems`` names, per sensor, what the board's own lines say: "missing" (it sends the
    others but not this one) or "unusable" (it sends a value that is no reading)."""
    if not connected:
        return part(FAULT, "Not connected or silent: check its cable and power; "
                           "GARBY keeps looking for it")
    missing = [str(SENSOR_NAMES.get(key) or key) for key, spec in specs.items()
               if spec.normalize((readings or {}).get(key)) is None]
    if missing:
        problems = problems or {}
        silent = [str(SENSOR_NAMES.get(key) or key) for key in specs if problems.get(key) == "missing"]
        unusable = [str(SENSOR_NAMES.get(key) or key) for key in specs if problems.get(key) == "unusable"]
        why = ""
        if silent:
            why = f": the board sends no {', '.join(silent)} line, check its wires there"
        elif unusable:
            why = f": the board's {', '.join(unusable)} value is not usable (see Logs)"
        return part(CAUTION, "Reporting; no valid reading from " + ", ".join(missing) + why)
    return part(OK, "Level and gas readings arriving")


class PartTracker:
    """Remembers what the two controllers last said about their parts. Thread-safe."""

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._executor_reset()
        self._mpu_valid = None   # the S3's own MPU statement
        self._mpu_problem = ""

    def _executor_reset(self):
        self._parts = None       # (sim, motors, load) from [PARTS ...]
        self._parts_at = None
        self._heading = None     # the executor's heading stream: [TEST DATA:M=..]
        self._heading_at = None
        self._motors_unavailable = False

    def observe(self, line):
        """Note what a controller line says about its parts. Never consumes the line."""
        line = line.strip()
        now = self._clock()
        with self._lock:
            if line == "[MCU READY]":
                self._executor_reset()   # a restarted executor reports again
                return
            match = _PARTS.fullmatch(line)
            if match:
                self._parts, self._parts_at = match.groups(), now
                return
            match = _TEST_DATA.match(line)
            if match:
                self._heading, self._heading_at = match.group(1) == "1", now
                return
            match = _BRIDGE_MPU.match(line)
            if match:
                self._mpu_valid = match.group(1) == "VALID"
                if self._mpu_valid:
                    self._mpu_problem = ""
                return
            match = _DIAG_MPU.match(line)
            if match:
                self._mpu_problem = "" if match.group(1) == "OK" else match.group(1)
                return
            if line == "[MOTION:MOTORS_UNAVAILABLE]":
                self._motors_unavailable = True

    def mcu_parts(self, link_up):
        """sim, mpu, motors, loadCell, plus the link the four are known through."""
        if not link_up:
            down = part(UNKNOWN, "Unknown while the robot's Bluetooth link is down")
            return {"link": part(FAULT, "Bluetooth link down: the controllers cannot report"),
                    "sim": down, "mpu": down, "motors": down, "loadCell": down}
        now = self._clock()
        with self._lock:
            fresh = self._parts_at is not None and now - self._parts_at <= REPORT_MAX_AGE_S
            parts = self._parts if fresh else None
            reported_before = self._parts is not None
            heading = (self._heading if self._heading_at is not None
                       and now - self._heading_at <= REPORT_MAX_AGE_S else None)
            mpu_valid, problem = self._mpu_valid, self._mpu_problem
            motors_unavailable = self._motors_unavailable
        if parts is None:
            why = ("No recent report from the executor" if reported_before else
                   "Not reported: the executor needs build STATUS-20261119 or later")
            sim = load = part(UNKNOWN, why)
            motors = (part(FAULT, "The executor reports its motor outputs unavailable")
                      if motors_unavailable else part(UNKNOWN, why))
        else:
            sim_code, motor_code, load_code = parts
            sim = {
                "R": part(OK, "Registered on the cellular network"),
                "N": part(FAULT, "Modem answers but is not registered on a network"),
                "X": part(FAULT, "Modem not answering: check its power and SIM"),
                "?": part(CAUTION, "Starting"),
            }[sim_code]
            motors = (part(OK, "Step outputs ready (no driver feedback is wired)")
                      if motor_code == "1" else
                      part(FAULT, "Step outputs did not start; the robot cannot drive"))
            load = (part(OK, "Weight readings arriving") if load_code == "1" else
                    part(FAULT, "No reading: HX711 not ready or not tared"))
        return {"link": part(OK, "Bluetooth link up"), "sim": sim,
                "mpu": self._mpu_part(heading, mpu_valid, problem),
                "motors": motors, "loadCell": load}

    @staticmethod
    def _mpu_part(heading, valid, problem):
        why = MPU_PROBLEMS.get(problem, problem.replace("_", " ").lower()) if problem else ""
        if heading is True:
            return part(OK, "Heading valid and reaching the executor")
        if heading is False or valid is False:
            if valid is False or why:
                return part(FAULT, "Not valid" + (f": {why}" if why else ""))
            return part(FAULT, "No heading reaching the executor")
        if valid:
            return part(OK, "Heading valid")
        return part(UNKNOWN, "Not reported yet")
