#!/usr/bin/env python3
"""
Combined application – Fast LiDAR + BLE with immediate obstacle push.
"""

import os, sys, time, queue, threading, asyncio, random, math, logging, signal, subprocess, glob
import json
from collections import deque
from datetime import datetime
from statistics import median
from copy import copy

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("combined_app")
# urllib3 logged a WARNING for each retry over a weak link (2026-12-03: 870 in one day); a cloud
# call that finally fails is named by FirebaseManager._cloud_call.
logging.getLogger("urllib3.connectionpool").setLevel(logging.ERROR)
# Pi software revision, shown by the phone app next to the controller build IDs.
PI_SOFTWARE_ID = "BINLEVEL-20261231"

from bridge_core import (
    BIN_FULL_CM,
    DISPOSAL_HOLD_S,
    GAS_WARMUP_S,
    CoalescingUpdateWorker,
    CoalescingBleQueue,
    ExponentialBackoff,
    ManualStartControl,
    SENSOR_SPECS,
    SensorLineMonitor,
    SensorTransitionTracker,
    build_health_status,
    clamp_heading_error_cm,
    describe_throttle_flags,
    format_lidar_blockage,
    lidar_status_code,
    partition_lidar_samples,
    robust_near_distance_cm,
    robust_wall_distance_cm,
    select_steering_samples,
    side_obstacle_names,
    THROTTLE_UNDERVOLTAGE_NOW,
)

from port_detection import LIDAR, SENSOR, PortDetector
from runtime_support import SingleInstanceGuard
from operator_support import OperatorControl, StopLatchStore, reboot_pi
import pi_power
import pi_health_log
from developer_support import (DeveloperTestControl, PHONE_NUDGE_S, RUN_OPS, TURN_ACTIONS,
                               parse_run_program)
import log_support
from notice_support import HealthReporter, probe_internet
from firebase_support import resolve_firebase_credentials
from disposal_support import DisposalRelay, READY_MAX_AGE_S
from lidar_map import build_lidar_map_snapshot
from lidar_geometry import robot_scan_angles
from hallway_geometry import (analyze_hallway, front_lane_geometry, front_gap_cm,
                              front_sector_trip, geometry_from_environment, path_nearest_cm,
                              rear_band_hits, rear_box_hit)
from rear_wall import crossing_centre_cm, fit_front_wall, fit_rear_wall, parking_wall_points
from motion_tracker import EgoMotionState, MotionAssessment, MotionTracker, build_segments
from scan_frame import build_scan_frame
import scan_speckle
from scan_speckle import SpeckleFilter
from scene_objects import SceneMonitor, analyze_scene, scene_markers
from wall_heading_offset import WallHeadingOffset
from station_mode import StationMode, without_station_walls
from trip_progress import TripProgress
from route_place import RoutePlace
import route_policy
import cloud_control
from front_range_map import FrontRangeMap
import part_status
from bin_alerts import WAIT_TEXT, BinAlerts, ScaleZeros
import clock_state
import power_watch
import startup_report
from run_record import RunRecord

import serial
# pyrefly: ignore [missing-import]
from bleak import BleakScanner, BleakClient
from ble_support import (
    SERVICE_UUID as DEFAULT_SERVICE_UUID,
    WRITE_CHAR_UUID as DEFAULT_WRITE_CHAR_UUID,
    NOTIFY_CHAR_UUID as DEFAULT_NOTIFY_CHAR_UUID,
    configured_uuid, adapter_options, discover_robot, robot_characteristics, subscribe,
    NotificationDecoder, DiscoveryDiagnostics,
)

# ═══ Firebase Manager ═══
# Firebase is operational telemetry, not a motion prerequisite. If its SDK is
# absent, keep LiDAR/BLE safety alive and report the integration as disabled.
try:
    # pyrefly: ignore [missing-import]
    import firebase_admin
    # pyrefly: ignore [missing-import]
    from firebase_admin import credentials, db
    FIREBASE_IMPORT_ERROR = None
except ImportError as exc:
    firebase_admin = None
    credentials = None
    db = None
    FIREBASE_IMPORT_ERROR = exc

# A missing or weak network link, not a defect (2026-12-03: the phone hotspot lost about 10% of
# its packets). Matched by class name: firebase-admin, requests and google-auth are optional.
_LINK_ERRORS = {"UnavailableError", "DeadlineExceededError", "TransportError", "ConnectionError",
                "Timeout"}


def cloud_unreachable(exc):
    """True when a cloud call failed for want of the network (connection or timeout)."""
    return isinstance(exc, (TimeoutError, ConnectionError)) or any(
        kind.__name__ in _LINK_ERRORS for kind in type(exc).__mro__)


class FirebaseManager:
    """Non-blocking, atomic Firebase RTDB bridge.

    Every write is a root-level multi-location update. Calls made by BLE, UART,
    and ROS threads only coalesce into a bounded in-memory map; one dedicated
    writer performs network I/O and retries failures with exponential backoff.
    """

    DEFAULT_DATABASE_URL = (
        "https://garby-thesis-default-rtdb.asia-southeast1.firebasedatabase.app"
    )

    def __init__(self, credential_path=None, database_url=None):
        if firebase_admin is None or credentials is None or db is None:
            raise RuntimeError(f"firebase-admin unavailable: {FIREBASE_IMPORT_ERROR}")
        credential_path = resolve_firebase_credentials(credential_path)
        database_url = database_url or os.environ.get(
            "GARBY_FIREBASE_DATABASE_URL", self.DEFAULT_DATABASE_URL
        )
        if not os.path.isfile(credential_path):
            raise FileNotFoundError(f"Firebase credential file not found: {credential_path}")

        if not firebase_admin._apps:
            cred = credentials.Certificate(credential_path)
            firebase_admin.initialize_app(cred, {"databaseURL": database_url, "httpTimeout": 2.0})
        self._root = db.reference("/")
        self._init_cloud_health()
        self._last_write_error_log = 0.0
        self._status_lock = threading.Lock()
        self._last_status_fields = {}
        self._writer = CoalescingUpdateWorker(self._commit_root_update)

    def _init_cloud_health(self):
        self._cloud_lock = threading.Lock()
        self._cloud_success_at = None
        self._cloud_last_ok = None
        self._cloud_lost_at = None

    def _cloud_call(self, operation, *args):
        """Every cloud read and write. A lost network is one WARNING and its end one INFO line;
        the callers retry without logging it again (cloud_unreachable)."""
        try:
            result = operation(*args)
        except Exception as exc:
            with self._cloud_lock:
                lost = cloud_unreachable(exc) and self._cloud_lost_at is None
                if lost:
                    self._cloud_lost_at = time.monotonic()
                self._cloud_last_ok = False
            if lost:
                logger.warning("Firebase unreachable (%s): the phone and the database wait for the "
                               "network; GARBY itself is not affected", type(exc).__name__)
            raise
        with self._cloud_lock:
            lost_at, self._cloud_lost_at = self._cloud_lost_at, None
            self._cloud_success_at = time.monotonic()
            self._cloud_last_ok = True
        if lost_at is not None:
            logger.info("Firebase reachable again after %.0f s", time.monotonic() - lost_at)
        return result

    def cloud_health(self):
        with self._cloud_lock:
            success_at, last_ok = self._cloud_success_at, self._cloud_last_ok
        pending = self._writer.pending_count()
        recent = success_at is not None and time.monotonic() - success_at <= 60.0
        online = last_ok is True and recent
        state = ("Offline" if last_ok is False else
                 "Connecting" if success_at is None else
                 "Stale" if not recent else "Pending" if pending else "Connected")
        return {"online": online, "state": state, "pending_fields": pending,
                "last_success_at": success_at}

    def _commit_root_update(self, updates):
        try:
            self._cloud_call(self._root.update, dict(updates))
        except Exception as exc:
            now = time.monotonic()
            if not cloud_unreachable(exc) and now - self._last_write_error_log >= 15.0:
                logger.error("Firebase write failed; retrying with backoff: %s", exc)
                self._last_write_error_log = now
            raise

    def _update(self, updates, *, urgent=False):
        self._writer.enqueue(updates, urgent=urgent)

    def close(self):
        flushed = self._writer.close(flush=True, timeout=3.0)
        if not flushed:
            logger.warning("Firebase shutdown deadline reached; pending telemetry was not fully flushed.")
        return flushed

    def update_app(self, reset_state):
        self._update({"APP/resetState": reset_state}, urgent=True)

    def get_reset_command(self, device_id):
        command = self._cloud_call(db.reference(f"/devices/{device_id}/commands/reset").get) or {}
        # The structured request owns identity and status. A leftover legacy
        # boolean must never resurrect a completed/failed request.
        return command

    def _transition_reset(self, device_id, requested_at, status, **fields):
        ref = db.reference(f"/devices/{device_id}/commands/reset")
        def transition(current):
            if not isinstance(current, dict):
                return current
            if current.get("requestedAt", 0) != requested_at:
                return current
            if current.get("status") not in ("pending", "ack"):
                return current
            return {**current, "status": status, **fields}
        result = self._cloud_call(ref.transaction, transition)
        return isinstance(result, dict) and result.get("requestedAt") == requested_at and result.get("status") == status

    def mark_reset_ack(self, device_id, requested_at):
        return self._transition_reset(device_id, requested_at, "ack", ackAt=int(time.time() * 1000))

    def mark_reset_done(self, device_id, requested_at):
        return self._transition_reset(device_id, requested_at, "done", doneAt=int(time.time() * 1000))

    def mark_reset_failed(self, device_id, requested_at, reason):
        return self._transition_reset(device_id, requested_at, "failed", failedAt=int(time.time() * 1000), reason=reason)

    def get_disposal_command(self, device_id):
        return self._cloud_call(db.reference(f"/devices/{device_id}/commands/dispose").get)

    def _transition_disposal(self, device_id, command, expected, status, **fields):
        ref = db.reference(f"/devices/{device_id}/commands/dispose")
        def transition(current):
            if (not isinstance(current, dict)
                    or any(current.get(key) != command.get(key)
                           for key in ("requestId", "requestedAt", "requestedBy"))
                    or current.get("status") not in expected):
                return current
            return {**current, "status": status, **fields}
        result = self._cloud_call(ref.transaction, transition)
        return (isinstance(result, dict) and result.get("status") == status
                and all(result.get(key) == command.get(key)
                        for key in ("requestId", "requestedAt", "requestedBy"))
                and all(result.get(key) == value for key, value in fields.items()))

    def claim_disposal(self, device_id, command, controller_id):
        return self._transition_disposal(
            device_id, command, ("pending",), "dispatching",
            controllerRequestId=controller_id, claimedAt=int(time.time() * 1000))

    def finish_disposal(self, device_id, command, status, reason=""):
        if status not in ("accepted", "failed", "unconfirmed"):
            raise ValueError("Invalid disposal outcome")
        return self._transition_disposal(
            device_id, command, ("pending", "dispatching"), status,
            reason=reason, resultAt=int(time.time() * 1000))

    # ---- phone control and map (cloud_control.py, 2026-11-14) ----
    def get_commands(self, device_id):
        """The whole commands node: one read serves the operator request and the map lease."""
        return self._cloud_call(db.reference(f"/devices/{device_id}/commands").get) or {}

    def _transition_operator(self, device_id, command, expected, status, **fields):
        ref = db.reference(f"/devices/{device_id}/commands/operator")
        identity = ("requestId", "requestedAt", "requestedBy", "action")
        def transition(current):
            if (not isinstance(current, dict)
                    or any(current.get(key) != command.get(key) for key in identity)
                    or current.get("status") not in expected):
                return current
            return {**current, "status": status, **fields}
        result = self._cloud_call(ref.transaction, transition)
        return (isinstance(result, dict) and result.get("status") == status
                and all(result.get(key) == command.get(key) for key in identity)
                and all(result.get(key) == value for key, value in fields.items()))

    def claim_operator(self, device_id, command):
        return self._transition_operator(device_id, command, ("pending",), "claimed",
                                         claimedAt=int(time.time() * 1000))

    def finish_operator(self, device_id, command, status, reason=""):
        if status not in ("accepted", "failed", "unconfirmed"):
            raise ValueError("Invalid operator outcome")
        return self._transition_operator(device_id, command, ("pending", "claimed"), status,
                                         reason=str(reason)[:120], resultAt=int(time.time() * 1000))

    def update_operator_mirror(self, device_id, mirror):
        self._update({f"devices/{device_id}/operator": mirror})

    def update_map_frame(self, device_id, frame):
        self._update({f"devices/{device_id}/map/frame": frame})

    def update_front_range_map(self, device_id, frame):
        self._update({f"devices/{device_id}/map/frontRange": frame})

    def update_logs(self, device_id, paths):
        """Fixed slots under devices/<id>/logs (cloud_control.LogPublisher, 2026-11-19)."""
        self._update({f"devices/{device_id}/logs/{path}": value for path, value in paths.items()})

    def update_disposal_availability(self, enabled):
        self._update({
            f"devices/{RESET_DEVICE_ID}/status/manualDisposalReady": bool(enabled),
            f"devices/{RESET_DEVICE_ID}/status/manualDisposalUpdatedAt": int(time.time() * 1000),
        })

    def update_robot_state(self, state):
        ready = state == "AT_DESTINATION"
        prefix = f"devices/{RESET_DEVICE_ID}/status/"
        with self._status_lock:
            self._location_robot_state = state
            self._update({
                "RASPI/STATES/isReadyToReturn": ready,
                prefix + "isReadyToReturn": ready,
                prefix + "robotState": state,
                **self._route_location_fields(),
            }, urgent=True)

    def _route_location_fields(self):
        """Called under _status_lock. The Pi's route place record (route_place.py, owner
        2026-11-19): the last confirmed arrival, kept through Pi restarts, emergency
        stops and IDLE. Arrival is executor telemetry, never localization."""
        prefix = f"devices/{RESET_DEVICE_ID}/status/"
        point, changed_ms, arrival = place_record.snapshot()
        if point == "UNKNOWN":
            # A failed first database read must not erase a parked location that
            # this new installation has not yet recovered.
            return {}
        updates = {prefix + "location": point, prefix + "isAtStation": point == "POINT_A"}
        if (point, changed_ms) != getattr(self, "_route_location", None):
            updates[prefix + "locationUpdatedAt"] = changed_ms or int(time.time() * 1000)
            if arrival is not None:
                updates[prefix + "lastArrival"] = arrival
        self._route_location = (point, changed_ms)
        return updates

    def update_route_place(self):
        with self._status_lock:
            self._update(self._route_location_fields(), urgent=True)

    def get_route_place(self):
        """Existing place and timestamps, for a Pi with no local record."""
        status = self._cloud_call(db.reference(f"/devices/{RESET_DEVICE_ID}/status").get) or {}
        if not isinstance(status, dict):
            return None, None, None
        return status.get("location"), status.get("lastArrival"), status.get("locationUpdatedAt")

    def refresh_route_place_if_unknown(self):
        """Recover an existing arrival without overriding newer local route evidence."""
        if place_record.point != "UNKNOWN":
            return False
        location, arrival, changed_at = self.get_route_place()
        if not place_record.adopt(location, arrival, changed_at_ms=changed_at):
            return False
        logger.info("Route place taken from the database: %s", location)
        self.update_route_place()
        return True

    def update_mcu_states(self, is_blocked=None, is_fully_loaded=None,
                          is_sim_registered=None, is_started=None):
        updates = {}
        if is_blocked is not None:        updates["isBlocked"] = is_blocked
        if is_fully_loaded is not None:   updates["isFullyLoaded"] = is_fully_loaded
        if is_sim_registered is not None: updates["isSimModuleRegistered"] = is_sim_registered
        if is_started is not None:        updates["isStarted"] = is_started
        self._update({f"MCU/STATES/{key}": value for key, value in updates.items()})

    def update_mcu_load_cell(self, value):
        updated_at = 0 if value == -1 else int(time.time() * 1000)
        self._update({
            "MCU/VALUES/LOAD_CELL": value,
            "MCU/VALUES/updatedAt": updated_at,
            "RASPI/VALUES/LOAD_CELL/WEIGHT_IN_KG": value,
            "RASPI/VALUES/LOAD_CELL/updatedAt": updated_at,
            f"devices/{RESET_DEVICE_ID}/sensors/weight/value": value,
            f"devices/{RESET_DEVICE_ID}/sensors/weight/unit": "kg",
            f"devices/{RESET_DEVICE_ID}/sensors/weight/sensorType": "LOAD_CELL",
            f"devices/{RESET_DEVICE_ID}/sensors/weight/updatedAt": updated_at
        })

    def get_raspi_launch_time(self):
        return self._cloud_call(db.reference("/RASPI/STATES/launchTime").get)

    def update_raspi_states(self, launch_time):
        self._update({"RASPI/STATES/launchTime": launch_time}, urgent=True)

    def update_raspi_heartbeat(self, status_fields=None):
        now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        last_seen = int(time.time() * 1000)
        updates = {
            "RASPI/STATES/recent_uptime": now,
            "RASPI/STATES/lastSeen": last_seen,
            f"devices/{RESET_DEVICE_ID}/status/recent_uptime": now,
            f"devices/{RESET_DEVICE_ID}/status/lastSeen": last_seen,
        }
        # Diagnostics are change-only. lastSeen remains a low-rate heartbeat.
        if status_fields:
            with self._status_lock:
                for key, value in status_fields.items():
                    if value is not None and self._last_status_fields.get(key) != value:
                        updates[f"devices/{RESET_DEVICE_ID}/status/{key}"] = value
                        self._last_status_fields[key] = value
        self._update(updates)

    def update_raspi_sensors(self, air_quality=None, ammonia=None,
                             methane=None, ultrasonic_distance=None, *, ultrasonic_no_echo=False):
        updated_at = int(time.time() * 1000)
        updates = {}
        if ultrasonic_distance is not None or ultrasonic_no_echo:
            unavailable_distance = SENSOR_SPECS["ultrasonic"].sentinel
            distance = unavailable_distance if ultrasonic_no_echo else ultrasonic_distance
            level_updated_at = updated_at if ultrasonic_no_echo or distance != unavailable_distance else 0
            updates.update({
                "RASPI/VALUES/ULTRASONIC_SENSOR/CM_DISTANCE": distance,
                "RASPI/VALUES/ULTRASONIC_SENSOR/updatedAt": level_updated_at,
                f"devices/{RESET_DEVICE_ID}/sensors/level/value": distance,
                f"devices/{RESET_DEVICE_ID}/sensors/level/unit": "cm",
                f"devices/{RESET_DEVICE_ID}/sensors/level/sensorType": "ULTRASONIC_SENSOR",
                f"devices/{RESET_DEVICE_ID}/sensors/level/updatedAt": level_updated_at,
                f"devices/{RESET_DEVICE_ID}/sensors/level/noEchoAt": updated_at if ultrasonic_no_echo else 0,
            })
        if air_quality is not None:
            updates.update({
                "RASPI/VALUES/MQ135_SENSOR/AIR_QUALITY": air_quality,
                "RASPI/VALUES/MQ135_SENSOR/updatedAt": updated_at,
                f"devices/{RESET_DEVICE_ID}/sensors/mq135/value": air_quality,
                f"devices/{RESET_DEVICE_ID}/sensors/mq135/unit": "ppm",
                f"devices/{RESET_DEVICE_ID}/sensors/mq135/sensorType": "MQ135_SENSOR",
                f"devices/{RESET_DEVICE_ID}/sensors/mq135/updatedAt": updated_at
            })
        if ammonia is not None:
            updates.update({
                "RASPI/VALUES/MQ137/AMMONIA": ammonia,
                "RASPI/VALUES/MQ137/updatedAt": updated_at,
                f"devices/{RESET_DEVICE_ID}/sensors/mq137/value": ammonia,
                f"devices/{RESET_DEVICE_ID}/sensors/mq137/unit": "ppm",
                f"devices/{RESET_DEVICE_ID}/sensors/mq137/sensorType": "MQ137",
                f"devices/{RESET_DEVICE_ID}/sensors/mq137/updatedAt": updated_at
            })
        if methane is not None:
            updates.update({
                "RASPI/VALUES/MQ4_SENSOR/METHANE": methane,
                "RASPI/VALUES/MQ4_SENSOR/updatedAt": updated_at,
                f"devices/{RESET_DEVICE_ID}/sensors/mq4/value": methane,
                f"devices/{RESET_DEVICE_ID}/sensors/mq4/unit": "ppm",
                f"devices/{RESET_DEVICE_ID}/sensors/mq4/sensorType": "MQ4_SENSOR",
                f"devices/{RESET_DEVICE_ID}/sensors/mq4/updatedAt": updated_at
            })
        if updates:
            self._update(updates)

# ═══ Configuration ═══
def _resolve_sensor_serial_port():
    """An explicit override, or None to find the board by the data it sends."""
    return os.environ.get("GARBY_SENSOR_SERIAL_PORT") or None

SERIAL_PORT = _resolve_sensor_serial_port()
SERIAL_BAUD = int(os.environ.get("GARBY_SENSOR_SERIAL_BAUD", "9600"))
# Both roles search through one detector, so neither can open the other's port.
serial_ports = PortDetector(
    lidar_baud=int(os.environ.get("GARBY_LIDAR_BAUDRATE", "115200")),
    sensor_baud=SERIAL_BAUD,
)

SERVICE_UUID     = configured_uuid("GARBY_BLE_SERVICE_UUID", DEFAULT_SERVICE_UUID)
WRITE_CHAR_UUID  = configured_uuid("GARBY_BLE_WRITE_CHAR_UUID", DEFAULT_WRITE_CHAR_UUID)
NOTIFY_CHAR_UUID = configured_uuid("GARBY_BLE_NOTIFY_CHAR_UUID", DEFAULT_NOTIFY_CHAR_UUID)
DEVICE_NAME      = os.environ.get("GARBY_BLE_DEVICE_NAME", "GarbyESP32").strip() or "GarbyESP32"
BLE_MAC_ADDRESS  = os.environ.get("GARBY_BLE_ADDRESS", "").strip() or None

THRESHOLD_CM      = 95.0                  # straight-ahead (FRONT sector) stop distance
BACK_THRESHOLD_CM = 35.0                  # back distance shown on the monitor
# Every forward route segment ignores what lies behind the body, and every turn
# spins in place under its own sweep (T=) (owner, 2026-11-14: the base spot has a
# wall 22.5 cm behind the LiDAR). The back group still reports unavailable data,
# and side clearance still holds both directions. Reverse parking (2026-11-16)
# does not use this: its rear clearance goes out separately as R=, which the
# bridge requires only while the executor backs ([BACK:START]..[BACK:END]).
BACK_DISTANCE_HOLDS_MOTION = False
# FRONT_LEFT/FRONT_RIGHT stop the robot at 60 cm, counting only the returns in the lane the
# body sweeps forward (body width + the front box's 5 cm each side; hallway_geometry
# front_lane_geometry). Owner, 2026-11-21: "Person walking beside was not walking on it's
# pathway yet it still detects as obstacle problem ... if the person was not on its pathway
# make still run". Counting the whole sector, the limit reached 12-25 cm beside the front
# corners, where everyone passing in the owner's 1.85 m hallway walks, and a wall that near held
# the robot for good (no stand-still centring since 2026-11-19). Inside the lane it stays: in
# the first 30 cm ahead of the LiDAR, beside the FRONT sector, it is the only stop (the front
# box starts at the assumed, unmeasured front edge). Beside the lane, what touches the body is
# the side bands' and the 22 cm side limit's, and the diagonals still veto steering toward
# their side (CL/CR, the whole sector).
FRONT_DIAGONAL_THRESHOLD_CM = 60.0

# Safety/transport timing. A 10 Hz LiDAR should update about every 100 ms;
# 0.8 s therefore allows several missed scans but never permits seconds of
# blind travel. Telemetry is intentionally slower than the safety stream.
LIDAR_STALE_TIMEOUT_S = 0.8
SENSOR_TX_PERIOD_S    = 1.0
NOTICE_HEALTH_PERIOD_S = 5.0
SENSOR_OFFLINE_DB_DELAY_S = 8.0
SENSOR_DB_PERIOD_S = 5.0
RASPI_HEARTBEAT_PERIOD_S = 30.0
RASPI_HEALTH_POLL_S = 5.0
VCIO_DEVICE = "/dev/vcio"
HWMON_GLOB = "/sys/class/hwmon/hwmon*"
FIREBASE_RESET_POLL_S = 2.0
FIREBASE_IDLE_POLL_S = 10.0
LOAD_CELL_CHANGE_KG = 0.05
ALLOW_RUNTIME_SAFETY_DISABLE = True

# Software LiDAR convention is 0 deg FRONT / 90 deg LEFT. Keep the physical
# mounting yaw configurable. 180 reproduces the old opposite-facing convention.
try:
    LIDAR_YAW_OFFSET_DEG = float(os.environ.get("GARBY_LIDAR_YAW_OFFSET_DEG", "0"))
    if not math.isfinite(LIDAR_YAW_OFFSET_DEG):
        raise ValueError
except ValueError:
    LIDAR_YAW_OFFSET_DEG = 0.0
    logger.warning("Invalid GARBY_LIDAR_YAW_OFFSET_DEG; using 0 degrees")

# The owner reports LEFT/RIGHT reversed in the current physical scan view.
# Reflect the robot's lateral coordinate AFTER yaw, preserving FRONT/BACK.
# Other mounts can explicitly retain the raw handedness with this option = 0.
_lidar_reflection = os.environ.get("GARBY_LIDAR_REFLECT_LEFT_RIGHT", "1").strip().lower()
if _lidar_reflection not in ("0", "1", "false", "true", "no", "yes", "off", "on"):
    logger.warning("Invalid GARBY_LIDAR_REFLECT_LEFT_RIGHT; using enabled")
    _lidar_reflection = "1"
LIDAR_REFLECT_LEFT_RIGHT = _lidar_reflection in ("1", "true", "yes", "on")

# Chassis outline relative to the LiDAR (hallway_geometry.py). Its boxes only add
# STOP/SLOW evidence to the sector limits below, and its wall line fits supply the
# WL/WR/H centering fields. Width 44 cm is the owner's measurement; the LiDAR-to-edge
# distances, LiDAR lateral offset and spin centre are unmeasured defaults.
CHASSIS = geometry_from_environment(warn=logger.warning)
# Long-baseline wall heading (hallway_geometry far fit, 2026-11-14). "0" keeps the
# near window's heading only, for a before/after floor comparison.
WALL_FAR_FIT = os.environ.get("GARBY_WALL_FAR_FIT", "1").strip() != "0"

# What the executor's wheels are doing ([DRIVE:...] lines, 2026-11-12), so the
# moving-object prediction can tell the robot's own motion from a person's.
ego_motion = EgoMotionState()
# The LiDAR's mounting angle, learned from sideways drift while driving
# (wall_heading_offset.py, 2026-11-14) and taken out of the H sent for centring.
# GARBY_WALL_HEADING_LEARN=0 turns it off for a before/after floor comparison.
# The route step in progress, from the executor's [LEG:..] notices, and the
# station steps on which the station's own walls do not hold the robot
# (station_mode.py, 2026-11-14). GARBY_STATION_WALL_MIN_GAP_CM (default 0 = off)
# keeps a wall this close ahead of the front edge as an obstacle; it needs a
# measured chassis outline.
station_mode = StationMode()
trip_progress = TripProgress()
# Where GARBY last parked: station (A), collection point (B) or in between, kept in
# ~/.local/state/garby/route-place.json across Pi restarts (owner, 2026-11-19).
place_record = RoutePlace()
# The phone's general status (owner, 2026-11-19): what the controllers say about their parts.
part_tracker = part_status.PartTracker()
_front_range_report = None  # last validated executor report and its monotonic receipt time
_front_range_points = None  # the executor's look map (2026-12-04) and its receipt time
_mirror_motion_hold = cloud_control.SettledText(cloud_control.HOLD_SETTLE_S)
_front_range_map = FrontRangeMap()
# Bin thresholds for the log and the phone: the executor's buzzer alarm and why a reached
# threshold does not start the run (owner, 2026-11-25). Display only.
bin_alerts = BinAlerts(pi_reason=lambda: automatic_run_blocker(), log=logger, zeros=ScaleZeros())
ROUTE_STATES = ("OUTBOUND", "RETURNING", "REVERSING")
try:
    STATION_WALL_MIN_GAP_CM = max(0.0, float(os.environ.get("GARBY_STATION_WALL_MIN_GAP_CM", "0")))
    if not math.isfinite(STATION_WALL_MIN_GAP_CM):
        raise ValueError
except ValueError:
    STATION_WALL_MIN_GAP_CM = 0.0
# Owner, 2026-11-19 evening: on every step of a forward run but the long hallway only a
# moving object holds GARBY (LiDAR._movers_only_step). Leaving its spot, something standing
# this close ahead of the front edge, in the swept corridor, still stops it: a bin or a
# person standing in the way. The far wall is beyond it at the hallway centre (about 45-75 cm
# on the 2026-11-19 floor runs). 0 turns it off.
try:
    LEAVING_CONTACT_CM = max(0.0, float(os.environ.get("GARBY_LEAVING_CONTACT_CM", "25")))
    if not math.isfinite(LEAVING_CONTACT_CM):
        raise ValueError
except ValueError:
    LEAVING_CONTACT_CM = 25.0


def _env_seconds(name, default, maximum=3600.0):
    """A non-negative number of seconds from the environment; the default when unusable."""
    raw = os.environ.get(name)
    if raw is None or not raw.strip():
        return default
    try:
        value = float(raw)
        if not math.isfinite(value) or value < 0:
            raise ValueError
    except ValueError:
        logger.warning("Invalid %s=%r; using %.0f s", name, raw, default)
        return default
    return min(value, maximum)


# Start-up and power-pull evidence (2026-11-27, docs/startup-safety-2026-11-27.md). Log and
# display only, except the waits named here: none of them grants motion.
#  * Gas readings count toward the threshold GAS_WARMUP_S after the sensor board's port opens:
#    its MQ heaters start cold at every Pi start and every USB power trip.
#  * An automatic run waits AUTO_START_HOLD_S after the Pi starts or the executor reports
#    [MCU READY] (a controller restart), so whoever switched GARBY on can step away first. The
#    threshold alarm still sounds at once; a Go from the phone or the monitor is not held.
#  * Phone requests other than the emergency stop wait for the network time (clock_state).
GAS_WARMUP_SECONDS = _env_seconds("GARBY_GAS_WARMUP_S", GAS_WARMUP_S)
AUTO_START_HOLD_S = _env_seconds("GARBY_AUTO_START_HOLD_S", 60.0)
_auto_start_hold_from = time.monotonic()
usb_trips = power_watch.UsbTripWatch(logger)
clock_watch = clock_state.ClockWatch()
network_time = clock_state.NetworkTimeGate(logger)
run_record = RunRecord(log=logger)
startup = startup_report.StartupChecklist(logger)
# Firebase waits this long for the network time before trying with the clock it has: Google
# refuses a key signed with a clock that is far off (invalid_grant, 2026-11-27 16:57).
CLOUD_CLOCK_WAIT_S = 90.0
_route_leg_logged = ""
wall_heading_offset = WallHeadingOffset(
    mounting=(LIDAR_YAW_OFFSET_DEG, LIDAR_REFLECT_LEFT_RIGHT),
    enabled=os.environ.get("GARBY_WALL_HEADING_LEARN", "1").strip() != "0")

SIDES_TOLERANCE   = 5.0
BLE_CMD_PERIOD    = 0.25
# The controller polls at up to 12.5 Hz, but the X3 delivers about 6 scans/s, so
# extra snapshots repeat the same evidence. Each PATH is an acknowledged write
# (two connection events; 100 ms at a 50 ms interval), so unbounded replies keep
# the link saturated. Urgent STOP packets bypass this floor.
STATUS_MIN_PERIOD_S = 0.15
BLE_STEERING_MAX_BYTES = 244  # current bridge's negotiated-ATT write ceiling

REQUEST_TOKEN = "[REQUEST-STATUS]"
RASPI_READY   = "[RASPI READY]"
RESET_DEVICE_ID = "garby-bin-01"
RESET_REQUEST_MAX_AGE_MS = 120_000
RESET_REQUEST_FUTURE_TOLERANCE_MS = 30_000
RESET_COMPLETION_TIMEOUT_S = 900.0

firebase = None
ser = None
ultrasonic = None
mq4 = mq137 = mq135 = None

latest_sensor_readings = {"ultrasonic": None, "mq4": None, "mq137": None, "mq135": None}
sensor_readings_lock = threading.Lock()

# The latest rear-wall fit for the monitor's Developer tab (owner, 2026-11-16), so the
# wall parking squares up to can be checked on the bench. Display only: the executor
# gets the same fit as age-checked D lines, and this copy grants nothing.
REAR_WALL_VIEW_MAX_AGE_S = 1.0
_rear_wall_view = (None, None)
_rear_wall_view_lock = threading.Lock()


def publish_rear_wall_view(fit, now=None):
    global _rear_wall_view
    with _rear_wall_view_lock:
        _rear_wall_view = (fit, time.monotonic() if now is None else now)


def rear_wall_view(now=None):
    """{"distance_cm", "angle_deg"} of a fit from the last second, else None."""
    with _rear_wall_view_lock:
        fit, at = _rear_wall_view
    now = time.monotonic() if now is None else now
    if fit is None or at is None or not 0.0 <= now - at <= REAR_WALL_VIEW_MAX_AGE_S:
        return None
    return {"distance_cm": fit.distance_cm, "angle_deg": fit.heading_deg}


sensor_tracker = SensorTransitionTracker(
    stale_after_s=SENSOR_OFFLINE_DB_DELAY_S,
    live_publish_period_s=SENSOR_DB_PERIOD_S,
)

serial_stop = threading.Event()
ble_connected = threading.Event()
lidar_healthy = threading.Event()
lidar_streaming = threading.Event()


class LidarDriverStatus:
    """What the driver supervisor is doing, for the monitor's LiDAR map only.

    Phases: searching, starting, running, failed. This is presentation, never
    path evidence: scans and their age alone decide STOP/GO.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._state = ("searching", "Looking for the LiDAR", time.monotonic())

    def set(self, phase, message):
        with self._lock:
            if self._state[:2] != (phase, message):
                self._state = (phase, str(message), time.monotonic())

    def snapshot(self):
        with self._lock:
            phase, message, since = self._state
        return {"phase": phase, "message": message, "since": since}


lidar_driver_status = LidarDriverStatus()
sensor_serial_connected = threading.Event()
_load_cell_lock = threading.Lock()
_last_load_cell_value = None
_last_load_cell_publish = 0.0

ble_send_queue = CoalescingBleQueue(maxlen=12)
ble_recv_queue = queue.Queue(maxsize=100)

_status_requested = threading.Event()
# Set at the start of an orderly shutdown. The LiDAR driver is stopped first, so a
# stale stream after this is expected: still fail-closed, but not logged as an error.
app_shutting_down = threading.Event()
_robot_running = threading.Event()
_reset_completed = threading.Event()
_reset_feedback = {}
_reset_feedback_lock = threading.Lock()
_ready_to_return = threading.Event()
_robot_state = "UNKNOWN"
latest_pi_health = {}
_motion_hold = ""
_disposal_ready_at = None
front_disabled = threading.Event()
back_disabled  = threading.Event()
# Sides read-only (owner, 2026-11-16: "add read only for sides too, so that the motor can
# be tested and run"): the side sector limits and the side bands beside the whole body
# stop holding motion; readings, zones and steering vetoes continue. Off at every start.
side_disabled  = threading.Event()
manual_start = ManualStartControl()
operator_control = OperatorControl(StopLatchStore())
developer_tests = DeveloperTestControl(
    store=StopLatchStore(str(operator_control.store.path) + ".developer"))
health_reporter = HealthReporter(cloud_expected=FIREBASE_IMPORT_ERROR is None)

# Module‑level ble_service placeholder – will be set after BLE connects
ble_service = None

# ═══ Serial Sensor Reader ═══
_SERIAL_LABEL_TO_KEY = {
    "ULTRASONIC": "ultrasonic",
    "MQ4": "mq4",
    "MQ137": "mq137",
    "MQ135": "mq135",
}
_SENSOR_LINE_MAX_BYTES = 160
# What the sensor board sends that cannot be used, or no longer sends (log and parts list).
sensor_lines = SensorLineMonitor(_SERIAL_LABEL_TO_KEY)

_SENSOR_FIREBASE_KEYS = {
    "ultrasonic": "ultrasonic_distance",
    "mq4": "methane",
    "mq137": "ammonia",
    "mq135": "air_quality",
}


def _sync_transport_sensor_values():
    values = sensor_tracker.latest_for_transport()
    with sensor_readings_lock:
        latest_sensor_readings.update(values)


def _queue_sensor_batch(batch):
    if not batch or not firebase:
        return False
    kwargs = {_SENSOR_FIREBASE_KEYS[key]: value for key, value in batch.items()}
    if "ultrasonic" in batch and batch["ultrasonic"] is None:
        kwargs["ultrasonic_no_echo"] = True
    firebase.update_raspi_sensors(**kwargs)
    return True


def note_bin_thresholds(now):
    """Log bin level and gas thresholds as this Pi judges them, with or without a robot link."""
    evidence = sensor_tracker.disposal_evidence(now)
    values = sensor_tracker.latest_for_transport(now=now)
    distance = values.get("ultrasonic")
    bin_alerts.note_sensor(
        "BIN", evidence.bin_qualified,
        "no usable echo" if distance is None or distance <= 0
        else f"{distance:.1f} cm to the trash, threshold {BIN_FULL_CM:.0f} cm")
    bin_alerts.note_sensor("GAS", evidence.gas_qualified, ", ".join(
        f"{label} {'none' if values.get(key) is None else values[key]}"
        for label, key in (("MQ4", "mq4"), ("MQ137", "mq137"), ("MQ135", "mq135"))))


def receiveSerial(stop_event):
    """Read UART sensors with reconnect/backoff and per-sensor liveness."""
    global ser, ultrasonic, mq4, mq137, mq135
    logger.info("Serial sensor bridge started.")
    reconnect_backoff = ExponentialBackoff(
        1.0,
        30.0,
        jitter=lambda delay: delay * random.uniform(0.9, 1.1),
    )
    pending_firebase = {}
    last_protocol_line = 0.0
    partial_line = b""
    partial_at = None
    discard_line = False
    gas_warming = False

    while not stop_event.is_set():
        if ser is None:
            try:
                port = find_sensor_port()
                if port is None:
                    raise FileNotFoundError("no serial port is sending sensor lines")
                ser = serial.Serial(
                    port=port,
                    baudrate=SERIAL_BAUD,
                    timeout=0.25,
                    write_timeout=0.5,
                )
                try:
                    ser.reset_input_buffer()
                except Exception:
                    pass
                reconnect_backoff.reset()
                sensor_lines.reset()
                logger.info("Opened sensor serial %s at %d baud.", port, SERIAL_BAUD)
                # Its gas heaters may have just been powered (Pi start, USB power trip).
                sensor_tracker.link_opened(time.monotonic(), GAS_WARMUP_SECONDS)
                gas_warming = GAS_WARMUP_SECONDS > 0
                if gas_warming:
                    logger.info("Gas readings count toward the gas threshold after a %.0f s heater "
                                "warm-up (MQ sensors read high while cold).", GAS_WARMUP_SECONDS)
            except Exception as exc:
                ser = None
                sensor_serial_connected.clear()
                sensor_tracker.mark_unavailable()
                pending_firebase.update(sensor_tracker.collect_due())
                _sync_transport_sensor_values()
                if pending_firebase and _queue_sensor_batch(pending_firebase):
                    pending_firebase.clear()
                delay = reconnect_backoff.next_delay()
                logger.warning("Sensor serial unavailable (%s); retry in %.1f s", exc, delay)
                stop_event.wait(delay)
                continue

        try:
            raw = ser.readline(_SENSOR_LINE_MAX_BYTES + 1)
            now = time.monotonic()
            if raw:
                # pySerial may return a partial line on timeout. Wait for LF so
                # a prefix such as ULTRASONIC:9 cannot count as a bin echo.
                line_at = now if partial_at is None else partial_at
                if (len(partial_line) + len(raw) > _SENSOR_LINE_MAX_BYTES
                        or now - line_at > SENSOR_OFFLINE_DB_DELAY_S):
                    discard_line = True
                if raw.endswith(b"\n"):
                    raw = b"" if discard_line else partial_line + raw
                    partial_line, partial_at, discard_line = b"", None, False
                else:
                    if not discard_line:
                        partial_line += raw
                    partial_at = line_at
                    raw = b""
            if raw:
                line = raw.decode("utf-8", errors="replace").strip()
                label, separator, raw_value = line.partition(":")
                key = _SERIAL_LABEL_TO_KEY.get(label.strip().upper()) if separator else None
                usable = False
                if key is not None:
                    # A bad numeric line interrupts qualification and leaves the display
                    # available until its normal liveness timeout.
                    try:
                        numeric_value = float(raw_value.strip())
                    except ValueError:
                        numeric_value = None
                    if numeric_value is not None and math.isfinite(numeric_value):
                        is_valid = sensor_tracker.ingest(key, numeric_value, now=line_at)
                        # The bin's 999 is a report too: the sensor answered without an echo.
                        usable = is_valid or (key == "ultrasonic"
                                              and numeric_value == SENSOR_SPECS[key].sentinel)
                        last_protocol_line = line_at
                        sensor_serial_connected.set()
                        if usable:
                            startup.ready("sensors", str(getattr(ser, "port", "") or ""))
                        if is_valid:
                            value = SENSOR_SPECS[key].normalize(numeric_value)
                            if key == "ultrasonic":
                                ultrasonic = value
                            elif key == "mq4":
                                mq4 = value
                            elif key == "mq137":
                                mq137 = value
                            elif key == "mq135":
                                mq135 = value
                    else:
                        sensor_tracker.interrupt_disposal(key)
                problem = sensor_lines.line(line, key, usable, line_at)
                if problem:
                    logger.log(logging.INFO if key is None else logging.WARNING, "%s", problem)

            for message in sensor_lines.missing(now):
                logger.warning("%s", message)
            if gas_warming and sensor_tracker.gas_warmup_left(now) <= 0:
                gas_warming = False
                logger.info("Gas sensors warmed up: gas readings count toward the gas threshold now.")
            note_bin_thresholds(now)
            if last_protocol_line and now - last_protocol_line >= SENSOR_OFFLINE_DB_DELAY_S:
                sensor_serial_connected.clear()

            pending_firebase.update(sensor_tracker.collect_due(now=now))
            _sync_transport_sensor_values()
            if pending_firebase and _queue_sensor_batch(pending_firebase):
                pending_firebase.clear()
        except (serial.SerialException, OSError) as exc:
            logger.warning("Sensor serial link lost: %s", exc)
            sensor_serial_connected.clear()
            sensor_tracker.mark_unavailable()
            pending_firebase.update(sensor_tracker.collect_due())
            _sync_transport_sensor_values()
            if pending_firebase and _queue_sensor_batch(pending_firebase):
                pending_firebase.clear()
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            partial_line, partial_at, discard_line = b"", None, False
            stop_event.wait(reconnect_backoff.next_delay())
        except Exception as exc:
            # An unexpected parser bug must not create a tight crash/restart loop.
            logger.exception("Unexpected serial bridge error: %s", exc)
            stop_event.wait(0.5)

    if ser is not None:
        try:
            ser.close()
        except Exception:
            pass
        ser = None
    sensor_serial_connected.clear()
    logger.info("Serial sensor bridge stopped.")


def _read_cpu_temperature_c():
    for path in (
        "/sys/class/thermal/thermal_zone0/temp",
        "/sys/class/hwmon/hwmon0/temp1_input",
    ):
        try:
            with open(path, "r", encoding="ascii") as handle:
                raw = float(handle.read().strip())
            return raw / 1000.0 if raw > 200.0 else raw
        except (OSError, ValueError):
            continue
    return None


def _read_undervoltage_alarm():
    """Read the kernel's supply alarm, which needs no group membership."""
    for sensor in glob.glob(HWMON_GLOB):
        try:
            with open(os.path.join(sensor, "name"), "r", encoding="ascii") as handle:
                if handle.read().strip() != "rpi_volt":
                    continue
            with open(os.path.join(sensor, "in0_lcrit_alarm"), "r", encoding="ascii") as handle:
                return int(handle.read().strip())
        except (OSError, ValueError):
            continue
    return None


def _read_throttled_flags():
    # vcgencmd reports throttling as well as undervoltage but needs /dev/vcio
    # (video group), so it fails silently for a default user. Fall back to the
    # hwmon alarm, not soc:firmware/get_throttled: that file is deprecated and
    # logs a kernel WARN with a stack trace when read.
    if os.access(VCIO_DEVICE, os.R_OK | os.W_OK):
        try:
            result = subprocess.run(
                ["vcgencmd", "get_throttled"],
                capture_output=True,
                text=True,
                timeout=1.0,
                check=False,
            )
            return int(result.stdout.strip().split("=", 1)[-1], 16)
        except (OSError, ValueError, subprocess.SubprocessError):
            pass
    alarm = _read_undervoltage_alarm()
    if alarm is None:
        return None
    return THROTTLE_UNDERVOLTAGE_NOW if alarm else 0


def collect_health_status():
    cpu_temp = _read_cpu_temperature_c()
    throttled_flags = _read_throttled_flags()
    return build_health_status(
        cpu_temperature_c=cpu_temp,
        throttled_flags=throttled_flags,
        ble_connected=ble_connected.is_set(),
        lidar_healthy=lidar_streaming.is_set(),  # a blind direction is not a dead LiDAR
        sensor_serial_connected=sensor_serial_connected.is_set(),
    )


def collect_notice_health():
    """Cloud result and actual sensor freshness, independent of internet probes."""
    with sensor_readings_lock:
        readings = dict(latest_sensor_readings)
    sensors_valid = sensor_serial_connected.is_set() and all(
        SENSOR_SPECS[key].normalize(readings.get(key)) is not None for key in SENSOR_SPECS)
    return {
        "cloud": firebase.cloud_health() if firebase else None,
        "lidar": lidar_streaming.is_set(),  # a blind direction must not text "LiDAR down"
        "sensors": sensors_valid,
        "cpu_temperature_c": _read_cpu_temperature_c(),
        "throttled_flags": _read_throttled_flags(),
    }


def notice_health_loop(stop_event):
    """A stalled probe never blocks Tk, ROS, BLE, or refreshes path clearance."""
    logger.info("SMS health monitor started.")
    while not stop_event.is_set():
        started = time.monotonic()
        try:
            internet = probe_internet()
            health_reporter.observe(internet, **collect_notice_health())
        except Exception:
            logger.exception("SMS health check unavailable; reporting unknown")
            health_reporter.invalidate()
        if ble_connected.is_set() and not stop_event.is_set():
            ble_send_queue.put_nowait(health_reporter.packet())
        stop_event.wait(max(0.0, NOTICE_HEALTH_PERIOD_S - (time.monotonic() - started)))
    logger.info("SMS health monitor stopped.")


def _health_text(status):
    return (f"{describe_throttle_flags(status.get('throttledFlags'))}, "
            f"CPU {status.get('cpuTemperatureC', 'unknown')} C")


def _health_log_text(status, voltage=None):
    """The minute line (pi_health_log): clock, fan, load and input voltage read only now."""
    text = pi_health_log.health_line(
        status.get("cpuTemperatureC"), pi_health_log.cpu_frequency_mhz(),
        pi_health_log.fan_rpm(HWMON_GLOB), pi_health_log.load_average(),
        voltage, describe_throttle_flags(status.get("throttledFlags")))
    # 2026-11-27: the USB power trips of Nov 23-27 were only in the kernel journal.
    return text + (f", USB power trips since start: {usb_trips.trips}" if usb_trips.trips else "")


def _service_startup_evidence():
    """Every health poll (5 s): USB power trips, clock steps, network time, the start-up list."""
    usb_trips.poll()
    for step in clock_watch.take_unreported():
        logger.info("The system clock was set %s (by a time server: the Pi has no clock "
                    "battery). Log times before this line are off by that much; motion checks "
                    "use their own clock and are not affected.", clock_state.describe_step(step))
    if network_time.is_set():
        startup.ready("clock")
    startup.poll()


def raspi_heartbeat_loop(stop_event):
    """Log supply/thermal changes locally; report to the cloud at its slower period.

    Health must not depend on Firebase: a BLE drop can only be correlated with
    undervoltage or throttling if the change is in this process's own log. Since
    2026-11-18 (owner: the Pi throttled, overheated and reset) a line every minute, and
    one at once on heat or a new throttle state, say what the Pi was doing before a reset.
    """
    global latest_pi_health
    logger.info("RasPi heartbeat/health updater started.")
    policy = pi_health_log.HealthLogPolicy()
    last_cloud_beat = None
    while not stop_event.is_set():
        try:
            _service_startup_evidence()
        except Exception:
            logger.exception("Start-up evidence check failed")
        try:
            status = collect_health_status()
            latest_pi_health = status
            decision = policy.update(time.monotonic(), status.get("cpuTemperatureC"),
                                     status.get("throttledFlags"))
            if decision is not None:
                warning, reason = decision
                voltage = pi_health_log.input_voltage_v(VCIO_DEVICE)
                logger.log(logging.WARNING if warning else logging.INFO, "%s: %s", reason,
                           _health_log_text(status, voltage))
                # What the next start reports if this run ends without its shutdown.
                run_record.alive(inputV=voltage,
                                 throttling=describe_throttle_flags(status.get("throttledFlags")),
                                 usbTrips=usb_trips.trips or None, robot=_robot_state)
            now = time.monotonic()
            if firebase and (last_cloud_beat is None
                             or now - last_cloud_beat >= RASPI_HEARTBEAT_PERIOD_S):
                firebase.update_raspi_heartbeat(status)
                last_cloud_beat = now
        except Exception as e:
            if not cloud_unreachable(e):
                logger.error(f"RasPi heartbeat update failed: {e}")
        stop_event.wait(RASPI_HEALTH_POLL_S)
    logger.info("RasPi heartbeat updater stopped.")


def firebase_connection_loop(stop_event):
    """Initialize Firebase without making robot safety depend on the network."""
    global firebase
    if firebase_admin is None:
        logger.warning("Firebase disabled because firebase-admin is not installed: %s",
                       FIREBASE_IMPORT_ERROR)
        stop_event.wait()
        return
    backoff = ExponentialBackoff(
        2.0,
        60.0,
        jitter=lambda delay: delay * random.uniform(0.9, 1.1),
    )
    # 2026-11-27: started at boot, before a time server had set the clock, the key was
    # refused ("invalid_grant ... iat and exp") and the phone bridge logged ERROR tracebacks.
    # The robot does not wait for the cloud; only the cloud connection waits, at most this long.
    waited_from = time.monotonic()
    if network_time.must_wait():
        logger.info("The cloud connection waits for the network time (up to %.0f s): the Pi has "
                    "no clock battery, and the cloud refuses a key signed with a wrong clock.",
                    CLOUD_CLOCK_WAIT_S)
        while (not stop_event.is_set() and network_time.must_wait()
               and time.monotonic() - waited_from < CLOUD_CLOCK_WAIT_S):
            stop_event.wait(1.0)
        if not stop_event.is_set() and network_time.must_wait():
            logger.warning("The network time is still not set after %.0f s; connecting to the "
                           "cloud with the Pi's own clock. If it is far off, the cloud refuses "
                           "the key until a time server answers.", CLOUD_CLOCK_WAIT_S)
    while not stop_event.is_set() and firebase is None:
        try:
            manager = FirebaseManager()
            if place_record.point == "UNKNOWN":
                # First start with the place record: keep what the database knew.
                try:
                    manager.refresh_route_place_if_unknown()
                except Exception as exc:
                    logger.warning("Route place not read from the database: %s", exc)
            firebase = manager
            manager.update_robot_state(_robot_state)
            try:
                existing = manager.get_raspi_launch_time()
                if not existing:
                    manager.update_raspi_states(
                        launch_time=datetime.now().strftime("%Y-%m-%d %H:%M:%S")
                    )
            except Exception as exc:
                # SDK/network recovery is automatic; the write worker and reset
                # poller will retry without restarting the safety bridge.
                logger.warning("Firebase initial read unavailable: %s", exc)
            logger.info("Firebase bridge initialized.")
            startup.ready("cloud")
            break
        except Exception as exc:
            delay = backoff.next_delay()
            logger.log(logging.WARNING if cloud_unreachable(exc) else logging.ERROR,
                       "Firebase initialization failed (%s); retry in %.1f s", exc, delay)
            stop_event.wait(delay)

    # This thread otherwise idles after SDK initialization. Retry a failed first
    # place read here, away from every motion/parser/operator worker. UNKNOWN
    # never overwrites the database while it is unavailable.
    while not stop_event.is_set() and firebase and place_record.point == "UNKNOWN":
        if stop_event.wait(30.0):
            return
        try:
            firebase.refresh_route_place_if_unknown()
        except Exception as exc:
            logger.warning("Route place not read from the database: %s", exc)
    stop_event.wait()

def firebase_reset_command_loop(stop_event):
    logger.info("Firebase reset command bridge started.")
    in_flight_requested_at = 0
    # "" = [RESET:<id>] over OUTBOUND COMPLETE; ":B" = [RESET:<id>:B] from IDLE at the
    # remembered collection area (route_policy.py, owner 2026-11-19 evening).
    in_flight_suffix = ""
    completed_requested_at = None
    accepted_at = 0.0
    last_reset_relay_at = 0.0
    poll_backoff = ExponentialBackoff(2.0, 30.0)

    while not stop_event.is_set():
        # Polled quickly wherever a return may be asked for: at the destination, or idle at
        # the remembered collection area (2026-11-19 evening).
        wait_s = (FIREBASE_RESET_POLL_S if in_flight_requested_at or _ready_to_return.is_set()
                  or place_record.point == "POINT_B" else FIREBASE_IDLE_POLL_S)
        try:
            if not firebase:
                stop_event.wait(FIREBASE_IDLE_POLL_S)
                continue

            command = firebase.get_reset_command(RESET_DEVICE_ID)
            poll_backoff.reset()
            is_command = isinstance(command, dict)
            status = str(command.get("status", "")).lower() if is_command else ""
            requested_at_raw = command.get("requestedAt", 0) if is_command else 0
            try:
                requested_at = int(requested_at_raw or 0)
            except (TypeError, ValueError):
                requested_at = 0

            should_send = status in ("pending", "ack")
            if should_send:
                wait_s = FIREBASE_RESET_POLL_S
            if (should_send and requested_at != in_flight_requested_at
                    and requested_at != completed_requested_at and network_time.held()):
                # Its age cannot be judged before the clock is set (clock_state, 2026-11-27):
                # a Return tapped while GARBY was off must not start it minutes later.
                stop_event.wait(FIREBASE_RESET_POLL_S)
                continue
            now_ms = int(time.time() * 1000)
            if should_send and requested_at <= 0:
                if requested_at != completed_requested_at:
                    firebase.mark_reset_failed(
                        RESET_DEVICE_ID,
                        requested_at,
                        "missing_reset_timestamp"
                    )
                    completed_requested_at = requested_at
                    logger.warning("[RESET] Rejected timestamp-less Firebase reset request.")
                stop_event.wait(FIREBASE_RESET_POLL_S)
                continue
            age_ms = now_ms - requested_at
            request_is_fresh = (
                should_send and
                -RESET_REQUEST_FUTURE_TOLERANCE_MS <= age_ms <= (
                    int(RESET_COMPLETION_TIMEOUT_S * 1000) if status == "ack" else RESET_REQUEST_MAX_AGE_MS
                )
            )
            # Acceptance freshness is checked once. A legitimate long return
            # must not expire after 120 seconds while the MCU is still running.
            if should_send and not request_is_fresh and requested_at != in_flight_requested_at:
                if requested_at != completed_requested_at:
                    firebase.mark_reset_failed(
                        RESET_DEVICE_ID,
                        requested_at,
                        "stale_or_future_reset_request"
                    )
                    logger.warning("[RESET] Rejected stale/future Firebase reset request.")
                completed_requested_at = requested_at
                if in_flight_requested_at == requested_at:
                    in_flight_requested_at = 0
                stop_event.wait(FIREBASE_RESET_POLL_S)
                continue

            is_new_request = (
                request_is_fresh and
                requested_at != in_flight_requested_at and
                requested_at != completed_requested_at
            )
            if operator_control.blocks_motion() and (is_new_request or in_flight_requested_at):
                blocked_id = in_flight_requested_at or requested_at
                firebase.mark_reset_failed(RESET_DEVICE_ID, blocked_id, "operator_emergency_stop")
                completed_requested_at = blocked_id
                in_flight_requested_at = 0
                stop_event.wait(FIREBASE_RESET_POLL_S)
                continue
            if is_new_request:
                if in_flight_requested_at:
                    firebase.mark_reset_failed(RESET_DEVICE_ID, requested_at, "return_already_in_progress")
                    stop_event.wait(FIREBASE_RESET_POLL_S)
                    continue
                offer = current_route_offer()
                if not offer.can_return:
                    # Refused on the Pi, nothing sent: a plain [RESET:<id>] reaching a moving
                    # outbound route would end it in a route fault.
                    reason = {"POINT_A": "already_at_base", "IN_TRANSIT": "stopped_on_the_way",
                              "UNKNOWN": "place_unknown"}.get(place_record.point, "robot_not_ready")
                    if _robot_state not in ("IDLE", "AT_DESTINATION") or not ble_connected.is_set():
                        reason = "robot_not_ready"
                    firebase.mark_reset_failed(RESET_DEVICE_ID, requested_at, reason)
                    completed_requested_at = requested_at
                    logger.info("Return to base refused: %s", offer.return_blocked)
                    stop_event.wait(FIREBASE_RESET_POLL_S)
                    continue
                in_flight_requested_at = requested_at
                in_flight_suffix = offer.return_suffix
                accepted_at = time.monotonic()
                last_reset_relay_at = 0.0
                logger.info("Return to base requested from the %s%s",
                            "collection area" if in_flight_suffix else "destination",
                            " (GARBY idle there)" if in_flight_suffix else "")

            with _reset_feedback_lock:
                feedback = _reset_feedback.get(in_flight_requested_at)
            if in_flight_requested_at and feedback in ("DONE", "FAILED"):
                if feedback == "DONE":
                    firebase.mark_reset_done(RESET_DEVICE_ID, in_flight_requested_at)
                else:
                    firebase.mark_reset_failed(RESET_DEVICE_ID, in_flight_requested_at, "controller_rejected_or_route_incomplete")
                completed_requested_at = in_flight_requested_at
                in_flight_requested_at = 0
            elif in_flight_requested_at and feedback == "ACK":
                if status != "ack":
                    firebase.mark_reset_ack(RESET_DEVICE_ID, in_flight_requested_at)

            # A notification can be lost while BLE reconnects at arrival.
            # Re-query the same idempotent ID even after ACK so the MCU can
            # return its remembered DONE/FAILED without restarting motion.
            retry_interval = 10.0 if feedback == "ACK" else 3.0
            if (in_flight_requested_at and ble_connected.is_set() and
                    time.monotonic() - last_reset_relay_at >= retry_interval):
                # The same suffix every time: the executor answers a repeat of the same ID
                # with its remembered outcome either way.
                ble_send_queue.put_nowait(f"[RESET:{in_flight_requested_at}{in_flight_suffix}]",
                                          urgent=True)
                last_reset_relay_at = time.monotonic()

            if in_flight_requested_at and time.monotonic() - accepted_at > RESET_COMPLETION_TIMEOUT_S:
                firebase.mark_reset_failed(RESET_DEVICE_ID, in_flight_requested_at, "completion_unverified")
                completed_requested_at = in_flight_requested_at
                in_flight_requested_at = 0
        except Exception as e:
            if not cloud_unreachable(e):
                logger.error(f"Firebase reset bridge error: {e}")
            wait_s = poll_backoff.next_delay()

        stop_event.wait(wait_s)

    logger.info("Firebase reset command bridge stopped.")


def manual_disposal_available():
    age = time.monotonic() - _disposal_ready_at if _disposal_ready_at is not None else math.inf
    return (0 <= age <= READY_MAX_AGE_S and not operator_control.blocks_motion()
            and manual_start.status(ble_connected.is_set())["enabled"]
            and current_route_offer().can_go)


# Setting the place to Base by hand also arms the executor's automatic run again after a
# Developer test or a reverse run (ARM=1 in the SENSOR frame, for this long).
AUTO_ARM_S = 5.0
_auto_arm_until = float("-inf")


def automatic_run_blocker(ignore_stop=False):
    """Why the Pi offers no automatic run now, in plain words; "" when it does. ignore_stop:
    the same were the emergency stop released (release_stop_for_threshold); the controllers
    then show readiness by [SYSTEM READY], since [DISPOSAL READY:1] waits for the release."""
    connected = ble_connected.is_set()
    if app_shutting_down.is_set():
        return "The robot software is stopping."
    offer = current_route_offer(ignore_stop=ignore_stop)
    if not offer.can_go:
        return offer.go_blocked
    if place_record.bin_to_empty:
        return WAIT_TEXT["SENT_BACK"]
    if operator_control.status(connected)["pending"]:
        return "Another command is still being confirmed."
    if not (manual_start.status(connected)["enabled"] if ignore_stop else manual_disposal_available()):
        return "Waiting for the controllers to report ready."
    if automatic_run_hold_left() > 0:
        # 2026-11-27: right after power-on someone is usually beside GARBY, and leaving its spot
        # only moving objects or something within 25 cm hold it. The alarm still sounds.
        return (f"GARBY has just started: an automatic run waits {AUTO_START_HOLD_S:.0f} s after "
                "start-up, so whoever switched it on can step away.")
    return ""


# A reached threshold releases an emergency stop that was on before it (owner, 2026-12-03:
# "bypass release stop if the gas, bin distance, and loadcell reached its threshold"). The
# executor names the stop only when nothing else of its own holds the run, and the run then
# follows the usual alarm warning and every motion gate. A stop pressed after the alarm began
# is the operator's answer to it: it stays on until that alarm ends.
_operator_estop_at = float("-inf")


def release_stop_for_threshold():
    """Release the stop for a threshold's run when nothing else holds it. True if requested."""
    since = bin_alerts.stop_holds_alarm_since()
    if since is None or _operator_estop_at >= since or automatic_run_blocker(ignore_stop=True):
        return False
    if not operator_control.status(ble_connected.is_set())["can_release"]:
        return False
    return _request_operator_packet("RELEASE", "threshold alarm") is not None


def automatic_run_hold_left(now=None):
    """Seconds an automatic run still waits after the Pi or the executor started; 0 when none."""
    now = time.monotonic() if now is None else now
    return max(0.0, _auto_start_hold_from + AUTO_START_HOLD_S - now)


_bin_emptied_since = None


def _note_bin_emptied(evidence, now):
    """The bin was emptied once it reads below every threshold for DISPOSAL_HOLD_S; no reading at
    all is not that. Then thresholds may start a run again (place_record.bin_to_empty)."""
    global _bin_emptied_since
    if (evidence.bin_distance is None or evidence.bin_distance <= BIN_FULL_CM
            or evidence.gas_alert or bin_alerts.mirror()["alarm"]):
        _bin_emptied_since = None
    elif _bin_emptied_since is None:
        _bin_emptied_since = now
    elif now - _bin_emptied_since >= DISPOSAL_HOLD_S:
        place_record.on_bin_emptied()


def _automatic_disposal_packet():
    """Build the threshold frame at GATT write time, including the two qualification flags."""
    now = time.monotonic()
    evidence = sensor_tracker.disposal_evidence(now)
    _note_bin_emptied(evidence, now)
    echo = "999" if evidence.bin_distance is None else f"{evidence.bin_distance:.2f}"
    gas = "|GAS=1" if evidence.gas_alert else ""
    arm = "|ARM=1" if now < _auto_arm_until else ""
    auto = "0" if automatic_run_blocker() else "1"
    return f"SENSOR:US={echo}|AUTO={auto}{gas}{arm}|Q={int(evidence.bin_qualified)}{int(evidence.gas_qualified)}"


def disposal_unavailable_reason():
    """The phone's failure code when only the remembered place refuses a start."""
    connected = ble_connected.is_set()
    if (not connected or operator_control.blocks_motion() or developer_tests.busy()
            or _robot_state != "IDLE"):
        return ""
    return {"POINT_B": "at_collection_area", "IN_TRANSIT": "stopped_on_the_way",
            "UNKNOWN": "place_unknown"}.get(place_record.point, "")


def publish_disposal_availability():
    if firebase and hasattr(firebase, "update_disposal_availability"):
        firebase.update_disposal_availability(manual_disposal_available())


def firebase_disposal_command_loop(stop_event):
    relay = DisposalRelay(manual_start,
                          lambda packet: ble_send_queue.put_nowait(packet, urgent=True),
                          manual_disposal_available, disposal_unavailable_reason)
    backoff = ExponentialBackoff(2.0, 30.0)
    while not stop_event.is_set():
        wait_s = 2.0
        try:
            if firebase:
                relay.poll(firebase, RESET_DEVICE_ID, ble_connected.is_set(),
                           operator_control.blocks_motion(), hold=network_time.held())
                backoff.reset()
            else:
                wait_s = FIREBASE_IDLE_POLL_S
        except Exception as exc:
            if not cloud_unreachable(exc):
                logger.exception("Manual disposal cloud relay unavailable")
            wait_s = backoff.next_delay()
        stop_event.wait(wait_s)

# ═══ On-demand status responder ═══
def on_demand_status_responder(lidar_node, stop_event):
    logger.info("On-demand status responder started.")
    last_status_send = 0.0
    last_sensor_send = 0.0
    last_sides_send = None
    last_error_log = 0.0
    fallback_seq = 0
    while not stop_event.is_set():
        # Wake immediately when requested by MCU, or tick periodically at BLE_CMD_PERIOD (250 ms)
        if _status_requested.wait(timeout=BLE_CMD_PERIOD):
            wait_s = STATUS_MIN_PERIOD_S - (time.monotonic() - last_status_send)
            if wait_s > 0.0:
                stop_event.wait(wait_s)
        _status_requested.clear()

        if not ble_connected.is_set():
            continue

        last_status_send = time.monotonic()
        # The bridge's path watchdog depends on this stream, and it disconnects
        # after 10 s of silence. A dead thread here would make every later
        # reconnect drop again with no visible cause.
        try:
            if lidar_node is not None:
                build_fresh_snapshot = getattr(lidar_node, "build_status_packets_with_deadline", None)
                if callable(build_fresh_snapshot):
                    path_msg, sides_msg, path_deadline = build_fresh_snapshot()
                else:
                    path_msg, sides_msg = lidar_node.build_status_packets()
                    path_deadline = None
            else:
                # Fail closed if the LiDAR node is unavailable.
                fallback_seq = (fallback_seq + 1) & 0xFFFFFFFF
                path_msg = f"P:{fallback_seq}|F=S|B=S"
                sides_msg = f"S:{fallback_seq}|STABLE"
                path_deadline = None

            # Safety status always goes first. The mailbox coalesces older status
            # so a stale CLEAR cannot sit behind a newer STOP.
            ble_send_queue.put_nowait(path_msg, expires_at=path_deadline)

            now = time.monotonic()
            # MCU polls can arrive faster than the normal 250 ms cadence. Keep
            # immediate safety replies, but avoid repeating long steering writes
            # for every poll. Each emitted S retains this snapshot's P sequence.
            if last_sides_send is None or now - last_sides_send >= BLE_CMD_PERIOD:
                ble_send_queue.put_nowait(sides_msg, expires_at=path_deadline)
                last_sides_send = now
            if now - last_sensor_send < SENSOR_TX_PERIOD_S:
                continue
            last_sensor_send = now

            # Coalesce the poll. Build the offer at the GATT write so a queued
            # snapshot cannot outlive its sensor evidence or Base eligibility.
            ble_send_queue.put_nowait("SENSOR:")
        except Exception:
            # Missing packets become STOP at the bridge, so continuing is fail-closed.
            if last_status_send - last_error_log >= 5.0:
                last_error_log = last_status_send
                logger.exception("Status snapshot failed; bridge will hold STOP until it recovers")

    logger.info("On-demand status responder stopped.")

# ═══ BLE notification handler ═══
# The operator decides when GARBY moves (owner, 2026-11-16: "let me decide when will it
# move such as release stop and dispose manually"). Two things used to restart motion with
# no button pressed: a route still held from before this monitor started drove on as soon
# as the LiDAR cleared it, and changing a LiDAR read-only group released a held route.
# Both now latch the operator stop instead; Continue run, Reverse to start or Release stop
# (then Manual disposal) is the operator's choice. A Bluetooth reconnect mid-route is not
# a new monitor and changes nothing.
_route_check_pending = True      # until the first known state of this Pi process
_operator_pause_reason = ""
_OPERATOR_CHOICE = "Choose Continue run, Reverse to start, or Release stop."


def pause_route_for_operator(reason):
    """Latch the operator stop while a route runs. Returns True if it did."""
    global _operator_pause_reason
    if _robot_state not in ROUTE_STATES or operator_control.blocks_motion():
        return False
    logger.warning("Route stopped for the operator: %s", reason)
    _request_operator_packet("ESTOP", "Pi")
    _operator_pause_reason = reason
    return True


def read_operator_pause():
    """Why the Pi itself stopped the route, while that stop is still latched, else ""."""
    if not _operator_pause_reason or not operator_control.blocks_motion():
        return ""
    return f"{_operator_pause_reason[:1].upper()}{_operator_pause_reason[1:]}. {_OPERATOR_CHOICE}"


def publish_robot_state(state: str):
    global _robot_state, _motion_hold, _disposal_ready_at, _route_check_pending
    changed = state != _robot_state
    _robot_state = state
    if changed and state in ROUTE_STATES:
        trip_progress.invalidate()
    if state == "UNKNOWN":
        _disposal_ready_at = None
        operator_control.disconnect()
        developer_tests.disconnect()
        bin_alerts.disconnect()
        station_mode.invalidate()  # no controller state: back on the ordinary rules
    else:
        operator_control.note_state(state)
    if state == "UNKNOWN":
        _motion_hold = ""
        manual_start.reset()
        ble_send_queue.discard_kind("START")
        ble_send_queue.discard_kind("START_STATUS")
    else:
        manual_start.note_state(state)
    if changed:
        logger.info("Executor state: %s", state)
    if state != "UNKNOWN" and _route_check_pending:
        _route_check_pending = False
        if state in ROUTE_STATES:
            pause_route_for_operator("a route from before this monitor started was still running")
    if state == "AT_DESTINATION":
        _ready_to_return.set()
    else:
        _ready_to_return.clear()
    # Kept on the Pi too (route_place.py): only route evidence changes the place.
    place_record.on_state(state)
    if firebase:
        firebase.update_robot_state(state)
    publish_disposal_availability()


def current_route_offer(place_check=True, ignore_stop=False):
    """Which route may start from the remembered place now (route_policy.py, owner
    2026-11-19 evening). Display and request gating only: it never grants motion."""
    connected = ble_connected.is_set()
    busy = developer_tests.busy() or manual_start.status(connected)["pending"]
    return route_policy.route_offer(place_record.point, _robot_state, connected=connected,
                                    stopped=operator_control.blocks_motion() and not ignore_stop,
                                    busy=busy, place_check=place_check)


def request_manual_start(place_check=True):
    """The manual start (A -> B, "Go to the Collection area"). Since 2026-11-19 evening only
    from the remembered Base; the Developer's route test passes place_check=False after it set
    the place itself."""
    if developer_tests.busy():
        return {"enabled": False, "pending": False,
                "message": "Developer test pending; wait for it to finish"}
    if operator_control.blocks_motion():
        return {"enabled": False, "pending": False,
                "message": "Emergency stop latched; release stop before starting"}
    offer = current_route_offer(place_check)
    if not offer.can_go and not manual_start.status(ble_connected.is_set())["pending"]:
        logger.info("Manual start unavailable: %s", offer.go_blocked)
        return {"enabled": False, "pending": False, "message": offer.go_blocked}
    packet = manual_start.request(ble_connected.is_set())
    if packet is not None:
        ble_send_queue.put_nowait(packet, urgent=True)
        _status_requested.set()
        logger.info("Manual start requested; bypassing scale/bin trigger thresholds.")
        publish_disposal_availability()
    result = manual_start.status(ble_connected.is_set())
    if packet is None:
        logger.info("Manual start unavailable: %s", result["message"])
    return result


_read_only_groups = (False, False, False)


def safety_checks_changed():
    """Request a new path snapshot after a LiDAR read-only group changes. Every change is
    logged; one made while a route runs stops it for the operator's choice (2026-11-16)."""
    global _read_only_groups
    now = (front_disabled.is_set(), back_disabled.is_set(), side_disabled.is_set())
    changes = [f"{name} {'read only' if new else 'checks on'}"
               for name, old, new in zip(("Front", "Back", "Sides"), _read_only_groups, now)
               if old != new]
    _read_only_groups = now
    if changes:
        text = ", ".join(changes)
        logger.warning("LiDAR read-only changed: %s", text)
        pause_route_for_operator(f"LiDAR read-only changed ({text}) while a route was running")
    _status_requested.set()


def _request_operator_packet(action, source="monitor"):
    global _operator_pause_reason, _operator_estop_at
    _operator_pause_reason = ""  # the operator's own action: no Pi-made reason stands
    if action == "ESTOP":
        _operator_estop_at = time.monotonic()
        developer_tests.stopped_by_emergency()
    elif developer_tests.busy():
        return None
    packet = operator_control.request(action, ble_connected.is_set())
    if action == "ESTOP":
        manual_start.reset()
        for kind in ("START", "START_STATUS", "RESET"):
            ble_send_queue.discard_kind(kind)
    if packet:
        logger.warning("Operator action requested: %s%s", action,
                       "" if source == "monitor" else f" (from the {source})")
        _status_requested.set()
    publish_disposal_availability()
    return packet


def request_operator_action(action):
    _request_operator_packet(action)
    return operator_control.status(ble_connected.is_set())


def cloud_request_operator_action(action):
    """The phone's request through the monitor's own gate: (request ID or None, message)."""
    packet = _request_operator_packet(action, "phone")
    if packet is None:
        return None, operator_control.status(ble_connected.is_set())["message"]
    return packet[4:-1].split(":", 1)[0], ""


def cloud_set_read_only(group, enabled):
    """Front/back/side LiDAR read-only from the phone, under the Pi's own permission."""
    if not ALLOW_RUNTIME_SAFETY_DISABLE:
        return False, "not_permitted"
    if group == "front":
        event = front_disabled
    elif group == "back":
        event = back_disabled
    elif group == "side":
        event = side_disabled
    else:
        return False, "unknown_group"
    if enabled:
        event.set()
    else:
        event.clear()
    logger.warning("%s LiDAR distance checks %s (from the phone)", group.capitalize(),
                   "set to read-only" if enabled else "re-enabled")
    safety_checks_changed()
    return True, ""


# Phone Developer controls (2026-11-18). The same functions as the Developer window, so the
# phone can never do what the window cannot; the outcome follows in the mirror's developer
# fields. Taps use a Pi-timed nudge. Held arrows renew a separate, expiring cloud lease.
PHONE_TESTS = {"DEV_TEST_F": "F", "DEV_TEST_B": "B", "DEV_TEST_L": "L", "DEV_TEST_R": "R",
               "DEV_TEST_L90": "L90", "DEV_TEST_R90": "R90", "DEV_TEST_M1": "1",
               "DEV_TEST_M2": "2", "DEV_TEST_I": "I"}
PHONE_NUDGES = {"DEV_HOLD_W": "W", "DEV_HOLD_S": "S", "DEV_HOLD_A": "A", "DEV_HOLD_D": "D"}


def _developer_refusal(status):
    return status.get("blocked") or "The robot did not take it. Try again."


PHONE_PLACES = {"DEV_PLACE_BASE": "POINT_A", "DEV_PLACE_COLLECTION": "POINT_B"}
_dev_return_ids = []  # [RESET:<id>(:B)] sent for the Developer's B -> A test, newest last
# The executor's answers to that test, for the log and the phone's Logs tab.
DEV_RETURN_OUTCOMES = {
    "ACK": "GARBY took it and is returning to the Base",
    "DONE": "GARBY is back at the Base",
    "FAILED": "GARBY refused it (it must stand idle at the Collection area with its motors ready)",
}


def set_route_place_by_hand(point, source="the phone"):
    """The Developer's "GARBY is at ..." (owner, 2026-11-19 evening). (taken, plain reason)."""
    global _auto_arm_until
    offer = current_route_offer()
    if not offer.can_set_place:
        return False, offer.set_place_blocked
    if not place_record.set_by_operator(point):
        return False, "That is not a place GARBY parks at."
    logger.warning("Route place set by hand to %s (from %s)", route_policy.PLACE_NAMES[point], source)
    if point == "POINT_A":
        _auto_arm_until = time.monotonic() + AUTO_ARM_S
    if firebase:
        firebase.update_route_place()
    publish_disposal_availability()
    _status_requested.set()
    return True, ""


def start_route_test(to_collection, source="the phone"):
    """The Developer's route test (owner, 2026-11-19 evening: "a button where I can test it
    from point A to B or B to A"): set the start place, then start that route through the
    ordinary start path, with every gate a normal start has. (taken, plain reason)."""
    offer = current_route_offer(place_check=False)
    if to_collection and not offer.can_go:
        return False, offer.go_blocked
    if not to_collection and not offer.can_return:
        return False, offer.return_blocked
    taken, why = set_route_place_by_hand("POINT_A" if to_collection else "POINT_B", source)
    if not taken:
        return False, why
    if to_collection:
        status = request_manual_start(place_check=False)
        if not status.get("pending"):
            return False, status.get("message") or "GARBY did not take the start. Try again."
        logger.warning("Route test Base -> Collection area started (from %s)", source)
        return True, ""
    request_id = int(time.time() * 1000)
    suffix = current_route_offer().return_suffix
    if suffix is None:
        return False, "GARBY cannot return now. Try again."
    _dev_return_ids.append(request_id)
    del _dev_return_ids[:-4]
    # Sent twice a second apart: the executor answers a repeat of one ID with its first
    # outcome, so a lost write is covered without ever starting a second return.
    for delay in (0.0, 1.0):
        threading.Timer(delay, lambda: ble_send_queue.put_nowait(
            f"[RESET:{request_id}{suffix}]", urgent=True)).start()
    logger.warning("Route test Collection area -> Base started (from %s)", source)
    _status_requested.set()
    return True, ""


def cloud_developer_action(action, command=None):
    """A Developer request from the phone: (taken by the Pi, plain reason when not)."""
    command = command if isinstance(command, dict) else {}
    if action in PHONE_PLACES:
        return set_route_place_by_hand(PHONE_PLACES[action])
    if action in ("DEV_ROUTE_TO_COLLECTION", "DEV_ROUTE_TO_BASE"):
        return start_route_test(action == "DEV_ROUTE_TO_COLLECTION")
    if action == "DEV_CANCEL":
        if developer_tests.stop("from the phone"):
            logger.info("Developer test stopped from the phone")
            _status_requested.set()
            return True, ""
        return False, "No test is running."
    if action == "DEV_HOLD_STOP":
        release_hold()  # a stop: nothing held is nothing to stop
        return True, ""
    if action == "DEV_RUN_START":
        # The RunStart tab's Start run, with the phone's rows, max speed and acceleration.
        steps = parse_run_program(command.get("program"))
        if steps is None:
            return False, "The step list is not valid."
        why, _program = DeveloperTestControl.run_program(steps, command.get("speed"),
                                                         command.get("accel"))
        if why:
            return False, why
        run = developer_test_status()["run"]
        if developer_tests.busy() or run.get("running") or run.get("waiting_release"):
            return False, "A test or list is still running."
        if run.get("place") == "partway":
            # The window locks its rows here: Continue and Reverse act on the saved list.
            return False, ("A list stands part-way. Continue run, Reverse to start or Discard "
                           "saved first.")
        status = request_run(steps, command["speed"], command["accel"])
        return (True, "") if status.get("pending") else (False, _developer_refusal(status))
    if action in ("DEV_RUN_CONTINUE", "DEV_RUN_UNDO"):
        mode = "C" if action == "DEV_RUN_CONTINUE" else "U"
        run = developer_test_status()["run"]
        saved = run.get("saved")
        if developer_tests.busy() or run.get("waiting_release"):
            return False, "A test or list is still running."
        if not run.get("known"):
            return False, "The robot has not reported its saved list yet."
        if not saved:
            return False, "No saved RunStart list."
        if mode == "C" and saved["place"] == "end":
            return False, "The list already finished; nothing to continue."
        if mode == "U" and saved["place"] == "start":
            return False, "The list is at its start; nothing to reverse."
        status = request_run_resume(mode)
        if status.get("pending"):
            return True, ""
        return False, ("The emergency stop cannot be released now."
                       if operator_control.blocks_motion() else _developer_refusal(status))
    if action == "DEV_RUN_CLEAR":
        run = developer_test_status()["run"]
        if not ble_connected.is_set():
            return False, "Robot not connected. Wait for the Bluetooth link."
        if not run.get("saved"):
            return False, "No saved RunStart list to discard."
        if run.get("running") or run.get("waiting_release"):
            return False, "The list is moving. Stop it first."
        request_run_clear()
        return True, ""
    if action in PHONE_NUDGES:
        if developer_tests.busy():
            return False, "The last test is still finishing."
        status = request_hold(PHONE_NUDGES[action], command.get("fast") is True,
                              pulse_s=PHONE_NUDGE_S)
        return (True, "") if status.get("pending") else (False, _developer_refusal(status))
    test = PHONE_TESTS.get(action)
    if test is None:
        return False, "unknown_action"
    sensors = command.get("sensors", 7)
    if type(sensors) is not int or not 0 <= sensors <= 7:
        return False, "invalid_request"
    if developer_tests.busy():
        return False, "The last test is still finishing."
    if test in TURN_ACTIONS and not sensors & 2:
        return False, "Turns need the gyro (MPU) ticked."
    status = request_developer_test(test, sensors)
    return (True, "") if status.get("pending") else (False, _developer_refusal(status))


_launcher_info = {"mode": "monitor", "startedAt": int(time.time() * 1000),
                  "software": PI_SOFTWARE_ID}
_lidar_node_ref = None
# The run's log buffer (log_support.WindowLogHandler): the Log tab and the phone's Logs tab.
_log_buffer = None


def current_motion_hold():
    """Explain a controller hold using current Pi evidence; telemetry only."""
    if _motion_hold == "LiDAR obstacle" and _lidar_node_ref is not None:
        detail = _lidar_node_ref.obstacle_hold_reason()
        if detail:
            return detail
    return _motion_hold


_DEVELOPER_STATE_BLOCKS = {
    "UNKNOWN": "Waiting for the robot to report its state…",
    "OUTBOUND": "A route is running. Wait for it to finish first.",
    "RETURNING": "GARBY is returning. Wait for it to finish first.",
    "REVERSING": "GARBY is reversing to its start. Wait for it to finish first.",
    "AT_DESTINATION": "GARBY is parked at the destination. Send it back first.",
    "FAULT": "Route fault. Press the emergency stop, then Release stop.",
    "TESTING": "The last test is still finishing…",
}


def developer_test_blocker():
    """Plain reason Developer tests are unavailable, or "" when one may start."""
    connected = ble_connected.is_set()
    if not connected:
        return "Robot not connected. Wait for the Bluetooth link."
    if operator_control.blocks_motion():
        return "Emergency stop is on. Release it first."
    if _robot_state != "IDLE":
        return _DEVELOPER_STATE_BLOCKS.get(_robot_state, f"The robot is busy ({_robot_state}).")
    if manual_start.status(connected)["pending"]:
        return "A start request is still pending. Wait for it to finish."
    if not operator_control.status(connected)["can_configure"]:
        return "Another command is still being confirmed. Wait a moment."
    return ""


def developer_test_eligible():
    return not developer_test_blocker()


def developer_test_status():
    blocked = developer_test_blocker()
    return developer_tests.status(ble_connected.is_set(), not blocked, blocked=blocked)


def request_developer_test(action, sensors):
    packet = developer_tests.request(action, sensors, ble_connected.is_set(),
                                     developer_test_eligible())
    if packet:
        # Its dedicated lane is drained after emergency-stop delivery. The
        # writer checks readiness/age again and attempts this command once.
        logger.warning("Developer test requested: action=%s selected gates=%s", action, sensors)
        _status_requested.set()
    return developer_test_status()


def cancel_developer_test():
    """The Developer tests window was closed: end a running test (its lease lapses)."""
    if developer_tests.busy():
        developer_tests.cancel("Test stopped: the Developer tests window was closed.")
        logger.info("Developer test cancelled: its window was closed")
    developer_tests.cancel_after_release("Continue/Reverse cancelled: the Developer window was closed.")
    return developer_test_status()


# RunStart (owner, 2026-11-16): the Developer window's own list of steps. No LiDAR, sonar
# or gyro checks and no time limit, by the owner's choice; the KEEP lease (the window open,
# the Pi and the link alive) and the emergency stop end it. The executor keeps the list's
# exact place: Continue run finishes it, Reverse to start takes it back.
def request_run(steps, speed, accel):
    packet = developer_tests.request_run(steps, speed, accel, ble_connected.is_set(),
                                         developer_test_eligible())
    if packet:
        logger.warning("RunStart list requested: %s; max %s steps/s, acceleration %s steps/s²; "
                       "no sensor checks", ", ".join(f"{RUN_OPS[op]} {n}" for op, n in steps),
                       speed, accel)
        _status_requested.set()
    return developer_test_status()


def request_run_resume(mode):
    """Continue run (C) or Reverse to start (U) of the saved list. While the emergency stop
    is on it is released first, through the same confirmed gate as the main window."""
    words = "Continue run" if mode == "C" else "Reverse to start"
    if operator_control.blocks_motion():
        if (operator_control.status(ble_connected.is_set())["can_release"]
                and _request_operator_packet("RELEASE")):
            developer_tests.queue_run_after_release(mode)
            logger.warning("RunStart %s requested: releasing the emergency stop first", words)
        return developer_test_status()
    packet = developer_tests.request_run_resume(mode, ble_connected.is_set(),
                                                developer_test_eligible())
    if packet:
        logger.warning("RunStart %s requested; no sensor checks", words)
        _status_requested.set()
    return developer_test_status()


def request_run_clear():
    if developer_tests.request_run_clear(ble_connected.is_set()):
        logger.info("RunStart: discarding the saved list")
    return developer_test_status()


# Remote control (owner, 2026-11-16): the Developer window's arrows. One held arrow is
# one finite request with no step value; the window says "still held" every 100 ms and
# letting go sends [TEST END]. Same IDLE/readiness/emergency-stop rules as the tests.
def request_hold(action, fast, pulse_s=None):
    packet = developer_tests.request_hold(action, bool(fast), ble_connected.is_set(),
                                          developer_test_eligible(), pulse_s=pulse_s)
    if packet:
        logger.warning("Remote control: %s %s (%s), no sensor checks",
                       {"W": "Up/forward", "S": "Down/backward", "A": "Left", "D": "Right"}[action],
                       "held" if pulse_s is None else f"{pulse_s:.1f} s nudge from the phone",
                       "fast" if fast else "slow")
        _status_requested.set()
    return developer_test_status()


def hold_alive():
    developer_tests.still_held()


def release_hold():
    developer_tests.release()
    logger.info("Remote control: arrow let go")
    return developer_test_status()


def current_front_range():
    report = _front_range_report
    if report is None or not ble_connected.is_set():
        return None
    received_at, sample = report
    now = time.monotonic()
    age = now - received_at
    if not 0 <= age <= cloud_control.TOF_REPORT_MAX_AGE_S:
        return None
    result = {**sample, "ageMs": int(age * 1000), "frontCm": CHASSIS.front_cm}
    points = _front_range_points
    if points is not None and points[1] and 0 <= now - points[0] <= cloud_control.TOF_REPORT_MAX_AGE_S:
        result["o"] = points[1]  # display only: what the executor's look mapped
    return result


def build_operator_mirror():
    node = _lidar_node_ref
    people = objects = 0
    zones = ()
    if node is not None:
        people, objects, zones = node.cloud_view()
    status = dict(operator_control.status(ble_connected.is_set()))
    pause = read_operator_pause()
    if pause:
        status["message"] = pause  # the phone shows why the Pi stopped the route
    elif not status["pending"]:
        # ... and why a reached bin threshold has not started the run.
        status["message"] = bin_alerts.message() or status["message"]
    point, changed_ms, _arrival = place_record.snapshot()
    robot_state = _robot_state
    leg = station_mode.leg()
    route = current_route_offer().mirror(place_source=place_record.source(), place_at=changed_ms)
    front_range = current_front_range()
    return cloud_control.operator_mirror(
        status, robot_state=robot_state,
        front_read_only=front_disabled.is_set(), back_read_only=back_disabled.is_set(),
        side_read_only=side_disabled.is_set(), developer=developer_test_status(),
        read_only_allowed=ALLOW_RUNTIME_SAFETY_DISABLE,
        motion_hold=_mirror_motion_hold.show(
            current_motion_hold() if robot_state in ROUTE_STATES else "", time.monotonic()),
        zones=zones, route_leg=leg.describe() if robot_state in ROUTE_STATES else "",
        people=people, objects=objects, parts=current_parts(),
        launcher={**_launcher_info, "boards": startup.firmware()},
        front_range_state=front_range["state"] if front_range is not None else None,
        automation=bin_alerts.mirror(), route=route, trip=trip_progress.mirror(
            leg, robot_state, connected=status["connected"], in_transit=point == "IN_TRANSIT"))


def current_parts():
    """The phone's Status tab (owner, 2026-11-19): RasPi and MCU parts, display only."""
    with sensor_readings_lock:
        readings = dict(latest_sensor_readings)
    now = time.monotonic()
    problems = {key: sensor_lines.problem(key, now) for key in SENSOR_SPECS}
    node = _lidar_node_ref
    blind, scanned = node.blind_sides(now) if node is not None else ((), False)
    return {
        "pi": {"lidar": part_status.lidar_part(lidar_streaming.is_set(), lidar_driver_status.snapshot(),
                                               blind, scanned),
               "sensors": part_status.sensor_board_part(sensor_serial_connected.is_set(), readings,
                                                        SENSOR_SPECS, problems)},
        "mcu": part_tracker.mcu_parts(ble_connected.is_set()),
    }


# Read once at start: a later environment change must not move it.
STATUS_FILE = os.environ.get("GARBY_STATUS_FILE") or os.path.join(
    os.path.expanduser("~"), ".local", "state", "garby", "bridge-status.json")


def _write_status_file(mirror):
    """The same status for `run_headless.sh status`, with or without a cloud link."""
    path = STATUS_FILE
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        temporary = f"{path}.{os.getpid()}.tmp"
        with open(temporary, "w", encoding="utf-8") as handle:
            json.dump({**mirror, "pid": os.getpid(), "bleConnected": ble_connected.is_set(),
                       "lidarHealthy": lidar_streaming.is_set(),
                       "cloud": (firebase.cloud_health()["state"] if firebase else "Unavailable"),
                       # What each board reported (2026-11-27): was it flashed?
                       "firmware": {"Pi": PI_SOFTWARE_ID, **startup.firmware()}},
                      handle)
        os.replace(temporary, path)
    except OSError:
        pass  # a status file is a convenience; nothing depends on it


def cloud_pi_power(action):
    """Shut down or reboot the Pi alone, from the phone (owner, 2026-11-18).

    (accepted, reason, then): ``then`` starts ``sudo systemctl poweroff|reboot`` a moment
    after the phone has been answered. A latched emergency stop stays latched; a GARBY that
    stands parked needs none (owner, 2026-11-25) and is as it was after the restart."""
    verb, word = pi_power.VERBS[action], pi_power.WORDS[action]
    if not pi_power.permitted(verb):
        logger.warning("Pi %s from the phone refused: sudo does not allow systemctl %s "
                       "(one-time setup: sudo python3 RasPi/install_startup.py)", word, verb)
        return False, pi_power.SETUP_HINT, None
    accepted, reason = operator_control.pi_power_request(action, ble_connected.is_set())
    if not accepted:
        logger.info("Pi %s from the phone refused: %s", word, reason)
        return False, reason, None
    logger.warning("Pi %s requested from the phone; %s", word,
                   "the emergency stop stays latched" if operator_control.local_stop
                   else "GARBY stands parked, no emergency stop needed")
    publish_disposal_availability()
    _status_requested.set()

    def start():
        threading.Thread(target=_pi_power_after_reply, args=(verb, word), daemon=True,
                         name="phone-pi-power").start()
    return True, "", start


def _pi_power_after_reply(verb, word):
    if serial_stop.wait(pi_power.START_DELAY_S):
        # The bridge is already stopping: not a shutdown the operator can watch happen.
        operator_control.pi_power_result("the robot software was stopping")
        return
    try:
        pi_power.power(verb)
    except Exception as exc:
        logger.error("Pi %s failed%s: %s", word,
                     "; emergency stop remains latched" if operator_control.local_stop else "", exc)
        operator_control.pi_power_result(str(exc))
    else:
        logger.warning("Pi %s started (sudo systemctl %s)", word, verb)


def firebase_control_loop(stop_event):
    """Phone control: operator requests, the status mirror and leased map frames."""
    relay = cloud_control.OperatorRelay(cloud_request_operator_action, operator_control.outcome,
                                        cloud_set_read_only, dev_action=cloud_developer_action,
                                        pi_power=cloud_pi_power)
    publisher = cloud_control.MapPublisher()
    log_buffer = _log_buffer
    logs = cloud_control.LogPublisher(log_buffer.since) if log_buffer is not None else None
    last_poll = last_mirror_at = last_file_at = last_error_log = float("-inf")
    last_mirror = None
    lease = log_lease = sweep_lease = None
    phone_holding = False
    logger.info("Phone control bridge started.")
    while not stop_event.is_set():
        now = time.monotonic()
        try:
            mirror = build_operator_mirror()
            if now - last_file_at >= 5.0:
                last_file_at = now
                _write_status_file(mirror)
            manager = firebase
            if manager is not None and hasattr(manager, "get_commands"):
                poll_interval = cloud_control.PHONE_HOLD_POLL_S if phone_holding else cloud_control.COMMAND_POLL_S
                if now - last_poll >= poll_interval:
                    last_poll = now
                    commands = manager.get_commands(RESET_DEVICE_ID)
                    commands = commands if isinstance(commands, dict) else {}
                    operator = commands.get("operator")
                    # The emergency stop is never held; other requests wait for the clock.
                    relay.poll(manager, RESET_DEVICE_ID, operator, hold=network_time.held())
                    stopping = (isinstance(operator, dict) and operator.get("status") in ("pending", "claimed")
                                and operator.get("action") in ("ESTOP", "DEV_CANCEL", "DEV_HOLD_STOP"))
                    phone_holding = developer_tests.update_phone_hold(
                        commands.get("nudge"), ble_connected.is_set(), developer_test_eligible(),
                        can_keep=not stopping and not operator_control.blocks_motion()
                        and _robot_state in ("IDLE", "TESTING"))
                    lease = commands.get("map")
                    log_lease = commands.get("logs")
                    sweep_lease = commands.get("frontRangeMap")
                    mirror = build_operator_mirror()
                if (cloud_control.mirror_changed(last_mirror, mirror)
                        or now - last_mirror_at >= cloud_control.STATUS_REFRESH_S):
                    last_mirror, last_mirror_at = mirror, now
                    manager.update_operator_mirror(RESET_DEVICE_ID, mirror)
                node = _lidar_node_ref
                hot = bool(latest_pi_health.get("thermalWarning")) or (
                    (latest_pi_health.get("cpuTemperatureC") or 0) >= 75.0)
                keep, sweep_frame = _front_range_map.poll(
                    sweep_lease, enabled=_front_range_map_allowed() and not network_time.held(),
                    now_ms=int(time.time() * 1000), now=time.monotonic(), hot=hot)
                if keep is not None:
                    ble_send_queue.put_nowait(keep[0], expires_at=keep[1])
                if sweep_frame is not None:
                    manager.update_front_range_map(RESET_DEVICE_ID, sweep_frame)
                if (node is not None and cloud_control.lease_fresh(lease, int(time.time() * 1000))
                        and publisher.due(hot, now)):
                    frame = node.cloud_map_frame(publisher.seq)
                    if frame is not None:
                        manager.update_map_frame(RESET_DEVICE_ID, frame)
                if logs is not None and hasattr(manager, "update_logs"):
                    paths = logs.updates(
                        cloud_control.lease_fresh(log_lease, int(time.time() * 1000)), now)
                    if paths:
                        manager.update_logs(RESET_DEVICE_ID, paths)
        except Exception as exc:
            if not cloud_unreachable(exc) and now - last_error_log >= 30.0:
                last_error_log = now
                logger.exception("Phone control bridge unavailable; retrying")
        stop_event.wait(0.25)
    developer_tests.update_phone_hold(None, False, False)
    _front_range_map.reset()
    logger.info("Phone control bridge stopped.")


def _reboot_after_controller_ack():
    # The bridge and executor delay their own restarts to drain acknowledgement
    # traffic. Keep the BLE worker responsive during the OS request.
    if serial_stop.wait(2.0) or not operator_control.reboot_allowed():
        return
    try:
        reboot_pi()
    except Exception as exc:
        logger.error("Pi reboot failed; emergency stop remains latched: %s", exc)
        operator_control.reboot_result(str(exc))
    else:
        operator_control.reboot_result()


_last_run_saved = ""


def _front_range_map_allowed():
    """The Developer sweep: only while the confirmed emergency stop holds GARBY idle (owner,
    2026-12-03: "Release stop means garby were ready to run")."""
    if not ble_connected.is_set() or _robot_state != "IDLE":
        return False
    status = operator_control.status(connected=True)
    return (status["can_configure"] and status["emergency_stopped"] is True
            and status["ultrasonic_enabled"] is True)


def ble_notify_handler(msg: str):
    global _last_load_cell_value, _last_load_cell_publish, _motion_hold, _disposal_ready_at
    global _route_leg_logged, _last_run_saved, _auto_start_hold_from, _front_range_report
    global _front_range_points
    stripped = msg.strip()
    if stripped.startswith("[TR:"):
        if _front_range_map_allowed():
            _front_range_map.observe(stripped, time.monotonic())
        return
    if stripped.startswith("[TOFM:"):
        points = cloud_control.decode_front_range_map(stripped)
        if points is not None and ble_connected.is_set():
            _front_range_points = (time.monotonic(), points)
        return
    if stripped.startswith("[TOF:"):
        sample = cloud_control.decode_front_range(stripped)
        if sample is not None and ble_connected.is_set():
            _front_range_report = (time.monotonic(), sample)
        return
    if stripped.startswith("[TOF LOST:"):
        logger.warning("%s", stripped)
        return
    if stripped == "[TOF READY]" or stripped.startswith("[TOF MAP:"):
        logger.info("%s", stripped)
        return
    if stripped in ("[MCU READY]", "CONNECTED..."):
        _front_range_report = _front_range_points = None
        _front_range_map.reset()
    part_tracker.observe(stripped)  # display only; it never consumes a line
    # Start-up evidence (2026-11-27): firmware IDs, restarts after a brownout or a crash,
    # and when each controller part became ready. Display and log only.
    if startup.observe(stripped):
        return  # the executor's [EXECUTOR BOOT:..] line, logged in plain words
    if stripped == "[MCU READY]":
        # A controller (re)start: an automatic run waits again (AUTO_START_HOLD_S).
        _auto_start_hold_from = time.monotonic()
    elif stripped == "[SYSTEM READY]":
        startup.controller_line()
        startup.ready("controllers")
    elif stripped.startswith("[BRIDGE MPU VALID"):
        startup.ready("heading")
    if developer_tests.receive(stripped):
        if stripped.startswith(("[TEST ACK:", "[TEST DONE:", "[TEST FAILED:", "[TEST RESULT:")):
            logger.info("%s", stripped)
        elif stripped.startswith("[RUN SAVED:") and not developer_tests.run_active():
            # Status replies repeat it every few seconds: log only what changed.
            if stripped != _last_run_saved:
                _last_run_saved = stripped
                logger.info("%s", stripped)
        return
    if stripped.startswith("[DRIVE:"):
        # Wheel motion for the moving-object prediction: on every change and every
        # 2 s, so it stays out of the GUI log. Telemetry only; it grants nothing.
        ego_motion.update_from_line(stripped)
        return
    if stripped.startswith("[TRIP:"):
        if ble_connected.is_set():
            trip_progress.observe(stripped, station_mode.leg(), _robot_state)
        return
    if station_mode.update_from_line(stripped):
        # The route step in progress, repeated every 2 s (kept out of the GUI
        # log). Logged once per step: a floor run then shows where it was.
        leg = station_mode.leg()
        place_record.note_leg(leg.route, leg.reverse)
        described = leg.describe()
        if described != _route_leg_logged:
            _route_leg_logged = described
            logger.info("Route step: %s", described or "none (route ended)")
        return
    if bin_alerts.observe(stripped):
        release_stop_for_threshold()
        return  # logged in plain words; the raw line is not for the window
    # Status polls drive control but carry no useful GUI log information.
    # Excluding them also leaves room for fault and route notifications.
    if stripped not in (REQUEST_TOKEN, "[SYSTEM READY]"):
        try:
            ble_recv_queue.put_nowait(msg)
        except queue.Full:
            pass
    if stripped.startswith(("[BRIDGE ", "[HEADING ", "[HEADING:START", "[ROUTE ", "[AUTO DISPOSAL:",
                            "[REVERSE COMPLETE", "[PARK ", "[TOF LOOK ", "[TOF LAG ", "[TOF SEES ")):
        # Firmware ID, reset cause and link timing separate a supply problem from
        # a radio drop. Headless mode would otherwise discard them with the GUI queue.
        # [HEADING ...] lines are the executor's turn, straight and wall-fusion
        # reports: the evidence a floor run leaves for tuning. [TOF LOOK ...] is
        # what each ToF look decided (2026-12-05), [TOF LAG ...] the servo lag it
        # learned, [TOF SEES ...] the Developer sweep's nearest return and its light.
        logger.info("%s", stripped)
        if stripped == "[REVERSE COMPLETE]":
            if place_record.on_reverse_complete() and firebase:
                firebase.update_route_place()
        return
    if stripped in ("[POWER:LOW]", "[POWER:NORMAL]"):
        logger.info("Executor %s", "low-power hold (blocked; resumes when clear)"
                    if stripped == "[POWER:LOW]" else "back to normal power")
        return
    if stripped in ("[SONAR:SILENT]", "[SONAR:FAULT]"):
        logger.warning("Executor obstacle sonar %s: it cannot see low objects; check the sensor",
                       "heard no echo at any bearing in three full sweeps" if stripped == "[SONAR:SILENT]"
                       else "ECHO line stuck high")
        return
    if stripped.startswith("[OP "):
        if operator_control.notification(stripped) == "REBOOT":
            threading.Thread(target=_reboot_after_controller_ack, daemon=True,
                             name="operator-pi-reboot").start()
        publish_disposal_availability()
        return
    if stripped == "[DISPOSAL READY:1]":
        _disposal_ready_at = time.monotonic()
        publish_disposal_availability()
        return
    if stripped == "[SYSTEM READY]":
        manual_start.note_ready()
        return
    if stripped.startswith("[MOTION:") and stripped.endswith("]"):
        reason = stripped[8:-1]
        holds = {
            "CLEAR": "", "STOP": "LiDAR obstacle", "STOP:HUMAN": "LiDAR obstacle",
            "STOP:MPU": "MPU not ready", "STOP:STALE": "Stale LiDAR data",
            "STOP:WAITING_DATA": "Waiting for LiDAR", "WAITING_FOR_PATH": "Waiting for path data",
            "STOP:CLEARING": "Confirming clearance", "STOP:LINK": "BLE link unavailable",
            "CONFIRMING_CLEARANCE": "Confirming clearance",
            "STOP:MCU_LINK": "Controller UART unavailable", "STOP:PROTOCOL": "Invalid path data",
            "STOP:SEQUENCE": "Path sequence error", "LOCAL_OBSTACLE": "Front distance obstacle",
            "LOCAL_THIN": "Chair leg or foot near the path (front distance)",
            # 2026-12-04: held at rest, the front sensor sweeps slowly to see what is there.
            "LOCAL_LOOK": "Looking closely at a low object ahead (front distance)",
            "LOCAL_MOVING": "Something low is moving near the path (front distance)",
            "TOF_UNAVAILABLE": "VL53L1X unavailable", "TOF_COVERAGE": "Checking low front clearance",
            "MOTORS_UNAVAILABLE": "Motor outputs unavailable", "ROUTE_FAULT": "Route fault",
            "STOP:TURN": "Turn sweep blocked", "STOP:TURN_UNKNOWN": "Turn sweep unknown",
            "STOP:TURN_CLEARANCE": "Confirming turn clearance",
            # Reverse parking (2026-11-16).
            "STOP:BACK": "Obstacle behind (backing)", "STOP:BACK_UNKNOWN": "Rear clearance unknown",
            "STOP:BACK_CLEARANCE": "Confirming rear clearance",
            "PARK:WAIT_REAR_WALL": "Parking: waiting for two fresh rear-wall scans",
            "PARK:WALL_UNSTABLE": "Parking: rear-wall scans do not agree",
            "PARK:ALIGNING": "Parking: aligning square to the rear wall",
            # The next two come only from executors older than JANITOR-20261119: the held
            # squaring (until 2026-11-18) and that day's measured creep to the wall.
            "PARK:ALIGNMENT_UNCONFIRMED": "Parking: rear alignment needs checking",
            "PARK:CLOSING_IN": "Parking: closing in on the wall",
            # 2026-11-19 evening: the single backing move braked for a moving object near GARBY,
            # lost path data or lost heading; it backs the rest once that clears.
            "PARK:HELD": "Parking: waiting until it is safe behind",
            "STOP:BACK_UNCONFIRMED": "Bridge has not confirmed rear clearance (flash bridge PARK-20261116)",
        }
        hold = holds.get(reason, reason.replace("_", " "))
        if hold != _motion_hold:
            _motion_hold = hold
            logger.info("Executor motion: %s", current_motion_hold() or "clearance confirmed")
        return
    if stripped.startswith("[START ") and stripped.endswith("]"):
        fields = stripped[7:-1].split(":", 2)
        if len(fields) >= 2 and fields[1].isdecimal():
            outcome, request_id = fields[:2]
            if (outcome == "ACK" and len(fields) == 2) or (outcome == "FAILED" and len(fields) == 3):
                accepted = outcome == "ACK"
                reason = fields[2] if len(fields) == 3 else ""
                if manual_start.outcome(request_id, accepted, reason):
                    logger.info("Manual start %s: %s", request_id,
                                "accepted by executor" if accepted else f"rejected ({reason})")
                    publish_disposal_availability()
        return
    if stripped.startswith("[RESET ") and stripped.endswith("]"):
        try:
            outcome, request_id = stripped[7:-1].split(":", 1)
            if outcome in ("ACK", "DONE", "FAILED") and request_id.isdecimal():
                with _reset_feedback_lock:
                    previous = _reset_feedback.get(int(request_id))
                    if previous not in ("DONE", "FAILED"):
                        _reset_feedback[int(request_id)] = outcome
                    while len(_reset_feedback) > 32:
                        del _reset_feedback[next(iter(_reset_feedback))]
                if (int(request_id) in _dev_return_ids and outcome != previous
                        and previous not in ("DONE", "FAILED")):
                    logger.info("Route test Collection area -> Base: %s", DEV_RETURN_OUTCOMES[outcome])
        except ValueError:
            pass
        return
    states = {
        "[MCU READY]": "UNKNOWN", "[RUNNING]": "OUTBOUND",
        "[OUTBOUND COMPLETE]": "AT_DESTINATION", "[RETURNING]": "RETURNING",
        "[REVERSING]": "REVERSING", "[TESTING]": "TESTING",
        "[IDLE]": "IDLE", "[ROUTE FAULT]": "FAULT", "[RETURN REJECTED]": "FAULT",
    }
    if stripped == "[MCU READY]":
        ego_motion.invalidate()  # a restarted controller: wheel state unknown
        station_mode.invalidate()
        trip_progress.invalidate()
    if stripped in states:
        publish_robot_state(states[stripped])
    if stripped == "[RETURN COMPLETE]":
        # The executor sends IDLE first and replays both on status/reconnect.
        # Generic IDLE, RESET ACK/DONE and a command timeout never prove arrival.
        if _robot_state == "IDLE":
            place_record.on_return_complete()
            if firebase:
                firebase.update_route_place()
        return
    if stripped in (REQUEST_TOKEN, "CONNECTED...", "[BLE CONNECTION ESTABLISHED]"):
        _robot_running.set()
        _status_requested.set()
        return
    if stripped.startswith("LOAD_CELL:"):
        try:
            value = float(stripped.split(":", 1)[1])
            if not math.isfinite(value) or (value != -1 and (value < 0.0 or value > 200.0)):
                raise ValueError("load-cell value outside 0..200 kg or -1 unavailable sentinel")
            bin_alerts.note_weight(value)
            now = time.monotonic()
            with _load_cell_lock:
                changed = (
                    _last_load_cell_value is None
                    or abs(value - _last_load_cell_value) >= LOAD_CELL_CHANGE_KG
                )
                refresh_due = now - _last_load_cell_publish >= SENSOR_DB_PERIOD_S
                if firebase and (changed or refresh_due):
                    firebase.update_mcu_load_cell(round(value, 2))
                    _last_load_cell_value = value
                    _last_load_cell_publish = now
        except Exception as e:
            if not cloud_unreachable(e):
                logger.error(f"Load-cell Firebase update failed: {e}")
        return
    if stripped in ("[RESET]", "[IDLE]"):
        _robot_running.clear()
        if stripped == "[IDLE]":
            _reset_completed.set()

# ═══ BLE service: one connection task and one serialized writer ═══
class BleService(threading.Thread):
    # A 1 s first retry is enough for the ESP32 to restart advertising after a
    # throttled-link drop; the exponential growth still caps storm pressure.
    RETRY_MIN_S    = 1.0
    RETRY_MAX_S    = 30.0
    SCAN_TIMEOUT   = 12.0
    CONNECT_TIMEOUT = 30.0
    NOTIFY_TIMEOUT = 8.0
    WRITE_TIMEOUT = 2.0
    DRAIN_INTERVAL  = 0.02
    # Adaptive write-retry pacing for CPU/connection throttling: transient
    # congestion shows up as slow or timed-out writes. Escalate the retry gap
    # instead of dropping the session after the first glitch; the ESP32 link
    # watchdog tolerates 10 s of silence, so patient retries recover faster
    # than a full rescan cycle.
    WRITE_RETRY_STRIKES = 5
    WRITE_RETRY_BASE_S  = 0.05
    WRITE_RETRY_MAX_S   = 0.8

    def __init__(self, status_cb, notify_cb):
        super().__init__(daemon=True, name="ble-service")
        self.status_cb    = status_cb
        self.notify_cb    = notify_cb
        self._loop        = None
        self._client      = None
        self._candidate_client = None
        self._connection_phase = "idle"
        self._notification_decoder = NotificationDecoder()
        self._ended_client = None
        self._session_started_at = None
        self._last_write_ok_at = None
        self._write_char  = None
        self._notify_char = None
        self._connecting  = False
        self._stop_event  = None
        self._write_lock  = None
        self._retry_handle = None
        self._connect_task = None
        self._drain_task = None
        self._retry_backoff = ExponentialBackoff(
            self.RETRY_MIN_S,
            self.RETRY_MAX_S,
            jitter=lambda delay: delay * random.uniform(0.9, 1.1),
        )

    def stop(self):
        if self._loop and not self._loop.is_closed() and self._stop_event:
            self._loop.call_soon_threadsafe(self._stop_event.set)

    def disconnect_client(self, timeout=3.0):
        if self._loop and not self._loop.is_closed():
            future = asyncio.run_coroutine_threadsafe(self._do_disconnect(), self._loop)
            try:
                future.result(timeout=timeout)
            except Exception as e:
                logger.warning(f"BLE disconnect timeout/error: {e}")
        self.stop()
        if self.is_alive():
            self.join(timeout=1.0)

    async def _do_disconnect(self):
        if self._stop_event:
            self._stop_event.set()

    def run(self):
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._stop_event = asyncio.Event()
        self._write_lock = asyncio.Lock()
        try:
            self._loop.run_until_complete(self._run_service())
        finally:
            pending = asyncio.all_tasks(self._loop)
            for task in pending:
                task.cancel()
            if pending:
                self._loop.run_until_complete(
                    asyncio.gather(*pending, return_exceptions=True)
                )
            self._loop.close()
            ble_connected.clear()

    async def _run_service(self):
        self._schedule_connect(0.0)
        await self._stop_event.wait()
        if self._retry_handle:
            self._retry_handle.cancel()
            self._retry_handle = None
        pending = [task for task in (self._connect_task, self._drain_task)
                   if task and not task.done()]
        for task in pending:
            task.cancel()
        # Let the connection guard finish its bounded candidate cleanup before
        # closing the event loop or disconnecting the established client.
        if pending:
            await asyncio.gather(*pending, return_exceptions=True)
        client = self._client
        if client and client.is_connected:
            await self._close_quietly(client)
        self._client = None
        self._write_char = None
        self._notify_char = None
        ble_connected.clear()
        _robot_running.clear()
        ble_send_queue.clear()
        self._notification_decoder.reset()
        publish_robot_state("UNKNOWN")

    @staticmethod
    async def _close_quietly(client):
        try:
            await asyncio.wait_for(client.disconnect(), timeout=2.0)
        except Exception:
            pass

    def _schedule_connect(self, delay):
        if self._stop_event and self._stop_event.is_set():
            return
        if self._retry_handle:
            self._retry_handle.cancel()

        def launch():
            self._retry_handle = None
            if not self._stop_event.is_set():
                if self._connect_task and not self._connect_task.done():
                    self._schedule_connect(0.1)
                    return
                self._connect_task = self._loop.create_task(self._connect_guarded())

        self._retry_handle = self._loop.call_later(delay, launch)

    async def _connect_guarded(self):
        connected = False
        cancelled = False
        try:
            connected = await self._connect()
        except asyncio.CancelledError:
            cancelled = True
            raise
        except Exception as exc:
            logger.warning("BLE %s failed: %s: %s", self._connection_phase, type(exc).__name__, exc)
        finally:
            candidate = self._candidate_client
            self._candidate_client = None
            if not connected and candidate is not None:
                if self._client is candidate:
                    self._client = None
                    self._write_char = None
                    self._notify_char = None
                await self._close_quietly(candidate)
            self._connecting = False
        if not connected and not cancelled:
            self._schedule_retry(f"BLE {self._connection_phase} failed")

    def _schedule_retry(self, reason="Disconnected"):
        if not self._loop or self._loop.is_closed() or self._stop_event.is_set():
            return
        self._connecting = False
        _robot_running.clear()
        ble_connected.clear()
        publish_robot_state("UNKNOWN")
        delay = self._retry_backoff.next_delay()
        self._status(f"{reason} — retry {delay:.0f} s", "#f85149")
        self._schedule_connect(delay)

    def _status(self, text: str, color: str):
        try:
            self.status_cb(text, color)
        except Exception:
            logger.debug("BLE status callback failed", exc_info=True)

    def _on_disconnect(self, _client):
        if self._loop and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._handle_disconnect, _client)

    def _handle_disconnect(self, disconnected_client):
        # Ignore a late callback from an old session after a new one connected.
        if disconnected_client is not self._client:
            return
        self._client = None
        self._ended_client = disconnected_client
        self._write_char = None
        self._notify_char = None
        if self._drain_task and not self._drain_task.done():
            self._drain_task.cancel()
        _robot_running.clear()
        ble_connected.clear()
        ble_send_queue.clear()
        _front_range_map.reset()
        ego_motion.invalidate()
        publish_robot_state("UNKNOWN")
        self._notification_decoder.reset()
        logger.warning("BLE link lost: %s", self._session_summary())
        if not self._connecting:
            self._schedule_retry("Disconnected")

    def _session_summary(self):
        now = time.monotonic()
        session_s = now - self._session_started_at if self._session_started_at else 0.0
        write_age_s = now - self._last_write_ok_at if self._last_write_ok_at else -1.0
        return (f"session {session_s:.1f} s, last write {write_age_s:.2f} s ago, "
                f"Pi {_health_text(latest_pi_health)}")

    def _notification_handler(self, sender, data):
        if self.notify_cb:
            for part in self._notification_decoder.feed(data):
                self.notify_cb(part)

    async def _connect(self):
        if self._stop_event.is_set():
            return False
        if self._client and self._client.is_connected:
            return True
        self._connecting = True
        # Bleak only closes a session's D-Bus connection in disconnect(), even when
        # the link has already gone. Until then BlueZ keeps that session's
        # notification registration and re-arms it on connect, so every notification
        # arrives once more per leaked session, corrupting lines over two frames.
        ended_client, self._ended_client = self._ended_client, None
        if ended_client is not None:
            await self._close_quietly(ended_client)
        self._connection_phase = "discovery"
        self._status("Scanning for GARBY...", "#d29922")
        ble_send_queue.clear()
        manual_start.reset()
        operator_control.disconnect()
        self._notification_decoder.reset()
        discovery = DiscoveryDiagnostics()
        target = await asyncio.wait_for(discover_robot(
            BleakScanner, address=BLE_MAC_ADDRESS, name=DEVICE_NAME,
            service_uuid=SERVICE_UUID, timeout=self.SCAN_TIMEOUT, diagnostics=discovery),
            timeout=self.SCAN_TIMEOUT + 5.0)
        if target is None:
            raise ConnectionError(
                f"{DEVICE_NAME}: {discovery.failure_message()}; "
                "check selection, adapter/rfkill, ESP32 advertising, and other connected clients")

        self._connection_phase = "connection/GATT discovery"
        logger.info("BLE found %s [%s]; connecting", target.name or DEVICE_NAME, target.address)
        self._status(f"Connecting {target.address}...", "#d29922")
        client = BleakClient(
            target, disconnected_callback=self._on_disconnect,
            timeout=self.CONNECT_TIMEOUT, **adapter_options())
        self._candidate_client = client
        await asyncio.wait_for(client.connect(), timeout=self.CONNECT_TIMEOUT)
        if not client.is_connected or self._stop_event.is_set():
            raise ConnectionError("BLE disconnected before GATT setup")
        self._client = client

        write_char, notify_char = robot_characteristics(
            client, SERVICE_UUID, WRITE_CHAR_UUID, NOTIFY_CHAR_UUID)
        self._connection_phase = "notification subscription"
        await asyncio.wait_for(
            subscribe(client, notify_char,
                      lambda sender, data: self._session_notification(client, sender, data)),
            timeout=self.NOTIFY_TIMEOUT)
        # A disconnect callback can run while start_notify is suspended.
        if self._client is not client or not client.is_connected or self._stop_event.is_set():
            raise ConnectionError("BLE session changed during notification setup")

        self._write_char = write_char
        self._notify_char = notify_char
        self._connection_phase = "readiness write"
        await self._write_message(RASPI_READY, expected_client=client)
        if self._client is not client or not client.is_connected or self._stop_event.is_set():
            raise ConnectionError("BLE disconnected during readiness write")
        self._retry_backoff.reset()
        self._session_started_at = time.monotonic()
        _robot_running.set()
        ble_connected.set()
        _status_requested.set()
        self._connection_phase = "ready"
        self._status("Connected", "#3fb950")
        logger.info("BLE ready: notifications subscribed and readiness write acknowledged")
        self._drain_task = self._loop.create_task(self._drain_loop(client))
        return True

    def _session_notification(self, client, sender, data):
        # Queued callbacks from an old session cannot publish readiness or
        # append fragments to the replacement session's notification decoder.
        if client is self._client and client.is_connected and not self._stop_event.is_set():
            self._notification_handler(sender, data)

    async def _write_message(self, msg, expected_client=None, expires_at=None):
        client = self._client
        write_char = self._write_char
        if (
            not client
            or not client.is_connected
            or not write_char
            or (expected_client is not None and client is not expected_client)
        ):
            raise ConnectionError("BLE link is not writable")
        payload = msg.encode("utf-8")
        if not payload or len(payload) > 244 or any(c < 32 or c > 126 for c in payload):
            raise ValueError("BLE packet must be one printable line of at most 244 bytes")
        # The no-response limit can remain 20 bytes on older BlueZ versions or
        # while MTU negotiation is pending. Larger steering/telemetry frames
        # must use a write request rather than failing or being truncated.
        no_response_limit = getattr(write_char, "max_write_without_response_size", 20)
        async with self._write_lock:
            if client is not self._client or not client.is_connected:
                raise ConnectionError("BLE session changed before write")
            if msg.startswith("[HEALTH:"):
                # Check acquisition age after waiting for the serialized writer;
                # a delayed queue item must not become fresh evidence on arrival.
                msg = health_reporter.packet()
                payload = msg.encode("utf-8")
            if msg.startswith("[OP") and not operator_control.can_send(msg, ble_connected.is_set()):
                return
            if msg.startswith(("[TEST", "[RUN")) and not developer_tests.can_send(
                    msg, ble_connected.is_set(), developer_test_eligible(),
                    stopped=operator_control.blocks_motion()):
                return
            if msg.startswith("[TM:") and (expires_at is None or time.monotonic() >= expires_at
                    or not _front_range_map_allowed() or not _front_range_map.accepts(msg[4:-1])):
                return
            if operator_control.blocks_motion():
                if msg.startswith(("[START", "[RESET", "[TEST")) and not msg.startswith("[TEST END:"):
                    return
                if msg.startswith("P:"):
                    msg = msg.split("|", 1)[0] + "|F=S|B=S"
                    payload = msg.encode("utf-8")
            # A queued LiDAR snapshot cannot carry old CLEAR evidence across
            # its acquisition-age deadline. Revalidate after writer-lock wait
            # and immediately before starting the GATT operation.
            if (msg.startswith("P:") and expires_at is not None
                    and time.monotonic() >= expires_at):
                msg = msg.split("|", 1)[0] + "|F=S|B=S"
                payload = msg.encode("utf-8")
                logger.warning("Expired LiDAR path replaced with fail-closed STOP before BLE write")
            if msg.startswith("S:") and expires_at is not None:
                # The same acquisition deadline travels with P and S through
                # coalescing and the writer lock. Refresh G at the write boundary
                # so queue delays cannot rejuvenate clearance or misdate walls.
                now = time.monotonic()
                if now >= expires_at:
                    msg = msg.split("|", 1)[0] + "|STABLE"
                else:
                    acquired_at = expires_at - LIDAR_STALE_TIMEOUT_S
                    age_ms = max(0, math.ceil((now - acquired_at) * 1000.0))
                    msg = "|".join(f"G={age_ms}" if part.startswith("G=") else part
                                   for part in msg.split("|"))
                    if len(msg.encode("utf-8")) > BLE_STEERING_MAX_BYTES:
                        msg = msg.split("|", 1)[0] + "|STABLE"
                payload = msg.encode("utf-8")
            # Re-check at the write itself: a blocked writer must not deliver
            # an expired operator action after a reconnect or controller boot.
            if msg.startswith("[START:") and not manual_start.can_send(msg, ble_connected.is_set()):
                logger.warning("Manual start skipped before transmission: %s",
                               manual_start.status(ble_connected.is_set())["message"])
                return
            if msg.startswith("[START STATUS:") and not manual_start.can_query(msg, ble_connected.is_set()):
                return
            if msg == "SENSOR:":
                payload = _automatic_disposal_packet().encode("ascii")
            if msg.startswith("[START:"):
                manual_start.mark_sent(msg)
            if msg.startswith("[OP:"):
                operator_control.mark_sent(msg)
            if msg.startswith(("[TEST", "[RUN")):
                developer_tests.mark_sent(msg)
            acknowledged = (
                msg.startswith(("P:", "SENSOR:", "[RESET", "[START", "[OP", "[TEST", "[RUN",
                                "[HEALTH:", "[RASPI READY]"))
                or len(payload) > no_response_limit
            )
            await asyncio.wait_for(
                client.write_gatt_char(write_char, payload, response=acknowledged),
                timeout=self.WRITE_TIMEOUT,
            )
            self._last_write_ok_at = time.monotonic()
            if msg.startswith("[START:"):
                logger.info("Manual start %s written to BLE bridge; awaiting executor acknowledgement", msg[7:-1])

    async def _drain_loop(self, session_client):
        consecutive_write_failures = 0
        while (
            not self._stop_event.is_set()
            and self._client is session_client
            and session_client.is_connected
        ):
            query = None if operator_control.blocks_motion() else manual_start.next_query(ble_connected.is_set())
            if query:
                ble_send_queue.put_nowait(query)
            msg = operator_control.next_packet(ble_connected.is_set())
            expires_at = None
            if msg is None:
                msg = developer_tests.next_packet(
                    ble_connected.is_set(), developer_test_eligible(),
                    stopped=operator_control.blocks_motion())
            if msg is None:
                try:
                    msg, expires_at = ble_send_queue.get_entry_nowait()
                except queue.Empty:
                    await asyncio.sleep(self.DRAIN_INTERVAL)
                    continue
            try:
                await self._write_message(msg, expected_client=session_client,
                                          expires_at=expires_at)
                consecutive_write_failures = 0
                # Small inter-write yield keeps acknowledged GATT writes from
                # saturating a throttled connection interval back-to-back.
                await asyncio.sleep(0.005)
            except Exception as exc:
                consecutive_write_failures += 1
                # Escalating gaps ride out throttling-induced write stalls;
                # only a persistent failure drops the session.
                retry_delay = min(
                    self.WRITE_RETRY_MAX_S,
                    self.WRITE_RETRY_BASE_S * (2 ** (consecutive_write_failures - 1)),
                )
                logger.warning(
                    "BLE write glitch (%d/%d): %s: %s [packet=%s, connected=%s]",
                    consecutive_write_failures, self.WRITE_RETRY_STRIKES,
                    type(exc).__name__, str(exc) or "no error detail",
                    CoalescingBleQueue._kind(msg), session_client.is_connected,
                )
                if consecutive_write_failures < self.WRITE_RETRY_STRIKES:
                    # Never reinsert an old path packet: a newer STOP may already
                    # be queued. Ask the producer for a fresh sequenced snapshot.
                    if msg.startswith("P:"):
                        _status_requested.set()
                    elif msg.startswith("[RESET") or msg == RASPI_READY:
                        ble_send_queue.put_nowait(msg, urgent=True)
                    await asyncio.sleep(retry_delay)
                    continue
                logger.error("BLE persistent write failure: %s: %s; %s",
                             type(exc).__name__, exc, self._session_summary())
                if self._client is session_client:
                    self._client = None
                    self._write_char = None
                    self._notify_char = None
                    ble_send_queue.clear()
                    ble_connected.clear()
                    _robot_running.clear()
                    publish_robot_state("UNKNOWN")
                    self._notification_decoder.reset()
                await self._close_quietly(session_client)
                self._schedule_retry("Write failed")
                return
        logger.info("BLE drain loop exiting.")

    async def _urgent_write(self, msg):
        """Serialized, acknowledged safety write from the LiDAR callback."""
        try:
            await self._write_message(msg)
        except Exception as exc:
            logger.error(f"Urgent BLE write error: {exc}")
            # Replaying this old sequence could replace a newer STOP snapshot.
            _status_requested.set()

# ═══ GUI ═══
def create_gui_root(headless=False):
    """Check the display before starting workers; fall back to headless mode."""
    if headless:
        return None
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
        logger.info("No DISPLAY is set; running in headless mode.")
        return None
    try:
        import tkinter as tk
    except ImportError as exc:
        logger.warning("Tkinter is unavailable (%s); running in headless mode.", exc)
        return None
    try:
        return tk.Tk()
    except tk.TclError as exc:
        logger.warning("GUI display is unavailable (%s); running in headless mode.", exc)
        return None


def init_gui():
    # Imported only for desktop mode; headless operation does not need Tcl/Tk.
    from monitor_ui import LidarGUI as MonitorGUI

    def read_sensors():
        with sensor_readings_lock:
            return dict(latest_sensor_readings)

    def read_health():
        cloud = firebase.cloud_health() if firebase else {"online": False, "state": "Unavailable"}
        start_status = manual_start.status(ble_connected.is_set())
        hold = current_motion_hold() if _robot_state in ROUTE_STATES else ""
        developer_status = developer_test_status()
        if developer_status["pending"]:
            start_status = {"enabled": False, "pending": False,
                            "message": "Developer test pending; wait for it to finish"}
        if operator_control.blocks_motion():
            start_status = {"enabled": False, "pending": False,
                            "message": "Emergency stop latched; explicit release required"}
        if not start_status["pending"] and hold:
            start_status["message"] = f"Motors held: {hold}"
        return {
            "lidar": lidar_healthy.is_set(),
            "lidar_stream": lidar_streaming.is_set(),
            "lidar_driver": lidar_driver_status.snapshot(),
            "sensors": sensor_serial_connected.is_set(),
            "firebase": cloud["online"],
            "firebase_status": cloud["state"],
            "robot_state": _robot_state,
            "motion_hold": hold,
            "operator_pause": read_operator_pause(),
            "developer_tests": developer_status,
            "rear_wall": rear_wall_view(),
            "route_leg": station_mode.leg().describe() if _robot_state in ROUTE_STATES else "",
            "manual_start": start_status,
            "operator_controls": operator_control.status(ble_connected.is_set()),
        }

    class LidarGUI(MonitorGUI):
        def __init__(self, root, data_queue, recv_queue):
            super().__init__(
                root, data_queue, recv_queue,
                read_sensors=read_sensors, read_health=read_health,
                front_disabled=front_disabled, back_disabled=back_disabled,
                side_disabled=side_disabled,
                allow_safety_disable=ALLOW_RUNTIME_SAFETY_DISABLE,
                on_checks_changed=safety_checks_changed,
                request_start=request_manual_start,
                request_developer_test=request_developer_test,
                request_developer_cancel=cancel_developer_test,
                request_hold=request_hold, hold_alive=hold_alive, release_hold=release_hold,
                request_run=request_run, request_run_resume=request_run_resume,
                request_run_clear=request_run_clear,
                request_emergency_stop=lambda: request_operator_action("ESTOP"),
                request_release_stop=lambda: request_operator_action("RELEASE"),
                request_continue_run=lambda: request_operator_action("CONTINUE"),
                request_reverse_run=lambda: request_operator_action("REVERSE"),
                request_ultrasonic=lambda enabled: request_operator_action("SONAR_ON" if enabled else "SONAR_OFF"),
                request_system_reset=lambda: request_operator_action("REBOOT"),
                front_threshold_cm=THRESHOLD_CM,
                front_diagonal_threshold_cm=FRONT_DIAGONAL_THRESHOLD_CM,
                back_threshold_cm=BACK_THRESHOLD_CM,
                side_threshold_cm=LidarDistanceReader.SIDE_OBSTACLE_THRESHOLD_CM,
                stale_after_s=LIDAR_STALE_TIMEOUT_S,
            )

    return LidarGUI

# ═══ Headless key listener ═══
def start_headless_key_listener():
    if not sys.stdin.isatty():
        logger.info("stdin is not a TTY — headless operator keys disabled.")
        return
    import tty, termios
    logger.info("Operator keys: f = all-front thresholds, b = all-back thresholds, s = manual disposal (confirm with y), q = quit.")

    def _listener():
        fd = sys.stdin.fileno()
        try:
            old_settings = termios.tcgetattr(fd)
        except Exception:
            return
        try:
            tty.setcbreak(fd)
            confirmation_until = None
            while not serial_stop.is_set():
                ch = sys.stdin.read(1)
                if not ch:
                    break
                ch = ch.lower()
                if confirmation_until is not None:
                    if ch == 'y' and time.monotonic() <= confirmation_until:
                        request_manual_start()
                    else:
                        logger.info("Manual disposal cancelled.")
                    confirmation_until = None
                    if ch != 'q':
                        continue
                if ch == 'f':
                    if not ALLOW_RUNTIME_SAFETY_DISABLE:
                        continue
                    if front_disabled.is_set(): front_disabled.clear(); logger.info("FRONT re-enabled.")
                    else: front_disabled.set(); logger.info("FRONT disabled.")
                    safety_checks_changed()
                elif ch == 'b':
                    if not ALLOW_RUNTIME_SAFETY_DISABLE:
                        continue
                    if back_disabled.is_set(): back_disabled.clear(); logger.info("BACK re-enabled.")
                    else: back_disabled.set(); logger.info("BACK disabled.")
                    safety_checks_changed()
                elif ch == 'l':
                    if not ALLOW_RUNTIME_SAFETY_DISABLE:
                        continue
                    if side_disabled.is_set(): side_disabled.clear(); logger.info("SIDES re-enabled.")
                    else: side_disabled.set(); logger.info("SIDES set to read-only.")
                    safety_checks_changed()
                elif ch == 's':
                    logger.info("Manual disposal: are you sure? Press y within 10 seconds; any other key cancels.")
                    confirmation_until = time.monotonic() + 10.0
                elif ch == 'q':
                    os.kill(os.getpid(), signal.SIGINT); return
        except Exception:
            pass
        finally:
            try:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            except Exception:
                pass

    threading.Thread(target=_listener, daemon=True, name="key-listener").start()

# ═══ LiDAR port / driver ═══
def find_lidar_port():
    """An explicit GARBY_LIDAR_PORT wins; otherwise find the port streaming LiDAR packets."""
    configured = os.environ.get("GARBY_LIDAR_PORT")
    if configured:
        if SERIAL_PORT and os.path.realpath(configured) == os.path.realpath(SERIAL_PORT):
            raise RuntimeError("LiDAR and sensor UART cannot use the same serial device")
        return configured if os.path.exists(configured) else None
    return serial_ports.find(LIDAR, exclude=(SERIAL_PORT,))


def find_sensor_port():
    """An explicit GARBY_SENSOR_SERIAL_PORT wins; otherwise find the port sending sensor lines."""
    if SERIAL_PORT:
        return SERIAL_PORT
    return serial_ports.find(SENSOR, exclude=(os.environ.get("GARBY_LIDAR_PORT"),))


def _terminate_process(proc):
    if proc is None:
        return
    group = getattr(proc, "garby_process_group", None)
    if proc.poll() is not None and group is None:
        return
    try:
        if group is not None:
            os.killpg(group, signal.SIGTERM)
        else:
            proc.terminate()
        proc.wait(timeout=2.0)
        if group is not None:
            # ros2 run is a wrapper; a surviving driver child can retain the
            # serial port even after its parent exits. This is our own session.
            try:
                os.killpg(group, signal.SIGKILL)
            except ProcessLookupError:
                pass
    except Exception:
        try:
            if group is not None:
                os.killpg(group, signal.SIGKILL)
            else:
                proc.kill()
            proc.wait(timeout=1.0)
        except Exception:
            pass


def start_lidar_driver(stop_event=None, ros_node=None, port=None):
    if port is None:
        port = find_lidar_port()
    if port is None:
        raise RuntimeError("No serial port is streaming LiDAR data; check its USB cable and power")
    if stop_event and stop_event.wait(1.0):
        raise RuntimeError("LiDAR startup cancelled")
    logger.info(f"Starting LiDAR driver on {port}")
    lidar_driver_status.set("starting", "Starting the LiDAR driver")
    # Defaults match the bench-tested YDLIDAR X3 config
    # (ros2_ws/src/ydlidar_ros2_driver/config/ydlidar_x3.yaml). In particular
    # the X3 does NOT use DTR motor control; forcing it glitches the serial
    # stream and produces the "Checksum error" storm that prevents any valid
    # scan from ever being assembled/published.
    baudrate = os.environ.get("GARBY_LIDAR_BAUDRATE", "115200")
    lidar_type = os.environ.get("GARBY_LIDAR_TYPE", "1")
    sample_rate = os.environ.get("GARBY_LIDAR_SAMPLE_RATE", "3")
    # The YDLIDAR X3 uses its own motor control and must not be driven through
    # the serial adapter's DTR line.  Keep the override for other supported
    # models, but make the X3-safe value the default.
    motor_dtr = os.environ.get("GARBY_LIDAR_DTR", "false")
    frequency = os.environ.get("GARBY_LIDAR_FREQUENCY", "10.0")
    # Fixed resolution makes the SDK size every scan from a startup mean rounded
    # to tens (660 on 2026-11-12) and drop whatever a revolution sends beyond it
    # (the X3 sent 666-667: "Real points 666 > fixed points 660" on every scan).
    # Off, the driver bins every point at its own angle; the scan length varies
    # by a few points and every consumer already reads angle_increment.
    fixed_resolution = ("true" if os.environ.get("GARBY_LIDAR_FIXED_RESOLUTION", "0")
                        .strip().lower() in ("1", "true", "yes", "on") else "false")
    command = [
        "ros2", "run", "ydlidar_ros2_driver", "ydlidar_ros2_driver_node",
        "--ros-args",
        "-p", f"port:={port}",
        "-p", f"baudrate:={baudrate}",
        "-p", f"lidar_type:={lidar_type}",
        "-p", "device_type:=0",
        "-p", f"sample_rate:={sample_rate}",
        "-p", "isSingleChannel:=true",
        "-p", f"fixed_resolution:={fixed_resolution}",
        "-p", "reversion:=false",
        "-p", "inverted:=false",
        "-p", "intensity:=false",
        "-p", f"support_motor_dtr:={motor_dtr}",
        "-p", f"frequency:={frequency}",
        "-p", "range_max:=8.0",
        "-p", "range_min:=0.1",
        "-p", "angle_max:=180.0",
        "-p", "angle_min:=-180.0",
        "-p", "abnormal_check_count:=4",
        "-p", "invalid_range_is_inf:=false",
        "-p", "frame_id:=laser_frame",
        "-p", "auto_reconnect:=true",
    ]
    # Suppress verbose driver SDK output by default unless explicitly enabled with GARBY_LIDAR_DRIVER_LOGS=1
    suppress_driver_logs = os.environ.get("GARBY_LIDAR_DRIVER_LOGS", "0") != "1"
    proc = subprocess.Popen(
        command,
        stdout=subprocess.DEVNULL if suppress_driver_logs else None,
        # Keep failures visible even when verbose SDK stdout is suppressed: in the
        # log (window and file), not the terminal (owner, 2026-11-16). A repeated
        # line is counted, so an SDK error storm cannot flood the window.
        stderr=subprocess.PIPE,
        env=os.environ.copy(),
        start_new_session=(os.name == "posix"),
    )
    if getattr(proc, "stderr", None) is not None:
        log_support.start_line_logger(proc.stderr, logger, "LiDAR driver: ")
    if os.name == "posix":
        proc.garby_process_group = proc.pid
    try:
        for _ in range(30):
            if stop_event and stop_event.is_set():
                raise RuntimeError("LiDAR startup cancelled")
            if proc.poll() is not None:
                raise RuntimeError(f"LiDAR driver exited early with code {proc.returncode}")
            if lidar_healthy.is_set() or (ros_node is not None and ros_node.count_publishers("/scan") > 0):
                break
            if stop_event:
                stop_event.wait(1.0)
            else:
                time.sleep(1.0)
        else:
            raise RuntimeError("/scan topic publisher never appeared")
    except BaseException:
        # Ownership has not yet passed to the supervisor. Even cancellation or
        # a node exception must clean up this freshly launched child.
        _terminate_process(proc)
        raise
    return proc


class LidarDriverSupervisor(threading.Thread):
    """Restart a failed/stalled ROS driver with bounded backoff; look for a missing LiDAR
    for as long as it takes.

    Owner, 2026-11-18: "there will be a continuous scanning for LiDar if was not connected
    so that restart wont be needed". A LiDAR that is not plugged in (or not powered) is not a
    driver failure: the supervisor keeps looking every SEARCH_POLL_S (a new or re-plugged
    serial device is probed at once, a silent one again every NEGATIVE_RETRY_S), says so once
    and then every SEARCH_NOTE_EVERY_S, and starts the driver as soon as one streams. If the
    LiDAR's device disappears while the driver runs, it looks again at once. Display and log
    only: without scans, motion stays stopped exactly as before.
    """

    STARTUP_GRACE_PERIOD_S = 30.0
    RESTART_STALE_AFTER_S = 15.0
    SEARCH_POLL_S = 2.0
    SEARCH_NOTE_EVERY_S = 300.0
    SEARCH_MESSAGE = ("Looking for the LiDAR: plug in its USB cable and power; "
                      "it starts by itself")

    def __init__(self, stop_event, ros_node=None):
        super().__init__(daemon=True, name="lidar-driver-supervisor")
        self.stop_event = stop_event
        self.ros_node = ros_node
        self._process = None
        self._process_lock = threading.Lock()
        self._backoff = ExponentialBackoff(
            2.0,
            30.0,
            jitter=lambda delay: delay * random.uniform(0.9, 1.1),
        )
        self._searching_since = self._last_note = None

    def stop(self):
        with self._process_lock:
            proc = self._process
        _terminate_process(proc)

    def _find(self):
        """The LiDAR's port, or None while it is absent (said once, then every few minutes)."""
        port = find_lidar_port()
        now = time.monotonic()
        if port is None:
            if self._searching_since is None:
                self._searching_since = self._last_note = now
                logger.warning("LiDAR not found: no serial port is streaming LiDAR data. GARBY "
                               "keeps looking every %.0f s and starts it as soon as it is "
                               "plugged in and powered; no restart needed.", self.SEARCH_POLL_S)
            elif now - self._last_note >= self.SEARCH_NOTE_EVERY_S:
                self._last_note = now
                logger.info("Still looking for the LiDAR (%.0f min); check its USB cable and "
                            "power.", (now - self._searching_since) / 60.0)
            lidar_driver_status.set("searching", self.SEARCH_MESSAGE)
        elif self._searching_since is not None:
            logger.info("LiDAR found on %s after %.0f s of looking.", port,
                        now - self._searching_since)
            self._searching_since = None
        return port

    def _restart_delay(self, attempt_at):
        """The wait before the next start. After a USB power trip during this attempt, the
        trip cool-down (2026-11-27): each start tripped the shared USB limit again, 3-4
        times per boot, and every trip also cut the sensor board's power."""
        delay = self._backoff.next_delay()
        if attempt_at is None:
            return delay
        # The kernel counts the trip as the devices drop; read the counters a moment later.
        if self.stop_event.wait(1.0):
            return 0.0
        usb_trips.poll()
        # A trip during this attempt, and recent: an old trip the driver rode out is not why
        # it stopped now.
        if not usb_trips.tripped_since(max(attempt_at - 2.0, time.monotonic() - 60.0)):
            return delay
        cooldown = usb_trips.cooldown_s()
        if cooldown > delay:
            logger.warning("The USB power limit tripped while the LiDAR driver started: waiting "
                           "%.0f s before starting it again, so the supply recovers and the "
                           "sensor board keeps its power. %s.", cooldown, power_watch.FIX_ADVICE)
            lidar_driver_status.set("failed", f"USB power tripped; starting the LiDAR again in "
                                              f"{cooldown:.0f} s")
            delay = cooldown
        return delay

    def run(self):
        self._searching_since = self._last_note = None
        while not self.stop_event.is_set():
            port = None
            attempt_at = None
            try:
                lidar_driver_status.set("searching", self.SEARCH_MESSAGE if self._searching_since
                                        is not None else "Looking for the LiDAR")
                port = self._find()
                if port is None:
                    # Not a failure: look again soon, without the restart backoff.
                    self.stop_event.wait(self.SEARCH_POLL_S)
                    continue
                attempt_at = time.monotonic()
                proc = start_lidar_driver(self.stop_event, self.ros_node, port=port)
                with self._process_lock:
                    self._process = proc
                logger.info("LiDAR driver is online.")
                lidar_driver_status.set("running", "LiDAR driver running")
                started_at = time.monotonic()
                stale_since = None
                healthy_since = None

                while not self.stop_event.wait(1.0):
                    if proc.poll() is not None:
                        logger.error("LiDAR driver exited with code %s", proc.returncode)
                        lidar_driver_status.set(
                            "failed", f"LiDAR driver exited (code {proc.returncode})")
                        break
                    if not os.path.exists(port):
                        # Unplugged: look for it again now rather than after the stale wait.
                        logger.warning("LiDAR disconnected (%s is gone); looking for it again.", port)
                        lidar_driver_status.set("searching", self.SEARCH_MESSAGE)
                        break
                    now = time.monotonic()
                    if lidar_streaming.is_set():
                        stale_since = None
                        healthy_since = healthy_since or now
                        if now - healthy_since >= 10.0:
                            self._backoff.reset()
                    else:
                        healthy_since = None
                        in_startup_grace = (now - started_at) < self.STARTUP_GRACE_PERIOD_S
                        if not in_startup_grace:
                            stale_since = stale_since or now
                            if now - stale_since >= self.RESTART_STALE_AFTER_S:
                                logger.error(
                                    "LiDAR produced no usable fresh scan for %.0f s; restarting driver.",
                                    self.RESTART_STALE_AFTER_S,
                                )
                                lidar_driver_status.set(
                                    "failed", "No usable scan for "
                                    f"{self.RESTART_STALE_AFTER_S:.0f} s; restarting the driver")
                                break
            except Exception as exc:
                if not self.stop_event.is_set():
                    logger.error("LiDAR driver startup failed: %s", exc)
                    lidar_driver_status.set("failed", str(exc) or type(exc).__name__)
            finally:
                lidar_healthy.clear()
                lidar_streaming.clear()
                with self._process_lock:
                    proc = self._process
                    self._process = None
                _terminate_process(proc)

            if not self.stop_event.is_set():
                self.stop_event.wait(self._restart_delay(attempt_at))

# ═══ ROS 2 Node – FAST VERSION ═══
# pyrefly: ignore [missing-import]
import rclpy
# pyrefly: ignore [missing-import]
from rclpy.node import Node
# pyrefly: ignore [missing-import]
from rclpy.qos import qos_profile_sensor_data
# pyrefly: ignore [missing-import]
from rclpy.executors import SingleThreadedExecutor
# pyrefly: ignore [missing-import]
from sensor_msgs.msg import LaserScan

class ZoneLogLimiter:
    """Decide when the chassis-zone set is worth a console line.

    A zone that appears is new stop evidence and is named at once. A zone that
    clears is logged only after hold_s without another line, so an object on a
    zone boundary cannot print one line per scan. Log only: the PATH packet and
    the monitor carry every scan's zones regardless.
    """

    def __init__(self, hold_s=2.0):
        self.hold_s = float(hold_s)
        self._logged = None
        self._logged_at = 0.0

    def update(self, zones, now):
        zones = tuple(zones)
        if zones == self._logged:
            return False
        added = self._logged is None or bool(set(zones) - set(self._logged))
        if not added and now - self._logged_at < self.hold_s:
            return False
        self._logged, self._logged_at = zones, now
        return True


class LidarDistanceReader(Node):
    SIDES = {
        "FRONT":         0.0,
        "FRONT_LEFT":   45.0,
        "LEFT":         90.0,
        "BACK_LEFT":   135.0,
        "BACK":        180.0,
        "BACK_RIGHT":  225.0,
        "RIGHT":       270.0,
        "FRONT_RIGHT": 315.0,
    }
    FRONT_GROUP = {"FRONT", "FRONT_LEFT", "FRONT_RIGHT"}
    BACK_GROUP  = {"BACK",  "BACK_LEFT",  "BACK_RIGHT"}
    SIDE_GROUP  = {"LEFT", "RIGHT"}
    CLEARANCE_GROUPS = {
        "CF": {"FRONT", "FRONT_LEFT", "FRONT_RIGHT"},
        "CL": {"LEFT", "FRONT_LEFT", "BACK_LEFT"},
        "CR": {"RIGHT", "FRONT_RIGHT", "BACK_RIGHT"},
    }
    # A side return this close is inside the robot's lateral collision
    # envelope.  Report it as blocked in both travel directions so a nearby
    # person, bin, or wall-mounted fire extinguisher cannot be nudged into.
    SIDE_OBSTACLE_THRESHOLD_CM = 22.0
    CONE_DEG          = 22.0  # centered steering slice inside each 45° safety sector
    HISTORY_DEPTH     = 3
    MIN_VALID_POINTS  = 3
    OUTLIER_RATIO     = 2.5
    OUTLIER_CONFIRM   = 1      # faster response to real-world movement

    def __init__(self, gui, data_queue: queue.Queue, ble_service=None):
        super().__init__('lidar_distance_reader')
        self.gui        = gui
        self.data_queue = data_queue
        self.ble_service = ble_service
        self.history    = {side: deque(maxlen=self.HISTORY_DEPTH) for side in self.SIDES}
        self.steering_history = {
            side: deque(maxlen=self.HISTORY_DEPTH) for side in self.SIDES
        }
        self._pending_jump = {side: [None, 0] for side in self.SIDES}  # [candidate_cm, streak]
        self.last_sides_status  = "SIDES:STABLE"
        self._prev_front_blocked = False
        self._prev_back_blocked = False
        self._prev_side_blocked = False
        self._last_urgent_send = 0
        self._urgent_cooldown = 0.05
        self._last_scan_time = 0.0
        self._last_scan_stamp_ns = None
        self._last_scan_ros_clock_ns = None
        self._clock_steps_seen = clock_watch.steps()
        self._scan_acquisition_id = 0
        self._sector_data_valid = {side: False for side in self.SIDES}
        self._blind_since = {}  # when each direction's scans began to come back empty
        # Zones and wall fits of the current acquisition only (None = unknown).
        self._hallway = None
        self._rear_wall = None  # unmasked rear wall; parking orientation only
        # Leaving straight only (2026-11-20): travel still to the midpoint between the wall
        # ahead and the wall behind (rear_wall.crossing_centre_cm); the executor's C lines.
        self._centre_cx = None
        self._leaving_gap_cm = None  # unmasked swept gap ahead; the leaving contact guard only
        self._path_nearest_cm = None  # nearest return in the swept corridor ahead (CF)
        self._path_clearance_valid = False
        self._path_nearest_history = deque(maxlen=self.HISTORY_DEPTH)
        self._front_lane_history = deque(maxlen=self.HISTORY_DEPTH)
        self._front_edges = 0
        # Moving-object prediction (motion_tracker.py). It only adds STOP/SLOW
        # evidence; its failure leaves the sector and zone limits in charge.
        self._tracker = MotionTracker(CHASSIS)
        self._motion = MotionAssessment()
        self._motion_logged = (False, False, False)
        self._last_motion_log = 0.0
        self._last_tracker_error_log = 0.0
        self._front_trip_seen = False
        self._last_front_trip_log = -math.inf
        # Lone returns the scans before do not support (window glare, 2026-11-21) are taken
        # out of every scan before anything reads it (scan_speckle.py).
        self._speckle = SpeckleFilter(CHASSIS.rotation_x_cm, CHASSIS.lidar_y_cm)
        self._speckle_ranges = None     # this scan's ranges without them, for the monitor map
        self._speckle_count = 0         # taken out within LOG_RANGE_CM since the last log line
        self._speckle_nearest = None
        self._last_speckle_log = time.monotonic()
        self._last_speckle_error_log = -math.inf
        # Objects standing between the fitted walls (scene_objects.py). Like the
        # prediction it only adds caution speed; its failure changes nothing else.
        self._scene = SceneMonitor(CHASSIS)
        self._doors_logged = 0
        self._scene_caution = False
        self._markers = ()
        self._view_logged = (0, 0)
        self._last_view_log = 0.0
        self._last_scene_error_log = 0.0
        self._station_walls = False     # this scan had station wall returns taken out
        # Reverse parking (2026-11-18): whether the rear box holds anything besides
        # this scan's fitted parking wall (None = not known: the box counts as usual).
        self._rear_box_beyond_wall = None
        self._rear_bands_beyond_wall = None  # (left, right) without the parking wall
        self._station_logged = False
        self._cloud_frame = None        # this scan, before any station wall is taken out
                                        # (after its lone ghost returns are, 2026-11-21)
        self._last_path_codes = ""
        self._prev_turn_blocked = False
        self._prev_rear_blocked = False
        self._zone_log = ZoneLogLimiter()
        self._first_scan_received = False
        self._front_data_valid = False
        self._back_data_valid = False
        self._lidar_stale_announced = False
        self._last_callback_error_log = 0.0
        self._last_map_error_log = 0.0
        self._path_seq = 0
        self._path_seq_lock = threading.Lock()
        self._history_lock = threading.RLock()
        self._watchdog_timer = self.create_timer(0.25, self._watchdog_callback)
        # One ROS subscription only. Multiple subscriptions to /scan caused the
        # same scan to be processed repeatedly and distorted confirmation logic.
        scan_qos = copy(qos_profile_sensor_data)
        scan_qos.depth = 1
        self.create_subscription(LaserScan, '/scan', self.scan_callback, scan_qos)
        logger.info("Lidar Distance Reader started (fail-closed, yaw offset %.1f deg)",
                    LIDAR_YAW_OFFSET_DEG)

    def _next_path_seq(self):
        with self._path_seq_lock:
            self._path_seq = (self._path_seq + 1) & 0xFFFFFFFF
            return self._path_seq

    def _lidar_is_stale(self):
        # Safety has no startup grace: until the first scan is received the path
        # is unknown and therefore STOP. Driver supervision has its own grace.
        # CPU throttling must not extend permission to drive on an old scan.
        if not self._first_scan_received or self._last_scan_time <= 0.0:
            return True
        return (time.monotonic() - self._last_scan_time) > LIDAR_STALE_TIMEOUT_S

    def _watchdog_callback(self):
        if not self._lidar_is_stale():
            self._lidar_stale_announced = False
            return
        lidar_healthy.clear()
        lidar_streaming.clear()
        if self._lidar_stale_announced:
            return
        self._lidar_stale_announced = True
        if app_shutting_down.is_set():
            # Orderly shutdown stopped the driver on purpose. The STOP below is
            # still sent; this is not a sensor fault, so it is not an ERROR.
            logger.info("LiDAR driver stopped for shutdown; holding fail-closed STOP")
        elif not self._first_scan_received:
            # Nothing has been received yet, so nothing has gone stale: the driver
            # is still being found or started. The STOP below is sent either way.
            logger.info("Waiting for the first LiDAR scan; holding fail-closed STOP")
        elif clock_watch.stepped_within(3.0):
            # 2026-11-27 18:06:12: a time server set the clock (+1 h 9 min) and the scans
            # stamped across the change were dropped as old. Not a sensor fault.
            logger.info("LiDAR scans across a system clock change were dropped; holding "
                        "fail-closed STOP until fresh scans arrive")
        else:
            logger.error("LiDAR stream stale for > %.1f s; issuing fail-closed STOP",
                         LIDAR_STALE_TIMEOUT_S)
        seq = self._next_path_seq()
        path_msg = f"P:{seq}|F=S|B=S"
        if not self._dispatch_urgent_path(path_msg):
            ble_send_queue.put_nowait(path_msg, urgent=True)

    def _dispatch_urgent_path(self, path_msg):
        # One mailbox owns ordering for periodic and urgent packets. A second
        # direct-write path could race a newer STOP or create unbounded futures.
        ble_send_queue.put_nowait(path_msg, urgent=True)
        return True

    def _quick_min(self, side: str, window=5):
        valid = [v for v in self.history[side] if v is not None][-window:]
        if not valid:
            return None
        return min(valid)

    def _smoothed_distance(self, side: str):
        valid = [v for v in self.history[side] if v is not None]
        if not valid:
            return None
        return median(valid)

    def _steering_smoothed_distance(self, side: str):
        valid = [v for v in self.steering_history[side] if v is not None]
        if not valid:
            return None
        return median(valid)

    def _nearest_clearance(self, group, key=None):
        """Nearest safety history, requiring current coverage of every sector.

        Wall medians intentionally reject isolated objects; they must never
        authorize a steering tap toward one. Missing current rays also cannot
        borrow old clear measurements from another member of the group.

        CF (2026-11-19) is the FRONT sector and whatever lies ahead inside the
        swept corridor (path_nearest_cm), still only with all three front sectors
        covered: a side wall in a front diagonal no longer stops all steering.
        """
        if not all(self._sector_data_valid[side] for side in group):
            return None
        if key == "CF":
            if not self._path_clearance_valid:
                return None
            front = self._quick_min("FRONT")
            if front is None:
                return None
            path = min((value for value in self._path_nearest_history if value is not None),
                       default=None)
            return front if path is None else min(front, path)
        distances = [self._quick_min(side) for side in group]
        if any(value is None for value in distances):
            return None
        return min(distances)

    def _collect_blocked_sides(self, group, threshold_cm):
        """Return list of side names in *group* whose quick-min distance is
        within its stop limit: threshold_cm, or for a front diagonal the shorter limit
        on its returns in the body's lane only (2026-11-21). None represents open space
        with no obstacles."""
        blocked = []
        for side in group:
            if side in self.FRONT_DIAGONALS:
                d, limit_cm = self._lane_quick_min(side), FRONT_DIAGONAL_THRESHOLD_CM
            elif side == "FRONT" and self._hallway_leg():
                d, limit_cm = self._lane_quick_min(side), threshold_cm
            else:
                d, limit_cm = self._quick_min(side), threshold_cm
            if d is not None and d <= limit_cm:
                blocked.append(side)
        return blocked

    FRONT_DIAGONALS = ("FRONT_LEFT", "FRONT_RIGHT")
    FRONT_LANE_SECTORS = ("FRONT", *FRONT_DIAGONALS)

    def _hallway_leg(self):
        return (ble_connected.is_set() and _robot_state in ROUTE_STATES
                and station_mode.leg().op == "H")

    def _lane_quick_min(self, side):
        """Nearest in-lane return in this front sector over the quick-min window."""
        column = self.FRONT_LANE_SECTORS.index(side)
        valid = [entry[column] for entry in self._front_lane_history
                 if entry[column] is not None]
        return min(valid) if valid else None

    def _format_blocked_status(self, blocked_sides, all_sides):
        """Return LiDAR-only path state; UART ultrasonic is trash level."""
        return format_lidar_blockage(blocked_sides, all_sides)

    def _get_blocked_status(self, group, threshold_cm):
        blocked = self._collect_blocked_sides(group, threshold_cm)
        return self._format_blocked_status(blocked, group)

    def _back_status(self):
        """Back-group distance limit; see BACK_DISTANCE_HOLDS_MOTION."""
        if not BACK_DISTANCE_HOLDS_MOTION:
            return False, "CLEAR"
        return self._get_blocked_status(self.BACK_GROUP, BACK_THRESHOLD_CM)

    def _get_side_obstacle_status(self):
        distances = {
            side: self._quick_min(side)
            for side in self.SIDE_GROUP
        }
        blocked = side_obstacle_names(
            distances, self.SIDE_OBSTACLE_THRESHOLD_CM
        )
        return self._format_blocked_status(blocked, self.SIDE_GROUP)

    def _zone(self, name):
        return bool(self._hallway is not None and getattr(self._hallway, name))

    def _front_bypassed(self):
        return ALLOW_RUNTIME_SAFETY_DISABLE and front_disabled.is_set()

    def _sides_bypassed(self):
        return ALLOW_RUNTIME_SAFETY_DISABLE and side_disabled.is_set()

    ZONE_NAMES = (("FRONT_BOX", "front_stop"), ("SLOW", "front_slow"),
                  ("LEFT_BAND", "side_left"), ("RIGHT_BAND", "side_right"),
                  ("TURN_FRONT", "turn_front"), ("TURN_BACK", "turn_back"))
    REAR_ZONE_NAMES = (("REAR_BOX", "rear_stop"), ("LEFT_BAND_REAR", "rear_side_left"),
                       ("RIGHT_BAND_REAR", "rear_side_right"))

    def _active_zones(self):
        """Chassis zones holding a return in the current scan, for the log and GUI."""
        zones = [name for name, zone in self.ZONE_NAMES if self._zone(zone)]
        if self._scene_caution:
            zones.append("OBJECT_AHEAD")
        if self._station_walls:
            zones.append("STATION_WALLS_IGNORED")
        movers_only = self._movers_only_step()
        if movers_only:
            zones.append(self.MOVERS_ONLY_ZONES[movers_only])
        if self._motion.stop:
            zones.append("MOVING_STOP")
        elif self._motion.slow:
            zones.append("MOVING_SLOW")
        if self._motion.turn_stop:
            zones.append("MOVING_TURN")
        if station_mode.leg().backing:
            if movers_only == "back":
                # Only a moving object holds the parking: the rear zones are shown, not held.
                zones.extend(name for name, zone in self.REAR_ZONE_NAMES if self._zone(zone))
                return zones
            # Reverse parking: the zones that hold the backing move. Shown only then,
            # since the parking spot keeps a wall behind the robot at every start.
            parking_wall = self._parking_wall_only_behind()
            holding = self._rear_bands_holding()
            zones.extend(name for name, zone in self.REAR_ZONE_NAMES[:1] if self._zone(zone)
                         and not parking_wall)
            zones.extend(holding)
            if parking_wall or any(self._zone(zone) and name not in holding
                                   for name, zone in self.REAR_ZONE_NAMES[1:]):
                zones.append("PARKING_WALL_IGNORED")
        return zones

    MOVERS_ONLY_ZONES = {"leave": "LEAVING_MOVERS_ONLY", "turn": "TURN_MOVERS_ONLY",
                         "back": "PARKING_MOVERS_ONLY"}

    def _movers_only_step(self):
        """The step of a forward run in progress when only moving objects hold GARBY:
        "leave", "turn", "back", or "" for the ordinary limits.

        Owner, 2026-11-19 evening: "lidar must only detects moving objects or humans when
        moving at the center and only consider the blockage when running the hallway"; for
        parking, "the lidars reading on rear was for moving object ... Moving object at the
        area will make garby stops if it was near but keep parking when it was safe" (it
        widens the centre-turn rule of that afternoon to every step but the long hallway).
        Needs a fresh [LEG:..] notice of that step (station_mode.RouteLeg.movers_only), the
        link up, a route running and the executor's [DRIVE] report agreeing with the step:
        leaving, stopped or forward; a turn, stopped or spinning; parking, stopped, spinning
        (its one squaring spin at the turn spot, 2026-11-20) or backward. A lost notice, missing or disagreeing [DRIVE] telemetry, the long hallway
        and a reverse run keep every ordinary limit. Missing or stale scans hold as always.
        """
        kind = station_mode.leg().movers_only
        if not (kind and ble_connected.is_set() and _robot_state in ROUTE_STATES):
            return ""
        ego = ego_motion.snapshot()
        if not ego.fresh(time.monotonic()):
            return ""
        if ego.mode == "S":
            return kind
        if ego.mode == "T":
            # A spin in place: the turn itself, or (2026-11-20) the one squaring spin of a
            # backing step at its turn spot, which used to lose the rule while spinning and
            # stop-start for a still thing ahead. The spin sweep T= holds both, walls and all.
            return kind if kind in ("turn", "back") else ""
        if kind == "turn" or ego.mode != "F":
            return ""
        # [DRIVE:F:<cm/s>], + forward: leaving drives forward, parking backward.
        if kind == "leave":
            return kind if ego.speed_cm_s >= 0.0 else ""
        return kind if ego.speed_cm_s <= 0.0 else ""

    def _centre_turn(self):
        """A route turn under the movers-only rule (kept for the zone log and tests)."""
        return self._movers_only_step() == "turn"

    def _leaving_contact(self):
        """Leaving a spot: something standing within LEAVING_CONTACT_CM of the front edge in
        the corridor the body sweeps (hallway_geometry front_gap_cm).

        From the scan before the station mask as well (2026-11-20): both leaving steps are
        station steps, and the mask takes a clean straight far wall out of every consumer,
        so the guard was blind to the one wall a leaving robot drives at (for instance one
        set down by hand further out than its own parking leaves it). On the floor the
        leaving ends with that wall 45-75 cm ahead, so the guard does not stop a normal run.
        """
        gaps = [gap for gap in (self._leaving_gap_cm,
                                self._hallway.front_gap_cm if self._hallway is not None else None)
                if gap is not None]
        return LEAVING_CONTACT_CM > 0.0 and bool(gaps) and min(gaps) <= LEAVING_CONTACT_CM

    def _front_status(self):
        """The FRONT sector's 95 cm limit and the front diagonals' 60 cm in the body's lane
        (FRONT_DIAGONAL_THRESHOLD_CM, 2026-11-21), plus the front box (the path: body width +
        5 cm each side, to 95 cm from the LiDAR), plus a moving object on course to reach the
        path within STOP_TTC_S and already within 1 m of the body (2026-11-21).

        On a movers-only step (_movers_only_step: leaving, either turn, parking) only the
        moving object, and leaving also something right at the front (_leaving_contact):
        the far wall at the hallway centre, the end wall beside the last turn and the
        hallway wall in front while parking no longer hold GARBY. A spin can hit only what
        is inside the circle it sweeps, which the spin sweep (T=) holds, walls and all.
        Missing or stale front data and the spin sweep are unchanged.
        """
        movers_only = self._movers_only_step()
        if movers_only:
            if self._motion.stop:
                return True, "BLOCKED{MOVING}"
            if movers_only == "leave" and self._leaving_contact():
                return True, "BLOCKED{FRONT_CONTACT}"
            return False, "CLEAR"
        blocked, status = self._get_blocked_status(self.FRONT_GROUP, THRESHOLD_CM)
        if not blocked and self._zone("front_stop"):
            return True, "BLOCKED{FRONT_BOX}"
        if not blocked and self._motion.stop:
            # Generic obstacle code: the LiDAR cannot tell a person from a cart.
            return True, "BLOCKED{MOVING}"
        return blocked, status

    FRONT_TRIP_LOG_S = 2.0

    def _log_front_sector_trip(self, frame, now):
        """Name what made the FRONT sector stop the robot, once per hold (2026-11-21).

        The floor log of 2026-11-21 held 120 times on "FRONT" with nothing saying what was
        there. Diagnostic only: it decides nothing."""
        try:
            trip = (None if self._movers_only_step() or self._front_bypassed()
                    else front_sector_trip(frame, CHASSIS, THRESHOLD_CM))
        except Exception:
            trip = None
        if trip is not None and not self._front_trip_seen and \
                now - self._last_front_trip_log >= self.FRONT_TRIP_LOG_S:
            self._last_front_trip_log = now
            distance, bearing, rays, inside = trip
            logger.info("Front stop: nearest return %.2f m at %+.0f deg (+ = left), %d ray(s) "
                        "there%s", distance / 100.0, bearing, rays,
                        "; inside the assumed body outline (GARBY_CHASSIS_FRONT_CM)"
                        if inside else "")
        self._front_trip_seen = trip is not None

    def _side_status(self):
        """Radial side limit, plus a return within side_margin of the body. The operator's
        sides read-only bypasses both (missing or stale scans are handled before this and
        stay unknown); the zones are still listed and drawn. So does a movers-only step
        (2026-11-19 evening): moving objects hold it through the front and rear status, and
        a spin's sweep (T=) still holds whatever lies inside the circle it sweeps."""
        if self._sides_bypassed() or self._movers_only_step():
            return False, "CLEAR"
        blocked, status = self._get_side_obstacle_status()
        if not blocked:
            names = [name for name, zone in (("LEFT_BAND", "side_left"),
                                             ("RIGHT_BAND", "side_right"))
                     if self._zone(zone)]
            if names:
                return True, "BLOCKED{" + ",".join(names) + "}"
        return blocked, status

    def _rear_travel_status(self, side_blocked):
        """Reverse parking (2026-11-16): clearance for driving backwards, sent as R=.

        (None = unknown, never clear | True | False, status text). Computed for every
        scan whatever the robot is doing: the bridge needs R=C while the executor
        backs, so a lost route-step notice can never leave a backing move without
        it. Holds: the box behind the rear edge and a mover predicted to reach the
        body; the bands beside the rear half and side clearance are never bypassed.
        A read-only back group bypasses the box and the mover, as it bypasses every
        other back-group threshold. The back sectors' 35 cm limit is not used: it is
        measured from the LiDAR, so it adds nothing outside the body that the box
        misses, but does see the robot's own frame inside the (unmeasured) outline.
        """
        if self._hallway is None or not self._back_data_valid:
            return None, "LIDAR_UNAVAILABLE"
        if self._movers_only_step() == "back":
            # A route's parking (owner, 2026-11-19 evening): only a moving object predicted
            # to reach the body holds it; the parking wall, the rear box and the bands do not.
            if self._motion.stop:
                return True, "BLOCKED{MOVING}"
            return False, "CLEAR"
        if side_blocked:
            return True, "BLOCKED{SIDE}"
        bands = [] if self._sides_bypassed() else self._rear_bands_holding()
        if bands:
            return True, "BLOCKED{" + ",".join(bands) + "}"
        if ALLOW_RUNTIME_SAFETY_DISABLE and back_disabled.is_set():
            return False, "CLEAR"
        if self._zone("rear_stop") and not self._parking_wall_only_behind():
            return True, "BLOCKED{REAR_BOX}"
        if self._motion.stop:
            return True, "BLOCKED{MOVING}"
        return False, "CLEAR"

    def _parking_wall_only_behind(self):
        """Backing into a parking spot, with nothing in the rear box but the wall it
        parks against (owner, 2026-11-18: "When parking, please don't read the wall
        at the back as a problem since you will be close to that wall").

        Only during a route's backing step (_parking_step); otherwise the box holds as
        it was. The executor's contact guard (PARK_CONTACT_GUARD_CM, 0.5 cm since the evening
        of 2026-11-19) ends its single backing move at that same fitted wall. A return off that
        line still holds. A route's backing step is a movers-only step since that evening
        (_movers_only_step): this rule is what remains when its [DRIVE] report is missing
        or disagrees.
        """
        return self._parking_step() and self._rear_box_beyond_wall is False

    def _parking_step(self):
        """A route's backing step: a fresh [LEG:..:K] notice, the link up and a route
        running. A lost notice, a Developer backward test or any other move is not."""
        return bool(station_mode.leg().backing and ble_connected.is_set()
                    and _robot_state in ROUTE_STATES)

    def _rear_bands_holding(self):
        """Names of the bands beside the rear half that hold a backing move.

        Owner, 2026-11-19: park "ALMOST touching the wall". With the rear edge 1.5 cm
        off the wall, the wall's own returns at the rear corners fall within the bands'
        2 cm (range noise, a degree of skew). During a route's backing step those
        returns, on the fitted parking wall's line, do not hold; any other return in a
        band does, as before, and so does everything without a parking step or a fit.
        """
        beyond = self._rear_bands_beyond_wall if self._parking_step() else None
        return [name for index, (name, zone) in enumerate(self.REAR_ZONE_NAMES[1:])
                if self._zone(zone) and (beyond is None or beyond[index])]

    def _rear_beyond_parking_wall(self, frame):
        """(rear box, (left band, right band)): a return that is not on the fitted
        parking wall in each, or (None, None) without a fit (everything holds)."""
        try:
            on_wall = parking_wall_points(frame, self._rear_wall)
            if on_wall is None:
                return None, None
            keep = ~on_wall
            xs, ys = frame.xs[keep], frame.ys[keep]
            return rear_box_hit(xs, ys, CHASSIS), rear_band_hits(xs, ys, CHASSIS)
        except Exception:
            # Unknown: the whole rear box and both bands keep holding a backing move.
            now = time.monotonic()
            if now - self._last_scene_error_log >= 30.0:
                self._last_scene_error_log = now
                logger.exception("Parking wall check failed; the rear box holds as before")
            return None, None

    def obstacle_hold_reason(self):
        """Name the selected clearance gate, excluding bypassed/stale evidence."""
        with self._history_lock:
            if self._lidar_is_stale():
                return ""
            side = self._side_status()
            backing = station_mode.leg().backing
            for group, allowed, result in (
                ("Side", True, side),
                ("Front", self._front_data_valid and not self._front_bypassed() and not backing,
                 self._front_status()),
                ("Rear", self._back_data_valid and not (
                    ALLOW_RUNTIME_SAFETY_DISABLE and back_disabled.is_set()), self._back_status()),
                ("Rear travel", backing, self._rear_travel_status(side[0])),
            ):
                blocked, status = result
                if allowed and blocked:
                    return f"{group} clearance blocked ({status[8:-1]})"
            return ""

    def _turn_blocked(self, side_blocked):
        """Spin-in-place sweep. Unknown evidence is never a clear sweep."""
        if (self._hallway is None or not self._front_data_valid
                or not self._back_data_valid):
            return None
        bypass_allowed = ALLOW_RUNTIME_SAFETY_DISABLE
        front_hit = self._zone("turn_front") and not (bypass_allowed and front_disabled.is_set())
        back_hit = self._zone("turn_back") and not (bypass_allowed and back_disabled.is_set())
        # Something moving toward the circle the body sweeps: do not start spinning.
        moving_hit = self._motion.turn_stop and not self._front_bypassed()
        return bool(side_blocked or front_hit or back_hit or moving_hit)

    def _update_motion_prediction(self, ranges, angle_min, angle_inc, range_min, range_max,
                                  frame=None):
        """Track moving objects in this acquisition (acquired at _last_scan_time)."""
        try:
            # The wall fit of this same scan gives the robot's heading in the
            # hallway; its change between scans is the robot's own rotation.
            heading = self._hallway.heading_deg if self._hallway is not None else None
            segments = build_segments(
                frame, (CHASSIS.front_cm, CHASSIS.rear_cm, CHASSIS.half_width_cm))
            # Parking keeps its own rear rule for the whole step (motion_tracker.parking).
            self._tracker.parking = bool(station_mode.leg().backing)
            self._motion = self._tracker.update(
                ranges, angle_min=angle_min, angle_increment=angle_inc,
                range_min=range_min, range_max=range_max,
                scan_time=self._last_scan_time, ego=ego_motion.snapshot(),
                heading_deg=heading, segments=segments)
        except Exception:
            # Prediction only ever adds STOP/SLOW. A fault here must not hold the
            # robot through the sector limits' scan; it starts again next scan.
            self._tracker.reset()
            self._motion = MotionAssessment()
            now = time.monotonic()
            if now - self._last_tracker_error_log >= 30.0:
                self._last_tracker_error_log = now
                logger.exception("Moving-object prediction failed; sector and zone limits remain")
            return
        state = (self._motion.stop, self._motion.slow, self._motion.turn_stop)
        if state != self._motion_logged:
            now = time.monotonic()
            # A new hold is logged at once; a release or a slow-down at most every 2 s.
            if (self._motion.stop and not self._motion_logged[0]) or now - self._last_motion_log >= 2.0:
                self._motion_logged = state
                self._last_motion_log = now
                if self._motion.stop or self._motion.slow or self._motion.turn_stop:
                    action = ("STOP" if self._motion.stop else
                              "turn held" if self._motion.turn_stop else "caution speed")
                    logger.info("Moving-object prediction: %s (%s; robot %s)", action,
                                self._motion.reason or "moving object near", self._motion.ego)
                else:
                    logger.info("Moving-object prediction: clear")

    BLIND_SHOW_S = 3.0  # a direction empty for a scan or two is no news for the phone

    def blind_sides(self, now):
        """(directions without returns for BLIND_SHOW_S, whether a scan ever came), for the status."""
        return (tuple(side for side, since in self._blind_since.items() if now - since >= self.BLIND_SHOW_S),
                self._first_scan_received)

    def cloud_view(self):
        """(likely people, objects between the walls, active zones) for the phone."""
        with self._history_lock:
            if self._lidar_is_stale():
                return 0, 0, ()
            return (self._motion.person_count,
                    sum(obj.kind == "object" for obj in self._scene.scene.standing()),
                    tuple(self._active_zones()))

    def cloud_map_frame(self, seq):
        """One frame for the phone map, or None when the scan is not current."""
        with self._history_lock:
            return cloud_control.encode_map_frame(
                self._cloud_frame, seq=seq, scan_age_s=time.monotonic() - self._last_scan_time,
                hallway=self._hallway, markers=self._markers, zones=self._active_zones(),
                path=self._last_path_codes, hold=_motion_hold, front_range=current_front_range())

    SPECKLE_LOG_S = 60.0

    def _without_speckle(self, ranges, frame):
        """This scan without its lone returns that the scans before do not support
        (scan_speckle.py). Taking one out only removes stop evidence; a fault keeps them all."""
        now = time.monotonic()
        try:
            result = self._speckle.apply(ranges, frame, self._last_scan_time,
                                         ego_motion.snapshot(), now)
        except Exception:
            self._speckle.reset()
            if now - self._last_speckle_error_log >= 30.0:
                self._last_speckle_error_log = now
                logger.exception("LiDAR ghost filter failed; every return of the scan counts")
            return ranges, frame
        if result.near:
            self._speckle_count += result.near
            if self._speckle_nearest is None or result.nearest[0] < self._speckle_nearest[0]:
                self._speckle_nearest = result.nearest
        if self._speckle_count and now - self._last_speckle_log >= self.SPECKLE_LOG_S:
            distance, bearing = self._speckle_nearest
            logger.info("LiDAR ghost returns: %d lone return(s) within %.0f m left out in the last "
                        "%.0f s (not there in the scans before); nearest %.2f m at %+.0f deg "
                        "(+ = left)", self._speckle_count, scan_speckle.LOG_RANGE_CM / 100.0,
                        now - self._last_speckle_log, distance / 100.0, bearing)
            self._speckle_count, self._speckle_nearest = 0, None
            self._last_speckle_log = now
        return result.ranges, result.frame

    def _apply_station_mode(self, ranges, frame):
        """On a station step, take the station's own wall returns out of the scan.

        Every later consumer (sector limits, chassis zones, prediction, scene)
        sees those rays as "nothing within range". The map keeps drawing them.
        """
        active = (station_mode.active() and ble_connected.is_set()
                  and _robot_state in ROUTE_STATES)
        taken = 0
        if active:
            try:
                ranges, frame, taken = without_station_walls(ranges, frame, CHASSIS,
                                                             STATION_WALL_MIN_GAP_CM)
            except Exception:
                # A fault here leaves the ordinary, stricter rules in charge.
                active = False
                now = time.monotonic()
                if now - self._last_scene_error_log >= 30.0:
                    self._last_scene_error_log = now
                    logger.exception("Station wall detection failed; ordinary LiDAR limits apply")
        self._station_walls = taken > 0
        if active != self._station_logged:
            self._station_logged = active
            logger.info("Station step: %s", "the station's walls are left out of the LiDAR holds"
                        if active else "ended; ordinary LiDAR limits apply")
        return ranges, frame

    def _learn_wall_heading_offset(self):
        """Feed the mounting-angle learner; a fault there only stops the learning."""
        hallway = self._hallway
        try:
            wall_heading_offset.observe(
                self._last_scan_time,
                hallway.left.distance_cm if hallway and hallway.left else None,
                hallway.right.distance_cm if hallway and hallway.right else None,
                hallway.heading_deg if hallway else None, ego_motion.snapshot())
        except Exception:
            wall_heading_offset.enabled = False
            logger.exception("Wall heading offset learning stopped; H is sent uncorrected")

    def _update_scene(self, frame):
        """Objects standing between the walls of this acquisition, and map markers."""
        try:
            scene = analyze_scene(frame, self._hallway, CHASSIS)
            self._scene_caution = self._scene.update(scene, self._last_scan_time)
            self._markers = scene_markers(scene, self._motion)
            doors = self._scene.door_edges(self._last_scan_time)
            if doors != self._doors_logged:
                self._doors_logged = doors
                logger.info("Door leaf open into the hallway: %s",
                            ("none ahead", "left (keeps a little right on the long hallway)",
                             "right (keeps a little left on the long hallway)",
                             "both sides (stays centred)")[doors])
        except Exception:
            self._scene.reset()
            self._scene_caution = False
            self._markers = ()
            now = time.monotonic()
            if now - self._last_scene_error_log >= 30.0:
                self._last_scene_error_log = now
                logger.exception("Hallway object detection failed; sector and zone limits remain")
            return
        people = self._motion.person_count
        standing = [obj for obj in scene.standing() if obj.kind == "object"]  # doors log apart
        objects = len(standing)
        view = (people, objects)
        now = time.monotonic()
        if view != self._view_logged and (people > self._view_logged[0]
                                          or now - self._last_view_log >= 2.0):
            self._view_logged = view
            self._last_view_log = now
            if people or objects:
                nearest = standing[0] if objects else None
                logger.info(
                    "Hallway view: %d likely person(s), %d object(s) between the walls%s%s",
                    people, objects,
                    f"; nearest object {nearest.along_cm / 100.0:.1f} m ahead, "
                    f"{nearest.width_cm:.0f} cm wide" if nearest is not None else "",
                    f"; caution speed ({self._scene.reason})" if self._scene_caution else "")
            else:
                logger.info("Hallway view: clear")

    @staticmethod
    def _status_code(status):
        return lidar_status_code(status)

    def _send_immediate_status(self):
        # Use the same complete snapshot as periodic status. An obstacle in
        # one direction must never turn missing data in the other into CLEAR.
        path_msg, _, path_deadline = self.build_status_packets_with_deadline()
        ble_send_queue.put_nowait(path_msg, urgent=True, expires_at=path_deadline)

    def _invalidate_scan_locked(self):
        """Discard unusable acquisition evidence and dispatch its STOP now."""
        self._last_scan_time = 0.0
        self._front_data_valid = self._back_data_valid = False
        self._sector_data_valid = {side: False for side in self.SIDES}
        self._hallway = None
        self._rear_wall = None
        self._centre_cx = None
        self._leaving_gap_cm = None
        self._path_nearest_cm = None
        self._path_clearance_valid = False
        self._path_nearest_history.clear()
        self._front_lane_history.clear()
        self._front_edges = 0
        publish_rear_wall_view(None)
        self._tracker.reset()
        self._motion = MotionAssessment()
        self._scene.reset()
        self._scene_caution = False
        self._markers = ()
        self._cloud_frame = None
        self._speckle.reset()
        self._speckle_ranges = None
        for side in self.SIDES:
            self.history[side].clear()
            self.steering_history[side].clear()
            self._pending_jump[side] = [None, 0]
        self._watchdog_callback()

    def scan_callback(self, msg: LaserScan):
        display_frame = None
        with self._history_lock:
            try:
                display_frame = self._scan_callback_locked(msg)
            except Exception:
                # An exception leaving this callback ends executor.spin(), which
                # silently kills both this subscription and the stale watchdog.
                # Mark the data unusable so status packets report S.
                self._invalidate_scan_locked()
                now = time.monotonic()
                if now - self._last_callback_error_log >= 5.0:
                    self._last_callback_error_log = now
                    logger.exception("LiDAR scan processing failed; holding STOP")

        # Optional drawing geometry is produced after safety/urgent dispatch,
        # outside the history lock. Headless mode never traverses the scan for
        # a map. A display error cannot invalidate or delay a path decision.
        if display_frame is not None:
            frame, acquired_at = display_frame
            scan_snapshot = None
            try:
                # Without the lone ghost returns, as the phone map (same ray order).
                map_ranges = self._speckle_ranges
                scan_snapshot = build_lidar_map_snapshot(
                    msg.ranges if map_ranges is None else map_ranges, angle_min=msg.angle_min,
                    angle_increment=msg.angle_increment,
                    range_min=msg.range_min, range_max=msg.range_max,
                    acquired_at=acquired_at, yaw_offset_deg=LIDAR_YAW_OFFSET_DEG,
                    reflect_left_right=LIDAR_REFLECT_LEFT_RIGHT, markers=self._markers,
                )
            except Exception:
                now = time.monotonic()
                if now - self._last_map_error_log >= 5.0:
                    self._last_map_error_log = now
                    logger.exception("LiDAR display geometry unavailable")
            if self.data_queue.full():
                try: self.data_queue.get_nowait()
                except queue.Empty: pass
            try:
                # Summary freshness must retain source age even when optional
                # drawing geometry is unavailable.
                self.data_queue.put_nowait((*frame, scan_snapshot, acquired_at))
            except queue.Full:
                pass

    def _scan_acquisition_timing(self, msg):
        """Return acquisition age and advancing source/ROS timestamps."""
        try:
            stamp = msg.header.stamp
            if (stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000):
                return None
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if stamp_ns <= 0:
                return None
            ros_clock_ns = self.get_clock().now().nanoseconds
            steps = clock_watch.steps()
            if steps != self._clock_steps_seen:
                # The LiDAR stamps scans with the wall clock. When it was stepped back
                # (2026-12-03), new scans read as older than the last one and were dropped
                # until the clock caught up. Start the marks again; each scan's age is still
                # judged by the clock as it is now.
                self._clock_steps_seen = steps
                self._last_scan_stamp_ns = self._last_scan_ros_clock_ns = None
            # Receipt of the same acquisition is not a new observation. Keep
            # high-water marks even after rejecting a scan, so alternating old
            # stamps cannot reset the freshness budget under a paused clock.
            if ((self._last_scan_stamp_ns is not None
                 and stamp_ns <= self._last_scan_stamp_ns)
                    or (self._last_scan_ros_clock_ns is not None
                        and ros_clock_ns < self._last_scan_ros_clock_ns)):
                return None
            age = (ros_clock_ns - stamp_ns) / 1_000_000_000.0
        except (AttributeError, TypeError, ValueError, OverflowError):
            return None
        # A small negative age tolerates clock rounding; a future scan cannot
        # grant a longer safety budget after a clock jump or clock mismatch.
        if not math.isfinite(age) or age < -0.1:
            return None
        return max(0.0, age), stamp_ns, ros_clock_ns

    def _scan_callback_locked(self, msg: LaserScan):
        now = time.monotonic()
        scan_timing = self._scan_acquisition_timing(msg)
        scan_age = scan_timing[0] if scan_timing is not None else None
        if scan_age is None or scan_age > LIDAR_STALE_TIMEOUT_S:
            # A new callback can contain old data after CPU/DDS scheduling
            # delays. It must not refresh health, steering, or path permission.
            self._invalidate_scan_locked()
            return
        self._last_scan_stamp_ns = scan_timing[1]
        self._last_scan_ros_clock_ns = scan_timing[2]
        # This identifier belongs to the source acquisition, not a periodic
        # BLE poll. Repeated snapshots retain it, so one scan cannot supply
        # several independent centering confirmations at the bridge.
        self._scan_acquisition_id = (self._scan_acquisition_id + 1) & 0xFFFFFFFF
        if self._first_scan_received and now - self._last_scan_time > LIDAR_STALE_TIMEOUT_S:
            # Do not blend measurements from before a stream outage into the
            # first fresh scan, especially when restoring wall centering.
            for side in self.SIDES:
                self.history[side].clear()
                self.steering_history[side].clear()
                self._pending_jump[side] = [None, 0]
            self._front_lane_history.clear()
        # Convert the remaining acquisition-age budget to monotonic time so
        # later clock adjustments cannot extend permission on this scan.
        self._last_scan_time = now - scan_age
        first_scan = not self._first_scan_received
        self._first_scan_received = True
        self._lidar_stale_announced = False
        if first_scan:
            logger.info("First LiDAR scan received with %d range samples.", len(msg.ranges))
            startup.ready("lidar", f"{len(msg.ranges)} range samples")

        # One pass creates two geometries: gap-free nearest 45° sectors for
        # collision safety, and centered 22° slices for clean wall steering.
        # There are no eight-way comparisons and no safety blind angles.
        ranges = msg.ranges
        angle_min, angle_inc = robot_scan_angles(
            msg.angle_min, msg.angle_increment,
            yaw_offset_deg=LIDAR_YAW_OFFSET_DEG,
            reflect_left_right=LIDAR_REFLECT_LEFT_RIGHT,
        )
        # Preserve invalid metadata for the core validator. max/min/defaults
        # previously turned NaN, zero, and infinity into valid-looking limits.
        minimum_range = float(msg.range_min)
        maximum_range = float(msg.range_max)
        # The scan is converted to robot-frame points once for the zones and
        # walls, the moving-object tracker and the hallway-object scene.
        frame = build_scan_frame(
            ranges, angle_min=angle_min, angle_increment=angle_inc,
            range_min=minimum_range, range_max=maximum_range, lidar_y_cm=CHASSIS.lidar_y_cm)
        # A lone return the scans before did not have is window glare or speckle, not a thing
        # (owner, 2026-11-21: "it was a window reflection"). Out of every consumer and both maps.
        ranges, frame = self._without_speckle(ranges, frame)
        self._speckle_ranges = ranges
        self._cloud_frame = frame   # the phone map draws every return, like the monitor's
        # Station walls may be ignored for clearance, but the parking wall must
        # remain available for alignment. Measure the original acquisition first.
        self._rear_wall = fit_rear_wall(frame, CHASSIS)
        # The leaving straight ends at the hallway centre (owner, 2026-11-20): only while its
        # [LEG:..] notice is fresh, the wall ahead is fitted too, on the same unmasked scan.
        self._centre_cx = None
        if station_mode.leg().to_centre:
            try:
                self._centre_cx = crossing_centre_cm(fit_front_wall(frame, CHASSIS),
                                                     self._rear_wall, CHASSIS)
            except Exception:
                logger.exception("Hallway centre fit failed; the leaving straight drives its steps")
        # The leaving contact guard looks at the whole scan too (2026-11-20): on the leaving
        # (station) steps the mask below can take out the very far wall GARBY drives at.
        try:
            self._leaving_gap_cm = (front_gap_cm(frame.xs, frame.ys, CHASSIS)
                                    if frame is not None else None)
        except Exception:
            self._leaving_gap_cm = None   # then only the masked scan's gap below
            logger.exception("Leaving gap failed; the masked scan's gap is used")
        self._rear_box_beyond_wall = None   # this scan's own answers are computed below
        self._rear_bands_beyond_wall = None
        publish_rear_wall_view(self._rear_wall)
        # On a station step the station's own walls are taken out first, so
        # every consumer below sees the same scan.
        ranges, frame = self._apply_station_mode(ranges, frame)
        try:
            path_nearest = path_nearest_cm(frame, CHASSIS)
            path_clearance_valid = frame is not None
        except Exception:
            path_nearest = None
            path_clearance_valid = False
            logger.exception("Path clearance failed; front steering permission withdrawn")
        safety_dists, steering_dists, valid_points = partition_lidar_samples(
            ranges,
            angle_min=angle_min,
            angle_increment=angle_inc,
            range_min=minimum_range,
            range_max=maximum_range,
            steering_cone_deg=self.CONE_DEG,
        )
        self._sector_data_valid = {
            side: len(safety_dists[side]) >= self.MIN_VALID_POINTS
            for side in self.SIDES
        }
        self._blind_since = {side: self._blind_since.get(side, now)
                             for side, valid in self._sector_data_valid.items() if not valid}
        front_lane, edge_mask = None, 0
        try:
            front_lane, edge_mask = front_lane_geometry(frame, CHASSIS)
        except Exception:
            logger.exception("Front lane projection failed; using the full sectors")
        if front_lane is None:
            front_lane = tuple(robust_near_distance_cm(safety_dists[side])
                               for side in self.FRONT_LANE_SECTORS)
        self._hallway = analyze_hallway(
            ranges, angle_min=angle_min, angle_increment=angle_inc,
            range_min=minimum_range, range_max=maximum_range, geometry=CHASSIS, frame=frame,
            far_fit=WALL_FAR_FIT,
        )
        self._rear_box_beyond_wall, self._rear_bands_beyond_wall = \
            self._rear_beyond_parking_wall(frame)
        self._update_motion_prediction(ranges, angle_min, angle_inc, minimum_range,
                                       maximum_range, frame)
        self._update_scene(frame)
        self._learn_wall_heading_offset()
        # Missing coverage is a directional safety constraint, not a lost
        # connection. Show partial measurements without restarting the driver.
        if valid_points >= self.MIN_VALID_POINTS:
            lidar_streaming.set()
        else:
            lidar_streaming.clear()

        front_data_valid = all(
            len(safety_dists[side]) >= self.MIN_VALID_POINTS
            for side in self.FRONT_GROUP
        )
        back_data_valid = all(
            len(safety_dists[side]) >= self.MIN_VALID_POINTS
            for side in self.BACK_GROUP
        )
        side_data_valid = all(
            len(safety_dists[side]) >= self.MIN_VALID_POINTS
            for side in self.SIDE_GROUP
        )
        front_data_valid = front_data_valid and side_data_valid
        back_data_valid = back_data_valid and side_data_valid
        quality_degraded = (
            (self._front_data_valid and not front_data_valid)
            or (self._back_data_valid and not back_data_valid)
        )
        self._front_data_valid = front_data_valid
        self._back_data_valid = back_data_valid
        if front_data_valid and back_data_valid:
            lidar_healthy.set()
        else:
            lidar_healthy.clear()

        send_urgent_status = False
        with self._history_lock:
            # Commit CF with the same acquisition and sector histories used by
            # packet builders; never publish half of the next scan under old A.
            self._path_nearest_cm = path_nearest
            self._path_clearance_valid = path_clearance_valid
            if path_clearance_valid:
                self._path_nearest_history.append(path_nearest)
            else:
                self._path_nearest_history.clear()
            self._front_lane_history.append(front_lane)
            # An open door leaf ahead adds its side (scene_objects.DOOR_NUDGE_AHEAD_CM).
            self._front_edges = edge_mask | self._scene.door_edges(self._last_scan_time)
            for side in self.SIDES:
                dists = safety_dists[side]
                if len(dists) >= self.MIN_VALID_POINTS:
                    # Keep independent estimates: nearest return for collision
                    # safety and median wall geometry for smooth centering/tilt.
                    # Temporal confirmation handles non-emergency jump noise.
                    new_cm = robust_near_distance_cm(dists)
                    narrow_wall_dists = steering_dists[side]
                    # Centering needs an actual wall near +/-90 degrees.
                    # A sparse cone must not borrow doorway/diagonal rays
                    # from the wider safety sector to invent that wall.
                    if side in self.SIDE_GROUP:
                        wall_source = (narrow_wall_dists if len(narrow_wall_dists)
                                       >= self.MIN_VALID_POINTS else [])
                    else:
                        wall_source = select_steering_samples(
                            narrow_wall_dists, dists,
                            minimum_points=self.MIN_VALID_POINTS,
                        )
                    wall_cm = robust_wall_distance_cm(wall_source)
                    if wall_cm is None:
                        self.steering_history[side].clear()
                    else:
                        self.steering_history[side].append(wall_cm)
                    current_median = self._smoothed_distance(side)

                    # Fast-track close obstacles in either travel direction.
                    emergency_close = (
                        side in self.FRONT_GROUP and new_cm <= THRESHOLD_CM + 5.0
                    ) or (
                        side in self.BACK_GROUP and new_cm <= BACK_THRESHOLD_CM + 5.0
                    )
                    if emergency_close:
                        self.history[side].append(new_cm)
                        self._pending_jump[side] = [None, 0]
                    elif current_median is None:
                        self.history[side].append(new_cm)
                        self._pending_jump[side] = [None, 0]
                    else:
                        lo = current_median / self.OUTLIER_RATIO
                        hi = current_median * self.OUTLIER_RATIO
                        if lo <= new_cm <= hi:
                            self.history[side].append(new_cm)
                            self._pending_jump[side] = [None, 0]
                        else:
                            cand, streak = self._pending_jump[side]
                            if cand is not None and abs(new_cm - cand) <= (cand * 0.25):
                                streak += 1
                            else:
                                cand, streak = new_cm, 1
                            if streak >= self.OUTLIER_CONFIRM:
                                self.history[side].append(new_cm)
                                self._pending_jump[side] = [None, 0]
                            else:
                                self._pending_jump[side] = [cand, streak]
                else:
                    self.history[side].append(None)
                    # Missing current clearance must not be refreshed over BLE
                    # by republishing an older valid median.
                    self.steering_history[side].clear()
                    self._pending_jump[side] = [None, 0]

            if self.data_queue is not None:
                data_out = {}
                for side in self.SIDES:
                    # A new frame must not give an old range the acquisition
                    # time of a scan that has no usable current coverage.
                    if not self._sector_data_valid[side]:
                        data_out[side] = None
                        continue
                    display_history = (
                        self.steering_history[side]
                        if side in ("LEFT", "RIGHT")
                        else self.history[side]
                    )
                    valid = [v for v in display_history if v is not None]
                    if valid:
                        med_cm = median(valid)
                        data_out[side] = (
                            med_cm / 100.0,
                            med_cm / 100.0,
                            len(valid),
                        )
                    else:
                        data_out[side] = None

            front_blocked, _ = self._front_status()
            back_blocked, _ = self._back_status()
            side_blocked, _ = self._side_status()
            turn_blocked = bool(self._turn_blocked(side_blocked))
            rear_blocked = bool(self._rear_travel_status(side_blocked)[0])
            # Side obstacles are direction-independent: the robot must not
            # resume in reverse while the same lateral object is still close.
            reported_front_blocked = front_blocked or side_blocked
            reported_back_blocked = back_blocked or side_blocked
            bypass_allowed = ALLOW_RUNTIME_SAFETY_DISABLE
            if bypass_allowed and not side_blocked:
                if front_disabled.is_set():
                    reported_front_blocked = False
                if back_disabled.is_set():
                    reported_back_blocked = False

            now = time.monotonic()
            changed_to_blocked = (
                (reported_front_blocked or reported_back_blocked)
                and (
                    reported_front_blocked != self._prev_front_blocked
                    or reported_back_blocked != self._prev_back_blocked
                    or side_blocked != self._prev_side_blocked
                )
            ) or (turn_blocked and not self._prev_turn_blocked) or (
                rear_blocked and not self._prev_rear_blocked)
            if (
                quality_degraded
                or (changed_to_blocked
                    and now - self._last_urgent_send > self._urgent_cooldown)
            ):
                send_urgent_status = True
                self._last_urgent_send = now

            self._prev_front_blocked = reported_front_blocked
            self._prev_back_blocked = reported_back_blocked
            self._prev_side_blocked = side_blocked
            self._prev_turn_blocked = turn_blocked
            self._prev_rear_blocked = rear_blocked
            # The eight sector readings cannot show a chassis-zone block, so a
            # change is logged: otherwise a held robot has no visible reason.
            zones = self._active_zones()
            # Moving-object zones show in the GUI footer; the prediction logs its
            # own line with the reason, so the zone log keeps to the chassis zones.
            chassis_zones = [zone for zone in zones
                             if not zone.startswith(("MOVING_", "STATION_"))]
            if self._zone_log.update(chassis_zones, now):
                logger.info("LiDAR chassis zones: %s",
                            ", ".join(chassis_zones) if chassis_zones else "clear")
            self._log_front_sector_trip(frame, now)

        if send_urgent_status:
            self._send_immediate_status()

        if self.data_queue is not None:
            return (
                (data_out, msg.range_min, msg.range_max, self.CONE_DEG,
                 self.last_sides_status + ("|Z=" + ",".join(zones) if zones else "")),
                self._last_scan_time,
            )

    def build_status_packets(self):
        with self._history_lock:
            return self._build_status_packets_locked()

    def build_status_packets_with_deadline(self):
        """Return one path snapshot plus its LiDAR evidence deadline."""
        with self._history_lock:
            deadline = (None if self._lidar_is_stale()
                        else self._last_scan_time + LIDAR_STALE_TIMEOUT_S)
            path_msg, sides_msg = self._build_status_packets_locked()
            return path_msg, sides_msg, deadline

    def _build_status_packets_locked(self):
        seq = self._next_path_seq()
        if self._lidar_is_stale():
            self.last_sides_status = "SIDES:STABLE"
            return f"P:{seq}|F=S|B=S", f"S:{seq}|STABLE"

        with self._history_lock:
            front_blocked, front_status = self._front_status()
            back_blocked, back_status = self._back_status()
            side_blocked, side_status = self._side_status()

            # Fresh-but-incomplete scans are unknown, never clear. Manual GUI
            # bypasses are intentionally unable to override unavailable data.
            if not self._front_data_valid:
                front_blocked, front_status = True, "LIDAR_UNAVAILABLE"
            if not self._back_data_valid:
                back_blocked, back_status = True, "LIDAR_UNAVAILABLE"

            bypass_allowed = ALLOW_RUNTIME_SAFETY_DISABLE
            if self._front_data_valid and bypass_allowed and front_disabled.is_set():
                front_blocked, front_status = False, "CLEAR"
            if self._back_data_valid and bypass_allowed and back_disabled.is_set():
                back_blocked, back_status = False, "CLEAR"

            if side_blocked:
                # This override is intentionally after the manual front/back
                # bypass checks: side collision protection is never disabled
                # by a front/back toggle, only by its own sides read-only.
                front_blocked, front_status = True, side_status
                back_blocked, back_status = True, side_status

            turn_blocked = self._turn_blocked(side_blocked)
            turn_code = "S" if turn_blocked is None else ("O" if turn_blocked else "C")
            rear_blocked, _ = self._rear_travel_status(side_blocked)
            rear_code = "S" if rear_blocked is None else ("O" if rear_blocked else "C")
            front_code = self._status_code(front_status)
            # W = clear to the 95 cm stop but something in the swept corridor
            # within front_slow_cm, a closing mover, or (2026-11-14) an object
            # standing in the path between the walls within 4 m: drive at caution
            # speed. A bypassed front group bypasses all of these as well.
            static_slow = self._zone("front_slow") or self._scene_caution
            if self._movers_only_step():
                static_slow = False  # only a closing mover slows a movers-only step
            if (front_code == "C" and (static_slow or self._motion.slow)
                    and not (bypass_allowed and front_disabled.is_set())):
                front_code = "W"

            med = {
                side: self._steering_smoothed_distance(side)
                for side in self.SIDES
            }
            clearance = {
                key: self._nearest_clearance(group, key)
                for key, group in self.CLEARANCE_GROUPS.items()
            }
            hallway = self._hallway
            centre_cx = self._centre_cx
            scan_age_ms = max(0, round((time.monotonic() - self._last_scan_time) * 1000.0))

        path_msg = (f"P:{seq}|F={front_code}"
                    f"|B={self._status_code(back_status)}|T={turn_code}|R={rear_code}")
        self._last_path_codes = path_msg.split("|", 1)[1]

        key_map = {
            "LEFT": "L", "RIGHT": "R", "FRONT": "F", "BACK": "B",
            "FRONT_LEFT": "FL", "FRONT_RIGHT": "FR",
            "BACK_LEFT": "BL", "BACK_RIGHT": "BR",
        }
        sides_parts = [
            f"{key_map[side]}={value:.1f}"
            for side, value in med.items() if value is not None
        ]
        sides_parts.extend(
            f"{key}={value:.1f}"
            for key, value in clearance.items() if value is not None
        )
        sides_parts.append(f"A={self._scan_acquisition_id}")
        # Wall line fits of this acquisition for hallway centering: perpendicular
        # distance from the chassis centerline (cm), the robot's heading relative
        # to the walls (deg, + = rotated left) and the acquisition age at this
        # snapshot (ms). Missing walls are omitted, never filled from history.
        if hallway is not None:
            if hallway.left is not None:
                sides_parts.append(f"WL={hallway.left.distance_cm:.1f}")
            if hallway.right is not None:
                sides_parts.append(f"WR={hallway.right.distance_cm:.1f}")
            if hallway.heading_deg is not None:
                # Less the LiDAR mounting error learned from drift (zero until learned).
                sides_parts.append(f"H={wall_heading_offset.correct(hallway.heading_deg):.2f}")
        if self._rear_wall is not None:
            sides_parts.append(f"RD={self._rear_wall.distance_cm:.1f}")
            sides_parts.append(f"RH={self._rear_wall.heading_deg:.2f}")
        if centre_cx is not None:
            # Position evidence for the leaving straight only (bridge C line): never clearance.
            sides_parts.append(f"CX={centre_cx:.1f}")
        sides_parts.append(f"G={scan_age_ms}")

        fl, fr = med.get("FRONT_LEFT"), med.get("FRONT_RIGHT")
        bl, br = med.get("BACK_LEFT"), med.get("BACK_RIGHT")
        tilt_val = None
        if None not in (fl, fr, bl, br):
            tilt_val = 0.5 * (fl - fr) + 0.5 * (br - bl)
        elif fl is not None and fr is not None:
            tilt_val = fl - fr
        if tilt_val is not None:
            # Receiver weights T directly; bound it so a doorway or far return
            # cannot request a disproportionate correction.
            tilt_val = clamp_heading_error_cm(tilt_val)
            sides_parts.append(f"T={tilt_val:.1f}")

        if sides_parts:
            sides_cmd = "|".join(sides_parts)
            sides_msg = f"S:{seq}|{sides_cmd}"
            if self._hallway_leg():
                edge_field = f"|E={self._front_edges}"
                # Reserve three more bytes for G to grow before the BLE write.
                if len(sides_msg) + len(edge_field) <= BLE_STEERING_MAX_BYTES - 3:
                    sides_msg += edge_field
                    sides_cmd += edge_field
            if len(sides_msg.encode("ascii")) <= BLE_STEERING_MAX_BYTES:
                self.last_sides_status = "SIDES:" + sides_cmd
            else:
                # A pathological sensor range/metadata must not create a
                # fragmented or truncated steering command. PATH is preserved.
                sides_msg = f"S:{seq}|STABLE"
                self.last_sides_status = "SIDES:STABLE"
        else:
            sides_msg = f"S:{seq}|STABLE"
            self.last_sides_status = "SIDES:STABLE"
        return path_msg, sides_msg

    def build_combined_cmd(self) -> str:
        """Compatibility helper; new transport uses build_status_packets()."""
        path_msg, sides_msg = self.build_status_packets()
        return f"{path_msg}||{sides_msg}"



# ═══ Main ═══
def enable_file_log(directory):
    """A floor run used to leave no log unless the console was captured."""
    return log_support.enable_file_log(directory)


def terminal_note(text):
    """One line for the ssh terminal; a closed terminal must not stop the monitor."""
    try:
        print(text, file=sys.__stdout__, flush=True)
    except (OSError, ValueError, AttributeError):
        pass


def show_log_in_window(gui, window_log, log_dir):
    """Monitor mode (owner, 2026-11-16): the log goes to the window's Log tab and a daily
    file; the terminal (the ssh session) gets one line saying where."""
    path = log_support.enable_file_log(log_dir or log_support.DEFAULT_LOG_DIR)
    log_support.move_console_to_window(window_log)
    logging.captureWarnings(True)
    threading.excepthook = lambda hook: logger.error(
        "Thread %s failed", getattr(hook.thread, "name", "?"),
        exc_info=(hook.exc_type, hook.exc_value, hook.exc_traceback))
    gui.attach_log(window_log, path)
    terminal_note(f"GARBY monitor {PI_SOFTWARE_ID} is running in its window. The log is on its "
                  "Log tab" + (f" and in {path}" if path else "") + ".")
    return path


def log_power_and_previous_run():
    """At start (2026-11-27): the Pi's supply and USB limit, USB trips earlier in this boot,
    and whether the previous run ended without its normal shutdown (a power cut)."""
    try:
        supply = power_watch.read_supply()
        usb_trips.limit_ma = power_watch.usb_limit_ma(supply)
        logger.info("%s", power_watch.supply_text(supply, pi_health_log.input_voltage_v(VCIO_DEVICE)))
        if supply and supply.get("usb_over_current_detected"):
            logger.warning("The Pi's firmware reported a USB over-current at power-up. %s.",
                           power_watch.FIX_ADVICE)
        earlier = max(power_watch.over_current_counts().values(), default=0)
        if earlier:
            logger.warning("The USB power limit already tripped %d time(s) since the Pi started "
                           "(before this run): every USB device lost power then. %s.", earlier,
                           power_watch.FIX_ADVICE)
        usb_trips.poll()   # later trips are counted from here
    except Exception:
        logger.exception("Pi supply check failed")
    try:
        described = run_record.describe_previous(run_record.start(PI_SOFTWARE_ID))
        if described:
            logger.log(*described)
    except Exception:
        logger.exception("Previous-run check failed")


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Combined Sensor + LiDAR App")
    parser.add_argument("--headless", action="store_true", help="Run without GUI")
    parser.add_argument("--log-dir", default=os.environ.get("GARBY_LOG_DIR", ""),
                        help="Also write the log to a daily file here (kept 14 days)")
    args = parser.parse_args()
    if args.log_dir:
        enable_file_log(args.log_dir)
    # Acquire before starting workers or touching ROS/serial resources.
    guard = SingleInstanceGuard()
    try:
        guard.__enter__()
    except RuntimeError:
        if pi_power.service_active():
            # 2026-11-18: with startup installed, a monitor started over ssh finds the boot
            # service already running GARBY headless.
            raise SystemExit(
                "GARBY is already running from the boot service (headless; the phone app is "
                "its monitor). For the monitor window instead: sudo systemctl stop "
                f"{pi_power.SERVICE}, then start this again. It starts again at the next boot.")
        raise
    try:
        _run_application(args)
    finally:
        guard.close()


def _run_application(args):
    global firebase, ser, ble_service, _lidar_node_ref, _log_buffer
    # Buffer from the start, so the Log tab also shows how this run began. Headless runs
    # keep it too: it is what the phone's Logs tab shows (2026-11-19).
    window_log = log_support.WindowLogHandler()
    logging.getLogger().addHandler(window_log)
    _log_buffer = window_log
    gui_root = create_gui_root(args.headless)
    headless = gui_root is None
    _launcher_info.update(mode="headless" if headless else "monitor",
                          startedAt=int(time.time() * 1000),
                          # Whether a Pi reboot brings GARBY back by itself (the phone says so).
                          bootStart=pi_power.boot_start())
    logger.info("GARBY Pi software %s starting (%s)", PI_SOFTWARE_ID, _launcher_info["mode"])
    serial_stop.clear()
    data_queue = None if headless else queue.Queue(maxsize=5)
    gui = None
    log_path = None
    if gui_root is not None:
        gui = init_gui()(gui_root, data_queue, ble_recv_queue)
        log_path = show_log_in_window(gui, window_log, getattr(args, "log_dir", ""))
        # Map the complete monitor before initializing peripherals. A missing
        # sensor board or slow ROS discovery must not leave a blank window.
        gui_root.update_idletasks()
    else:
        # Headless: the console stays, and the buffer stays for the phone's Logs tab.
        # 2026-11-18: a headless run started without --log-dir (run_bridge.sh with no
        # display) used to keep no file, so the floor run's heat and resets left no record.
        log_path = enable_file_log(getattr(args, "log_dir", "") or log_support.DEFAULT_LOG_DIR)
    # After the window is painted and the log file is open: the supply, USB trips earlier in
    # this boot, and whether the previous run ended without its shutdown (2026-11-27).
    log_power_and_previous_run()

    def ble_cb_status(text, color):
        if gui is not None:
            gui.set_ble_status(text, color)

    ble = BleService(ble_cb_status, ble_notify_handler)
    ble_service = ble
    ble.start()

    firebase_thread = threading.Thread(
        target=lambda: firebase_connection_loop(serial_stop),
        daemon=True,
        name="firebase-connection",
    )
    firebase_thread.start()

    serial_thread = threading.Thread(
        target=lambda: receiveSerial(serial_stop),
        daemon=True,
        name="uart-sensors",
    )
    serial_thread.start()

    heartbeat_thread = threading.Thread(
        target=lambda: raspi_heartbeat_loop(serial_stop),
        daemon=True,
        name="raspi-heartbeat",
    )
    heartbeat_thread.start()

    notice_thread = threading.Thread(
        target=lambda: notice_health_loop(serial_stop),
        daemon=True,
        name="sms-health-monitor",
    )
    notice_thread.start()

    reset_thread = threading.Thread(
        target=lambda: firebase_reset_command_loop(serial_stop),
        daemon=True,
        name="firebase-reset",
    )
    reset_thread.start()

    threading.Thread(target=lambda: firebase_disposal_command_loop(serial_stop),
                     daemon=True, name="firebase-disposal").start()

    rclpy.init()
    node = LidarDistanceReader(None, data_queue, ble_service)
    _lidar_node_ref = node
    threading.Thread(target=lambda: firebase_control_loop(serial_stop),
                     daemon=True, name="firebase-phone-control").start()
    ros_executor = SingleThreadedExecutor()
    ros_executor.add_node(node)
    ros_thread = threading.Thread(
        target=ros_executor.spin,
        daemon=True,
        name="ros2-safety-executor",
    )
    ros_thread.start()

    lidar_supervisor = LidarDriverSupervisor(serial_stop, node)
    lidar_supervisor.start()

    status_responder_thread = threading.Thread(
        target=lambda: on_demand_status_responder(node, serial_stop),
        daemon=True,
        name="status-responder",
    )
    status_responder_thread.start()

    shutdown_started = threading.Event()

    def shutdown():
        # Guard against being invoked twice (e.g. SIGINT + WM_DELETE_WINDOW
        # racing each other) — re-entering this would double-close BLE/ROS
        # resources and could itself be a source of a hang.
        if shutdown_started.is_set():
            return
        shutdown_started.set()
        app_shutting_down.set()
        logger.info("Shutting down...")
        try:
            run_record.closed()   # an orderly stop; the next start reports nothing
        except Exception:
            pass

        # Watchdog: guarantees the process actually exits even if a step
        # below hangs (e.g. rclpy's executor.shutdown() blocking forever on
        # a stuck callback, or the BLE asyncio thread never waking up).
        # This was the root cause of the process staying alive after
        # "dispose" — a blocked cleanup step meant os._exit()/sys.exit()
        # further down was never reached.
        def _force_kill():
            time.sleep(5.0)
            logger.warning("Shutdown taking too long — forcing process exit.")
            os._exit(1)
        threading.Thread(target=_force_kill, daemon=True, name="shutdown-watchdog").start()

        serial_stop.set()
        lidar_supervisor.stop()
        wall_heading_offset.save(force=True)

        try:
            if ble: ble.disconnect_client()
        except Exception as e:
            logger.error(f"BLE cleanup error: {e}")

        try:
            ros_executor.shutdown(timeout_sec=2.0)
        except Exception as e:
            logger.error(f"ROS executor shutdown error: {e}")

        try:
            node.destroy_node()
        except Exception as e:
            logger.error(f"Node destroy error: {e}")

        try:
            rclpy.shutdown()
        except Exception as e:
            logger.error(f"rclpy shutdown error: {e}")

        # Explicitly tear down the Tk event loop rather than relying on
        # sys.exit() alone to unwind out of mainloop() — mainloop() only
        # returns once the root window is destroyed.
        if gui_root is not None:
            try:
                gui_root.quit()
                gui_root.destroy()
            except Exception as e:
                logger.error(f"GUI teardown error: {e}")

        try:
            if firebase:
                firebase.close()
        except Exception as e:
            logger.error("Firebase shutdown error: %s", e)

        logger.info("Shutdown complete.")
        if gui is not None:
            terminal_note("GARBY monitor stopped." + (f" Log: {log_path}" if log_path else ""))
        os._exit(0)

    signal.signal(signal.SIGINT,  lambda s, f: shutdown())
    signal.signal(signal.SIGTERM, lambda s, f: shutdown())

    if headless:
        start_headless_key_listener()
        try:
            while not serial_stop.is_set():
                # Bounded drain plus wait prevents a notification burst
                # from turning the headless main loop into a CPU hot-loop.
                for _ in range(20):
                    try:
                        ble_recv_queue.get_nowait()
                    except queue.Empty:
                        break
                serial_stop.wait(0.5)
        except KeyboardInterrupt:
            shutdown()
    else:
        root = gui_root
        root.protocol("WM_DELETE_WINDOW", shutdown)
        try:
            root.mainloop()
        except KeyboardInterrupt:
            shutdown()

if __name__ == '__main__':
    main()
