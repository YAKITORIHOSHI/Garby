"""Exercise the production Pi runtime with ROS/BLE/Firebase peripherals replaced.

No production algorithm is copied into this suite. These tests cover the
runtime wiring that helper-only tests cannot reach.
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import asyncio
import importlib.util
import math
from pathlib import Path
import queue
import re
import sys
import tempfile
import threading
import time
import logging
import types
import unittest
import weakref
from unittest.mock import Mock, patch

class FakeNode:
    def __init__(self, name): pass
    def create_timer(self, *args): return None
    def create_subscription(self, *args): self.subscription_qos = args[-1]
    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=time.time_ns()))
    def get_logger(self):
        # rclpy's RcutilsLogger names: info, warning, error. Records keep the
        # severity a message would reach the console with.
        records = self.__dict__.setdefault("log_records", [])
        return types.SimpleNamespace(
            info=lambda message, **kwargs: records.append(("INFO", message)),
            warning=lambda message, **kwargs: records.append(("WARNING", message)),
            error=lambda message, **kwargs: records.append(("ERROR", message)))

def load_runtime(*, lidar_reflection="0"):
    # Existing fixtures express raw FRONT=0 / LEFT=+90 synthetic geometry.
    # Physical-mount tests pass None to exercise the actual deployment default
    # or their explicit environment, rather than hiding it behind this fixture.
    replacements = {}
    for name in ("serial", "bleak", "firebase_admin", "rclpy", "rclpy.node", "rclpy.qos", "rclpy.executors", "sensor_msgs", "sensor_msgs.msg"):
        replacements[name] = types.ModuleType(name)
    replacements["bleak"].BleakScanner = object
    replacements["bleak"].BleakClient = object
    replacements["rclpy.node"].Node = FakeNode
    replacements["rclpy.qos"].qos_profile_sensor_data = types.SimpleNamespace(depth=5)
    replacements["rclpy.executors"].SingleThreadedExecutor = object
    replacements["sensor_msgs.msg"].LaserScan = object
    spec = importlib.util.spec_from_file_location("garby_runtime_test", (raspi_path.RASPI / "final_w_serial.py"))
    runtime = importlib.util.module_from_spec(spec)
    # Import creates the operator controller. Tests must neither depend on the
    # robot's persisted emergency stop nor write its request-ID reservation.
    # Retain the directory for as long as this runtime fixture is in use.
    runtime._test_operator_state = tempfile.TemporaryDirectory(prefix="garby-runtime-operator-")
    weakref.finalize(runtime, runtime._test_operator_state.cleanup)
    environment = {
        "GARBY_OPERATOR_STOP_FILE": str(Path(runtime._test_operator_state.name) / "operator-stop"),
        "GARBY_STATUS_FILE": str(Path(runtime._test_operator_state.name) / "bridge-status.json"),
        # Neither read the robot's learned LiDAR mounting error nor write one.
        "GARBY_WALL_HEADING_OFFSET_FILE":
            str(Path(runtime._test_operator_state.name) / "wall-heading-offset.json"),
        # Nor read or write the robot's remembered route place (2026-11-19).
        "GARBY_ROUTE_PLACE_FILE":
            str(Path(runtime._test_operator_state.name) / "route-place.json"),
        # Nor its scale's power-on zeros (2026-11-25).
        "GARBY_SCALE_ZERO_FILE":
            str(Path(runtime._test_operator_state.name) / "scale-zero.json"),
        # Nor the running GARBY's run record, which tells a power cut at the next start
        # (2026-11-27).
        "GARBY_RUN_RECORD_FILE":
            str(Path(runtime._test_operator_state.name) / "run-record.json"),
        # Phone requests do not wait for this host's network time (a test of that gate
        # sets runtime.network_time itself, test_startup_safety.py).
        "GARBY_REQUIRE_NETWORK_TIME": "0"}
    if lidar_reflection is not None:
        environment["GARBY_LIDAR_REFLECT_LEFT_RIGHT"] = lidar_reflection
    with patch.dict(sys.modules, replacements), patch.dict("os.environ", environment):
        spec.loader.exec_module(runtime)
    # Fixtures run on their own fake monotonic clocks: their GARBY started long ago, so the
    # start-up hold on automatic runs (2026-11-27) is over unless a test starts one itself
    # (test_startup_safety.py).
    runtime._auto_start_hold_from = float("-inf")
    return runtime

class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.runtime = load_runtime()

    @staticmethod
    def scan(ranges=None, *, stamp_ns=None):
        if stamp_ns is None:
            stamp_ns = time.time_ns()
        return types.SimpleNamespace(ranges=ranges if ranges is not None else [2.0]*360,
            angle_min=-math.pi, angle_increment=math.pi/180,
            range_min=0.1, range_max=8.0,
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)))

    def test_invalid_yaw_does_not_crash_before_logger_initialization(self):
        with patch.dict("os.environ", {"GARBY_LIDAR_YAW_OFFSET_DEG": "bad-value"}):
            self.assertEqual(load_runtime().LIDAR_YAW_OFFSET_DEG, 0.0)

    def test_runtime_fixture_isolates_persistent_operator_state(self):
        with tempfile.TemporaryDirectory() as directory:
            live_stop = Path(directory) / "operator-stop"
            live_stop.write_text("Preserve this stop\n")
            with patch.dict("os.environ", {"GARBY_OPERATOR_STOP_FILE": str(live_stop)}):
                runtime = load_runtime()
            self.assertNotEqual(runtime.operator_control.store.path, live_stop)
            self.assertFalse(runtime.operator_control.local_stop)
            runtime.operator_control.store.reserve_ids(256)
            self.assertEqual(live_stop.read_text(), "Preserve this stop\n")
            self.assertFalse(live_stop.with_name("operator-stop.request-id").exists())

    def test_moving_object_prediction_only_adds_stop_and_slow_and_follows_the_front_bypass(self):
        # 2026-11-12: a predicted contact is the generic obstacle code (O), a nearby
        # mover is caution speed (W), a mover heading for the spin circle holds a
        # turn (T=O). The operator's read-only front bypass removes them all.
        node = self.runtime.LidarDistanceReader(None, None)
        node.scan_callback(self.scan())
        assessment = self.runtime.MotionAssessment
        self.assertIn("F=C|B=C|T=C", node.build_status_packets()[0])
        node._motion = assessment(stop=True, reason="test")
        self.assertIn("F=O|B=C", node.build_status_packets()[0])
        node._motion = assessment(slow=True)
        self.assertIn("F=W|B=C", node.build_status_packets()[0])
        node._motion = assessment(turn_stop=True)
        self.assertIn("|T=O", node.build_status_packets()[0])
        self.runtime.front_disabled.set()
        try:
            for value in (assessment(stop=True), assessment(slow=True), assessment(turn_stop=True)):
                node._motion = value
                self.assertIn("F=C|B=C|T=C", node.build_status_packets()[0])
        finally:
            self.runtime.front_disabled.clear()

    def test_an_object_approaching_fast_is_stopped_within_a_metre_before_the_static_box(self):
        # Owner, 2026-11-21: "Make the collision/obstacle break near like 1meter". Until then
        # this object was stopped for while still 3 m away.
        node = self.runtime.LidarDistanceReader(None, None)
        last_path = ""
        distance = 4.5
        for k in range(20):
            ranges = [7.9] * 360
            distance = 4.5 - 1.5 * 0.12 * k        # 1.5 m/s toward the robot
            for ray in range(176, 185):          # ~40 cm wide straight ahead
                ranges[ray] = distance
            node.scan_callback(self.scan(ranges))
            last_path = node.build_status_packets()[0]
            if distance > 1.6:                   # over 1.1 m from the body's front edge
                self.assertNotIn("F=O", last_path, f"{distance:.2f} m")
            time.sleep(0.12)
        self.assertGreater(distance, 0.95)       # still outside the 95 cm static box
        self.assertIn("F=O", last_path)
        self.assertIn("MOVING_STOP", node._active_zones())

    def hallway_scan(self, world, robot_x=0.0):
        from test_motion_tracker import ANGLE_MIN, RANGE_MAX_M, STEP
        stamp_ns = time.time_ns()
        return types.SimpleNamespace(
            ranges=world.scan(robot_x), angle_min=ANGLE_MIN, angle_increment=STEP,
            range_min=0.1, range_max=RANGE_MAX_M,
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)))

    def test_an_object_standing_in_the_path_only_adds_caution_speed(self):
        # 2026-11-14: a box between the fitted walls, 3 m ahead in the robot's own
        # path, asks for caution speed (W) once three scans in a row show it. It
        # never becomes a STOP, and the read-only front bypass removes it.
        from test_scene_objects import clear_world
        runtime = self.runtime
        world = clear_world()
        world.add_person(300.0, 0.0, 0.0, 0.0, radius=20.0)
        node = runtime.LidarDistanceReader(None, None)
        paths = []
        for _ in range(4):
            node.scan_callback(self.hallway_scan(world))
            paths.append(node.build_status_packets()[0].split("|", 1)[1])
            time.sleep(0.02)
        self.assertEqual(paths[:2], ["F=C|B=C|T=C|R=C"] * 2)
        self.assertEqual(paths[2:], ["F=W|B=C|T=C|R=C"] * 2)
        self.assertIn("OBJECT_AHEAD", node._active_zones())
        self.assertEqual([marker[2] for marker in node._markers], ["object"])
        runtime.front_disabled.set()
        try:
            self.assertIn("F=C|B=C|T=C", node.build_status_packets()[0])
        finally:
            runtime.front_disabled.clear()
        # An unusable scan discards the scene with the rest of the evidence.
        stale = self.hallway_scan(world)
        stale.header.stamp.sec -= 5
        node.scan_callback(stale)
        self.assertFalse(node._scene_caution)
        self.assertEqual(node._markers, ())
        self.assertIn("F=S", node.build_status_packets()[0])

    def test_an_empty_hallway_and_a_fixture_ask_for_nothing(self):
        from test_scene_objects import clear_world
        world = clear_world()
        world.add_person(260.0, 88.0, 0.0, 0.0, radius=8.0)   # on the wall
        node = self.runtime.LidarDistanceReader(None, None)
        for _ in range(5):
            node.scan_callback(self.hallway_scan(world))
            self.assertIn("F=C|B=C|T=C", node.build_status_packets()[0])
            time.sleep(0.02)
        self.assertEqual(node._markers, ())

    def test_a_scene_fault_changes_no_path_decision(self):
        from test_scene_objects import clear_world
        runtime = self.runtime
        world = clear_world()
        world.add_person(300.0, 0.0, 0.0, 0.0, radius=20.0)
        node = runtime.LidarDistanceReader(None, None)
        with patch.object(runtime, "analyze_scene", side_effect=RuntimeError("scene")), \
                self.assertLogs(runtime.logger, level="ERROR"):
            for _ in range(4):
                node.scan_callback(self.hallway_scan(world))
        self.assertIn("F=C|B=C|T=C", node.build_status_packets()[0])
        self.assertEqual(node._markers, ())

    def test_markers_reach_the_map_snapshot(self):
        from test_scene_objects import clear_world
        world = clear_world()
        world.add_person(300.0, 0.0, 0.0, 0.0, radius=20.0)
        frames = queue.Queue(maxsize=5)
        node = self.runtime.LidarDistanceReader(None, frames)
        node.scan_callback(self.hallway_scan(world))
        snapshot = frames.get_nowait()[5]
        self.assertEqual([marker[2] for marker in snapshot.markers], ["object"])
        self.assertAlmostEqual(snapshot.markers[0][0], 2.9, delta=0.15)

    def test_the_learned_lidar_mounting_error_is_taken_out_of_h_only(self):
        from test_scene_objects import clear_world
        runtime = self.runtime
        learner = runtime.wall_heading_offset
        self.assertEqual(learner.offset_deg, 0.0)
        self.assertEqual(learner.path.parent, Path(runtime._test_operator_state.name))
        node = runtime.LidarDistanceReader(None, None)

        def fields():
            node.scan_callback(self.hallway_scan(clear_world()))
            return dict(part.split("=") for part in node.build_status_packets()[1].split("|")[1:])
        before = fields()
        learner.offset_deg = 1.5
        try:
            after = fields()
        finally:
            learner.offset_deg = 0.0
        self.assertAlmostEqual(float(after["H"]), float(before["H"]) - 1.5, delta=0.1)
        self.assertAlmostEqual(float(after["WL"]), float(before["WL"]), delta=0.5)
        self.assertAlmostEqual(float(after["WR"]), float(before["WR"]), delta=0.5)

    def test_driving_a_hallway_with_a_rotated_lidar_learns_its_mounting_error(self):
        # The production path: real wall fits of a ray-cast hallway, [DRIVE] speed.
        from test_scene_objects import clear_world
        runtime = self.runtime
        learner = runtime.wall_heading_offset
        node = runtime.LidarDistanceReader(None, None)
        world = clear_world()
        world.pillars = []
        world.door_gap = (1e9, 1e9)
        try:
            with patch.object(runtime.time, "monotonic") as clock, \
                    patch.object(runtime.time, "time_ns") as wall_clock:
                t, x, y = 5000.0, 0.0, 0.0
                for _ in range(120):
                    clock.return_value = t
                    wall_clock.return_value = int(t * 1e9)
                    runtime.ego_motion._clock = lambda now=t: now
                    # The executor's figure for 71 cm/s on the floor (147 vs 78.4 steps/cm).
                    runtime.ble_notify_handler("[DRIVE:F:133]")
                    # The robot holds a true heading of -2 deg: the measured H is 0.
                    scan = self.hallway_scan(world, x)
                    scan.ranges = world.scan(x, y, -2.0 + 2.0)
                    stamp = int(t * 1e9)
                    scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(stamp, 10**9)
                    node.get_clock = lambda now=stamp: types.SimpleNamespace(
                        now=lambda: types.SimpleNamespace(nanoseconds=now))
                    node.scan_callback(scan)
                    t += 0.174
                    x += 71.0 * 0.174 * math.cos(math.radians(-2.0))
                    y += 71.0 * 0.174 * math.sin(math.radians(-2.0))
            self.assertGreater(learner.windows, 2)
            self.assertGreater(learner.offset_deg, 0.25)
        finally:
            learner.offset_deg, learner.windows = 0.0, 0
            runtime.ego_motion._clock = time.monotonic
            runtime.ego_motion.invalidate()

    def station_scan(self, extra=()):
        # Parked with the back to the station wall (test_station_mode.PARKED).
        from test_hallway_geometry import world_scan
        from test_station_mode import PARKED
        scan = world_scan(list(PARKED) + list(extra))
        stamp_ns = time.time_ns()
        return types.SimpleNamespace(
            ranges=scan["ranges"], angle_min=scan["angle_min"],
            angle_increment=scan["angle_increment"], range_min=0.1, range_max=8.0,
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)))

    def path_after(self, node, scan, repeats=4):
        for _ in range(repeats):
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
            node.scan_callback(scan)
            time.sleep(0.01)
        return node.build_status_packets()[0].split("|", 1)[1]

    def test_a_station_step_takes_the_station_walls_out_of_every_lidar_hold(self):
        # 2026-11-14: while the executor says a station step is running, the wall the
        # robot is parked against holds neither the turn sweep nor anything else.
        runtime = self.runtime
        node = runtime.LidarDistanceReader(None, None)
        runtime.ble_connected.set()
        try:
            runtime.ble_notify_handler("[RUNNING]")
            self.assertIn("T=O", self.path_after(node, self.station_scan()))   # ordinary rules
            while not runtime.ble_recv_queue.empty():
                runtime.ble_recv_queue.get_nowait()
            with self.assertLogs(runtime.logger, level="INFO") as logs:
                runtime.ble_notify_handler("[LEG:OF:1/15:S:5]")
                runtime.ble_notify_handler("[LEG:OF:1/15:S:5]")   # the 2 s repeat
            self.assertEqual(sum("Route step: Outbound step 2 of 15" in line for line in logs.output), 1)
            self.assertTrue(runtime.ble_recv_queue.empty())      # kept out of the GUI log
            self.assertEqual(self.path_after(node, self.station_scan()), "F=C|B=C|T=C|R=C")
            self.assertIn("STATION_WALLS_IGNORED", node._active_zones())
            # A bin in front of the robot at the station still stops it.
            from test_station_mode import box
            self.assertIn("F=O", self.path_after(node, self.station_scan(box(70.0, 0.0))))
            self.assertEqual(self.path_after(node, self.station_scan()), "F=C|B=C|T=C|R=C")
            # An ordinary step, the end of the route, a controller restart and a
            # lost link each put the ordinary rules back.
            for ending in ("[LEG:OF:2/15:L:0]", "[LEG:0]", "[MCU READY]"):
                with self.subTest(ending=ending):
                    runtime.ble_notify_handler("[RUNNING]")
                    runtime.ble_notify_handler("[LEG:OF:1/15:S:5]")
                    self.assertEqual(self.path_after(node, self.station_scan()), "F=C|B=C|T=C|R=C")
                    runtime.ble_notify_handler(ending)
                    self.assertIn("T=O", self.path_after(node, self.station_scan()))
            runtime.ble_notify_handler("[RUNNING]")
            runtime.ble_notify_handler("[LEG:OF:1/15:S:5]")
            runtime.ble_connected.clear()
            self.assertIn("T=O", self.path_after(node, self.station_scan()))
            runtime.ble_connected.set()
            # Outside a route the notice means nothing.
            runtime.ble_notify_handler("[IDLE]")
            runtime.ble_notify_handler("[LEG:OF:1/15:S:5]")
            self.assertIn("T=O", self.path_after(node, self.station_scan()))
        finally:
            runtime.ble_connected.clear()
            runtime.station_mode.invalidate()
            runtime.publish_robot_state("UNKNOWN")

    def test_a_station_notice_that_stops_arriving_expires(self):
        runtime = self.runtime
        node = runtime.LidarDistanceReader(None, None)
        runtime.ble_connected.set()
        try:
            runtime.ble_notify_handler("[RETURNING]")
            runtime.ble_notify_handler("[LEG:RF:13/15:S:3]")
            self.assertEqual(self.path_after(node, self.station_scan()), "F=C|B=C|T=C|R=C")
            leg = runtime.station_mode._leg
            runtime.station_mode._leg = type(leg)(leg.route, leg.reverse, leg.step, leg.count, leg.op,
                                                  leg.flags, leg.received_at - 4.0)
            self.assertIn("T=O", self.path_after(node, self.station_scan()))
        finally:
            runtime.ble_connected.clear()
            runtime.station_mode.invalidate()
            runtime.publish_robot_state("UNKNOWN")

    def test_reversing_is_a_route_state_and_its_notices_are_logged(self):
        runtime = self.runtime
        with self.assertLogs(runtime.logger, level="INFO") as logs:
            runtime.ble_notify_handler("[REVERSING]")
            runtime.ble_notify_handler("[ROUTE REVERSE:4/15]")
            runtime.ble_notify_handler("[REVERSE COMPLETE]")
        self.assertEqual(runtime._robot_state, "REVERSING")
        self.assertTrue(any("Executor state: REVERSING" in line for line in logs.output))
        self.assertTrue(any("[ROUTE REVERSE:4/15]" in line for line in logs.output))
        self.assertTrue(any("[REVERSE COMPLETE]" in line for line in logs.output))
        runtime.publish_robot_state("UNKNOWN")

    def ready_controller(self, runtime, *, stopped=False, resume=False, reverse=False):
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[IDLE]")
        runtime.ble_notify_handler(
            f"[OP STATUS:1:ESTOP={int(stopped)}:SONAR=1:RESUME={int(resume)}:REV={int(reverse)}]")

    def test_the_phone_uses_the_monitors_own_gate_and_gets_the_controllers_answer(self):
        # 2026-11-14: a phone request goes through request_operator_action's gate.
        import cloud_control
        from test_cloud_control import FakeManager, request
        runtime = self.runtime
        relay = cloud_control.OperatorRelay(runtime.cloud_request_operator_action,
                                            runtime.operator_control.outcome,
                                            runtime.cloud_set_read_only)
        now_ms = int(time.time() * 1000)

        def fresh(action, request_id):
            command = request(action, request_id)
            command["requestedAt"] = now_ms - 500
            return FakeManager(command)
        try:
            # Release without a confirmed stop: the gate refuses, nothing is queued.
            self.ready_controller(runtime)
            manager = fresh("RELEASE", "1" * 32)
            relay.poll(manager, "garby", manager.command, now_ms)
            self.assertEqual(manager.command["status"], "failed")
            self.assertIsNone(runtime.operator_control._pending)
            # A stop is applied locally at once, then confirmed by the executor's ACK.
            manager = fresh("ESTOP", "2" * 32)
            with self.assertLogs(runtime.logger, level="WARNING") as logs:
                relay.poll(manager, "garby", manager.command, now_ms)
            self.assertTrue(runtime.operator_control.blocks_motion())
            self.assertIn("from the phone", logs.output[0])
            self.assertEqual(manager.command["status"], "claimed")
            packet = runtime.operator_control.next_packet(True)
            runtime.operator_control.mark_sent(packet)
            request_id = packet[4:-1].split(":")[0]
            runtime.ble_notify_handler(f"[OP ACK:{request_id}:ESTOP]")
            relay.poll(manager, "garby", manager.command, now_ms + 1000)
            self.assertEqual(manager.command["status"], "accepted")
            # Reverse with a route record: queued, refused by the executor, reported.
            self.ready_controller(runtime, stopped=True, resume=True, reverse=True)
            manager = fresh("REVERSE", "3" * 32)
            relay.poll(manager, "garby", manager.command, now_ms)
            packet = runtime.operator_control.next_packet(True)
            self.assertTrue(packet.endswith(":REVERSE]"))
            runtime.operator_control.mark_sent(packet)
            runtime.ble_notify_handler(f"[OP FAILED:{packet[4:-1].split(':')[0]}:NO_ROUTE]")
            relay.poll(manager, "garby", manager.command, now_ms + 1000)
            self.assertEqual((manager.command["status"], manager.command["reason"]),
                             ("failed", "NO_ROUTE"))
            self.assertTrue(runtime.operator_control.blocks_motion())
            # Read-only from the phone follows the Pi's own permission.
            manager = fresh("FRONT_READONLY_ON", "4" * 32)
            relay.poll(manager, "garby", manager.command, now_ms)
            self.assertTrue(runtime.front_disabled.is_set())
            self.assertEqual(manager.command["status"], "accepted")
            with patch.object(runtime, "ALLOW_RUNTIME_SAFETY_DISABLE", False):
                manager = fresh("BACK_READONLY_ON", "5" * 32)
                relay.poll(manager, "garby", manager.command, now_ms)
            self.assertFalse(runtime.back_disabled.is_set())
            self.assertEqual((manager.command["status"], manager.command["reason"]),
                             ("failed", "not_permitted"))
            # Home uses this permission to offer Continue. It appears only when
            # the stopped executor reports a resumable route.
            self.ready_controller(runtime, stopped=True)
            self.assertFalse(runtime.build_operator_mirror()["canContinue"])
            manager = fresh("CONTINUE", "6" * 32)
            relay.poll(manager, "garby", manager.command, now_ms)
            self.assertEqual(manager.command["status"], "failed")
            self.assertTrue(runtime.operator_control.blocks_motion())
            self.ready_controller(runtime, stopped=True, resume=True, reverse=True)
            mirror = runtime.build_operator_mirror()
            self.assertTrue(mirror["emergencyStopped"] and mirror["canContinue"])
            manager = fresh("CONTINUE", "7" * 32)
            relay.poll(manager, "garby", manager.command, now_ms)
            packet = runtime.operator_control.next_packet(True)
            self.assertTrue(packet.endswith(":CONTINUE]"))
            self.assertTrue(runtime.operator_control.can_send(packet, True))
            runtime.operator_control.mark_sent(packet)
            relay.poll(manager, "garby", manager.command, now_ms + 1000)
            self.assertEqual(manager.command["status"], "claimed")
            self.assertTrue(runtime.operator_control.blocks_motion())
            request_id = packet[4:-1].split(":")[0]
            runtime.ble_notify_handler(f"[OP ACK:{request_id}:CONTINUE]")
            relay.poll(manager, "garby", manager.command, now_ms + 2000)
            self.assertEqual(manager.command["status"], "accepted")
            self.assertFalse(runtime.operator_control.blocks_motion())
        finally:
            runtime.front_disabled.clear()
            runtime.ble_connected.clear()
            runtime.publish_robot_state("UNKNOWN")

    def test_every_phone_developer_action_runs_the_developer_windows_own_functions(self):
        # 2026-11-18: four of these called functions that did not exist. The poll raised after
        # the claim, so RunStart and every remote-drive request from the phone did nothing
        # and ended "unconfirmed".
        import cloud_control
        import developer_support
        from test_cloud_control import FakeManager, request
        runtime = self.runtime
        relay = cloud_control.OperatorRelay(runtime.cloud_request_operator_action,
                                            runtime.operator_control.outcome,
                                            runtime.cloud_set_read_only,
                                            dev_action=runtime.cloud_developer_action)
        now_ms = int(time.time() * 1000)
        ids = iter(f"{number:032x}" for number in range(1, 100))

        def phone(action, **extra):
            command = request(action, next(ids), **extra)
            command["requestedAt"] = now_ms - 500
            manager = FakeManager(command)
            relay.poll(manager, "garby", manager.command, now_ms)
            return manager.command["status"], manager.command.get("reason", "")

        def pending_packet():
            return runtime.developer_tests._pending["packet"]
        tests = runtime.developer_tests
        try:
            self.ready_controller(runtime)
            runtime.ble_notify_handler("[TEST READY:1]")
            # Bench tests carry the phone's sensor selection; turns need the gyro.
            self.assertEqual(phone("DEV_TEST_L", sensors=5),
                             ("failed", "Turns need the gyro (MPU) ticked."))
            self.assertEqual(phone("DEV_TEST_F", sensors=1), ("accepted", ""))
            self.assertTrue(pending_packet().endswith(":F:400:1]"))
            self.assertEqual(phone("DEV_TEST_B"), ("failed", "The last test is still finishing."))
            self.assertEqual(phone("DEV_CANCEL"), ("accepted", ""))
            self.assertFalse(tests.busy())
            self.assertIn("from the phone", runtime.build_operator_mirror()["developerMessage"])
            self.assertEqual(phone("DEV_CANCEL"), ("failed", "No test is running."))
            self.assertEqual(phone("DEV_TEST_M1", sensors=9), ("failed", "invalid_request"))
            # The robot's readiness lapses with a cancel: the refusal says why.
            status, reason = phone("DEV_TEST_M2", sensors=0)
            self.assertEqual(status, "failed")
            self.assertIn("ready", reason)
            runtime.ble_notify_handler("[TEST READY:1]")
            self.assertEqual(phone("DEV_TEST_M2", sensors=0), ("accepted", ""))
            self.assertTrue(pending_packet().endswith(":2:100:0]"))
            phone("DEV_CANCEL")
            # Remote drive from the phone is a nudge the Pi times itself.
            runtime.ble_notify_handler("[TEST READY:1]")
            self.assertEqual(phone("DEV_HOLD_W", fast=True), ("accepted", ""))
            self.assertTrue(pending_packet().endswith(":W:4702:0]"))
            self.assertEqual(tests._pending["pulse_s"], developer_support.PHONE_NUDGE_S)
            self.assertEqual(phone("DEV_HOLD_STOP"), ("accepted", ""))
            self.assertFalse(tests.busy())  # let go before it was sent: nothing moved
            runtime.ble_notify_handler("[TEST READY:1]")
            self.assertEqual(phone("DEV_HOLD_A", fast="yes"), ("accepted", ""))
            self.assertTrue(pending_packet().endswith(":A:2351:0]"))  # only true is Fast
            phone("DEV_HOLD_STOP")
            # RunStart: only what the robot reports saved, from where it stands.
            runtime.ble_notify_handler("[TEST READY:1]")
            self.assertEqual(phone("DEV_RUN_CONTINUE"),
                             ("failed", "The robot has not reported its saved list yet."))
            runtime.ble_notify_handler("[RUN SAVED:0]")
            self.assertEqual(phone("DEV_RUN_UNDO"), ("failed", "No saved RunStart list."))
            self.assertEqual(phone("DEV_RUN_CLEAR"),
                             ("failed", "No saved RunStart list to discard."))
            runtime.ble_notify_handler("[RUN SAVED:555:1:420:2351:4800:F4000,L980]")
            self.assertEqual(runtime.build_operator_mirror()["developerRun"]["place"], "partway")
            # Start run is locked while a list stands part-way, as the window's rows are.
            self.assertEqual(phone("DEV_RUN_START", program="F10", speed=2351, accel=4800),
                             ("failed", "A list stands part-way. Continue run, Reverse to start "
                                        "or Discard saved first."))
            self.assertEqual(phone("DEV_RUN_CONTINUE"), ("accepted", ""))
            self.assertTrue(pending_packet().endswith(":C:555]"))
            self.assertEqual(phone("DEV_RUN_CLEAR"), ("failed", "The list is moving. Stop it first."))
            self.assertEqual(phone("DEV_CANCEL"), ("accepted", ""))
            self.assertIn("Continue run or Reverse to start",
                          runtime.build_operator_mirror()["developerRun"]["message"])
            runtime.ble_notify_handler("[RUN SAVED:555:1:980:2351:4800:F4000,L980]")
            self.assertEqual(phone("DEV_RUN_CONTINUE"),
                             ("failed", "The list already finished; nothing to continue."))
            # Start run: the phone's rows, max speed and acceleration, checked as the window's.
            runtime.ble_notify_handler("[TEST READY:1]")
            for program in (None, "", "F0", "X10", "F10,,L2", "F1234567", 5):
                self.assertEqual(phone("DEV_RUN_START", program=program, speed=2351, accel=4800),
                                 ("failed", "The step list is not valid."), program)
            status, reason = phone("DEV_RUN_START", program="F10", speed=10001, accel=4800)
            self.assertEqual(status, "failed")
            self.assertIn("Max speed", reason)
            status, reason = phone("DEV_RUN_START", program="F10", speed=2351, accel=99)
            self.assertIn("Acceleration", reason)
            status, reason = phone("DEV_RUN_START", program="F10", speed=2351.5, accel=4800)
            self.assertIn("Max speed", reason)
            status, reason = phone("DEV_RUN_START", program=",".join(["F10"] * 21), speed=2351,
                                   accel=4800)
            self.assertEqual(status, "failed")
            self.assertEqual(phone("DEV_RUN_START", program="F10,L980,C650000", speed=10000,
                                   accel=8500), ("accepted", ""))
            self.assertTrue(pending_packet().endswith(":P:10000:8500:F10,L980,C650000]"))
            self.assertEqual(phone("DEV_RUN_START", program="F10", speed=2351, accel=4800),
                             ("failed", "A test or list is still running."))
            self.assertEqual(phone("DEV_CANCEL"), ("accepted", ""))
            # After an emergency stop, Reverse releases it first, as the window's button does.
            self.ready_controller(runtime, stopped=True)
            runtime.ble_notify_handler("[TEST READY:1]")
            self.assertEqual(phone("DEV_RUN_UNDO"), ("accepted", ""))
            self.assertTrue(runtime.operator_control.next_packet(True).endswith(":RELEASE]"))
            self.assertTrue(runtime.build_operator_mirror()["developerRun"]["waitingRelease"])
            self.assertEqual(phone("DEV_CANCEL"), ("accepted", ""))
            self.assertFalse(runtime.build_operator_mirror()["developerRun"]["waitingRelease"])
            self.assertEqual(phone("DEV_RUN_CLEAR"), ("accepted", ""))
            self.assertEqual(tests.next_packet(True, False), "[RUN CLEAR:555]")
        finally:
            runtime.ble_connected.clear()
            runtime.publish_robot_state("UNKNOWN")

    def test_the_phone_mirror_and_map_frame_come_from_the_current_scan_only(self):
        import base64, struct
        from test_scene_objects import clear_world
        runtime = self.runtime
        world = clear_world()
        world.add_person(300.0, 0.0, 0.0, 0.0, radius=20.0)
        node = runtime.LidarDistanceReader(None, None)
        self.assertIsNone(node.cloud_map_frame(1))                 # no scan yet
        for _ in range(4):
            node.scan_callback(self.hallway_scan(world))
            node.build_status_packets()
            time.sleep(0.02)
        frame = node.cloud_map_frame(9)
        self.assertEqual((frame["v"], frame["seq"], frame["p"]), (1, 9, "F=W|B=C|T=C|R=C"))
        self.assertEqual([marker[2] for marker in frame["m"]], [3])
        self.assertIn("OBJECT_AHEAD", frame["z"])
        distances = struct.unpack("<360H", base64.b64decode(frame["d"]))
        self.assertAlmostEqual(distances[0], 280, delta=8)          # the box ahead
        self.assertTrue(80 <= distances[90] <= 97)                  # the wall (or its pillar) on the left
        with patch.object(runtime, "_lidar_node_ref", node):
            mirror = runtime.build_operator_mirror()
        self.assertEqual((mirror["people"], mirror["objects"], mirror["supported"]), (0, 1, False))
        self.assertIsNone(mirror["emergencyStopped"])
        self.assertEqual(mirror["launcher"]["software"], runtime.PI_SOFTWARE_ID)
        self.assertEqual(mirror["launcher"]["boards"], runtime.startup.firmware())
        # A scan the path logic calls stale is not published as a map either.
        node._last_scan_time -= 2.0
        self.assertIsNone(node.cloud_map_frame(10))
        with patch.object(runtime, "_lidar_node_ref", node):
            self.assertEqual(runtime.build_operator_mirror()["objects"], 0)

    def test_the_phone_gets_the_real_length_of_every_route_step(self):
        sketch = Path(__file__).resolve().parents[2] / "MAIN_EXECUTOR_CODE"
        route = (sketch / "pointsRun.ino").read_text(encoding="utf-8")
        limits = {"LEAVING_MAX_STEPS": route, "PARK_BACK_STEPS": (sketch / "HeadingControl.h").read_text(encoding="utf-8")}
        for name in ("OUTBOUND_ROUTE", "RETURN_ROUTE"):
            rows = re.findall(r"\{RouteOp::(\w+), (\w+)", route.split(name + "[] = {")[1].split("};")[0])
            lengths = []
            for op, amount in rows:
                if not amount.isdigit():
                    name = amount.replace("PARK_BACK_STEPS", "PARK_BACK_MAX_STEPS")
                    amount = re.search(name + r" = (\d+)", limits[amount]).group(1)
                lengths.append(0 if op.startswith("TURN") else round(int(amount) / 147))
            self.assertEqual(lengths, self.runtime.trip_progress.STEPS_CM)
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[RUNNING]")
        runtime.ble_notify_handler("[LEG:OF:2/5:H:0]")
        self.assertEqual(runtime.build_operator_mirror()["trip"]["stepsCm"], [56, 0, 4184, 0, 82])

    def test_trip_position_is_bound_to_the_current_route_and_leg(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[RUNNING]")
        runtime.ble_notify_handler("[LEG:OF:2/5:H:0]")
        self.assertEqual(runtime.build_operator_mirror()["trip"],
                         {"direction": "OF", "step": 2, "count": 5, "op": "H", "current": True,
                          "stepsCm": runtime.trip_progress.STEPS_CM})
        runtime.ble_notify_handler("[TRIP:OF:2:465]")
        sample = runtime.build_operator_mirror()["trip"]
        self.assertEqual(sample["position"], 465)
        self.assertGreater(sample["reportedAt"], 0)
        for invalid in ("[TRIP:RF:2:555]", "[TRIP:OF:1:555]", "[TRIP:OF:2:1000]",
                        "[TRIP:OF:2:-1]", "[TRIP:OF:2:15.5]"):
            runtime.ble_notify_handler(invalid)
            self.assertEqual(runtime.build_operator_mirror()["trip"], sample)
        runtime.ble_notify_handler("[LEG:OF:3/5:L:0]")
        self.assertEqual(runtime.build_operator_mirror()["trip"], {**sample, "current": False})
        runtime.ble_notify_handler("[TRIP:OF:2:975]")
        self.assertEqual(runtime.build_operator_mirror()["trip"], {**sample, "current": False})
        runtime.ble_notify_handler("[TRIP:OF:3:981]")
        turn = runtime.build_operator_mirror()["trip"]
        self.assertEqual(turn["op"], "L")
        self.assertEqual(turn["position"], 981)
        self.assertTrue(turn["current"])

    def test_trip_retains_its_own_time_through_a_hold_and_clears_on_arrival(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[RETURNING]")
        runtime.ble_notify_handler("[LEG:RF:4/5:K:1]")
        runtime.ble_notify_handler("[TRIP:RF:4:991]")
        sample = runtime.build_operator_mirror()["trip"]
        runtime.ble_notify_handler("[MOTION:STOP:BACK]")
        self.assertEqual(runtime.build_operator_mirror()["trip"], sample)
        runtime.ble_notify_handler("[LEG:0]")
        runtime.ble_notify_handler("[IDLE]")
        stopped = runtime.build_operator_mirror()
        self.assertEqual(stopped["trip"], {**sample, "current": False})
        self.assertEqual(stopped["route"]["place"], "IN_TRANSIT")
        runtime.ble_notify_handler("[RETURN COMPLETE]")
        parked = runtime.build_operator_mirror()
        self.assertNotIn("trip", parked)
        self.assertEqual(parked["route"]["place"], "POINT_A")

    def test_a_new_trip_or_executor_restart_clears_the_previous_sample(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[RUNNING]")
        runtime.ble_notify_handler("[LEG:OF:2/5:H:0]")
        runtime.ble_notify_handler("[TRIP:OF:2:465]")
        runtime.ble_connected.clear()
        runtime.publish_robot_state("UNKNOWN")
        self.assertFalse(runtime.build_operator_mirror()["trip"]["current"])
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[REVERSING]")
        runtime.ble_notify_handler("[LEG:OB:2/5:H:0]")
        self.assertNotIn("position", runtime.build_operator_mirror()["trip"])
        runtime.ble_notify_handler("[TRIP:OB:2:401]")
        self.assertEqual(runtime.build_operator_mirror()["trip"]["position"], 401)
        runtime.ble_notify_handler("[MCU READY]")
        self.assertNotIn("trip", runtime.build_operator_mirror())

    def test_the_phone_control_loop_polls_mirrors_and_publishes_only_under_a_lease(self):
        from test_scene_objects import clear_world
        runtime = self.runtime
        node = runtime.LidarDistanceReader(None, None)
        node.scan_callback(self.hallway_scan(clear_world()))

        class Cloud:
            def __init__(self):
                self.commands = {}
                self.mirrors, self.frames, self.reads = [], [], 0
            def cloud_health(self): return {"state": "Online", "online": True}
            def get_commands(self, device_id):
                self.reads += 1
                return self.commands
            def update_operator_mirror(self, device_id, mirror): self.mirrors.append(mirror)
            def update_map_frame(self, device_id, frame): self.frames.append(frame)
        cloud = Cloud()
        stop = threading.Event()

        def run(seconds):
            stop.clear()
            worker = threading.Thread(target=runtime.firebase_control_loop, args=(stop,))
            with patch.object(runtime, "firebase", cloud), \
                    patch.object(runtime, "_lidar_node_ref", node):
                worker.start()
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    stamp = self.hallway_scan(clear_world())
                    node.scan_callback(stamp)
                    time.sleep(0.1)
                stop.set()
                worker.join(3)
            self.assertFalse(worker.is_alive())
        run(0.7)
        self.assertGreaterEqual(cloud.reads, 1)
        self.assertEqual(len(cloud.mirrors), 1)          # unchanged status is not rewritten
        self.assertEqual(cloud.frames, [])               # nobody is watching the map
        status_file = Path(runtime._test_operator_state.name) / "bridge-status.json"
        self.assertEqual(Path(runtime.STATUS_FILE), status_file)   # never the robot's own file
        self.assertIn('"robotState"', status_file.read_text())
        cloud.commands = {"map": {"leaseAt": int(time.time() * 1000)}}
        run(1.4)
        self.assertGreaterEqual(len(cloud.frames), 1)
        self.assertLessEqual(len(cloud.frames), 4)       # at most two a second
        cloud.commands = {"map": {"leaseAt": int(time.time() * 1000) - 60_000}}
        published = len(cloud.frames)
        run(1.2)
        self.assertLessEqual(len(cloud.frames) - published, 1)   # the lease ran out

    def test_part_reports_reach_the_phone_mirror_and_a_missing_lidar_is_named(self):
        # Owner, 2026-11-19: the app reports what is missing (Activity tab general status).
        runtime = self.runtime
        runtime.lidar_healthy.clear()
        runtime.lidar_driver_status.set("searching", "Looking for the LiDAR")
        runtime.ble_connected.set()
        self.addCleanup(runtime.ble_connected.clear)
        runtime.ble_notify_handler("[PARTS SIM=X MOT=1 LOAD=0]")
        runtime.ble_notify_handler("[TEST DATA:M=1:Y=5:W=0:H=0]")
        parts = runtime.build_operator_mirror()["parts"]
        self.assertEqual(parts["pi"]["lidar"]["state"], "fault")
        self.assertIn("no restart needed", parts["pi"]["lidar"]["detail"])
        self.assertEqual({name: value["state"] for name, value in parts["mcu"].items()},
                         {"link": "ok", "sim": "fault", "mpu": "ok", "motors": "ok",
                          "loadCell": "fault"})
        runtime.ble_connected.clear()
        self.assertEqual(runtime.build_operator_mirror()["parts"]["mcu"]["sim"]["state"], "unknown")

    def test_front_range_reports_reach_the_phone_and_expire_independently_of_lidar(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        node = runtime.LidarDistanceReader(None, None)
        with patch.object(runtime.time, "monotonic", return_value=100.0):
            self.assertNotIn("frontRangeState", runtime.build_operator_mirror())
            runtime.ble_notify_handler("[TOF:1:R:L:-1,0,500,725,600,0,-1]")
            mirror = runtime.build_operator_mirror()
            self.assertEqual(mirror["frontRangeState"], "ready")
            self.assertFalse(mirror["canContinue"])
            self.assertIsNone(mirror["emergencyStopped"])
            self.assertIsNone(node.cloud_map_frame(1))
            node.scan_callback(self.scan())
            self.assertEqual(node.cloud_map_frame(2)["frontRange"],
                             {"state": "ready", "nudge": "left", "ageMs": 0,
                              "frontCm": runtime.CHASSIS.front_cm, "mm": [-1, 0, 500, 725, 600, 0, -1]})
            runtime.ble_notify_handler("[TOF:1:F:-:0,0,0,0,0,0,0]")
            self.assertEqual(runtime.build_operator_mirror()["frontRangeState"], "ready")
            runtime.ble_notify_handler("[TOF:2:R:L:----001A--1E1F201J1O--0000----]")
            profile = [-1, -1, 0, 460, -1, 500, 510, 720, 550, 600, -1, 0, 0, -1, -1]
            self.assertEqual(node.cloud_map_frame(3)["frontRange"],
                             {"state": "ready", "nudge": "left", "ageMs": 0,
                              "frontCm": runtime.CHASSIS.front_cm, "p": profile,
                              "mm": [-1, 0, 500, 720, 600, 0, -1]})
            valid_report = runtime.current_front_range()
            for fields in ("B5" + "--" * 14, "-0" + "--" * 14, "00" * 16, "a0" + "--" * 14):
                runtime.ble_notify_handler(f"[TOF:2:R:-:{fields}]")
            runtime.ble_notify_handler(f"[TOF:2:F:-:{'00' * 15}]")
            self.assertEqual(runtime.current_front_range(), valid_report)
        with patch.object(runtime.time, "monotonic", return_value=102.0):
            self.assertNotIn("frontRangeState", runtime.build_operator_mirror())
            for code, state in (("F", "fault"), ("O", "off")):
                runtime.ble_notify_handler(f"[TOF:1:{code}:-:-1,-1,-1,-1,-1,-1,-1]")
                self.assertEqual(runtime.build_operator_mirror()["frontRangeState"], state)
            runtime.ble_connected.clear()
            self.assertNotIn("frontRangeState", runtime.build_operator_mirror())

    def test_the_look_map_reaches_the_phone_map_while_fresh(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        node = runtime.LidarDistanceReader(None, None)
        report = "[TOF:2:R:-:" + "--" * 15 + "]"
        mapped = [[49, 44, 1], [60, -48, 0]]
        with patch.object(runtime.time, "monotonic", return_value=100.0):
            with self.assertNoLogs("combined_app", level="INFO"):
                runtime.ble_notify_handler(report)
                runtime.ble_notify_handler("[TOFM:1:49,44p;60,-48]")
                runtime.ble_notify_handler("[TOFM:1:49;44]")  # damaged: the last map stays
            self.assertEqual(runtime.current_front_range()["o"], mapped)
            node.scan_callback(self.scan())
            self.assertEqual(node.cloud_map_frame(1)["frontRange"]["o"], mapped)
            runtime.ble_notify_handler("[TOFM:1:]")
            self.assertNotIn("o", runtime.current_front_range())
            runtime.ble_notify_handler("[TOFM:1:49,44p]")
        with patch.object(runtime.time, "monotonic", return_value=101.7):
            runtime.ble_notify_handler(report)
            self.assertNotIn("o", runtime.current_front_range())  # the map is 1.7 s old
            runtime.ble_notify_handler("[TOFM:1:49,44p]")
            runtime.ble_notify_handler("[MCU READY]")
            runtime.ble_notify_handler(report)
            self.assertNotIn("o", runtime.current_front_range())

    def test_the_phone_shows_a_motion_hold_once_it_has_lasted(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime._robot_state = "OUTBOUND"
        with patch.object(runtime.time, "monotonic", return_value=200.0):
            runtime.ble_notify_handler("[MOTION:LOCAL_LOOK]")
            self.assertEqual(runtime.build_operator_mirror()["motionHold"], "")
        with patch.object(runtime.time, "monotonic", return_value=201.0):
            self.assertEqual(runtime.build_operator_mirror()["motionHold"],
                             "Looking closely at a low object ahead (front distance)")
            runtime.ble_notify_handler("[MOTION:LOCAL_MOVING]")
            self.assertIn("Looking closely", runtime.build_operator_mirror()["motionHold"])
        with patch.object(runtime.time, "monotonic", return_value=202.0):
            self.assertEqual(runtime.build_operator_mirror()["motionHold"],
                             "Something low is moving near the path (front distance)")

    def test_optical_session_and_dropout_logs_are_distinguishable(self):
        with self.assertLogs("combined_app", level="INFO") as logs:
            for line in ("[TOF MAP:START]", "[TOF MAP:EXPIRED]", "[TOF LOST:TIMEOUT]", "[TOF READY]"):
                self.runtime.ble_notify_handler(line)
        self.assertEqual(logs.output, [
            "INFO:combined_app:[TOF MAP:START]",
            "INFO:combined_app:[TOF MAP:EXPIRED]",
            "WARNING:combined_app:[TOF LOST:TIMEOUT]",
            "INFO:combined_app:[TOF READY]",
        ])

    def test_developer_sweep_runs_only_while_the_confirmed_stop_holds_garby_idle(self):
        # Owner, 2026-12-03: "Release stop means garby were ready to run".
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[IDLE]")
        self.assertFalse(runtime._front_range_map_allowed())
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=1:SONAR=0]")
        self.assertFalse(runtime._front_range_map_allowed())                     # ToF + servo off
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=1:SONAR=1]")
        self.assertTrue(runtime._front_range_map_allowed())
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=0:SONAR=1]")
        self.assertFalse(runtime._front_range_map_allowed())                     # released: ready to run
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=1:SONAR=1]")
        runtime.ble_notify_handler("[RUNNING]")
        self.assertFalse(runtime._front_range_map_allowed())

    def test_developer_sweep_runs_through_the_cloud_loop_without_a_lidar_node(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[IDLE]")
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=1:SONAR=1]")
        lease = {"id": "0123abcd", "by": "operator", "expiresAt": int(time.time() * 1000) + 3500}
        manager = Mock()
        manager.get_commands.return_value = {"frontRangeMap": lease}
        manager.cloud_health.return_value = {"state": "Online", "online": True}

        class TwoPasses:
            count = 0
            def is_set(self):
                return self.count >= 2
            def wait(self, _):
                self.count += 1
                if self.count == 1:
                    runtime.ble_notify_handler("[TR:0123abcd:8:725]")
                    runtime.ble_notify_handler("[TR:0123abcd:p:510]")

        with patch.object(runtime, "firebase", manager), patch.object(runtime, "_lidar_node_ref", None), \
                patch.object(runtime.network_time, "held", return_value=False):
            runtime.firebase_control_loop(TwoPasses())

        command, deadline = runtime.ble_send_queue.get_entry_nowait()
        self.assertEqual(command, "[TM:0123abcd]")
        self.assertIsNotNone(deadline)
        manager.update_front_range_map.assert_called_once()
        device, frame = manager.update_front_range_map.call_args.args
        self.assertEqual(device, runtime.RESET_DEVICE_ID)
        self.assertEqual((frame["id"], frame["bin"], frame["p"]), ("0123abcd", 8, [[8, 725, 0]]))
        self.assertEqual(frame["profile"]["bin"], 17)
        self.assertEqual([row[:2] for row in frame["profile"]["p"]], [[16, 725], [17, 510]])
        manager.update_map_frame.assert_not_called()
        self.assertNotIn("frontRangeState", runtime.build_operator_mirror())

    def test_the_log_reaches_the_phone_only_while_its_logs_tab_holds_a_lease(self):
        runtime = self.runtime
        buffer = runtime.log_support.WindowLogHandler()
        for index in range(3):
            buffer.emit(logging.LogRecord("combined_app", logging.WARNING, __file__, 1,
                                          "LiDAR not found %d", (index,), None))

        class Cloud:
            def __init__(self):
                self.commands, self.logs = {}, []
            def cloud_health(self): return {"state": "Online", "online": True}
            def get_commands(self, device_id): return self.commands
            def update_operator_mirror(self, device_id, mirror): pass
            def update_map_frame(self, device_id, frame): pass
            def update_logs(self, device_id, paths): self.logs.append(paths)
        cloud = Cloud()

        def run(seconds):
            stop = threading.Event()
            worker = threading.Thread(target=runtime.firebase_control_loop, args=(stop,))
            with patch.object(runtime, "firebase", cloud), patch.object(runtime, "_log_buffer", buffer):
                worker.start()
                time.sleep(seconds)
                stop.set()
                worker.join(3)
            self.assertFalse(worker.is_alive())
        run(0.6)
        self.assertEqual(cloud.logs, [])                         # nobody is reading
        cloud.commands = {"logs": {"leaseAt": int(time.time() * 1000)}}
        run(0.6)
        self.assertEqual(len(cloud.logs), 1)
        written = {path: value for path, value in cloud.logs[0].items() if value}
        self.assertEqual(sorted(written), ["lines/1", "lines/2", "lines/3", "updatedAt"])
        self.assertEqual(written["lines/3"]["level"], "W")
        self.assertIn("[WARNING] LiDAR not found 2", written["lines/3"]["text"])

    def test_drive_lines_feed_the_prediction_and_stay_out_of_the_gui_log(self):
        runtime = self.runtime
        while not runtime.ble_recv_queue.empty():
            runtime.ble_recv_queue.get_nowait()
        runtime.ble_notify_handler("[DRIVE:F:71]")
        # Kept as floor speed (2026-11-21): 71 at the executor's 78.4 steps/cm is 37.8 cm/s.
        self.assertEqual(runtime.ego_motion.snapshot().mode, "F")
        self.assertAlmostEqual(runtime.ego_motion.snapshot().speed_cm_s, 71.0 * 78.36 / 147.0,
                               delta=0.05)
        self.assertTrue(runtime.ble_recv_queue.empty())
        runtime.ble_notify_handler("[DRIVE:bogus]")
        self.assertEqual(runtime.ego_motion.snapshot().mode, "F")
        runtime.ble_notify_handler("[MCU READY]")
        self.assertIsNone(runtime.ego_motion.snapshot().mode)
        with self.assertLogs(runtime.logger, level="WARNING"):
            runtime.ble_notify_handler("[SONAR:SILENT]")

    def test_headless_scan_skips_display_but_retains_path_decisions(self):
        node = self.runtime.LidarDistanceReader(None, None)
        node.scan_callback(self.scan())
        self.assertIn("F=C|B=C", node.build_status_packets()[0])
        blocked = self.scan(); blocked.ranges[180] = .45
        node.scan_callback(blocked)
        self.assertIn("F=O", node.build_status_packets()[0])

    def test_gui_frame_contains_circular_detail_from_current_acquisition(self):
        frames = queue.Queue(maxsize=5)
        node = self.runtime.LidarDistanceReader(None, frames)
        scan = self.scan([1.0 + index / 360.0 for index in range(360)])
        node.scan_callback(scan)
        frame = frames.get_nowait()
        self.assertEqual(len(frame), 7, "GUI needs scan points and independent acquisition time")
        snapshot = frame[5]
        self.assertGreater(len(snapshot.points_m), 8)
        self.assertLessEqual(len(snapshot.points_m), 360)
        self.assertEqual(snapshot.acquired_at, node._last_scan_time)
        self.assertEqual(snapshot.yaw_offset_deg, self.runtime.LIDAR_YAW_OFFSET_DEG)
        self.assertEqual(frame[6], snapshot.acquired_at)

    def test_headless_does_not_build_map_and_display_build_runs_outside_safety_lock(self):
        headless = self.runtime.LidarDistanceReader(None, None)
        display = self.runtime.LidarDistanceReader(None, queue.Queue())
        builder = self.runtime.build_lidar_map_snapshot

        def assert_unlocked(*args, **kwargs):
            self.assertFalse(display._history_lock._is_owned())
            self.assertIn("F=C|B=C", display.build_status_packets()[0])
            return builder(*args, **kwargs)

        with patch.object(self.runtime, "build_lidar_map_snapshot", side_effect=assert_unlocked) as build:
            headless.scan_callback(self.scan())
            build.assert_not_called()
            display.scan_callback(self.scan())
            build.assert_called_once()

    def test_display_failure_does_not_change_safety_evidence(self):
        frames = queue.Queue()
        node = self.runtime.LidarDistanceReader(None, frames)
        with patch.object(self.runtime, "build_lidar_map_snapshot", side_effect=RuntimeError("display only")):
            with self.assertLogs("combined_app", level="ERROR"):
                node.scan_callback(self.scan())
        self.assertIn("F=C|B=C", node.build_status_packets()[0])
        self.assertFalse(node._lidar_is_stale())
        self.assertIsNone(frames.get_nowait()[5])

    def test_map_keeps_acquisition_age_and_rejected_scans_cannot_refresh_it(self):
        frames = queue.Queue()
        node = self.runtime.LidarDistanceReader(None, frames)
        scan = self.scan()
        with patch.object(node, "_scan_acquisition_timing", return_value=(.35, 1, 1)):
            with patch.object(self.runtime.time, "monotonic", return_value=100):
                node.scan_callback(scan)
        snapshot = frames.get_nowait()[5]
        self.assertAlmostEqual(snapshot.acquired_at, 99.65)
        with patch.object(node, "_scan_acquisition_timing", return_value=None):
            node.scan_callback(scan)
        self.assertTrue(frames.empty())
        self.assertEqual(snapshot.acquired_at, 99.65)
        self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_snapshot_keeps_its_deadline_when_evidence_expires_during_construction(self):
        node = self.runtime.LidarDistanceReader(None, None)
        now = [100.0]
        with patch.object(node, "_scan_acquisition_timing", return_value=(0, 1, 1)), \
                patch.object(self.runtime.time, "monotonic", side_effect=lambda: now[0]):
            node.scan_callback(self.scan())
            build = node._build_status_packets_locked
            def delayed_build():
                packets = build()
                now[0] += self.runtime.LIDAR_STALE_TIMEOUT_S + .01
                return packets
            with patch.object(node, "_build_status_packets_locked", side_effect=delayed_build):
                path, sides, deadline = node.build_status_packets_with_deadline()
        self.assertIn("F=C|B=C", path)
        self.assertIn("G=0", sides)
        self.assertAlmostEqual(deadline, 100.0 + self.runtime.LIDAR_STALE_TIMEOUT_S)

    def test_display_geometry_failure_keeps_acquisition_age_in_frame(self):
        frames = queue.Queue()
        node = self.runtime.LidarDistanceReader(None, frames)
        with patch.object(node, "_scan_acquisition_timing", return_value=(.35, 1, 1)), \
                patch.object(self.runtime.time, "monotonic", return_value=100), \
                patch.object(self.runtime, "build_lidar_map_snapshot", return_value=None):
            node.scan_callback(self.scan())
        frame = frames.get_nowait()
        self.assertIsNone(frame[5])
        self.assertEqual(len(frame), 7, "A missing map cannot reset summary freshness to arrival time")
        self.assertAlmostEqual(frame[6], 99.65)

    def test_map_never_reuses_previous_finite_returns_for_missing_or_invalid_scan(self):
        frames = queue.Queue()
        node = self.runtime.LidarDistanceReader(None, frames)
        # Distinct acquisitions must have distinct source stamps even on a
        # coarse/frozen host clock. Duplicate-source rejection is tested below.
        stamp = time.time_ns()
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=stamp + 2))
        node.scan_callback(self.scan(stamp_ns=stamp))
        self.assertEqual(len(frames.get_nowait()[5].points_m), 360)
        node.scan_callback(self.scan([math.inf] * 360, stamp_ns=stamp + 1))
        self.assertEqual(frames.get_nowait()[5].points_m, ())
        self.assertIn("F=C|B=C", node.build_status_packets()[0])
        invalid = self.scan(stamp_ns=stamp + 2)
        invalid.angle_increment = 0
        node.scan_callback(invalid)
        self.assertIsNone(frames.get_nowait()[5])
        self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_summary_cannot_refresh_old_distance_when_current_sector_is_missing(self):
        frames = queue.Queue(maxsize=5)
        node = self.runtime.LidarDistanceReader(None, frames)
        node.scan_callback(self.scan())
        self.assertIsNotNone(frames.get_nowait()[0]["FRONT"])
        partial = self.scan()
        for index in range(158, 203):
            partial.ranges[index] = math.nan
        node.scan_callback(partial)
        current = frames.get_nowait()
        self.assertIsNone(current[0]["FRONT"], "Missing current rays cannot relabel a historical range as fresh")
        self.assertIsNotNone(current[0]["BACK"])
        self.assertIn("F=S|B=C", node.build_status_packets()[0])

    def test_read_only_controls_bypass_selected_thresholds_without_changing_readings(self):
        self.assertTrue(self.runtime.ALLOW_RUNTIME_SAFETY_DISABLE)
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan()
        for index in (0, 45, 135, 180, 225, 315):
            scan.ranges[index] = .15
        node.scan_callback(scan)
        # Back readings never hold a forward route segment (owner, 2026-11-14).
        self.assertIn("F=O|B=C", node.build_status_packets()[0])
        self.runtime.front_disabled.set()
        self.assertIn("F=C|B=C", node.build_status_packets()[0])
        self.runtime.back_disabled.set()
        self.assertIn("F=C|B=C", node.build_status_packets()[0])
        for side in node.FRONT_GROUP | node.BACK_GROUP:
            self.assertEqual(node._quick_min(side), 15)
        self.runtime.front_disabled.clear()
        self.assertIn("F=O|B=C", node.build_status_packets()[0])
        self.runtime.front_disabled.set()
        scan = self.scan(list(scan.ranges))
        scan.ranges[90] = .15
        node.scan_callback(scan)
        self.assertIn("F=O|B=O", node.build_status_packets()[0])

    def test_group_toggles_cannot_clear_missing_or_stale_lidar(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        self.runtime.front_disabled.set()
        self.runtime.back_disabled.set()
        self.assertIn("F=S|B=S", node.build_status_packets()[0])
        scan = self.scan()
        for index in range(158, 203):
            scan.ranges[index] = math.nan
        node.scan_callback(scan)
        self.assertIn("F=S|B=C", node.build_status_packets()[0])
        node._last_scan_time = 0
        self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_manual_start_uses_end_to_end_readiness_without_sensor_values(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.place_record.set_by_operator("POINT_A")  # Go starts only from the Base
        self.assertFalse(runtime.request_manual_start()["enabled"])
        with self.assertRaises(queue.Empty):
            runtime.ble_send_queue.get_nowait()
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        self.assertTrue(runtime.manual_start.status(True)["enabled"])
        self.assertTrue(all(value is None for value in runtime.latest_sensor_readings.values()))
        runtime.front_disabled.set()
        runtime.back_disabled.set()
        runtime.operator_control.notification("[OP STATUS:1:ESTOP=0:SONAR=0]")
        self.assertIs(runtime.operator_control.status(True)["ultrasonic_enabled"], False)
        result = runtime.request_manual_start()
        self.assertTrue(result["pending"])
        packet = runtime.ble_send_queue.get_nowait()
        self.assertTrue(packet.startswith("[START:"))
        runtime.request_manual_start()
        with self.assertRaises(queue.Empty):
            runtime.ble_send_queue.get_nowait()
        runtime.ble_notify_handler(f"[START ACK:{packet[7:-1]}]")
        runtime.ble_notify_handler("[RUNNING]")
        self.assertFalse(runtime.manual_start.status(True)["pending"])
        self.assertEqual(runtime._robot_state, "OUTBOUND")

    def test_controller_reboot_and_ble_loss_cancel_manual_start_requests(self):
        for reset in ("controller", "BLE"):
            with self.subTest(reset=reset):
                runtime = load_runtime()
                runtime.ble_connected.set()
                runtime.place_record.set_by_operator("POINT_A")  # Go starts only from the Base
                runtime.ble_notify_handler("[SYSTEM READY]")
                runtime.ble_notify_handler("[IDLE]")
                runtime.request_manual_start()
                if reset == "controller":
                    runtime.ble_notify_handler("[MCU READY]")
                else:
                    service = runtime.BleService(lambda *args: None, None)
                    service._client = client = object()
                    service._connecting = True
                    service._handle_disconnect(client)
                self.assertFalse(runtime.manual_start.status(True)["enabled"])
                self.assertFalse(runtime.manual_start.status(True)["pending"])
                with self.assertRaises(queue.Empty):
                    runtime.ble_send_queue.get_nowait()

    def test_accepted_start_shows_the_executor_motion_hold_in_the_monitor(self):
        import monitor_ui

        class Surface:
            def __init__(self, *args, **options):
                self.options = options

        with patch.object(monitor_ui, "LidarGUI", Surface):
            gui = self.runtime.init_gui()(None, queue.Queue(), queue.Queue())
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.place_record.set_by_operator("POINT_A")  # Go starts only from the Base
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.request_manual_start()
        packet = runtime.ble_send_queue.get_nowait()
        runtime.ble_notify_handler(f"[START ACK:{packet[7:-1]}]")
        runtime.ble_notify_handler("[RUNNING]")
        runtime.ble_notify_handler("[MOTION:STOP:MPU]")
        status = gui.options["read_health"]()["manual_start"]
        self.assertIn("MPU", status["message"])
        self.assertFalse(status["enabled"])
        runtime.ble_notify_handler("[MOTION:CLEAR]")
        self.assertNotIn("MPU", gui.options["read_health"]()["manual_start"]["message"])

    def test_a_side_band_hold_names_the_gate_on_the_monitor_and_phone(self):
        import monitor_ui

        class Surface:
            def __init__(self, *args, **options):
                self.options = options

        runtime = self.runtime
        runtime._mirror_motion_hold = runtime.cloud_control.SettledText(0)  # the words, not the wait
        node = runtime.LidarDistanceReader(None, None)
        runtime._lidar_node_ref = node
        runtime.ble_connected.set()
        runtime.front_disabled.set()
        runtime.back_disabled.set()
        runtime.ble_notify_handler("[RUNNING]")
        runtime.ble_notify_handler("[LEG:OF:0/15:B:5]")
        # The nearest side return is in the chassis band. The broad LEFT
        # median can still read clear; front/back read-only never bypasses it.
        ranges = [2.0] * 360
        ranges[270] = .23
        node.scan_callback(self.scan(ranges))
        runtime.ble_notify_handler("[MOTION:STOP]")
        path_before = node.build_status_packets()[0].split("|", 1)[1]
        self.assertEqual(path_before, "F=O|B=O|T=O|R=O")
        with patch.object(monitor_ui, "LidarGUI", Surface):
            gui = runtime.init_gui()(None, queue.Queue(), queue.Queue())
        health = gui.options["read_health"]()
        self.assertIn("LEFT_BAND", health["manual_start"]["message"])
        self.assertIn("LEFT_BAND", health["motion_hold"])
        self.assertIn("LEFT_BAND", runtime.build_operator_mirror()["motionHold"])
        # Reporting is telemetry: it consumes no clearance sequence and
        # changes none of the path decisions, including on a station step.
        self.assertEqual(node.build_status_packets()[0].split("|", 1)[1], path_before)
        runtime.ble_notify_handler("[MOTION:STOP:MPU]")
        self.assertEqual(gui.options["read_health"]()["motion_hold"], "MPU not ready")
        self.assertEqual(runtime.build_operator_mirror()["motionHold"], "MPU not ready")
        node._last_scan_time -= 2
        runtime.ble_notify_handler("[MOTION:STOP]")
        self.assertNotIn("LEFT_BAND", gui.options["read_health"]()["motion_hold"])

    def test_a_bypassed_front_zone_is_not_reported_as_a_motion_hold(self):
        runtime = self.runtime
        runtime._mirror_motion_hold = runtime.cloud_control.SettledText(0)  # the words, not the wait
        node = runtime.LidarDistanceReader(None, None)
        runtime._lidar_node_ref = node
        runtime.ble_notify_handler("[RUNNING]")
        ranges = [2.0] * 360
        ranges[180] = .5
        node.scan_callback(self.scan(ranges))
        runtime.ble_notify_handler("[MOTION:STOP]")
        self.assertIn("FRONT", runtime.build_operator_mirror()["motionHold"])
        runtime.front_disabled.set()
        self.assertNotIn("FRONT", runtime.build_operator_mirror()["motionHold"])
        runtime.ble_notify_handler("[MOTION:CLEAR]")
        self.assertEqual(runtime.build_operator_mirror()["motionHold"], "")

    def test_runtime_gui_wires_buttons_to_real_control_events(self):
        try:
            import monitor_ui
        except ImportError:
            self.skipTest("Tkinter is not installed")

        class Surface:
            def __init__(self, *args, **options):
                self.options = options

        with patch.object(monitor_ui, "LidarGUI", Surface):
            gui = self.runtime.init_gui()(None, queue.Queue(), queue.Queue())
        self.assertTrue(gui.options["allow_safety_disable"])
        self.assertIs(gui.options["front_disabled"], self.runtime.front_disabled)
        self.assertIs(gui.options["back_disabled"], self.runtime.back_disabled)
        gui.options["on_checks_changed"]()
        self.assertTrue(self.runtime._status_requested.is_set())
        self.assertIs(gui.options["request_start"], self.runtime.request_manual_start)
        self.assertFalse(gui.options["read_health"]()["manual_start"]["enabled"])

    def test_headless_and_display_modes_produce_identical_safety_packets(self):
        display = self.runtime.LidarDistanceReader(None, queue.Queue(maxsize=5))
        headless = self.runtime.LidarDistanceReader(None, None)
        # G is the scan's age when each snapshot is built, so two nodes polled a
        # millisecond apart differ there by design and nowhere else.
        def without_age(packets):
            return tuple("|".join(part for part in packet.split("|") if not part.startswith("G="))
                         for packet in packets)
        for index in (None, 180, 270, 0, None, None, None):
            scan = self.scan()
            if index is not None: scan.ranges[index] = .15
            display.scan_callback(scan); headless.scan_callback(scan)
            self.assertEqual(without_age(display.build_status_packets()),
                             without_age(headless.build_status_packets()))
        missing = self.scan([math.nan] * 360)
        display.scan_callback(missing); headless.scan_callback(missing)
        self.assertEqual(without_age(display.build_status_packets()),
                         without_age(headless.build_status_packets()))

    def test_idle_cloud_polling_slows_but_destination_polling_stays_fast(self):
        for ready, expected in ((False, 10.0), (True, 2.0)):
            waits = []
            runtime = load_runtime()
            if ready: runtime._ready_to_return.set()
            runtime.firebase = types.SimpleNamespace(get_reset_command=lambda device: {})
            class Stop:
                def is_set(self): return bool(waits)
                def wait(self, delay): waits.append(delay)
            runtime.firebase_reset_command_loop(Stop())
            self.assertEqual(waits, [expected])

    def test_no_first_scan_cannot_produce_clearance(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        self.assertIn("F=S|B=S", node.build_status_packets()[0])
        self.assertEqual(node.subscription_qos.depth, 1)

    def test_obstacle_clears_after_fresh_scans(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(self.scan())
        self.assertIn("F=C|B=C", node.build_status_packets()[0])
        blocked = self.scan(); blocked.ranges[180] = 0.45
        node.scan_callback(blocked)
        self.assertIn("F=O", node.build_status_packets()[0])
        for _ in range(3): node.scan_callback(self.scan())
        self.assertIn("F=C|B=C", node.build_status_packets()[0])

    def watchdog_logs(self, node):
        # Since 2026-11-16 these lines use the Pi log (window and file), not the
        # ROS node logger that printed straight to the ssh terminal.
        records = []
        handler = logging.Handler()
        handler.emit = records.append
        self.runtime.logger.addHandler(handler)
        try:
            node._watchdog_callback()
        finally:
            self.runtime.logger.removeHandler(handler)
        return [(record.levelname, record.getMessage()) for record in records
                if "LiDAR" in record.getMessage()]

    def test_no_scan_yet_is_reported_as_waiting_and_still_holds_stop(self):
        # 2026-11-12 field log: an ERROR "stream stale" 0.15 s after start, nine
        # seconds before the driver had even been launched. No scan is not a
        # lost stream; the fail-closed STOP must be unchanged either way.
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        self.runtime.ble_send_queue.clear()
        records = self.watchdog_logs(node)
        self.assertIn("F=S|B=S", self.runtime.ble_send_queue.get_nowait())
        self.assertEqual([level for level, _ in records], ["INFO"])
        self.assertIn("Waiting for the first LiDAR scan", records[0][1])
        self.assertEqual(self.watchdog_logs(node), [])  # announced once per outage
        node.scan_callback(self.scan())
        node._last_scan_time = 0
        records = self.watchdog_logs(node)
        self.assertEqual([level for level, _ in records], ["ERROR"])
        self.assertIn("stale", records[0][1])

    def test_orderly_shutdown_stops_lidar_without_an_error_but_still_holds_stop(self):
        # 2026-11-15 owner log: "[ERROR] LiDAR stream stale ... issuing fail-closed STOP"
        # right before "Shutdown complete": shutdown stops the driver first.
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(self.scan())
        self.runtime.ble_send_queue.clear()
        node._last_scan_time = 0
        self.runtime.app_shutting_down.set()
        try:
            records = self.watchdog_logs(node)
        finally:
            self.runtime.app_shutting_down.clear()
        self.assertIn("F=S|B=S", self.runtime.ble_send_queue.get_nowait())
        self.assertEqual([level for level, _ in records], ["INFO"])
        self.assertIn("shutdown", records[0][1])

    def test_missing_side_sector_fails_closed(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan()
        for i in range(247, 293): scan.ranges[i] = math.nan
        node.scan_callback(scan)
        self.assertIn("F=S|B=S", node.build_status_packets()[0])
        self.assertTrue(self.runtime.lidar_streaming.is_set())
        self.assertFalse(self.runtime.lidar_healthy.is_set())
        node._last_scan_time = 0
        node._watchdog_callback()
        self.assertFalse(self.runtime.lidar_streaming.is_set())

    def test_quality_loss_cannot_urgently_clear_an_existing_front_obstacle(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan(); scan.ranges[180] = 0.45
        node.scan_callback(scan)
        self.runtime.ble_send_queue.clear()
        scan = self.scan(list(scan.ranges))
        for i in list(range(0, 23)) + list(range(338, 360)):
            scan.ranges[i] = math.nan  # rear sector disappears
        node.scan_callback(scan)
        self.assertIn("F=O|B=S", self.runtime.ble_send_queue.get_nowait())

    def test_new_front_obstacle_cannot_urgently_clear_an_invalid_rear(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan()
        for i in list(range(0, 23)) + list(range(338, 360)):
            scan.ranges[i] = math.nan
        node.scan_callback(scan)
        self.runtime.ble_send_queue.clear()
        scan = self.scan(list(scan.ranges))
        scan.ranges[180] = 0.45
        node.scan_callback(scan)
        self.assertIn("F=O|B=S", self.runtime.ble_send_queue.get_nowait())

    def test_partial_scan_quality_loss_is_urgent_in_each_direction(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan()
        for i in list(range(0, 23)) + list(range(338, 360)):
            scan.ranges[i] = math.nan
        node.scan_callback(scan)
        self.runtime.ble_send_queue.clear()
        scan = self.scan(list(scan.ranges))
        for i in range(158, 203): scan.ranges[i] = math.nan
        node.scan_callback(scan)
        try: packet = self.runtime.ble_send_queue.get_nowait()
        except queue.Empty: self.fail("Losing the remaining usable direction must queue an urgent STOP")
        self.assertIn("F=S|B=S", packet)

    def test_side_wall_estimate_requires_current_finite_narrow_returns(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(self.scan())
        scan = self.scan()
        for i in range(259, 282): scan.ranges[i] = math.inf
        node.scan_callback(scan)
        path, sides = node.build_status_packets()
        self.assertIn("F=C|B=C", path)
        self.assertNotIn("|L=", sides)
        self.assertIn("|R=200.0", sides)

    def test_invalid_sector_cannot_publish_its_old_steering_clearance(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(self.scan())
        scan = self.scan()
        for i in range(158, 203): scan.ranges[i] = math.nan
        node.scan_callback(scan)
        path, sides = node.build_status_packets()
        self.assertIn("F=S|B=C", path)
        self.assertNotIn("|F=", sides)

    def test_recovered_side_wall_does_not_mix_pre_dropout_estimates(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        for _ in range(3): node.scan_callback(self.scan())
        missing = self.scan()
        for i in range(248, 293): missing.ranges[i] = math.nan
        node.scan_callback(missing)
        recovered = self.scan()
        for i in range(248, 293): recovered.ranges[i] = 1.2
        node.scan_callback(recovered)
        self.assertIn("|L=120.0", node.build_status_packets()[1])

    def test_recovered_scan_does_not_mix_pre_outage_wall_history(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        with patch.object(self.runtime.time, "monotonic", return_value=100.0):
            for _ in range(3): node.scan_callback(self.scan())
        with patch.object(self.runtime.time, "monotonic", return_value=101.0):
            node.scan_callback(self.scan([1.2] * 360))
            self.assertIn("|L=120.0", node.build_status_packets()[1])

    def test_invalid_geometry_does_not_kill_ros_callback(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan(); scan.angle_increment = math.nan
        node.scan_callback(scan)
        self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_invalid_range_limits_are_not_normalized_into_clearance(self):
        for minimum, maximum in ((math.nan,8.0),(0.1,math.inf),(0.1,math.nan),(0.1,0.0),(-1.0,8.0)):
            with self.subTest(minimum=minimum, maximum=maximum):
                node=self.runtime.LidarDistanceReader(None, queue.Queue())
                scan=self.scan();scan.range_min=minimum;scan.range_max=maximum
                node.scan_callback(scan)
                self.assertIn("F=S|B=S",node.build_status_packets()[0])

    def test_zero_range_samples_are_unavailable_even_with_zero_minimum(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan([0.0] * 360); scan.range_min = 0.0
        node.scan_callback(scan)
        self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_slow_cadence_does_not_extend_permission_into_outage(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        with patch.object(self.runtime.time, "monotonic", return_value=99.0): node.scan_callback(self.scan())
        with patch.object(self.runtime.time, "monotonic", return_value=100.0): node.scan_callback(self.scan())
        with patch.object(self.runtime.time, "monotonic", return_value=100.81):
            self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_delayed_scan_cannot_refresh_clearance_or_health(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(self.scan())
        self.runtime.ble_send_queue.clear()
        scan = self.scan(); scan.header.stamp.sec = 99; scan.header.stamp.nanosec = 0
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=100_000_000_000))
        node.scan_callback(scan)
        self.assertIn("F=S|B=S", node.build_status_packets()[0])
        self.assertFalse(self.runtime.lidar_healthy.is_set())
        self.assertIn("F=S|B=S", self.runtime.ble_send_queue.get_nowait())

    def test_acquisition_age_counts_toward_stale_budget_after_receipt(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan(); scan.header.stamp.sec = 99; scan.header.stamp.nanosec = 400_000_000
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=100_000_000_000))
        with patch.object(self.runtime.time, "monotonic", return_value=100.0):
            node.scan_callback(scan)
            self.assertIn("F=C|B=C", node.build_status_packets()[0])
        with patch.object(self.runtime.time, "monotonic", return_value=100.21):
            self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_frozen_ros_clock_cannot_refresh_a_repeated_acquisition(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        scan = self.scan(); scan.header.stamp.sec = 100; scan.header.stamp.nanosec = 0
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=100_000_000_000))
        with patch.object(self.runtime.time, "monotonic", return_value=100.0):
            node.scan_callback(scan)
            self.assertIn("F=C|B=C", node.build_status_packets()[0])
        for now in (100.1, 102.0, 104.0):
            with self.subTest(now=now), patch.object(self.runtime.time, "monotonic", return_value=now):
                node.scan_callback(scan)
                self.assertIn("F=S|B=S", node.build_status_packets()[0])
                self.assertFalse(self.runtime.lidar_healthy.is_set())

    def test_old_source_stamps_do_not_rebase_and_current_scan_recovers(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        ros_ns = [100_300_000_000]
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=ros_ns[0]))
        def deliver(stamp_ns, monotonic):
            scan = self.scan()
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            with patch.object(self.runtime.time, "monotonic", return_value=monotonic):
                node.scan_callback(scan)
                return node.build_status_packets()[0]
        self.assertIn("F=C|B=C", deliver(100_200_000_000, 100.0))
        ros_ns[0] = 100_400_000_000
        self.assertIn("F=S|B=S", deliver(100_100_000_000, 100.1))
        self.assertIn("F=S|B=S", deliver(100_200_000_000, 100.2))
        ros_ns[0] = 100_600_000_000
        self.assertIn("F=C|B=C", deliver(100_500_000_000, 100.3))

    def test_backward_ros_clock_cannot_authorize_an_advancing_future_stamp(self):
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        ros_ns = [100_000_000_000]
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=ros_ns[0]))
        scan = self.scan(); scan.header.stamp.sec = 100; scan.header.stamp.nanosec = 0
        node.scan_callback(scan)
        ros_ns[0] = 99_990_000_000
        scan = self.scan(); scan.header.stamp.sec = 100; scan.header.stamp.nanosec = 10_000_000
        node.scan_callback(scan)
        self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_missing_zero_future_or_malformed_stamp_fails_closed(self):
        for stamp in (None, (0, 0), (102, 0), (100, -1), (100, 1_000_000_000)):
            with self.subTest(stamp=stamp):
                node = self.runtime.LidarDistanceReader(None, queue.Queue())
                node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=100_000_000_000))
                scan = self.scan()
                if stamp is None: del scan.header
                else: scan.header.stamp.sec, scan.header.stamp.nanosec = stamp
                node.scan_callback(scan)
                self.assertIn("F=S|B=S", node.build_status_packets()[0])

    def test_old_clear_cannot_replace_new_urgent_stop(self):
        mailbox = self.runtime.CoalescingBleQueue()
        mailbox.put_nowait("P:11|F=O|B=C", urgent=True)
        mailbox.put_nowait("P:10|F=C|B=C")
        self.assertEqual(mailbox.get_nowait(), "P:11|F=O|B=C")
        with self.assertRaises(queue.Empty): mailbox.get_nowait()

    def test_mailbox_handles_sequence_wrap(self):
        mailbox = self.runtime.CoalescingBleQueue()
        mailbox.put_nowait("P:4294967295|F=C|B=C")
        mailbox.put_nowait("P:0|F=O|B=C", urgent=True)
        self.assertEqual(mailbox.get_nowait(), "P:0|F=O|B=C")

    def test_idle_without_matching_return_id_is_not_completion(self):
        self.runtime.ble_notify_handler("[IDLE]")
        self.assertEqual(self.runtime._reset_feedback, {})
        self.runtime.ble_notify_handler("[RESET DONE:12345]")
        self.runtime.ble_notify_handler("[RESET ACK:12345]")
        self.assertEqual(self.runtime._reset_feedback, {12345: "DONE"})

    def test_status_polls_refresh_control_without_filling_gui_log(self):
        for _ in range(1000): self.runtime.ble_notify_handler("[REQUEST-STATUS]")
        self.assertTrue(self.runtime._status_requested.is_set())
        self.assertTrue(self.runtime.ble_recv_queue.empty())
        self.runtime.ble_notify_handler("[ROUTE FAULT]")
        self.assertEqual(self.runtime.ble_recv_queue.get_nowait(), "[ROUTE FAULT]")

    def test_status_request_burst_preserves_path_but_bounds_steering_traffic(self):
        runtime = self.runtime
        stop = threading.Event()
        times = iter((10.0, 10.01, 10.02, 10.03, 10.30))
        clock = [0.0]
        packets = []
        requests = types.SimpleNamespace(
            wait=lambda timeout: clock.__setitem__(0, next(times)) or True,
            clear=lambda: None,
        )
        snapshots = [0]

        def snapshot():
            snapshots[0] += 1
            if snapshots[0] == 5:
                stop.set()
            return (f"P:{snapshots[0]}|F=O|B=C", f"S:{snapshots[0]}|STABLE")

        runtime.ble_connected.set()
        with patch.object(runtime, "_status_requested", requests), \
             patch.object(runtime, "ble_send_queue", types.SimpleNamespace(
                 put_nowait=lambda packet, **kwargs: packets.append(packet))), \
             patch.object(runtime.time, "monotonic", side_effect=lambda: clock[0]):
            runtime.on_demand_status_responder(types.SimpleNamespace(
                build_status_packets=snapshot), stop)
        self.assertEqual([p for p in packets if p.startswith("P:")],
                         [f"P:{i}|F=O|B=C" for i in range(1, 6)])
        self.assertEqual([p for p in packets if p.startswith("S:")],
                         ["S:1|STABLE", "S:5|STABLE"])
        self.assertEqual(sum(p.startswith("SENSOR:") for p in packets), 1)

    def test_gui_log_retains_only_recent_notification_lines(self):
        # Only the Tk text surface is replaced; the production GUI log pump
        # processes a real queue and produces the retained visible text.
        class TextSurface:
            def __init__(self): self.lines = [f"old-{i}\n" for i in range(300)]
            def configure(self, **kwargs): pass
            def insert(self, position, text): self.lines.extend(text.splitlines(keepends=True))
            def see(self, position): pass
            def index(self, position): return f"{len(self.lines)+1}.0"
            def delete(self, start, end): del self.lines[:int(end.split(".")[0])-1]
            def yview(self): return (0, 1)
        try:
            import tkinter
        except ImportError:
            self.skipTest("Tkinter is not installed")
        gui_type = self.runtime.init_gui()
        gui = gui_type.__new__(gui_type)
        gui.root = types.SimpleNamespace(after=lambda *args: None)
        gui.recv_queue = queue.Queue()
        gui.log_text = TextSurface()
        gui.recv_queue.put_nowait("[ROUTE FAULT]")
        gui._process_ble_recv()
        self.assertLessEqual(len(gui.log_text.lines), 250)
        self.assertIn("[ROUTE FAULT]", gui.log_text.lines[-1])
        self.assertNotIn("old-0\n", gui.log_text.lines)

    def test_destination_notifies_firebase_readiness(self):
        states=[]
        self.runtime.firebase = types.SimpleNamespace(update_robot_state=states.append)
        self.runtime.ble_notify_handler("[OUTBOUND COMPLETE]")
        self.assertTrue(self.runtime._ready_to_return.is_set())
        self.runtime.ble_notify_handler("[RETURNING]")
        self.assertFalse(self.runtime._ready_to_return.is_set())
        self.assertEqual(states, ["AT_DESTINATION", "RETURNING"])

    def test_old_disconnect_cannot_remove_current_client(self):
        service = self.runtime.BleService(lambda *args: None, None)
        service._client = object()
        service._handle_disconnect(object())
        self.assertIsNotNone(service._client)

    def test_explicit_missing_lidar_port_does_not_fall_back_to_sensor_board(self):
        with patch.dict("os.environ", {"GARBY_LIDAR_PORT": "/missing-lidar"}), patch.object(self.runtime.os.path, "exists", return_value=False):
            self.assertIsNone(self.runtime.find_lidar_port())

    def test_configured_lidar_cannot_share_sensor_serial_device(self):
        self.runtime.SERIAL_PORT="/same-device"
        with patch.dict("os.environ",{"GARBY_LIDAR_PORT":"/same-device"}):
            with self.assertRaisesRegex(RuntimeError,"same serial device"):
                self.runtime.find_lidar_port()

    def test_automatic_lidar_selection_excludes_sensor_serial_device(self):
        self.runtime.SERIAL_PORT="/dev/ttyUSB1"
        self.runtime.serial_ports=self.runtime.PortDetector(lister=lambda:{},identify=lambda path:(path,))
        with patch.dict("os.environ",{},clear=True),patch.object(self.runtime.glob,"glob",return_value=[]),patch.object(self.runtime.os.path,"exists",side_effect=lambda path:path=="/dev/ttyUSB1"):
            self.assertIsNone(self.runtime.find_lidar_port())

    def test_weight_unavailability_clears_firebase_freshness(self):
        manager=self.runtime.FirebaseManager.__new__(self.runtime.FirebaseManager)
        writes=[];manager._update=lambda values:writes.append(values)
        manager.update_mcu_load_cell(-1)
        update=writes[0]
        self.assertEqual(update["devices/garby-bin-01/sensors/weight/value"],-1)
        self.assertEqual(update["devices/garby-bin-01/sensors/weight/updatedAt"],0)
        self.assertEqual(update["RASPI/VALUES/LOAD_CELL/updatedAt"],0)

    def test_detected_ports_are_used_when_nothing_is_configured(self):
        calls=[]
        def find(role,exclude=()):
            calls.append((role,exclude))
            return {"lidar":"/dev/ttyUSB1","sensor":"/dev/ttyUSB0"}[role]
        self.runtime.SERIAL_PORT=None
        self.runtime.serial_ports=types.SimpleNamespace(find=find)
        with patch.dict('os.environ',{},clear=True):
            self.assertEqual(self.runtime.find_lidar_port(),"/dev/ttyUSB1")
            self.assertEqual(self.runtime.find_sensor_port(),"/dev/ttyUSB0")
        self.assertEqual([role for role,_ in calls],["lidar","sensor"])

    def test_explicit_ports_win_and_are_never_probed(self):
        def find(*args,**kwargs): self.fail("an explicit port must not be probed")
        self.runtime.serial_ports=types.SimpleNamespace(find=find)
        self.runtime.SERIAL_PORT="/dev/ttyAMA0"
        with patch.dict('os.environ',{"GARBY_LIDAR_PORT":"/dev/ttyUSB3"}), \
             patch.object(self.runtime.os.path,'exists',return_value=True):
            self.assertEqual(self.runtime.find_lidar_port(),"/dev/ttyUSB3")
            self.assertEqual(self.runtime.find_sensor_port(),"/dev/ttyAMA0")

    def test_explicit_port_of_one_device_is_kept_out_of_the_other_search(self):
        seen={}
        def find(role,exclude=()):
            seen[role]=[path for path in exclude if path]
        self.runtime.serial_ports=types.SimpleNamespace(find=find)
        self.runtime.SERIAL_PORT="/dev/ttyAMA0"
        with patch.dict('os.environ',{},clear=True):
            self.runtime.find_lidar_port()
        self.runtime.SERIAL_PORT=None
        with patch.dict('os.environ',{"GARBY_LIDAR_PORT":"/dev/ttyUSB3"}):
            self.runtime.find_sensor_port()
        self.assertEqual(seen,{"lidar":["/dev/ttyAMA0"],"sensor":["/dev/ttyUSB3"]})

    def test_no_detected_lidar_stops_driver_start_with_a_clear_reason(self):
        with patch.object(self.runtime,"find_lidar_port",return_value=None):
            with self.assertRaisesRegex(RuntimeError,"streaming LiDAR"):
                self.runtime.start_lidar_driver()

    def test_sensor_reader_opens_the_detected_port_and_reads_it(self):
        opened=[];ingested=[]
        class Stop:
            def __init__(self): self.count=0
            def is_set(self): return self.count>=1
            def wait(self,_delay=None): self.count+=1
        stop=Stop()
        class FakeSerial:
            def __init__(inner,**kwargs): opened.append(kwargs["port"])
            def reset_input_buffer(inner): pass
            def readline(inner, _size=None):
                stop.count+=1
                return b"MQ4:123\n"
            def close(inner): pass
        self.runtime.serial.Serial=FakeSerial
        self.runtime.serial.SerialException=OSError
        self.runtime.SERIAL_PORT=None
        self.runtime.serial_ports=types.SimpleNamespace(find=lambda role,exclude=():"/dev/ttyUSB4")
        original=self.runtime.sensor_tracker.ingest
        self.runtime.sensor_tracker.ingest=lambda key,value,now=None:(ingested.append((key,value)),original(key,value,now=now))[1]
        with patch.dict('os.environ',{},clear=True):
            self.runtime.receiveSerial(stop)
        self.assertEqual(opened,["/dev/ttyUSB4"])
        self.assertEqual(ingested,[("mq4",123.0)])

    def test_missing_sensor_board_is_reported_unavailable_and_retried(self):
        class Stop:
            def __init__(self): self.count=0
            def is_set(self): return self.count>=2
            def wait(self,_delay=None): self.count+=1
        searches=[]
        def find(role,exclude=()):
            searches.append(role)
        self.runtime.SERIAL_PORT=None
        self.runtime.serial_ports=types.SimpleNamespace(find=find)
        self.runtime.sensor_serial_connected.set()
        with patch.dict('os.environ',{},clear=True), self.assertLogs("combined_app",level="WARNING") as logs:
            self.runtime.receiveSerial(Stop())
        self.assertEqual(searches,["sensor","sensor"])
        self.assertFalse(self.runtime.sensor_serial_connected.is_set())
        self.assertTrue(any("no serial port is sending sensor lines" in line for line in logs.output))

    def test_weight_unavailable_notification_does_not_authorize_motion(self):
        values=[]
        self.runtime.firebase=types.SimpleNamespace(update_mcu_load_cell=values.append)
        self.runtime.ble_notify_handler("LOAD_CELL:-1")
        self.assertEqual(values,[-1])
        self.assertFalse(self.runtime._ready_to_return.is_set())
        with self.assertRaises(queue.Empty): self.runtime.ble_send_queue.get_nowait()

    def test_old_reset_completion_cannot_overwrite_new_request(self):
        current = {"requestedAt": 20, "status": "pending", "requestedBy": "operator"}
        ref = types.SimpleNamespace(transaction=lambda callback: callback(dict(current)))
        manager = self.runtime.FirebaseManager.__new__(self.runtime.FirebaseManager)
        manager._init_cloud_health()
        self.runtime.db = types.SimpleNamespace(reference=lambda path: ref)
        self.assertFalse(manager.mark_reset_done("test", 10))
        self.assertTrue(manager.mark_reset_done("test", 20))

    def test_return_may_finish_after_acceptance_window(self):
        runtime=self.runtime
        now=[1000.0]
        requested=int(now[0]*1000)
        command={"requestedAt":requested,"status":"pending"}
        outcomes=[]
        class Firebase:
            def get_reset_command(self, device): return dict(command)
            def mark_reset_ack(self, device, request): command["status"]="ack"; return True
            def mark_reset_done(self, device, request): outcomes.append(("done",request)); command["status"]="done"; return True
            def mark_reset_failed(self, device, request, reason): outcomes.append((reason,request)); command["status"]="failed"; return True
        class Stop:
            count=0
            def is_set(self): return self.count>=4
            def wait(self, delay):
                self.count+=1; now[0]+=70
                runtime._reset_feedback[requested]="ACK" if self.count<3 else "DONE"
        # A return is taken only from the destination or the remembered collection area (2026-11-19).
        runtime.publish_robot_state("AT_DESTINATION")
        runtime.firebase=Firebase(); runtime.ble_connected.set()
        with patch.object(runtime.time,"time",side_effect=lambda:now[0]), patch.object(runtime.time,"monotonic",side_effect=lambda:now[0]):
            runtime.firebase_reset_command_loop(Stop())
        self.assertEqual(outcomes,[("done",requested)])

    def test_lost_completion_is_recovered_by_idempotent_outcome_query(self):
        runtime=self.runtime
        now=[1000.0]; requested=int(now[0]*1000); polls=[]; outcomes=[]
        runtime._reset_feedback[requested]="ACK"
        runtime.ble_connected.set()
        runtime.publish_robot_state("AT_DESTINATION")  # where a return is taken (2026-11-19)
        class Firebase:
            def get_reset_command(self, device): return {"requestedAt":requested,"status":"ack"}
            def mark_reset_done(self, device, request): outcomes.append(request); return True
            def mark_reset_failed(self, *args): raise AssertionError("valid return must not fail")
        class Stop:
            count=0
            def is_set(self): return self.count>=3
            def wait(self, delay):
                self.count+=1; now[0]+=10
                try: polls.append(runtime.ble_send_queue.get_nowait())
                except queue.Empty: pass
                if len(polls)>=2: runtime.ble_notify_handler(f"[RESET DONE:{requested}]")
        runtime.firebase=Firebase()
        with patch.object(runtime.time,"time",side_effect=lambda:now[0]), patch.object(runtime.time,"monotonic",side_effect=lambda:now[0]):
            runtime.firebase_reset_command_loop(Stop())
        self.assertEqual(polls,[f"[RESET:{requested}]",f"[RESET:{requested}]"])
        self.assertEqual(outcomes,[requested])

class StatusStreamTests(unittest.TestCase):
    """The status responder feeds the bridge's path watchdog; it must be bounded and survive."""
    class Node:
        def __init__(self): self.seq = 0
        def build_status_packets(self):
            self.seq += 1
            return f"P:{self.seq}|F=C|B=C", f"S:{self.seq}|STABLE"

    def setUp(self):
        self.runtime = load_runtime()
        self.runtime.ble_connected.set()
        self.stop = threading.Event()
        self.sent = []
        original = self.runtime.ble_send_queue.put_nowait
        def record(msg, urgent=False, expires_at=None):
            self.sent.append(msg)
            original(msg, urgent=urgent, expires_at=expires_at)
        self.runtime.ble_send_queue.put_nowait = record

    def run_responder(self, node, seconds, flood=False):
        worker = threading.Thread(
            target=self.runtime.on_demand_status_responder, args=(node, self.stop), daemon=True)
        worker.start()
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if flood:
                self.runtime._status_requested.set()
            time.sleep(0.01)
        alive = worker.is_alive()
        self.stop.set(); worker.join(timeout=2)
        return alive

    def paths(self):
        return [m for m in self.sent if m.startswith("P:")]

    def test_request_flood_cannot_exceed_the_scan_rate_budget(self):
        self.run_responder(self.Node(), 1.0, flood=True)
        # 100 Hz of requests would otherwise each cost an acknowledged GATT write.
        self.assertLessEqual(len(self.paths()), 8)
        self.assertGreaterEqual(len(self.paths()), 4)

    def test_unrequested_stream_keeps_the_watchdog_fed(self):
        self.run_responder(self.Node(), 0.9)
        self.assertGreaterEqual(len(self.paths()), 3)

    def test_path_and_steering_queue_the_same_acquisition_deadline(self):
        deadline = time.monotonic() + self.runtime.LIDAR_STALE_TIMEOUT_S
        class Snapshot(self.Node):
            def build_status_packets_with_deadline(inner):
                path, sides = inner.build_status_packets()
                return path, sides, deadline
        self.run_responder(Snapshot(), .35)
        entries = []
        while True:
            try:
                entries.append(self.runtime.ble_send_queue.get_entry_nowait())
            except queue.Empty:
                break
        evidence = {message[0]: expiry for message, expiry in entries if message.startswith(("P:", "S:"))}
        self.assertEqual(evidence, {"P": deadline, "S": deadline})

    def test_unexpected_exception_cannot_silently_end_the_status_stream(self):
        class Flaky(self.Node):
            def build_status_packets(inner):
                inner.seq += 1
                if inner.seq == 1:
                    raise RuntimeError("boom")
                return f"P:{inner.seq}|F=C|B=C", f"S:{inner.seq}|STABLE"
        with self.assertLogs("combined_app", level="ERROR"):
            alive = self.run_responder(Flaky(), 0.7)
        self.assertTrue(alive)
        self.assertTrue(self.paths())


class ScanCallbackGuardTests(unittest.TestCase):
    def test_malformed_metadata_clears_health_and_queues_stop_immediately(self):
        runtime = load_runtime()
        node = runtime.LidarDistanceReader(None, None)
        node.scan_callback(RuntimeTests.scan())
        self.assertTrue(runtime.lidar_healthy.is_set())
        self.assertTrue(runtime.lidar_streaming.is_set())
        runtime.ble_send_queue.clear()
        malformed = RuntimeTests.scan()
        malformed.range_min = None
        with self.assertLogs("combined_app", level="ERROR"):
            node.scan_callback(malformed)
        self.assertFalse(runtime.lidar_healthy.is_set())
        self.assertFalse(runtime.lidar_streaming.is_set())
        self.assertIn("F=S|B=S", runtime.ble_send_queue.get_nowait())
        self.assertFalse(any(node._sector_data_valid.values()))
        self.assertTrue(all(not history for history in node.steering_history.values()))
        # The watchdog coalesces this unavailable interval, and a later good
        # acquisition restores normal processing without retaining error data.
        node._watchdog_callback()
        with self.assertRaises(queue.Empty):
            runtime.ble_send_queue.get_nowait()
        node.scan_callback(RuntimeTests.scan())
        self.assertTrue(runtime.lidar_healthy.is_set())
        self.assertTrue(runtime.lidar_streaming.is_set())
        self.assertIn("F=C|B=C", node.build_status_packets()[0])
        with self.assertRaises(queue.Empty):
            runtime.ble_send_queue.get_nowait()

    def test_processing_exception_fails_closed_and_keeps_the_executor_alive(self):
        runtime = load_runtime()
        node = runtime.LidarDistanceReader(None, queue.Queue(maxsize=5))
        node.scan_callback(RuntimeTests.scan())
        self.assertFalse(node._lidar_is_stale())
        with patch.object(runtime, "partition_lidar_samples", side_effect=RuntimeError("boom")):
            with self.assertLogs("combined_app", level="ERROR"):
                node.scan_callback(RuntimeTests.scan())
        self.assertTrue(node._lidar_is_stale())
        self.assertIn("F=S", node.build_status_packets()[0])


class PiHealthTests(unittest.TestCase):
    def setUp(self):
        self.runtime = load_runtime()

    def hwmon(self, directory, alarm="0", name="rpi_volt"):
        sensor = Path(directory) / "hwmon2"
        sensor.mkdir()
        (sensor / "name").write_text(name + "\n")
        (sensor / "in0_lcrit_alarm").write_text(alarm + "\n")
        return str(Path(directory) / "hwmon*")

    def test_undervoltage_is_visible_without_video_group_access(self):
        with tempfile.TemporaryDirectory() as directory:
            pattern = self.hwmon(directory, alarm="1")
            with patch.object(self.runtime, "HWMON_GLOB", pattern), \
                    patch.object(self.runtime.os, "access", return_value=False):
                self.assertEqual(self.runtime._read_throttled_flags() & 0x1, 0x1)

    def test_healthy_supply_reports_zero_not_unknown(self):
        with tempfile.TemporaryDirectory() as directory:
            pattern = self.hwmon(directory, alarm="0")
            with patch.object(self.runtime, "HWMON_GLOB", pattern), \
                    patch.object(self.runtime.os, "access", return_value=False):
                self.assertEqual(self.runtime._read_throttled_flags(), 0)

    def test_no_voltage_source_stays_unknown(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(self.runtime, "HWMON_GLOB", str(Path(directory) / "hwmon*")), \
                    patch.object(self.runtime.os, "access", return_value=False):
                self.assertIsNone(self.runtime._read_throttled_flags())

    def test_firmware_flags_are_preferred_when_vcio_is_accessible(self):
        result = types.SimpleNamespace(stdout="throttled=0x50005\n")
        with patch.object(self.runtime.os, "access", return_value=True), \
                patch.object(self.runtime.subprocess, "run", return_value=result):
            self.assertEqual(self.runtime._read_throttled_flags(), 0x50005)

    def test_throttling_is_logged_without_firebase_and_only_on_change(self):
        flags = iter([0, 0x1, 0x1, 0])
        class Stop:
            def __init__(self): self.count = 0
            def is_set(self): return self.count >= 4
            def wait(self, _delay): self.count += 1
        self.runtime.firebase = None
        with patch.object(self.runtime, "_read_throttled_flags", side_effect=lambda: next(flags)), \
                patch.object(self.runtime, "_read_cpu_temperature_c", return_value=50.0), \
                self.assertLogs("combined_app", level="INFO") as logs:
            self.runtime.raspi_heartbeat_loop(Stop())
        # 2026-11-18: one line when it starts (and every minute), one per change.
        changes = [line for line in logs.output if "Pi health" in line or "Pi throttle" in line]
        self.assertEqual(len(changes), 3, changes)
        self.assertIn("throttling: none", changes[0])
        self.assertIn("WARNING", changes[1])
        self.assertIn("undervoltage-now", changes[1])
        self.assertIn("throttling: none", changes[2])

    def test_cloud_heartbeat_keeps_its_slower_period(self):
        class Firebase:
            def __init__(self): self.beats = 0
            def update_raspi_heartbeat(self, status): self.beats += 1
        class Stop:
            def __init__(self): self.count = 0
            def is_set(self): return self.count >= 5
            def wait(self, _delay): self.count += 1
        self.runtime.firebase = Firebase()
        with patch.object(self.runtime, "_read_throttled_flags", return_value=0), \
                patch.object(self.runtime, "_read_cpu_temperature_c", return_value=50.0):
            self.runtime.raspi_heartbeat_loop(Stop())
        self.assertEqual(self.runtime.firebase.beats, 1)


class BridgeDiagnosticTests(unittest.TestCase):
    def test_bridge_diagnostics_reach_the_pi_log(self):
        runtime = load_runtime()
        with self.assertLogs("combined_app", level="INFO") as logs:
            runtime.ble_notify_handler("[BRIDGE DIAG fw=1 reset=BROWNOUT drops=2 last_drop=0x208]")
            runtime.ble_notify_handler("[BRIDGE BOOT:BROWNOUT]")
        self.assertTrue(any("last_drop=0x208" in line for line in logs.output))
        self.assertTrue(any("BRIDGE BOOT:BROWNOUT" in line for line in logs.output))


class DriverOwnershipTests(unittest.TestCase):
    def setUp(self):
        self.runtime=load_runtime()
        self.process=types.SimpleNamespace(pid=12345,returncode=None,poll=lambda:None)
        self.stop=types.SimpleNamespace(wait=lambda delay:False,is_set=lambda:False)

    def test_startup_owns_only_its_child_and_never_runs_global_cleanup(self):
        node=types.SimpleNamespace(count_publishers=lambda topic:1)
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),patch.object(self.runtime.subprocess,"Popen",return_value=self.process) as launch,patch.object(self.runtime.subprocess,"run") as command:
            self.assertIs(self.runtime.start_lidar_driver(self.stop,node),self.process)
        command.assert_not_called()
        self.assertEqual(launch.call_args.kwargs["start_new_session"],self.runtime.os.name=="posix")

    def test_driver_errors_go_to_the_log_not_the_terminal(self):
        # Owner, 2026-11-16: logs in the monitor window, not the ssh terminal.
        import io
        node=types.SimpleNamespace(count_publishers=lambda topic:1)
        self.process.stderr=io.BytesIO(b"[YDLIDAR] Error, cannot bind to the specified port\n")
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),patch.object(self.runtime.subprocess,"Popen",return_value=self.process) as launch,\
                self.assertLogs("combined_app",level="WARNING") as logs:
            self.runtime.start_lidar_driver(self.stop,node)
            for _ in range(100):
                if logs.output: break
                time.sleep(0.01)
        self.assertEqual(launch.call_args.kwargs["stderr"],self.runtime.subprocess.PIPE)
        self.assertIn("LiDAR driver: [YDLIDAR] Error, cannot bind",logs.output[0])

    def launch_command(self, environment):
        node=types.SimpleNamespace(count_publishers=lambda topic:1)
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),patch.object(self.runtime.subprocess,"Popen",return_value=self.process) as launch,patch.dict('os.environ',environment):
            if "GARBY_LIDAR_FIXED_RESOLUTION" not in environment:
                self.runtime.os.environ.pop("GARBY_LIDAR_FIXED_RESOLUTION",None)
            self.runtime.start_lidar_driver(self.stop,node)
        return launch.call_args.args[0]

    def test_x3_driver_keeps_every_measured_point_of_each_revolution(self):
        # 2026-11-12 bench: the SDK sized fixed resolution at 660 bins (startup
        # mean rounded down to tens) while the X3 sent 666-667 points per turn,
        # so "Real points 666 > fixed points 660" dropped the surplus from every
        # scan and left 1-degree gaps beside the seam. Each point keeps its angle.
        command=self.launch_command({})
        self.assertIn("fixed_resolution:=false",command)
        self.assertNotIn("fixed_resolution:=true",command)
        for value,expected in (("1","true"),("true","true"),("0","false"),("junk","false")):
            with self.subTest(value=value):
                self.assertIn(f"fixed_resolution:={expected}",
                              self.launch_command({"GARBY_LIDAR_FIXED_RESOLUTION":value}))

    class TwoWaits:
        """Stop the supervisor at its second wait, whatever the path."""
        def __init__(self): self.waits=0
        def is_set(self): return self.waits>=2
        def wait(self,delay=None):
            self.waits+=1
            return self.is_set()

    def test_supervisor_tells_the_map_why_the_lidar_driver_failed(self):
        phases=[]
        def fails(stop_event,node,port=None):
            phases.append(self.runtime.lidar_driver_status.snapshot()["phase"])
            raise RuntimeError("/scan topic publisher never appeared")
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),\
                patch.object(self.runtime,"start_lidar_driver",side_effect=fails),self.assertLogs("combined_app",level="ERROR"):
            self.runtime.LidarDriverSupervisor(self.TwoWaits()).run()
        self.assertEqual(phases[0],"searching")
        status=self.runtime.lidar_driver_status.snapshot()
        self.assertEqual(status["phase"],"failed")
        self.assertIn("publisher never appeared",status["message"])

    def test_a_missing_lidar_is_looked_for_until_it_appears_without_a_restart(self):
        # Owner, 2026-11-18: "continuous scanning for LiDar if was not connected so that
        # restart wont be needed". Not plugged in is not a failure: no ERROR, no backoff.
        ports=iter([None,None,None,"/dev/ttyUSB0"])
        started=[];waits=[]
        process=types.SimpleNamespace(returncode=3,poll=lambda:3)
        class Stop:
            def __init__(s): s.n=0
            def is_set(s): return s.n>=5
            def wait(s,delay=None):
                waits.append(delay);s.n+=1
                return s.is_set()
        def start(stop_event,node,port=None):
            started.append(port)
            return process
        supervisor=self.runtime.LidarDriverSupervisor(Stop())
        with patch.object(self.runtime,"find_lidar_port",side_effect=lambda:next(ports)),\
                patch.object(self.runtime,"start_lidar_driver",side_effect=start),\
                patch.object(self.runtime,"_terminate_process"),\
                self.assertLogs("combined_app",level="INFO") as logs:
            supervisor.run()
        self.assertEqual(waits[:3],[supervisor.SEARCH_POLL_S]*3)       # every 2 s, no backoff
        self.assertEqual(started,["/dev/ttyUSB0"])                      # the port found is used
        searching=[line for line in logs.output if "LiDAR not found" in line]
        self.assertEqual(len(searching),1)                               # said once
        self.assertIn("WARNING",searching[0]);self.assertIn("no restart needed",searching[0])
        self.assertTrue(any("LiDAR found on /dev/ttyUSB0" in line for line in logs.output))
        self.assertFalse(any("startup failed" in line for line in logs.output))

    def test_still_looking_is_repeated_rarely_and_the_map_says_it_starts_by_itself(self):
        clock=[0.0]
        supervisor=self.runtime.LidarDriverSupervisor(self.TwoWaits())
        with patch.object(self.runtime,"find_lidar_port",return_value=None),\
                patch.object(self.runtime.time,"monotonic",side_effect=lambda:clock[0]),\
                self.assertLogs("combined_app",level="INFO") as logs:
            for t in (0.0,2.0,299.0,301.0,303.0):
                clock[0]=t
                self.assertIsNone(supervisor._find())
        self.assertEqual(len([l for l in logs.output if "LiDAR not found" in l]),1)
        self.assertEqual(len([l for l in logs.output if "Still looking" in l]),1)
        status=self.runtime.lidar_driver_status.snapshot()
        self.assertEqual(status["phase"],"searching")
        self.assertIn("starts by itself",status["message"])

    def test_an_unplugged_lidar_is_looked_for_again_at_once(self):
        process=types.SimpleNamespace(returncode=None,poll=lambda:None)
        ports=iter(["/dev/ttyUSB0",None])
        class Stop:
            def __init__(s): s.n=0
            def is_set(s): return s.n>=3
            def wait(s,delay=None):
                s.n+=1
                return s.is_set()
        with patch.object(self.runtime,"find_lidar_port",side_effect=lambda:next(ports)),\
                patch.object(self.runtime,"start_lidar_driver",return_value=process),\
                patch.object(self.runtime,"_terminate_process") as terminate,\
                patch.object(self.runtime.os.path,"exists",return_value=False),\
                self.assertLogs("combined_app",level="WARNING") as logs:
            self.runtime.LidarDriverSupervisor(Stop()).run()
        self.assertTrue(any("LiDAR disconnected (/dev/ttyUSB0 is gone)" in l for l in logs.output))
        terminate.assert_any_call(process)
        self.assertEqual(self.runtime.lidar_driver_status.snapshot()["phase"],"searching")

    def test_supervisor_reports_running_then_a_driver_exit(self):
        seen=[]
        process=types.SimpleNamespace(returncode=3,poll=lambda:3)
        def started(stop_event,node,port=None):
            return process
        original=self.runtime.lidar_driver_status.set
        def record(phase,message):
            seen.append(phase)
            original(phase,message)
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),patch.object(self.runtime,"start_lidar_driver",side_effect=started),patch.object(self.runtime,"_terminate_process"),patch.object(self.runtime.lidar_driver_status,"set",side_effect=record),self.assertLogs("combined_app",level="ERROR"):
            self.runtime.LidarDriverSupervisor(self.TwoWaits()).run()
        self.assertEqual(seen,["searching","running","failed"])
        self.assertIn("exited (code 3)",self.runtime.lidar_driver_status.snapshot()["message"])

    def test_publisher_exception_cleans_up_the_new_child(self):
        def fails(topic): raise RuntimeError("DDS failure")
        node=types.SimpleNamespace(count_publishers=fails)
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),patch.object(self.runtime.subprocess,"Popen",return_value=self.process),patch.object(self.runtime,"_terminate_process") as terminate:
            with self.assertRaisesRegex(RuntimeError,"DDS failure"):
                self.runtime.start_lidar_driver(self.stop,node)
        terminate.assert_called_once_with(self.process)

    def test_cancelled_startup_cleans_up_the_new_child(self):
        self.stop.is_set=lambda:True
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),patch.object(self.runtime.subprocess,"Popen",return_value=self.process),patch.object(self.runtime,"_terminate_process") as terminate:
            with self.assertRaisesRegex(RuntimeError,"cancelled"):
                self.runtime.start_lidar_driver(self.stop,None)
        terminate.assert_called_once_with(self.process)

    def test_early_driver_exit_is_reported_and_cleaned_up(self):
        self.process.poll=lambda:1;self.process.returncode=1
        with patch.object(self.runtime,"find_lidar_port",return_value="/fake-lidar"),patch.object(self.runtime.subprocess,"Popen",return_value=self.process),patch.object(self.runtime,"_terminate_process") as terminate:
            with self.assertRaisesRegex(RuntimeError,"exited early"):
                self.runtime.start_lidar_driver(self.stop,None)
        terminate.assert_called_once_with(self.process)

    def test_parent_exit_does_not_leave_an_owned_driver_child(self):
        process=types.SimpleNamespace(garby_process_group=12345,poll=lambda:0,wait=lambda timeout:0)
        with patch.object(self.runtime.os,"killpg",create=True) as kill,patch.object(self.runtime.signal,"SIGKILL",9,create=True):
            self.runtime._terminate_process(process)
            self.assertEqual(kill.call_args_list[0].args,(12345,self.runtime.signal.SIGTERM))
            self.assertEqual(kill.call_args_list[1].args,(12345,self.runtime.signal.SIGKILL))


class BleWriteTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self): self.runtime=load_runtime()

    async def test_sweep_renewal_expires_inside_the_ble_writer_lock(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[IDLE]")
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=1:SONAR=1]")  # the sweep needs the stop on
        writes = []

        async def write(characteristic, payload, **kwargs):
            writes.append(payload.decode())

        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        tick = types.SimpleNamespace(monotonic=lambda: 100.0)
        lease = {"id": "0123abcd", "by": "operator", "expiresAt": 103500}
        keep, _ = runtime._front_range_map.poll(lease, now=100, now_ms=100000, enabled=True)
        with patch.object(runtime, "time", tick):
            await service._write_message(keep[0], expires_at=keep[1])
            await service._write_lock.acquire()
            pending = asyncio.create_task(service._write_message(keep[0], expires_at=keep[1]))
            await asyncio.sleep(0)
            tick.monotonic = lambda: 100.3
            service._write_lock.release()
            await pending
        self.assertEqual(writes, ["[TM:0123abcd]"])

    async def test_developer_test_writes_once_and_checks_expiry_inside_the_writer(self):
        runtime = self.runtime
        now = [100.0]
        runtime.developer_tests._clock = lambda: now[0]
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[TEST READY:1]")
        writes = []
        async def write(characteristic, payload, **kwargs):
            writes.append(payload)
        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        with patch.object(runtime, "developer_test_eligible", return_value=True):
            packet = runtime.developer_tests.request("F", 0, True, True)
            await service._write_message(packet)
            await service._write_message(packet)
            self.assertEqual(writes, [packet.encode()])
            runtime.developer_tests.cancel("new test")
            runtime.ble_notify_handler("[TEST READY:1]")
            packet = runtime.developer_tests.request("1", 0, True, True)
            await service._write_lock.acquire()
            waiter = asyncio.create_task(service._write_message(packet))
            await asyncio.sleep(0)
            now[0] += 2.01
            service._write_lock.release()
            await waiter
        self.assertEqual(len(writes), 1)
        self.assertFalse(runtime.developer_tests.busy())

    async def test_remote_control_hold_and_release_cross_the_real_writer(self):
        # Owner, 2026-11-16: the arrows drive only while held; letting go is one END.
        runtime = self.runtime
        runtime.ble_connected.set()
        for line in ("[SYSTEM READY]", "[IDLE]", "[OP STATUS:1:ESTOP=0:SONAR=1]", "[TEST READY:1]"):
            runtime.ble_notify_handler(line)
        writes = []
        async def write(characteristic, payload, **kwargs):
            writes.append(payload.decode())
        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        status = runtime.request_hold("W", True)
        self.assertTrue(status["pending"])
        packet = runtime.developer_tests.next_packet(True, True)
        self.assertTrue(packet.endswith(":W:4702:0]"))
        await service._write_message(packet)
        identity = packet.split(":")[1]
        runtime.ble_notify_handler(f"[TEST ACK:{identity}]")
        runtime.hold_alive()
        keep = runtime.developer_tests.next_packet(True, False)
        self.assertEqual(keep, f"[TEST KEEP:{identity}]")
        await service._write_message(keep)
        runtime.release_hold()
        end = runtime.developer_tests.next_packet(True, False)
        self.assertEqual(end, f"[TEST END:{identity}]")
        await service._write_message(end)
        self.assertIsNone(runtime.developer_tests.next_packet(True, False))  # sent once, no KEEP after
        runtime.ble_notify_handler(f"[TEST DONE:{identity}]")
        self.assertFalse(runtime.developer_tests.busy())
        self.assertEqual(writes, [packet, keep, end])

    async def test_remote_control_release_is_written_while_a_stop_is_latched(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        for line in ("[SYSTEM READY]", "[IDLE]", "[OP STATUS:1:ESTOP=0:SONAR=1]", "[TEST READY:1]"):
            runtime.ble_notify_handler(line)
        writes = []
        async def write(characteristic, payload, **kwargs):
            writes.append(payload.decode())
        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        runtime.request_hold("S", False)
        packet = runtime.developer_tests.next_packet(True, True)
        await service._write_message(packet)
        identity = packet.split(":")[1]
        runtime.release_hold()
        end = runtime.developer_tests.next_packet(True, False)
        self.assertEqual(end, f"[TEST END:{identity}]")
        with patch.object(runtime.operator_control, "blocks_motion", return_value=True):
            await service._write_message(end)
        self.assertEqual(writes, [packet, end])

    async def test_developer_pending_request_blocks_route_start_and_estop_ends_its_lease(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.place_record.set_by_operator("POINT_A")  # Go starts only from the Base
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=0:SONAR=1]")
        runtime.ble_notify_handler("[TEST READY:1]")
        status = runtime.request_developer_test("F", 0)
        self.assertTrue(status["pending"])
        self.assertFalse(runtime.request_manual_start()["enabled"])
        self.assertFalse(runtime.manual_start.status(True)["pending"])
        runtime.request_operator_action("ESTOP")
        self.assertFalse(runtime.developer_tests.busy())
        self.assertIsNone(runtime.developer_tests.next_packet(True, True, stopped=True))
        self.assertTrue(runtime.operator_control.local_stop)

    async def test_all_writes_are_serialized_and_return_is_acknowledged(self):
        active=0; maximum=0; writes=[]
        async def write(characteristic,payload,response):
            nonlocal active,maximum
            active+=1; maximum=max(maximum,active)
            await asyncio.sleep(0)
            writes.append((payload,response));active-=1
        client=types.SimpleNamespace(is_connected=True,write_gatt_char=write)
        service=self.runtime.BleService(lambda *args:None,None)
        service._client=client; service._write_char=object();service._write_lock=asyncio.Lock()
        self.runtime.ble_connected.set()
        self.runtime.ble_notify_handler("[SYSTEM READY]")
        self.runtime.ble_notify_handler("[IDLE]")
        packet = self.runtime.manual_start.request(True)
        await asyncio.gather(service._write_message("P:1|F=C|B=C"),
                             service._write_message("[RESET:12345]"), service._write_message(packet))
        self.assertEqual(maximum,1)
        self.assertIn((packet.encode(), True), writes)
        self.assertTrue(all(response for _,response in writes))
        with self.assertRaises(ValueError): await service._write_message("SENSOR:US=2\nGO\nGO")

    async def test_automatic_disposal_rechecks_base_and_echo_age_at_the_gatt_write(self):
        runtime = self.runtime
        clock = [100.0]
        writes = []

        async def write(characteristic, payload, response):
            self.assertTrue(response)
            writes.append(payload.decode("ascii"))

        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        runtime.ble_connected.set()
        with patch.object(runtime.time, "monotonic", side_effect=lambda: clock[0]):
            runtime.ble_notify_handler("[SYSTEM READY]")
            runtime.ble_notify_handler("[IDLE]")
            runtime.ble_notify_handler("[DISPOSAL READY:1]")
            for when, distance in ((88, 40), (91, 39), (94, 39), (97, 39), (100, 38)):
                runtime.sensor_tracker.ingest("ultrasonic", distance, when)
            await service._write_message("SENSOR:")
            runtime.place_record.set_by_operator("POINT_B")
            await service._write_message("SENSOR:")
            runtime.place_record.set_by_operator("POINT_A")
            await service._write_message("SENSOR:")
            async with service._write_lock:
                delayed = asyncio.create_task(service._write_message("SENSOR:"))
                await asyncio.sleep(0)
                clock[0] = 100.2
                runtime.sensor_tracker.ingest("ultrasonic", 999, clock[0])
            await delayed
            runtime.request_operator_action("ESTOP")
            await service._write_message("SENSOR:")
        # AUTO is independent of qualification. A no-echo report while the write waited
        # withdraws qualification even though the full-bin indication is still held.
        self.assertEqual(writes, [
            "SENSOR:US=39.00|AUTO=0|Q=10", "SENSOR:US=39.00|AUTO=0|Q=10", "SENSOR:US=39.00|AUTO=1|Q=10",
            "SENSOR:US=39.00|AUTO=1|Q=00", "SENSOR:US=39.00|AUTO=0|Q=00",
        ])

    async def test_automatic_gas_disposal_rechecks_samples_and_stop_at_the_gatt_write(self):
        runtime = self.runtime
        clock = [99.5]
        writes = []

        async def write(characteristic, payload, response):
            self.assertTrue(response)
            writes.append(payload.decode("ascii"))

        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        runtime.ble_connected.set()
        runtime.place_record.set_by_operator("POINT_A")
        with patch.object(runtime.time, "monotonic", side_effect=lambda: clock[0]):
            runtime.ble_notify_handler("[SYSTEM READY]")
            runtime.ble_notify_handler("[IDLE]")
            runtime.ble_notify_handler("[DISPOSAL READY:1]")
            for when in (90, 92, 95, 98, 99.5):
                runtime.sensor_tracker.ingest("mq137", 700, when)
            await service._write_message("SENSOR:")
            clock[0] = 100.0
            runtime.sensor_tracker.ingest("mq137", 700, clock[0])
            await service._write_message("SENSOR:")
            runtime.place_record.set_by_operator("POINT_B")
            await service._write_message("SENSOR:")
            runtime.place_record.set_by_operator("POINT_A")
            async with service._write_lock:
                delayed = asyncio.create_task(service._write_message("SENSOR:"))
                await asyncio.sleep(0)
                clock[0] = 100.2
                runtime.sensor_tracker.ingest("mq137", 640, clock[0])
            await delayed
            clock[0] = 100.3
            runtime.sensor_tracker.ingest("mq137", 700, clock[0])
            runtime.request_operator_action("ESTOP")
            await service._write_message("SENSOR:")
        self.assertEqual(writes, [
            "SENSOR:US=999|AUTO=1|GAS=1|Q=00", "SENSOR:US=999|AUTO=1|GAS=1|Q=01",
            "SENSOR:US=999|AUTO=0|GAS=1|Q=01", "SENSOR:US=999|AUTO=1|GAS=1|Q=00",
            "SENSOR:US=999|AUTO=0|GAS=1|Q=00",
        ])

    async def test_start_expiring_behind_another_write_is_never_delivered(self):
        runtime = self.runtime
        writes = []

        async def write(*args, **kwargs):
            writes.append(args)

        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        runtime.ble_connected.set()
        runtime.manual_start.note_ready(100)
        runtime.manual_start.note_state("IDLE", 100)
        packet = runtime.manual_start.request(True, 100)
        with patch("bridge_core.time.monotonic", return_value=103):
            await service._write_message(packet)
        self.assertEqual(writes, [])
        self.assertFalse(runtime.manual_start.status(True, 103)["pending"])

    async def test_a_second_queued_copy_cannot_repeat_a_start_attempt(self):
        runtime = self.runtime
        writes = []

        async def write(characteristic, payload, **kwargs):
            writes.append(payload)

        service = runtime.BleService(lambda *args: None, None)
        service._client = types.SimpleNamespace(is_connected=True, write_gatt_char=write)
        service._write_char = object()
        service._write_lock = asyncio.Lock()
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        packet = runtime.manual_start.request(True)
        await service._write_message(packet)
        await service._write_message(packet)
        self.assertEqual(writes, [packet.encode()])
        self.assertTrue(runtime.manual_start.status(True)["pending"])

    async def test_failed_start_write_is_not_automatically_retried(self):
        runtime = self.runtime
        service = runtime.BleService(lambda *args: None, None)
        service._stop_event = asyncio.Event()
        service._write_lock = asyncio.Lock()
        service._write_char = object()
        writes = []

        async def fail(characteristic, payload, **kwargs):
            writes.append(payload)
            if payload == b"[OP STATUS]":
                return
            service._stop_event.set()
            raise TimeoutError("uncertain write")

        service._client = client = types.SimpleNamespace(is_connected=True, write_gatt_char=fail)
        runtime.ble_connected.set()
        runtime.place_record.set_by_operator("POINT_A")  # Go starts only from the Base
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.request_manual_start()
        await service._drain_loop(client)
        self.assertEqual(sum(packet.startswith(b"[START:") for packet in writes), 1)
        with self.assertRaises(queue.Empty):
            runtime.ble_send_queue.get_nowait()

    async def test_lost_start_ack_is_recovered_by_a_query_without_replaying_start(self):
        runtime = self.runtime
        service = runtime.BleService(lambda *args: None, runtime.ble_notify_handler)
        service._stop_event = asyncio.Event()
        service._write_lock = asyncio.Lock()
        service._write_char = object()
        runtime.ble_connected.set()
        runtime.place_record.set_by_operator("POINT_A")  # Go starts only from the Base
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.request_manual_start()
        writes = []

        async def receive(characteristic, payload, **kwargs):
            writes.append(payload.decode())
            if payload.startswith(b"[START STATUS:"):
                request_id = payload.decode()[14:-1]
                runtime.ble_notify_handler(f"[START ACK:{request_id}]")
                runtime.ble_notify_handler("[RUNNING]")
                service._stop_event.set()

        service._client = client = types.SimpleNamespace(is_connected=True, write_gatt_char=receive)
        # Allow the real service loop to tick, without waiting on BLE hardware.
        try:
            await asyncio.wait_for(service._drain_loop(client), timeout=1.5)
        except asyncio.TimeoutError:
            self.fail("A lost acknowledgement left the start pending without querying the executor")
        self.assertEqual(sum(message.startswith("[START:") for message in writes), 1)
        self.assertTrue(any(message.startswith("[START STATUS:") for message in writes))
        self.assertFalse(runtime.manual_start.status(True)["pending"])
        self.assertEqual(runtime._robot_state, "OUTBOUND")

    async def test_uncertain_start_write_queries_the_result_instead_of_resending(self):
        runtime = self.runtime
        service = runtime.BleService(lambda *args: None, runtime.ble_notify_handler)
        service._stop_event = asyncio.Event()
        service._write_lock = asyncio.Lock()
        service._write_char = object()
        writes = []

        async def receive(characteristic, payload, **kwargs):
            writes.append(payload.decode())
            if payload.startswith(b"[START:"):
                # Delivery is uncertain; a timeout cannot establish that the
                # executor did not consume it, so never send START again.
                runtime.ble_notify_handler("[RUNNING]")
                raise TimeoutError("acknowledged write result lost")
            if payload.startswith(b"[START STATUS:"):
                runtime.ble_notify_handler(f"[START ACK:{payload.decode()[14:-1]}]")
                service._stop_event.set()

        service._client = client = types.SimpleNamespace(is_connected=True, write_gatt_char=receive)
        runtime.ble_connected.set()
        runtime.place_record.set_by_operator("POINT_A")  # Go starts only from the Base
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.request_manual_start()
        await asyncio.wait_for(service._drain_loop(client), timeout=1.5)
        self.assertEqual(sum(message.startswith("[START:") for message in writes), 1)
        self.assertTrue(any(message.startswith("[START STATUS:") for message in writes))
        self.assertFalse(runtime.manual_start.status(True)["pending"])
        self.assertEqual(runtime._robot_state, "OUTBOUND")

    async def test_failed_urgent_write_never_reinserts_old_sequence(self):
        service=self.runtime.BleService(lambda *args:None,None)
        self.runtime.ble_send_queue.put_nowait("P:5|F=O|B=C",urgent=True)
        await service._urgent_write("P:4|F=C|B=C")
        self.assertEqual(self.runtime.ble_send_queue.get_nowait(),"P:5|F=O|B=C")
        self.assertTrue(self.runtime._status_requested.is_set())

    async def test_steering_write_respects_negotiated_no_response_limit(self):
        writes=[]
        async def write(characteristic,payload,response): writes.append(response)
        service=self.runtime.BleService(lambda *args:None,None)
        service._client=types.SimpleNamespace(is_connected=True,write_gatt_char=write)
        service._write_lock=asyncio.Lock()
        steering="S:1|L=1.10|R=1.80|F=2.50|B=2.50"
        service._write_char=types.SimpleNamespace(max_write_without_response_size=20)
        await service._write_message(steering)
        service._write_char=types.SimpleNamespace(max_write_without_response_size=244)
        await service._write_message(steering)
        self.assertEqual(writes,[True,False])

if __name__ == "__main__": unittest.main()
