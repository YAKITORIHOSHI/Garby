"""Production Firebase mapping/transactions with an in-memory network boundary."""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import json
import os
from pathlib import Path
import queue
import re
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import patch
from test_runtime import load_runtime
import firebase_support


class FirebaseContractTests(unittest.TestCase):
    def setUp(self):
        self.runtime = load_runtime()
        self.manager = self.runtime.FirebaseManager.__new__(self.runtime.FirebaseManager)
        self.manager._init_cloud_health()
        self.manager._last_write_error_log = 0.0
        self.manager._status_lock = threading.Lock()
        self.manager._last_status_fields = {}
        self.writes = []
        self.manager._root = types.SimpleNamespace(update=lambda data: self.writes.append(dict(data)))
        self.manager._writer = self.runtime.CoalescingUpdateWorker(self.manager._commit_root_update)
        self.addCleanup(self.manager.close)

    def snapshot(self):
        self.manager.close()
        result = {}
        for batch in self.writes:
            result.update(batch)
        return result

    def test_manager_passes_the_discovered_key_to_the_admin_sdk(self):
        certificates = []
        self.runtime.firebase_admin = types.SimpleNamespace(
            _apps={}, initialize_app=lambda *args: None)
        self.runtime.credentials = types.SimpleNamespace(
            Certificate=lambda path: certificates.append(path) or object())
        self.runtime.db = types.SimpleNamespace(reference=lambda path: self.manager._root)
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            (base / "Firebase").mkdir()
            key = base / "Firebase" / "renamed-key.json"
            key.write_text('{"type":"service_account"}')
            with patch.object(firebase_support, "__file__", str(base / "firebase_support.py")), \
                 patch.dict(os.environ, {}, clear=True):
                manager = self.runtime.FirebaseManager()
                self.addCleanup(manager.close)
        self.assertEqual(certificates, [str(key)])

    def test_cloud_health_requires_success_expires_and_reports_failure(self):
        self.manager._init_cloud_health()
        self.assertEqual(self.manager.cloud_health()["state"], "Connecting")
        with patch.object(self.runtime.time, "monotonic", return_value=100):
            self.manager._cloud_call(lambda: None)
            self.assertTrue(self.manager.cloud_health()["online"])
            self.assertEqual(self.manager.cloud_health().get("last_success_at"), 100)
            with self.assertRaises(OSError):
                self.manager._cloud_call(lambda: (_ for _ in ()).throw(OSError("offline")))
            self.assertFalse(self.manager.cloud_health()["online"])
            self.manager._cloud_call(lambda: None)
        with patch.object(self.runtime.time, "monotonic", return_value=161):
            self.assertEqual(self.manager.cloud_health()["state"], "Stale")

    def test_a_lost_network_is_one_warning_and_its_end_one_info_line(self):
        # 2026-12-03: a phone hotspot losing packets made every cloud loop's retry an ERROR
        # with a traceback, and urllib3 added a WARNING for each retry.
        runtime = self.runtime

        class UnavailableError(Exception):           # firebase_admin's, matched by name
            pass

        def offline(*_args, **_kwargs):
            raise UnavailableError("Failed to establish a connection")

        class Offline:
            def __getattr__(self, _name):
                return offline

        class OnePass:
            count = 0
            def is_set(self):
                return self.count >= 1
            def wait(self, _seconds):
                self.count += 1

        with self.assertLogs(runtime.logger, "INFO") as caught:
            for _ in range(3):
                with self.assertRaises(UnavailableError):
                    self.manager._cloud_call(offline)
            self.manager._cloud_call(lambda: None)
            with patch.object(runtime, "firebase", Offline()):
                runtime.firebase_disposal_command_loop(OnePass())
                runtime.firebase_control_loop(OnePass())
            with self.assertRaises(UnavailableError):
                self.manager._root = types.SimpleNamespace(update=offline)
                self.manager._commit_root_update({"a": 1})
        levels = [r.levelname for r in caught.records]
        self.assertNotIn("ERROR", levels)
        self.assertEqual([r.getMessage().split(" (")[0] for r in caught.records
                          if r.getMessage().startswith("Firebase")][:2],
                         ["Firebase unreachable", "Firebase reachable again after 0 s"])
        self.assertTrue(runtime.cloud_unreachable(UnavailableError()))
        self.assertTrue(runtime.cloud_unreachable(TimeoutError()))
        self.assertFalse(runtime.cloud_unreachable(ValueError("a defect")))
        import logging
        self.assertGreaterEqual(logging.getLogger("urllib3.connectionpool").getEffectiveLevel(), logging.ERROR)

    def test_sensor_batch_matches_dashboard_and_legacy_paths(self):
        self.manager.update_raspi_sensors(air_quality=12, ammonia=3, methane=4, ultrasonic_distance=25)
        result = self.snapshot()
        for sensor, legacy, value in (
            ('mq135', 'MQ135_SENSOR/AIR_QUALITY', 12),
            ('mq137', 'MQ137/AMMONIA', 3),
            ('mq4', 'MQ4_SENSOR/METHANE', 4),
            ('level', 'ULTRASONIC_SENSOR/CM_DISTANCE', 25),
        ):
            self.assertEqual(result[f'devices/garby-bin-01/sensors/{sensor}/value'], value)
            self.assertEqual(result[f'RASPI/VALUES/{legacy}'], value)
            self.assertGreater(result[f'devices/garby-bin-01/sensors/{sensor}/updatedAt'], 0)
        self.assertEqual(result["devices/garby-bin-01/sensors/level/noEchoAt"], 0)
        self.assertFalse(any('/commands/' in path for path in result))

    def test_bin_no_echo_arrives_from_serial_with_its_own_dashboard_status(self):
        stop = threading.Event()
        reports = iter([b"ULTRASONIC:999\n"] * 3)

        def read_no_echo(_size=None):
            line = next(reports, None)
            if line is None:
                stop.set()
            return line or b""

        self.runtime.find_sensor_port = lambda: "/dev/ttyUSB-test"
        self.runtime.serial.Serial = lambda **_kwargs: types.SimpleNamespace(
            readline=read_no_echo, reset_input_buffer=lambda: None, close=lambda: None
        )
        self.runtime.firebase = self.manager
        self.runtime.receiveSerial(stop)
        self.assertIsNone(self.runtime.latest_sensor_readings["ultrasonic"])

        result = self.snapshot()
        prefix = "devices/garby-bin-01/sensors/level/"
        self.assertEqual(result[prefix + "value"], 999.0)
        self.assertGreater(result[prefix + "updatedAt"], 0)
        self.assertEqual(result[prefix + "noEchoAt"], result[prefix + "updatedAt"])
        self.assertEqual(result["RASPI/VALUES/ULTRASONIC_SENSOR/CM_DISTANCE"], 999.0)

    def test_split_bin_frames_publish_only_complete_echo_or_timeout(self):
        stop = threading.Event()
        fragments = iter((b"ULTRASONIC:9", b"", b"99\r\n") * 3 + (b"ULTRA", b"SONIC:74.5\r\n") * 3)

        def readline(_size=None):
            fragment = next(fragments, None)
            if fragment is None:
                stop.set()
                return b""
            return fragment

        self.runtime.find_sensor_port = lambda: "/dev/ttyUSB-test"
        self.runtime.serial.Serial = lambda **_kwargs: types.SimpleNamespace(
            readline=readline, reset_input_buffer=lambda: None, close=lambda: None
        )
        self.runtime.firebase = self.manager
        self.manager._update = lambda data: self.writes.append(dict(data))
        self.runtime.receiveSerial(stop)

        prefix = "devices/garby-bin-01/sensors/level/"
        level_reports = [batch for batch in self.writes if prefix + "value" in batch]
        live_values = [batch[prefix + "value"] for batch in level_reports if batch[prefix + "updatedAt"]]
        self.assertEqual(live_values, [999.0, 74.5])
        timeout, echo = level_reports[-2:]
        self.assertEqual(timeout[prefix + "noEchoAt"], timeout[prefix + "updatedAt"])
        self.assertEqual(echo[prefix + "noEchoAt"], 0)
        self.assertEqual(self.runtime.latest_sensor_readings["ultrasonic"], 74.5)
        self.assertEqual([echo for _, echo in self.runtime.sensor_tracker._bin_reports], [None] * 3 + [74.5] * 3)

    def test_bin_reader_discards_overlong_and_expired_lines(self):
        stop = threading.Event()
        start = now = time.monotonic()
        stale_after = self.runtime.SENSOR_OFFLINE_DB_DELAY_S
        fragments = iter((
            (0.0, b"ULTRASONIC:5"),
            (0.3, b" " * 161),
            (0.4, b"ULTRASONIC:2\n"),  # tail of the overlong line
            (1.0, b"ULTRASONIC:7"),
            (stale_after + 2.0, b"2\n"),  # finish the stale line
            (stale_after + 2.1, b"ULTRASONIC:81\n"),
            (stale_after + 2.2, b"ULTRASONIC:81\n"),
            (stale_after + 2.3, b"ULTRASONIC:81\n"),
        ))

        def readline(_size=None):
            nonlocal now
            reading = next(fragments, None)
            if reading is None:
                stop.set()
                return b""
            elapsed, fragment = reading
            now = start + elapsed
            return fragment

        self.runtime.find_sensor_port = lambda: "/dev/ttyUSB-test"
        self.runtime.serial.Serial = lambda **_kwargs: types.SimpleNamespace(
            readline=readline, reset_input_buffer=lambda: None, close=lambda: None
        )
        self.runtime.firebase = self.manager
        self.manager._update = lambda data: self.writes.append(dict(data))
        clock = types.SimpleNamespace(monotonic=lambda: now, time=time.time)
        with patch.object(self.runtime, "time", clock):
            self.runtime.receiveSerial(stop)

        prefix = "devices/garby-bin-01/sensors/level/"
        live_values = [batch[prefix + "value"] for batch in self.writes if batch.get(prefix + "updatedAt")]
        self.assertEqual(live_values, [81.0])
        self.assertEqual([echo for _, echo in self.runtime.sensor_tracker._bin_reports], [81.0] * 3)

    def test_unavailable_bin_clears_freshness_while_gas_keeps_reporting(self):
        self.manager.update_raspi_sensors(ultrasonic_distance=999.0, methane=4)
        result = self.snapshot()
        prefix = "devices/garby-bin-01/sensors/level/"
        self.assertEqual(result[prefix + "value"], 999.0)
        self.assertEqual(result[prefix + "updatedAt"], 0)
        self.assertEqual(result[prefix + "noEchoAt"], 0)
        self.assertEqual(result["RASPI/VALUES/ULTRASONIC_SENSOR/updatedAt"], 0)
        self.assertGreater(result["devices/garby-bin-01/sensors/mq4/updatedAt"], 0)

    def test_unavailable_weight_invalidates_all_timestamp_mirrors(self):
        self.manager.update_mcu_load_cell(-1)
        result = self.snapshot()
        for path in ('MCU/VALUES/updatedAt', 'RASPI/VALUES/LOAD_CELL/updatedAt',
                     'devices/garby-bin-01/sensors/weight/updatedAt'):
            self.assertEqual(result[path], 0)
        self.assertEqual(result['devices/garby-bin-01/sensors/weight/value'], -1)

    def test_dashboard_weight_refreshes_in_motion_and_while_stopped(self):
        self.runtime.firebase = self.manager
        self.manager._update = lambda data: self.writes.append(dict(data))
        self.runtime.ble_connected.set()
        now = 100.0
        start = now
        clock = types.SimpleNamespace(monotonic=lambda: now, time=lambda: 1000.0 + now)
        prefix = "devices/garby-bin-01/sensors/weight/"
        with patch.object(self.runtime, "time", clock):
            self.runtime.ble_notify_handler("LOAD_CELL:2.50")
            now += 1.0
            self.runtime.ble_notify_handler("LOAD_CELL:2.52")
            self.assertEqual(len(self.writes), 1)

            for index, (state, hold, stopped) in enumerate((
                ("OUTBOUND", "", False),
                ("OUTBOUND", "LiDAR obstacle", False),
                ("RETURNING", "", False),
                ("IDLE", "", True),
            ), 1):
                with self.subTest(state=state, hold=hold, stopped=stopped):
                    now = start + index * 5.0
                    self.runtime._robot_state = state
                    self.runtime._motion_hold = hold
                    self.runtime.operator_control.local_stop = stopped
                    self.runtime.ble_notify_handler("LOAD_CELL:2.52")
                    self.assertEqual(self.writes[-1][prefix + "value"], 2.52)
                    self.assertEqual(self.writes[-1][prefix + "updatedAt"], int(clock.time() * 1000))

            now += 1.0
            self.runtime.ble_notify_handler("LOAD_CELL:-1.00")
            self.assertEqual(self.writes[-1][prefix + "updatedAt"], 0)
            now += 1.0
            self.runtime.ble_notify_handler("LOAD_CELL:0.00")
            self.assertEqual(self.writes[-1][prefix + "value"], 0.0)
            self.assertEqual(self.writes[-1][prefix + "updatedAt"], int(clock.time() * 1000))
        self.assertTrue(self.runtime.operator_control.blocks_motion())
        with self.assertRaises(queue.Empty):
            self.runtime.ble_send_queue.get_nowait()

    def test_bin_and_gas_dashboard_values_refresh_from_serial_during_route_and_stops(self):
        stop = threading.Event()
        self.runtime.firebase = self.manager
        self.manager._update = lambda data: self.writes.append(dict(data))
        sensors = (("ULTRASONIC", "level", 25), ("MQ4", "mq4", 4),
                   ("MQ135", "mq135", 12), ("MQ137", "mq137", 3))
        states = (("OUTBOUND", "", False), ("OUTBOUND", "LiDAR obstacle", False), ("IDLE", "", True))
        start = now = float(int(time.monotonic()))   # whole seconds: 5.0 s steps are exact at any uptime
        clock = types.SimpleNamespace(monotonic=lambda: now, time=lambda: 1000.0 + (now - start))
        # The bin's level needs three echoes; then it holds still while they stay close.
        frames = iter([(0.0, *states[0], "ULTRASONIC:25\n")] * 2 +
                      [(index * 5.0 + channel * 0.125, state, hold, stopped, f"{label}:{value + index}\n")
                       for index, (state, hold, stopped) in enumerate(states)
                       for channel, (label, _, value) in enumerate(sensors)])

        def readline(_size=None):
            nonlocal now
            frame = next(frames, None)
            if frame is None:
                stop.set()
                return b""
            seconds, state, hold, stopped, report = frame
            now = start + seconds
            self.runtime._robot_state = state
            self.runtime._motion_hold = hold
            self.runtime.operator_control.local_stop = stopped
            return report.encode()

        self.runtime.find_sensor_port = lambda: "/dev/ttyUSB-test"
        self.runtime.serial.Serial = lambda **_kwargs: types.SimpleNamespace(
            readline=readline, reset_input_buffer=lambda: None, close=lambda: None)
        with patch.object(self.runtime, "time", clock):
            self.runtime.receiveSerial(stop)

        for channel, (_, sensor, value) in enumerate(sensors):
            with self.subTest(sensor=sensor):
                prefix = f"devices/garby-bin-01/sensors/{sensor}/"
                sentinel = 999 if sensor == "level" else -1
                samples = [(batch[prefix + "value"], batch[prefix + "updatedAt"])
                           for batch in self.writes if prefix + "value" in batch
                           and batch[prefix + "value"] != sentinel]
                self.assertEqual(samples, [(value + (index if sensor != "level" else 0),
                                            1000000 + index * 5000 + channel * 125)
                                           for index in range(len(states))])

    def test_readiness_and_heartbeat_do_not_grant_motion(self):
        self.manager.update_robot_state('AT_DESTINATION')
        self.manager.update_raspi_heartbeat({'lidarHealthy': False, 'bleConnected': False})
        result = self.snapshot()
        self.assertTrue(result['devices/garby-bin-01/status/isReadyToReturn'])
        self.assertFalse(result['devices/garby-bin-01/status/lidarHealthy'])
        self.assertGreater(result['devices/garby-bin-01/status/lastSeen'], 0)
        self.assertFalse(any('/commands/' in path or path == 'APP/resetState' for path in result))

    def test_firebase_failure_retries_real_writer_without_dropping_update(self):
        attempts = []
        succeeded = threading.Event()
        def network(data):
            attempts.append(dict(data))
            if len(attempts) == 1:
                raise OSError('simulated outage')
            self.writes.append(dict(data)); succeeded.set()
        self.manager._root = types.SimpleNamespace(update=network)
        self.manager.update_mcu_states(is_blocked=True)
        self.assertTrue(succeeded.wait(3), 'writer never recovered')
        self.assertGreaterEqual(len(attempts), 2)
        self.assertTrue(self.snapshot()['MCU/STATES/isBlocked'])

    def test_outbound_completion_publishes_point_b(self):
        self.runtime.firebase = self.manager
        self.runtime.ble_notify_handler('[OUTBOUND COMPLETE]')
        self.manager.close()
        result = {key: value for batch in self.writes for key, value in batch.items()}
        prefix = 'devices/garby-bin-01/status/'
        self.assertEqual(result[prefix + 'location'], 'POINT_B')
        self.assertFalse(result[prefix + 'isAtStation'])
        self.assertEqual(result[prefix + 'lastArrival']['point'], 'POINT_B')

    def test_only_explicit_arrival_marks_station_and_route_motion_clears_it(self):
        prefix = 'devices/garby-bin-01/status/'
        self.runtime.firebase = self.manager
        for notice in ('[RUNNING]', '[RETURNING]', '[REVERSING]'):
            with self.subTest(notice=notice):
                updates = []
                with patch.object(self.manager, '_update', side_effect=lambda data, **kw: updates.append(data)):
                    self.runtime.ble_notify_handler('[IDLE]')
                    self.runtime.ble_notify_handler('[RETURN COMPLETE]')
                    self.assertTrue(updates[-1][prefix + 'isAtStation'])
                    self.runtime.ble_notify_handler(notice)
                    self.runtime.ble_notify_handler('[RETURN COMPLETE]')  # delayed old event
                result = {key: value for batch in updates for key, value in batch.items()}
                self.assertEqual(result[prefix + 'location'], 'IN_TRANSIT')
                self.assertFalse(result[prefix + 'isAtStation'])
                self.assertFalse(any('/commands/' in path for batch in updates for path in batch))

    def test_repeated_status_preserves_the_original_arrival_confirmation_time(self):
        prefix = 'devices/garby-bin-01/status/'
        updates = []
        self.runtime.firebase = self.manager
        with patch.object(self.manager, '_update', side_effect=lambda data, **kw: updates.append(data)):
            with patch.object(self.runtime.place_record, '_clock', return_value=1000.0):
                self.runtime.ble_notify_handler('[IDLE]')
                self.runtime.ble_notify_handler('[RETURN COMPLETE]')
            with patch.object(self.runtime.place_record, '_clock', return_value=1010.0):
                self.runtime.ble_notify_handler('[IDLE]')
                self.runtime.ble_notify_handler('[RETURN COMPLETE]')
        result = {key: value for batch in updates for key, value in batch.items()}
        self.assertEqual(result[prefix + 'lastArrival']['confirmedAt'], 1000000)
        self.assertNotIn(prefix + 'lastArrival', updates[-1])

    def test_boot_and_reset_acknowledgement_do_not_report_station(self):
        self.runtime.firebase = self.manager
        for notice in ('[MCU READY]', '[IDLE]', '[RESET ACK:1234]', '[RESET DONE:1234]'):
            self.runtime.ble_notify_handler(notice)
        result = self.snapshot()
        prefix = 'devices/garby-bin-01/status/'
        self.assertNotIn(prefix + 'location', result)
        self.assertNotIn(prefix + 'isAtStation', result)
        self.assertNotIn(prefix + 'lastArrival', result)

    def test_idle_alone_cannot_claim_station_and_return_completion_is_replayed(self):
        self.runtime.firebase = self.manager
        prefix = 'devices/garby-bin-01/status/'
        # Boot, release and a developer test all produce IDLE without proving arrival.
        self.runtime.ble_notify_handler('[IDLE]')
        self.runtime.ble_notify_handler('[RETURN COMPLETE]')
        self.runtime.ble_notify_handler('[IDLE]')
        self.runtime.ble_notify_handler('[RETURN COMPLETE]')
        result = self.snapshot()
        self.assertEqual(result[prefix + 'robotState'], 'IDLE')
        self.assertEqual(result[prefix + 'location'], 'POINT_A')
        self.assertTrue(result[prefix + 'isAtStation'])
        self.assertEqual(result[prefix + 'lastArrival']['source'], 'RETURN_COMPLETE')

    def test_idle_and_unexpected_completion_never_invent_an_arrival(self):
        self.runtime.firebase = self.manager
        self.runtime.ble_notify_handler('[IDLE]')
        self.runtime.ble_notify_handler('[RETURNING]')
        self.runtime.ble_notify_handler('[RETURN COMPLETE]')  # no completed/idle state
        self.runtime.ble_notify_handler('[ROUTE FAULT]')
        self.runtime.ble_notify_handler('[IDLE]')
        result = self.snapshot()
        prefix = 'devices/garby-bin-01/status/'
        self.assertEqual(result[prefix + 'location'], 'IN_TRANSIT')
        self.assertFalse(result[prefix + 'isAtStation'])
        self.assertNotIn(prefix + 'lastArrival', result)

    def test_motion_and_disconnect_preserve_in_transit_and_last_arrival(self):
        self.runtime.firebase = self.manager
        self.runtime.ble_notify_handler('[OUTBOUND COMPLETE]')
        self.runtime.ble_notify_handler('[RETURNING]')
        self.runtime.publish_robot_state('UNKNOWN')
        result = self.snapshot()
        prefix = 'devices/garby-bin-01/status/'
        self.assertEqual(result[prefix + 'location'], 'IN_TRANSIT')
        self.assertFalse(result[prefix + 'isAtStation'])
        self.assertEqual(result[prefix + 'lastArrival']['point'], 'POINT_B')

    def test_parked_location_survives_generic_idle_and_unknown_on_restart(self):
        self.runtime.firebase = self.manager
        self.runtime.ble_notify_handler('[OUTBOUND COMPLETE]')
        from route_place import RoutePlace
        self.runtime.place_record = RoutePlace(self.runtime.place_record.path)
        for notice in ('[MCU READY]', '[IDLE]', '[TESTING]', '[IDLE]'):
            self.runtime.ble_notify_handler(notice)
        result = self.snapshot()
        prefix = 'devices/garby-bin-01/status/'
        self.assertEqual(result[prefix + 'location'], 'POINT_B')
        self.assertFalse(result[prefix + 'isAtStation'])
        self.assertEqual(result[prefix + 'lastArrival']['source'], 'OUTBOUND_COMPLETE')

    def test_failed_first_place_read_can_recover_without_erasing_database_arrival(self):
        prefix = 'devices/garby-bin-01/status/'
        arrival = {'point': 'POINT_B', 'confirmedAt': 123000, 'source': 'OUTBOUND_COMPLETE'}
        updates = []
        with patch.object(self.manager, '_update', side_effect=lambda data, **kw: updates.append(data)), \
                patch.object(self.manager, 'get_route_place',
                             side_effect=[OSError('offline'), ('POINT_B', arrival, 123000)]):
            self.manager.update_robot_state('UNKNOWN')
            with self.assertRaises(OSError):
                self.manager.refresh_route_place_if_unknown()
            self.assertFalse(any(prefix + 'location' in update for update in updates))
            self.assertTrue(self.manager.refresh_route_place_if_unknown())
        result = {key: value for batch in updates for key, value in batch.items()}
        self.assertEqual(result[prefix + 'location'], 'POINT_B')
        self.assertEqual(result[prefix + 'locationUpdatedAt'], 123000)
        self.assertEqual(result[prefix + 'lastArrival']['confirmedAt'], 123000)

    def test_cloud_place_read_cannot_override_route_evidence_that_arrives_during_it(self):
        def read_then_route():
            self.runtime.publish_robot_state('OUTBOUND')
            return 'POINT_B', {'point': 'POINT_B', 'confirmedAt': 100}, 100
        with patch.object(self.manager, 'get_route_place', side_effect=read_then_route), \
                patch.object(self.manager, 'update_route_place') as publish:
            self.assertFalse(self.manager.refresh_route_place_if_unknown())
        publish.assert_not_called()
        self.assertEqual(self.runtime.place_record.point, 'IN_TRANSIT')

    def test_cloud_place_read_leaves_an_existing_local_record_in_charge(self):
        self.runtime.place_record.on_return_complete()
        with patch.object(self.manager, 'get_route_place') as read:
            self.assertFalse(self.manager.refresh_route_place_if_unknown())
        read.assert_not_called()
        self.assertEqual(self.runtime.place_record.point, 'POINT_A')

    def test_connection_worker_retries_initial_place_read_without_other_workers(self):
        waits = []
        class Stop:
            stopped = False
            def is_set(self):
                return self.stopped
            def wait(self, timeout=None):
                waits.append(timeout)
                if timeout is None:
                    self.stopped = True
                return self.stopped
        arrival = {'point': 'POINT_B', 'confirmedAt': 123000, 'source': 'OUTBOUND_COMPLETE'}
        with patch.object(self.runtime, 'firebase_admin', types.SimpleNamespace()), \
                patch.object(self.runtime, 'FirebaseManager', return_value=self.manager), \
                patch.object(self.manager, 'get_route_place', side_effect=[
                    OSError('offline'), ('POINT_B', arrival, 123000)]) as read, \
                patch.object(self.manager, 'get_raspi_launch_time', return_value='already-set'):
            self.runtime.firebase_connection_loop(Stop())
        self.assertEqual(read.call_count, 2)
        self.assertEqual(waits, [30.0, None])
        result = self.snapshot()
        prefix = 'devices/garby-bin-01/status/'
        self.assertEqual(result[prefix + 'location'], 'POINT_B')
        self.assertEqual(result[prefix + 'lastArrival']['confirmedAt'], 123000)

    def test_terminal_or_replaced_return_requests_are_not_overwritten(self):
        for current in ({'requestedAt': 20, 'status': 'pending'},
                        {'requestedAt': 10, 'status': 'failed'},
                        {'requestedAt': 10, 'status': 'done'}):
            with self.subTest(current=current):
                saved = dict(current)
                def transaction(callback):
                    updated = callback(dict(saved)); saved.clear(); saved.update(updated)
                    return saved
                self.runtime.db = types.SimpleNamespace(reference=lambda path: types.SimpleNamespace(transaction=transaction))
                self.manager.mark_reset_ack('garby-bin-01', 10)
                self.assertEqual(saved, current)

    def test_return_transition_preserves_request_identity(self):
        saved = {'requestedAt': 10, 'status': 'pending', 'requestedBy': 'test-operator'}
        def transaction(callback):
            updated = callback(dict(saved)); saved.clear(); saved.update(updated)
            return saved
        self.runtime.db = types.SimpleNamespace(reference=lambda path: types.SimpleNamespace(transaction=transaction))
        self.assertTrue(self.manager.mark_reset_ack('garby-bin-01', 10))
        self.assertTrue(self.manager.mark_reset_done('garby-bin-01', 10))
        self.assertEqual(saved['requestedBy'], 'test-operator')
        self.assertEqual(saved['status'], 'done')

    def test_android_and_pi_target_same_database_and_device(self):
        mobile_root = os.environ.get('GARBY_MOBILE_APP_ROOT')
        if not mobile_root:
            self.skipTest('Optional cross-repository check: set GARBY_MOBILE_APP_ROOT to a separate app checkout')
        android = Path(mobile_root) / 'app'
        config = json.loads((android / 'google-services.json').read_text())
        constants = (android / 'src/main/java/com/thesis/garby/realtime/Constants.kt').read_text()
        url = re.search(r'const val DATABASE_URL = "([^"]+)"', constants).group(1)
        device = re.search(r'const val DEFAULT_DEVICE_ID = "([^"]+)"', constants).group(1)
        self.assertEqual(url.rstrip('/'), self.manager.DEFAULT_DATABASE_URL.rstrip('/'))
        self.assertEqual(config['project_info']['firebase_url'].rstrip('/'), url.rstrip('/'))
        self.assertEqual(device, self.runtime.RESET_DEVICE_ID)


if __name__ == '__main__':
    unittest.main()
