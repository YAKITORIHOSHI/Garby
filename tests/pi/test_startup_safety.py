"""Start-up and power-pull safety (2026-11-27, docs/startup-safety-2026-11-27.md).

Each case names the evidence it comes from. Where a defect is behavioural, the test fails on
the code before this change (artifacts/startup-safety-2026-11-27/VERIFICATION.md).
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import json
import logging
import os
import queue
import re
import tempfile
import threading
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import clock_state
import power_watch
import startup_report
from bridge_core import SensorTransitionTracker
from cloud_control import OperatorRelay
from disposal_support import DisposalRelay
from run_record import RunRecord

from test_runtime import load_runtime


class FakeClock:
    def __init__(self, now=1000.0):
        self.now = now

    def __call__(self):
        return self.now


def _logs(logger_name="garby-test"):
    log = logging.getLogger(logger_name)
    log.setLevel(logging.DEBUG)
    return log


class SupplyTests(unittest.TestCase):
    """The Pi 5 firmware's supply negotiation, as /proc/device-tree/chosen/power holds it."""

    def tree(self, directory, max_current, enable=0, detected=0):
        base = Path(directory)
        for name, value in (("max_current", max_current), ("usb_max_current_enable", enable),
                            ("usb_over_current_detected", detected), ("power_reset", 0)):
            (base / name).write_bytes(value.to_bytes(4, "big"))
        return str(base)

    def test_a_5_amp_supply_gives_the_usb_ports_1_6_amps(self):
        with tempfile.TemporaryDirectory() as directory:
            supply = power_watch.read_supply(self.tree(directory, 5000))
        self.assertEqual(power_watch.usb_limit_ma(supply), 1600)
        self.assertIn("5 V/5 A USB-PD", power_watch.supply_text(supply, 5.12))
        self.assertIn("input 5.12 V", power_watch.supply_text(supply, 5.12))

    def test_a_weaker_supply_limits_them_to_600_milliamps_unless_forced(self):
        with tempfile.TemporaryDirectory() as directory:
            weak = power_watch.read_supply(self.tree(directory, 3000))
            forced = power_watch.read_supply(self.tree(directory, 3000, enable=1, detected=1))
        self.assertEqual(power_watch.usb_limit_ma(weak), 600)
        self.assertIn("0.6 A", power_watch.supply_text(weak))
        self.assertEqual(power_watch.usb_limit_ma(forced), 1600)
        self.assertTrue(forced["usb_over_current_detected"])
        self.assertIn("pull its voltage down", power_watch.supply_text(forced))

    def test_no_firmware_report_is_said_so(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertIsNone(power_watch.read_supply(directory))
        self.assertIsNone(power_watch.usb_limit_ma(None))
        self.assertIn("not reported", power_watch.supply_text(None))

    def test_the_kernels_over_current_counters_are_read_per_port(self):
        with tempfile.TemporaryDirectory() as directory:
            for hub, port, count in (("usb2", "usb2-port1", 3), ("usb4", "usb4-port1", 3),
                                     ("usb5", "usb5-port1", "junk")):
                folder = Path(directory) / hub / f"{hub[3:]}-0:1.0" / port
                folder.mkdir(parents=True)
                (folder / "over_current_count").write_text(f"{count}\n")
            pattern = os.path.join(directory, "usb*", "*", "usb*-port*", "over_current_count")
            self.assertEqual(power_watch.over_current_counts(pattern),
                             {"usb2-port1": 3, "usb4-port1": 3})


class UsbTripTests(unittest.TestCase):
    """2026-11-23..27: every trip flagged all four ports at once, 3-4 times per boot."""

    def setUp(self):
        self.counts = {"usb2-port1": 0, "usb3-port1": 0, "usb4-port1": 0, "usb5-port1": 0}
        self.clock = FakeClock()
        self.watch = power_watch.UsbTripWatch(_logs(), counts=lambda: dict(self.counts),
                                              clock=self.clock, limit_ma=600)

    def trip(self):
        for port in self.counts:
            self.counts[port] += 1

    def test_trips_before_the_first_poll_are_the_kernels_not_reported_again(self):
        self.trip()
        self.assertEqual(self.watch.poll(), [])
        self.assertEqual(self.watch.trips, 0)

    def test_one_trip_on_every_port_is_one_warning_with_what_to_do(self):
        self.watch.poll()
        self.trip()
        with self.assertLogs("garby-test", "WARNING") as caught:
            tripped = self.watch.poll()
        self.assertEqual(len(tripped), 4)
        self.assertEqual(self.watch.trips, 1)
        self.assertEqual(len(caught.records), 1)
        text = caught.records[0].getMessage()
        self.assertIn("USB power limit tripped", text)
        self.assertIn("0.6 A on this supply", text)
        self.assertIn("own 5 V", text)
        self.assertEqual(self.watch.poll(), [])           # nothing new: nothing said

    def test_the_lidar_waits_longer_after_each_trip_and_forgets_old_ones(self):
        self.watch.poll()
        self.assertEqual(self.watch.cooldown_s(), 0.0)
        waits = []
        for _ in range(4):
            self.trip()
            with self.assertLogs("garby-test", "WARNING"):
                self.watch.poll()
            waits.append(self.watch.cooldown_s())
            self.clock.now += 20.0
        self.assertEqual(waits, [30.0, 60.0, 120.0, 120.0])
        self.assertTrue(self.watch.tripped_since(self.clock.now - 25.0))
        self.clock.now += power_watch.TRIP_MEMORY_S + 1.0
        self.assertEqual(self.watch.cooldown_s(), 0.0)

    def test_a_port_that_comes_back_with_a_lower_count_is_not_a_trip(self):
        self.watch.poll()
        self.counts["usb2-port1"] = 0
        self.counts.pop("usb3-port1")
        self.assertEqual(self.watch.poll(), [])
        self.counts["usb3-port1"] = 0
        self.assertEqual(self.watch.poll(), [])


class ClockTests(unittest.TestCase):
    """2026-11-27: GARBY started at "16:57"; a time server set the clock to 18:06 later."""

    def test_the_timesyncd_flag_or_the_kernel_state_says_whether_the_time_is_set(self):
        with tempfile.TemporaryDirectory() as directory:
            flag = Path(directory) / "synchronized"
            answer = lambda stdout, code=0: (lambda *a, **k: types.SimpleNamespace(
                stdout=stdout, returncode=code))
            self.assertFalse(clock_state.network_time_set(flag, run=answer("no\n")))
            self.assertTrue(clock_state.network_time_set(flag, run=answer("yes\n")))
            self.assertIsNone(clock_state.network_time_set(flag, run=answer("maybe\n")))
            self.assertIsNone(clock_state.network_time_set(flag, run=answer("yes\n", 1)))
            def missing(*args, **kwargs):
                raise FileNotFoundError("timedatectl")
            self.assertIsNone(clock_state.network_time_set(flag, run=missing))
            self.assertFalse(clock_state.network_time_set(flag, run=None))
            flag.write_text("")
            self.assertTrue(clock_state.network_time_set(flag, run=None))

    def test_a_clock_step_is_noticed_once_and_named(self):
        wall, mono = FakeClock(1_795_769_838.0), FakeClock(10.0)
        watch = clock_state.ClockWatch(wall=wall, mono=mono)
        wall.now += 1.0; mono.now += 1.0
        self.assertIsNone(watch.poll())                   # time passing is no step
        wall.now += 0.01                                  # NTP slewing: at most 0.5 ms a second
        self.assertIsNone(watch.poll())
        wall.now += 4134.0
        self.assertEqual(watch.take_unreported(), [4134.0])
        self.assertEqual(watch.take_unreported(), [])
        self.assertTrue(watch.stepped_within(3.0))
        mono.now += 4.0; wall.now += 4.0
        self.assertFalse(watch.stepped_within(3.0))
        # 2026-12-03 15:58:35 and 15:59:08: timesyncd steps an offset over 0.4 s.
        seen = watch.steps()
        wall.now -= 0.6
        self.assertEqual(watch.steps(), seen + 1)
        self.assertTrue(watch.stepped_within(3.0))
        self.assertEqual(clock_state.describe_step(watch.take_unreported()[0]), "-0.6 s")
        self.assertEqual(clock_state.describe_step(4134.0), "+1 h 8 min 54 s")
        self.assertEqual(clock_state.describe_step(-3.0), "-3.0 s")
        self.assertEqual(clock_state.describe_step(120.0), "+2 min")


class NetworkTimeGateTests(unittest.TestCase):
    def setUp(self):
        self.state = False
        self.asked = []
        self.clock = FakeClock()

        def check(full):
            self.asked.append(full)
            return self.state

        self.gate = clock_state.NetworkTimeGate(_logs(), check=check, clock=self.clock, enabled=True)

    def test_requests_wait_until_a_time_server_sets_the_clock(self):
        with self.assertLogs("garby-test", "INFO") as caught:
            reason = self.gate.held()
        self.assertIn("clock is not set", reason)
        self.assertIn("emergency stop still works", caught.records[0].getMessage())
        self.clock.now += 0.5
        self.assertTrue(self.gate.held())                 # not asked again within a second
        self.assertEqual(len(self.asked), 1)
        self.clock.now += clock_state.WAIT_NOTE_AFTER_S
        with self.assertLogs("garby-test", "WARNING") as caught:
            self.gate.held()
        self.assertIn("UDP port 123", caught.records[-1].getMessage())
        self.state = True
        self.clock.now += 1.0
        with self.assertLogs("garby-test", "INFO") as caught:
            self.assertEqual(self.gate.held(), "")
        self.assertIn("network time is set", caught.records[-1].getMessage())
        self.state = False                                # once set it stays set
        self.clock.now += 20.0
        self.assertEqual(self.gate.held(), "")
        self.assertFalse(self.gate.must_wait())

    def test_timedatectl_is_asked_only_every_ten_seconds(self):
        for _ in range(25):
            self.gate.is_set()
            self.clock.now += 1.0
        self.assertEqual(self.asked.count(True), 3)
        self.assertEqual(len(self.asked), 25)

    def test_an_unknown_clock_or_a_switched_off_gate_holds_nothing(self):
        self.state = None
        self.assertEqual(self.gate.held(), "")
        with patch.dict(os.environ, {clock_state.GATE_ENV: "0"}):
            gate = clock_state.NetworkTimeGate(_logs(), check=lambda full: False, clock=self.clock)
        self.assertEqual(gate.held(), "")
        self.assertFalse(gate.must_wait())


class FakeOperatorManager:
    def __init__(self):
        self.claimed, self.finished = [], []

    def claim_operator(self, device_id, command):
        self.claimed.append(command["action"])
        return True

    def finish_operator(self, device_id, command, status, reason):
        self.finished.append((command["action"], status, reason))


def _operator_command(action, requested_at):
    return {"version": 1, "requestId": "a" * 32, "requestedBy": "phone", "status": "pending",
            "requestedAt": requested_at, "action": action}


class PhoneRequestHoldTests(unittest.TestCase):
    """A Pi clock still at the last shutdown makes old phone requests look fresh."""

    def relay(self, actions):
        return OperatorRelay(lambda action: (actions.append(action) or "7", ""),
                             lambda _id: None, lambda *a: (True, ""))

    def test_an_old_release_passes_as_fresh_on_a_slow_clock_without_the_hold(self):
        # Real time 1 000 000 ms; the phone asked 95 s ago, while GARBY was off. The Pi's clock
        # is 90 s slow after a short power cut, so the request looks 5 s old.
        actions, manager = [], FakeOperatorManager()
        self.relay(actions).poll(manager, "garby", _operator_command("RELEASE", 905_000),
                                 now_ms=910_000)
        self.assertEqual(actions, ["RELEASE"])            # what happened before 2026-11-27

    def test_held_requests_stay_pending_and_the_emergency_stop_never_waits(self):
        actions, manager = [], FakeOperatorManager()
        relay = self.relay(actions)
        relay.poll(manager, "garby", _operator_command("RELEASE", 905_000), now_ms=910_000,
                   hold="the clock is not set")
        self.assertEqual((actions, manager.claimed, manager.finished), ([], [], []))
        relay.poll(manager, "garby", _operator_command("ESTOP", 905_000), now_ms=910_000,
                   hold="the clock is not set")
        self.assertEqual(actions, ["ESTOP"])
        self.assertEqual(manager.claimed, ["ESTOP"])
        # Once the clock is right, the same release is judged by its real age.
        relay.poll(manager, "garby", _operator_command("RELEASE", 905_000), now_ms=1_000_000)
        self.assertEqual(actions, ["ESTOP"])
        self.assertIn(("RELEASE", "failed", "expired_request"), manager.finished)

    def test_a_held_go_from_the_phone_stays_pending(self):
        finished = []
        command = {"version": 1, "requestId": "b" * 32, "requestedBy": "phone",
                   "requestedAt": 905_000, "status": "pending"}
        manager = types.SimpleNamespace(
            get_disposal_command=lambda device: dict(command),
            finish_disposal=lambda *a: finished.append(a[2:]),
            claim_disposal=lambda *a: self.fail("a held Go was claimed"))
        control = types.SimpleNamespace(request=lambda connected: self.fail("a held Go was sent"))
        relay = DisposalRelay(control, lambda packet: None, lambda: True)
        relay.poll(manager, "garby", True, False, now_ms=910_000, hold="the clock is not set")
        self.assertEqual(finished, [])
        relay.poll(manager, "garby", True, False, now_ms=1_000_000)
        self.assertEqual(finished, [("failed", "invalid_or_expired_request")])


class RunRecordTests(unittest.TestCase):
    """A cut supply leaves no last line; the next start has to say so."""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "state" / "run-record.json"

    def record(self, boot="boot-1", now=1_795_769_000.0):
        return RunRecord(self.path, boot=boot, wall=lambda: now, log=_logs())

    def test_an_orderly_stop_reports_nothing_at_the_next_start(self):
        first = self.record()
        self.assertIsNone(first.describe_previous(first.start("STARTUP-20261127", pid=11)))
        first.alive(inputV=5.12, throttling="none", robot="IDLE")
        first.closed()
        second = self.record(boot="boot-2")
        self.assertIsNone(second.describe_previous(second.start("STARTUP-20261127", pid=12)))
        self.assertEqual([p.name for p in self.path.parent.iterdir()], ["run-record.json"])

    def test_a_run_that_stopped_with_the_pi_is_reported_as_a_power_loss(self):
        first = self.record(now=1_795_769_000.0)
        first.start("STARTUP-20261127", pid=11)
        first.alive(inputV=4.81, throttling="undervoltage-since-boot", usbTrips=3,
                    robot="OUTBOUND")
        second = self.record(boot="boot-2")
        level, text = second.describe_previous(second.start("STARTUP-20261127", pid=12))
        self.assertEqual(level, logging.WARNING)
        self.assertIn("lost power or reset", text)
        for part in ("input 4.81 V", "undervoltage-since-boot", "3 USB power trip(s)",
                     "robot OUTBOUND", "STARTUP-20261127"):
            self.assertIn(part, text)

    def test_a_killed_process_in_the_same_pi_session_is_named_as_such(self):
        first = self.record()
        first.start("STARTUP-20261127", pid=11)
        second = self.record()
        level, text = second.describe_previous(second.start("STARTUP-20261127", pid=12))
        self.assertIn("same Pi session", text)
        self.assertIn("killed or crashed", text)

    def test_an_unreadable_record_is_no_report_and_no_error(self):
        self.path.parent.mkdir(parents=True)
        self.path.write_text("{not json")
        record = self.record()
        self.assertIsNone(record.describe_previous(record.start("STARTUP-20261127")))
        self.assertFalse(json.loads(self.path.read_text())["closed"])


class StartupReportTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock(500.0)
        self.report = startup_report.StartupChecklist(_logs(), clock=self.clock)

    def messages(self, action):
        with self.assertLogs("garby-test", "INFO") as caught:
            action()
        return [(record.levelname, record.getMessage()) for record in caught.records]

    def test_each_part_is_named_once_with_its_time_and_a_summary_says_what_is_missing(self):
        self.clock.now += 7.0
        self.assertEqual(self.messages(lambda: self.report.ready("lidar", "634 range samples")),
                         [("INFO", "Start-up: LiDAR scans ready after 7 s (634 range samples)")])
        with self.assertNoLogs("garby-test", "INFO"):
            self.report.ready("lidar")
            self.report.ready("unknown part")
        self.clock.now += startup_report.SUMMARY_AFTER_S
        lines = self.messages(self.report.poll)
        self.assertIn("still waiting for sensor board, controllers, S3 gyro heading, network "
                      "time, cloud", lines[0][1])
        self.assertIn("ready: LiDAR scans", lines[0][1])
        with self.assertNoLogs("garby-test", "INFO"):
            self.report.poll()
        for part in ("sensors", "controllers", "heading", "clock"):
            self.report.ready(part)
        lines = self.messages(lambda: self.report.ready("cloud"))
        self.assertEqual(lines[-1][1], "Start-up complete: every part ready after 97 s")

    def test_the_s3_firmware_and_a_brownout_restart_are_named_once_per_s3_boot(self):
        expected = startup_report.EXPECTED_BRIDGE_BUILD
        diag = (f"[BRIDGE DIAG fw={expected} reset=BROWNOUT up_s=12 drops=0 last_drop=0x0 "
                "last_link_s=0 itvl_ms=50 sup_ms=4000 mpu_faults=0 mpu=OK/NONE]")
        lines = self.messages(lambda: self.assertFalse(self.report.observe(diag)))
        self.assertEqual([level for level, _ in lines], ["WARNING"])
        self.assertIn("S3 bridge restarted after a brownout", lines[0][1])
        self.clock.now += 60.0                            # the same boot, a later link
        with self.assertNoLogs("garby-test", "INFO"):
            self.report.observe(diag.replace("up_s=12", "up_s=72"))
        self.clock.now += 60.0                            # it browned out again
        lines = self.messages(lambda: self.report.observe(diag.replace("up_s=12", "up_s=3")))
        self.assertIn("brownout", lines[0][1])
        lines = self.messages(lambda: self.report.observe(
            diag.replace(expected, "RUNSTART-20261123").replace("BROWNOUT", "POWERON")))
        self.assertIn(f"expects {expected}. Upload the whole BLE_Receiver-Final", lines[0][1])

    def test_the_executors_boot_line_is_consumed_and_an_old_executor_is_named(self):
        expected = startup_report.EXPECTED_EXECUTOR_BUILD
        lines = self.messages(lambda: self.assertTrue(self.report.observe(
            f"[EXECUTOR BOOT:FW={expected}:RESET=BROWNOUT:UP_S=4]")))
        self.assertEqual(lines[0], ("INFO", f"Executor firmware {expected} (last start: BROWNOUT, up 4 s)"))
        self.assertIn("executor restarted after a brownout", lines[1][1])
        lines = self.messages(lambda: self.report.observe(
            "[EXECUTOR BOOT:FW=HOLD10-20261127:RESET=POWERON:UP_S=1]"))
        self.assertIn(f"expects {expected}. Upload the whole MAIN_EXECUTOR_CODE", lines[0][1])
        self.assertFalse(self.report.observe("[EXECUTOR BOOT:FW=x]"))
        silent = startup_report.StartupChecklist(_logs(), clock=self.clock)
        silent.controller_line()
        self.clock.now += startup_report.EXECUTOR_REPORT_WAIT_S
        lines = self.messages(silent.poll)
        self.assertIn("has not reported its firmware", lines[0][1])
        self.assertIn("MAIN_EXECUTOR_CODE", lines[0][1])
        self.clock.now += 100.0
        with self.assertNoLogs("garby-test", "WARNING"):
            silent.poll()

    def test_the_expected_builds_are_the_sketches_own(self):
        bridge = (raspi_path.ROOT / "BLE_Receiver-Final" / "BLE_Receiver-Final.ino").read_text()
        executor = (raspi_path.ROOT / "MAIN_EXECUTOR_CODE" / "MAIN_EXECUTOR_CODE.h").read_text()
        self.assertEqual(re.search(r'#define BRIDGE_FIRMWARE_ID\s+"([^"]+)"', bridge).group(1),
                         startup_report.EXPECTED_BRIDGE_BUILD)
        self.assertEqual(re.search(r'EXECUTOR_BUILD_ID\[\] = "([^"]+)"', executor).group(1),
                         startup_report.EXPECTED_EXECUTOR_BUILD)


class GasWarmUpTests(unittest.TestCase):
    """MQ heaters start cold at every Pi start and every USB power trip."""

    def readings(self, tracker, at, value=900):
        for step in range(3):
            for name in ("mq4", "mq135", "mq137"):
                tracker.ingest(name, value, at + step)
        return at + 2

    def test_a_cold_reading_after_the_port_opens_is_not_a_gas_alarm(self):
        tracker = SensorTransitionTracker()
        tracker.link_opened(100.0, warmup_s=180.0)
        at = self.readings(tracker, 101.0)
        self.assertTrue(tracker.confirmed_gas_threshold(at))   # the readings are kept and shown
        self.assertFalse(tracker.gas_alert(at))
        self.assertAlmostEqual(tracker.gas_warmup_left(at), 177.0)
        at = self.readings(tracker, 281.0)
        self.assertEqual(tracker.gas_warmup_left(at), 0.0)
        self.assertTrue(tracker.gas_alert(at))
        tracker.link_opened(at, warmup_s=180.0)                # a USB trip: cold again
        self.assertFalse(tracker.gas_alert(at))

    def test_without_an_opened_port_or_with_no_warm_up_nothing_changes(self):
        tracker = SensorTransitionTracker()
        self.assertTrue(tracker.gas_alert(self.readings(tracker, 10.0)))
        tracker = SensorTransitionTracker()
        tracker.link_opened(10.0, warmup_s=0.0)
        self.assertTrue(tracker.gas_alert(self.readings(tracker, 10.0)))


class RuntimeStartupTests(unittest.TestCase):
    def setUp(self):
        self.runtime = load_runtime()
        self.clock = 5000.0
        patcher = patch.object(self.runtime.time, "monotonic", side_effect=lambda: self.clock)
        patcher.start()
        self.addCleanup(patcher.stop)

    def ready_at_base(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.ble_notify_handler("[DISPOSAL READY:1]")
        runtime.place_record.set_by_operator("POINT_A")
        for age in (12, 9, 6, 3, 0):
            runtime.sensor_tracker.ingest("ultrasonic", 30, self.clock - age)

    def test_no_automatic_run_in_the_first_minute_after_start_or_a_controller_restart(self):
        runtime = self.runtime
        runtime._auto_start_hold_from = self.clock                # GARBY has just started
        self.ready_at_base()
        self.assertEqual(runtime._automatic_disposal_packet(), "SENSOR:US=30.00|AUTO=0|Q=10")
        self.assertIn("just started", runtime.automatic_run_blocker())
        self.clock += runtime.AUTO_START_HOLD_S + 0.1
        self.ready_at_base()
        self.assertEqual(runtime._automatic_disposal_packet(), "SENSOR:US=30.00|AUTO=1|Q=10")
        runtime.ble_notify_handler("[MCU READY]")                 # the executor restarted
        self.ready_at_base()
        self.assertEqual(runtime._automatic_disposal_packet(), "SENSOR:US=30.00|AUTO=0|Q=10")
        self.assertEqual(runtime.automatic_run_hold_left(), runtime.AUTO_START_HOLD_S)

    def test_the_hold_can_be_switched_off(self):
        with patch.dict(os.environ, {"GARBY_AUTO_START_HOLD_S": "0"}):
            runtime = load_runtime()
        self.assertEqual(runtime.AUTO_START_HOLD_S, 0.0)
        with patch.dict(os.environ, {"GARBY_AUTO_START_HOLD_S": "soon"}):
            self.assertEqual(load_runtime().AUTO_START_HOLD_S, 60.0)

    def test_the_serial_reader_starts_the_gas_warm_up_when_it_opens_the_port(self):
        runtime = self.runtime
        stop = threading.Event()
        script = []
        for _ in range(12):
            script += [b"MQ4:900\r\n", b"MQ137:900\r\n", b"MQ135:900\r\n"]
        lines = iter(script)

        def readline(_size=None):
            line = next(lines, None)
            self.clock += 0.3
            if line is None:
                stop.set()
                return b""
            return line

        runtime.find_sensor_port = lambda: "/dev/ttyUSB-test"
        runtime.serial.Serial = lambda **_kwargs: types.SimpleNamespace(
            port="/dev/ttyUSB-test", readline=readline, reset_input_buffer=lambda: None,
            close=lambda: None)
        with self.assertLogs(runtime.logger, "INFO") as caught:
            runtime.receiveSerial(stop)
        messages = [record.getMessage() for record in caught.records]
        self.assertTrue(any("heater warm-up" in message for message in messages))
        self.assertFalse(any(message.startswith("Threshold reached: gas") for message in messages))
        self.assertNotIn("GAS=1", runtime._automatic_disposal_packet())
        self.assertTrue(any(message.startswith("Start-up: sensor board ready") for message in messages))

    def test_the_executors_boot_line_is_logged_and_not_shown_raw(self):
        runtime = self.runtime
        while not runtime.ble_recv_queue.empty():
            runtime.ble_recv_queue.get_nowait()
        with self.assertLogs(runtime.logger, "WARNING") as caught:
            runtime.ble_notify_handler("[EXECUTOR BOOT:FW=HOLD10-20261127:RESET=BROWNOUT:UP_S=9]")
        self.assertTrue(runtime.ble_recv_queue.empty())
        self.assertIn("executor restarted after a brownout", caught.records[-1].getMessage())
        self.assertEqual(runtime.startup.firmware(), {"executor": "HOLD10-20261127"})

    def test_scans_after_a_small_backward_clock_step_are_used_at_once(self):
        # 2026-12-03: timesyncd stepped the clock back under a second. The LiDAR stamps its
        # scans with that clock, so new scans read as older than the last one and were dropped
        # until it caught up: "LiDAR stream stale ... fail-closed STOP".
        runtime = self.runtime
        wall, mono = FakeClock(1_796_000_000.0), FakeClock(100.0)
        runtime.clock_watch = runtime.clock_state.ClockWatch(wall=wall, mono=mono)
        node = runtime.LidarDistanceReader(None, queue.Queue())
        node.get_clock = lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(nanoseconds=int(wall.now * 1e9)))
        node.scan_callback(RuntimeTestsScan.scan(stamp_ns=int((wall.now - 0.05) * 1e9)))
        wall.now += 0.17 - 0.6; mono.now += 0.17                # one scan later, 0.6 s back
        stamp = int((wall.now - 0.05) * 1e9)
        node.scan_callback(RuntimeTestsScan.scan(stamp_ns=stamp))
        self.assertEqual(node._last_scan_stamp_ns, stamp)
        wall.now += 0.17; mono.now += 0.17
        node.scan_callback(RuntimeTestsScan.scan(stamp_ns=stamp))   # the same scan again: not new
        self.assertEqual(node._last_scan_stamp_ns, stamp)
        node.scan_callback(RuntimeTestsScan.scan(stamp_ns=int((wall.now - 1.0) * 1e9)))
        self.assertEqual(node._last_scan_stamp_ns, stamp)             # too old for the clock now

    def test_a_clock_step_is_not_reported_as_a_lidar_fault_but_still_holds_stop(self):
        runtime = self.runtime
        node = runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(RuntimeTestsScan.scan())
        runtime.ble_send_queue.clear()
        node._last_scan_time = 0
        runtime.clock_watch = types.SimpleNamespace(stepped_within=lambda seconds: True)
        records = []
        handler = logging.Handler()
        handler.emit = records.append
        runtime.logger.addHandler(handler)
        try:
            node._watchdog_callback()
        finally:
            runtime.logger.removeHandler(handler)
        lidar = [(r.levelname, r.getMessage()) for r in records if "LiDAR" in r.getMessage()]
        self.assertEqual([level for level, _ in lidar], ["INFO"])
        self.assertIn("clock change", lidar[0][1])
        self.assertIn("F=S|B=S", runtime.ble_send_queue.get_nowait())

    def test_phone_requests_wait_for_the_clock_in_the_control_loop(self):
        runtime = self.runtime
        runtime.network_time = types.SimpleNamespace(held=lambda: "the clock is not set",
                                                     must_wait=lambda: True, is_set=lambda: False)
        stop = threading.Event()
        acted = []
        command = {"version": 1, "requestId": "c" * 32, "requestedBy": "phone",
                   "status": "pending", "requestedAt": int(runtime.time.time() * 1000),
                   "action": "RELEASE"}

        class Manager:
            polled = 0

            def cloud_health(self):
                return {"state": "Connected"}

            def get_commands(self, device_id):
                Manager.polled += 1
                stop.set()
                return {"operator": dict(command)}

            def claim_operator(self, *args):
                acted.append("claim")
                return True

            def finish_operator(self, *args):
                acted.append("finish")

            def update_operator_mirror(self, *args):
                pass

        runtime.firebase = Manager()
        runtime.cloud_request_operator_action = lambda action: acted.append(action) or ("1", "")
        with self.assertNoLogs(runtime.logger, "ERROR"):
            runtime.firebase_control_loop(stop)
        self.assertEqual(Manager.polled, 1)
        self.assertEqual(acted, [])           # before 2026-11-27: ["claim", "RELEASE"]

    def test_a_return_to_base_waits_for_the_clock_and_is_then_judged_by_its_real_age(self):
        runtime = self.runtime
        held = ["the clock is not set"]
        runtime.network_time = types.SimpleNamespace(held=lambda: held[0])
        now = [1000.0]
        # On the Pi's slow clock this Return looks 10 s old; it was tapped while GARBY was off.
        command = {"requestedAt": int(now[0] * 1000) - 10_000, "status": "pending"}
        outcomes = []

        class Firebase:
            def get_reset_command(self, device):
                return dict(command)

            def mark_reset_failed(self, device, request, reason):
                outcomes.append(reason)
                command["status"] = "failed"
                return True

            def mark_reset_ack(self, *args):
                outcomes.append("ack")
                return True

        class Stop:
            count = 0

            def is_set(self):
                return self.count >= 6

            def wait(self, delay):
                self.count += 1
                if self.count == 3:              # the time server answers: +5 min
                    held[0] = ""
                    now[0] += 300.0

        runtime.publish_robot_state("AT_DESTINATION")
        runtime.firebase = Firebase()
        runtime.ble_connected.set()
        runtime.ble_send_queue.clear()
        with patch.object(runtime.time, "time", side_effect=lambda: now[0]):
            runtime.firebase_reset_command_loop(Stop())
        self.assertEqual(outcomes, ["stale_or_future_reset_request"])
        with self.assertRaises(queue.Empty):              # no [RESET:..] was ever sent
            runtime.ble_send_queue.get_nowait()

    def test_the_lidar_waits_out_a_usb_trip_before_it_starts_again(self):
        runtime = self.runtime
        stop = types.SimpleNamespace(wait=lambda seconds: False, is_set=lambda: False)
        supervisor = runtime.LidarDriverSupervisor(stop)
        supervisor._backoff = types.SimpleNamespace(next_delay=lambda: 2.0, reset=lambda: None)
        tripped = []
        runtime.usb_trips = types.SimpleNamespace(
            poll=lambda: None, tripped_since=lambda since: bool(tripped),
            cooldown_s=lambda: 30.0 * len(tripped))
        self.assertEqual(supervisor._restart_delay(self.clock), 2.0)     # no trip: as before
        self.assertEqual(supervisor._restart_delay(None), 2.0)
        tripped.append(self.clock)
        with self.assertLogs(runtime.logger, "WARNING") as caught:
            self.assertEqual(supervisor._restart_delay(self.clock), 30.0)
        self.assertIn("waiting 30 s", caught.records[0].getMessage())
        self.assertIn("USB power tripped", runtime.lidar_driver_status.snapshot()["message"])

    def test_the_start_names_the_supply_earlier_trips_and_a_lost_previous_run(self):
        runtime = self.runtime
        runtime.power_watch = types.SimpleNamespace(
            read_supply=lambda: {"max_current_ma": 3000, "usb_max_current_enable": False,
                                 "usb_over_current_detected": True, "power_reset": 0},
            usb_limit_ma=power_watch.usb_limit_ma, supply_text=power_watch.supply_text,
            over_current_counts=lambda: {"usb2-port1": 2, "usb4-port1": 2},
            FIX_ADVICE=power_watch.FIX_ADVICE)
        runtime.usb_trips = power_watch.UsbTripWatch(runtime.logger, counts=lambda: {})
        record_path = Path(runtime._test_operator_state.name) / "run-record.json"
        record_path.write_text(json.dumps({"software": "BUZZER-20261125", "bootId": "older boot",
                                           "startedAt": 1, "aliveAt": 2, "closed": False,
                                           "seen": {"inputV": 4.86}}))
        with self.assertLogs(runtime.logger, "INFO") as caught:
            runtime.log_power_and_previous_run()
        text = [record.getMessage() for record in caught.records]
        self.assertTrue(any("0.6 A" in line for line in text))
        self.assertTrue(any("firmware reported a USB over-current" in line for line in text))
        self.assertTrue(any("already tripped 2 time(s)" in line for line in text))
        self.assertTrue(any("lost power or reset" in line and "input 4.86 V" in line for line in text))
        self.assertEqual(runtime.usb_trips.limit_ma, 600)
        self.assertFalse(json.loads(record_path.read_text())["closed"])


class RuntimeTestsScan:
    @staticmethod
    def scan(stamp_ns=None):
        import math
        import time
        stamp_ns = time.time_ns() if stamp_ns is None else stamp_ns
        return types.SimpleNamespace(ranges=[2.0] * 360, angle_min=-math.pi,
                                     angle_increment=math.pi / 180, range_min=0.1, range_max=8.0,
                                     header=types.SimpleNamespace(stamp=types.SimpleNamespace(
                                         sec=stamp_ns // 1_000_000_000,
                                         nanosec=stamp_ns % 1_000_000_000)))


class PreflightTests(unittest.TestCase):
    def test_preflight_advises_on_the_usb_limit_trips_and_the_clock(self):
        import check_runtime
        import io
        from contextlib import redirect_stdout
        with patch.object(check_runtime.power_watch, "read_supply",
                          return_value={"max_current_ma": 3000, "usb_max_current_enable": False,
                                        "usb_over_current_detected": False, "power_reset": 0}), \
             patch.object(check_runtime.power_watch, "over_current_counts",
                          return_value={"usb2-port1": 5}), \
             patch.object(check_runtime.clock_state, "network_time_set", return_value=False):
            output = io.StringIO()
            with redirect_stdout(output):
                check_runtime.check_power_and_clock()
        lines = output.getvalue().splitlines()
        self.assertEqual(len(lines), 3)
        self.assertTrue(all(line.startswith("ADVISE ") for line in lines))
        self.assertIn("0.6 A", lines[0])
        self.assertIn("tripped 5 time(s)", lines[1])
        self.assertIn("network time is not set", lines[2])


if __name__ == "__main__":
    unittest.main()
