"""The Pi's heat and power evidence (owner, 2026-11-18: "the raspi experiencing throttling
that cause overheats ... ends up resetting it everytime"): a line every minute, a warning at
once, and a log file for every headless run."""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import patch

import pi_health_log as phl
from test_runtime import load_runtime


class PolicyTests(unittest.TestCase):
    def test_a_line_at_start_then_every_minute(self):
        policy = phl.HealthLogPolicy()
        self.assertEqual(policy.update(0.0, 50.0, 0), (False, "Pi health"))
        self.assertIsNone(policy.update(5.0, 50.0, 0))
        self.assertIsNone(policy.update(59.9, 51.0, 0))
        self.assertEqual(policy.update(60.0, 51.0, 0), (False, "Pi health"))
        self.assertIsNone(policy.update(65.0, 51.0, 0))

    def test_heat_warns_at_once_per_band_and_again_after_cooling(self):
        policy = phl.HealthLogPolicy()
        policy.update(0.0, 60.0, 0)
        self.assertEqual(policy.update(5.0, 70.4, 0), (True, "Pi hot: 70 C reached"))
        self.assertIsNone(policy.update(10.0, 72.0, 0))
        self.assertEqual(policy.update(15.0, 75.1, 0), (True, "Pi hot: 75 C reached"))
        self.assertIsNone(policy.update(20.0, 73.5, 0))          # inside the 2 C hysteresis
        self.assertIsNone(policy.update(25.0, 75.3, 0))          # not a new rise
        self.assertIsNone(policy.update(30.0, 72.5, 0))          # cooled below 73: re-armed
        self.assertEqual(policy.update(35.0, 75.0, 0), (True, "Pi hot: 75 C reached"))
        self.assertEqual(policy.update(40.0, 86.0, 0), (True, "Pi hot: 85 C reached"))
        self.assertIsNone(policy.update(45.0, 68.5, 0))          # still within 2 C of 70
        self.assertEqual(policy.update(50.0, 67.9, 0), (False, "Pi cooled down"))
        self.assertIsNone(policy.update(55.0, 69.0, 0))
        self.assertIsNone(policy.update(56.0, None, 0))           # no reading: nothing invented

    def test_throttle_changes_and_supply_alarm(self):
        policy = phl.HealthLogPolicy()
        policy.update(0.0, 50.0, 0)
        self.assertEqual(policy.update(5.0, 50.0, 0x1), (True, "Pi throttle state changed"))
        self.assertIsNone(policy.update(10.0, 50.0, 0x1))
        # Only "since boot" bits left: told, not a warning.
        self.assertEqual(policy.update(15.0, 50.0, 0x10000), (False, "Pi throttle state changed"))
        self.assertEqual(policy.update(20.0, 50.0, 0x50005), (True, "Pi throttle state changed"))
        self.assertEqual(policy.update(25.0, 50.0, None), (False, "Pi throttle state unreadable"))
        # Throttled from the first reading on: said at once.
        self.assertEqual(phl.HealthLogPolicy().update(0.0, 50.0, 0x4), (True, "Pi throttle state changed"))


class ReaderTests(unittest.TestCase):
    def test_fan_clock_and_line(self):
        with tempfile.TemporaryDirectory() as directory:
            for index, (name, files) in enumerate((("cpu_thermal", {"temp1_input": "50000"}),
                                                   ("pwmfan", {"fan1_input": "1819"}))):
                sensor = Path(directory) / f"hwmon{index}"
                sensor.mkdir()
                (sensor / "name").write_text(name + "\n")
                for file, value in files.items():
                    (sensor / file).write_text(value + "\n")
            self.assertEqual(phl.fan_rpm(str(Path(directory) / "hwmon*")), 1819)
            self.assertIsNone(phl.fan_rpm(str(Path(directory) / "missing*")))
            clock = Path(directory) / "scaling_cur_freq"
            clock.write_text("2400000\n")
            self.assertEqual(phl.cpu_frequency_mhz(str(clock)), 2400)
        self.assertEqual(phl.health_line(52.34, 1500, 1819, 0.42, 5.08, "none"),
                         "52.3 C, CPU 1500 MHz, fan 1819 rpm, load 0.42, input 5.08 V, throttling: none")
        self.assertEqual(phl.health_line(None, None, None, None, None, "unknown"),
                         "temperature unknown, CPU clock unknown, no fan sensor, load unknown, "
                         "input voltage unreadable, throttling: unknown")

    def test_input_voltage_needs_vcio_and_a_pi5_answer(self):
        calls = []

        def run(command, **kwargs):
            calls.append(command)
            return types.SimpleNamespace(returncode=0, stdout=" EXT5V_V volt(24)=5.08136000V\n")
        with tempfile.TemporaryDirectory() as directory:
            vcio = Path(directory) / "vcio"
            vcio.write_text("")
            self.assertEqual(phl.input_voltage_v(str(vcio), run=run), 5.08)
            self.assertEqual(calls, [["vcgencmd", "pmic_read_adc", "EXT5V_V"]])
            self.assertIsNone(phl.input_voltage_v(str(Path(directory) / "none"), run=run))
            pi4 = lambda command, **kwargs: types.SimpleNamespace(returncode=255, stdout="error=2")
            self.assertIsNone(phl.input_voltage_v(str(vcio), run=pi4))
            broken = lambda command, **kwargs: (_ for _ in ()).throw(OSError("no vcgencmd"))
            self.assertIsNone(phl.input_voltage_v(str(vcio), run=broken))


class RuntimeLogTests(unittest.TestCase):
    def test_a_headless_run_keeps_a_log_file_without_log_dir(self):
        # 2026-11-18: the 16:04 floor run (headless, started without --log-dir) kept no file.
        runtime = load_runtime()
        events = []

        class StartupReached(Exception):
            pass

        def first_worker(*args, **kwargs):
            events.append("worker")
            raise StartupReached()
        with patch.object(runtime, "create_gui_root", return_value=None), \
                patch.object(runtime, "enable_file_log", lambda directory: events.append(("log", directory))), \
                patch.object(runtime.pi_power, "boot_start", return_value=False), \
                patch.object(runtime.time, "sleep"), \
                patch.object(runtime, "BleService", first_worker), \
                patch.object(runtime.threading, "Thread", first_worker):
            with self.assertRaises(StartupReached):
                runtime._run_application(types.SimpleNamespace(headless=True, log_dir=""))
        self.assertEqual(events[0], ("log", "~/garby-logs"))
        self.assertIn("worker", events)

    def test_the_minute_line_names_clock_fan_load_and_supply(self):
        runtime = load_runtime()
        with patch.object(phl, "cpu_frequency_mhz", return_value=1500), \
                patch.object(phl, "fan_rpm", return_value=1819), \
                patch.object(phl, "load_average", return_value=0.5), \
                patch.object(phl, "input_voltage_v", return_value=None):
            text = runtime._health_log_text({"cpuTemperatureC": 61.0, "throttledFlags": 0x1})
        self.assertEqual(text, "61.0 C, CPU 1500 MHz, fan 1819 rpm, load 0.50, input voltage "
                               "unreadable, throttling: undervoltage-now")


class InstallerVideoGroupTests(unittest.TestCase):
    def test_joins_video_once(self):
        import install_startup
        calls = []

        def run(command, **kwargs):
            calls.append(command)
            return types.SimpleNamespace(returncode=0, stdout="garby adm dialout sudo\n")
        with patch.object(install_startup.subprocess, "run", run):
            self.assertTrue(install_startup.add_to_video_group("garby"))
        self.assertEqual(calls, [["id", "-nG", "garby"], ["usermod", "-aG", "video", "garby"]])
        calls.clear()

        def member(command, **kwargs):
            calls.append(command)
            return types.SimpleNamespace(returncode=0, stdout="garby video dialout\n")
        with patch.object(install_startup.subprocess, "run", member):
            self.assertFalse(install_startup.add_to_video_group("garby"))
        self.assertEqual(calls, [["id", "-nG", "garby"]])


if __name__ == "__main__":
    unittest.main()
