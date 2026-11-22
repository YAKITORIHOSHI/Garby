"""Dependency preflight must not silently disable geometry or prediction."""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import contextlib
import io
import os
import subprocess
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

import check_runtime


class DependencyTests(unittest.TestCase):
    def test_numpy_is_required_by_preflight_and_both_install_profiles(self):
        output = io.StringIO()
        with patch.object(check_runtime.importlib.util, "find_spec",
                          side_effect=lambda name: None if name == "numpy" else object()), \
                contextlib.redirect_stdout(output):
            self.assertEqual(check_runtime.check_python_dependencies(), ["numpy"])
        self.assertIn("FAIL Python dependency: numpy", output.getvalue())
        folder = raspi_path.RASPI
        self.assertIn("numpy>=", (folder / "requirements.txt").read_text())
        self.assertIn("-r requirements.txt", (folder / "requirements-firebase.txt").read_text())

    def test_present_numpy_passes_without_probing_devices(self):
        with patch.object(check_runtime.importlib.util, "find_spec", return_value=object()), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(check_runtime.check_python_dependencies(), [])


class _NoDevices:
    """A port detector that finds nothing: the LiDAR and sensor board are unplugged."""
    def __init__(self, **_kwargs):
        pass

    def find(self, _role, exclude=()):
        return None


class StartupWithoutDevicesTests(unittest.TestCase):
    """Owner, 2026-11-18: the boot service checks only the Pi itself. The LiDAR, sensor board
    and Bluetooth power are found later by the running bridge, so their absence must not stop
    the preflight that the installed service runs before every start."""

    def _run(self, argv, powered=False):
        def run(command, **_kwargs):
            if command[0] == "busctl":
                return subprocess.CompletedProcess(command, 0, "b true\n" if powered else "b false\n", "")
            return subprocess.CompletedProcess(command, 0, "", "")  # ros2 pkg prefix: found
        output = io.StringIO()
        with patch.object(sys, "argv", ["check_runtime.py", *argv]), \
                patch.dict(os.environ, {}, clear=False), \
                patch.object(check_runtime.importlib.util, "find_spec", return_value=object()), \
                patch.object(check_runtime.shutil, "which", side_effect=lambda name: f"/usr/bin/{name}"), \
                patch.object(check_runtime.subprocess, "run", side_effect=run), \
                patch.object(check_runtime, "PortDetector", _NoDevices), \
                patch.object(check_runtime, "SingleInstanceGuard", contextlib.nullcontext), \
                patch.object(check_runtime, "resolve_firebase_credentials", return_value="/fake"), \
                patch.object(check_runtime.sys, "platform", "linux"), \
                contextlib.redirect_stdout(output):
            for key in ("GARBY_LIDAR_PORT", "GARBY_SENSOR_SERIAL_PORT"):
                os.environ.pop(key, None)
            check_runtime.main()
        return output.getvalue()

    def test_unplugged_lidar_sensor_board_and_bluetooth_wait_instead_of_failing(self):
        text = self._run([])
        self.assertIn("WAIT LiDAR", text)
        self.assertIn("WAIT Sensor board", text)
        self.assertIn("WAIT Bluetooth adapter", text)
        self.assertNotIn("FAIL", text)
        self.assertIn("Runtime prerequisites PASS", text)
        self.assertIn("not connected yet: Bluetooth adapter, LiDAR, Sensor board", text)

    def test_require_devices_keeps_the_strict_bench_check(self):
        with self.assertRaises(SystemExit) as raised:
            self._run(["--require-devices"])
        self.assertIn("LiDAR", str(raised.exception))
        self.assertIn("Sensor board", str(raised.exception))

    def test_a_missing_python_package_still_fails_the_start(self):
        with patch.object(check_runtime, "check_python_dependencies", return_value=["bleak"]), \
                self.assertRaises(SystemExit) as raised:
            self._run([], powered=True)
        self.assertIn("bleak", str(raised.exception))


if __name__ == "__main__":
    unittest.main()
