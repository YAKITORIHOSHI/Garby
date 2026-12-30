"""The phone's general status (owner, 2026-11-19): RasPi and MCU parts, display only."""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import queue
import unittest
from unittest.mock import patch

import test_runtime as fixtures
from bridge_core import SENSOR_SPECS
from part_status import (CAUTION, FAULT, OK, REPORT_MAX_AGE_S, UNKNOWN, PartTracker,
                         lidar_part, sensor_board_part)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def states(parts):
    return {name: value["state"] for name, value in parts.items()}


class PiPartTests(unittest.TestCase):
    def test_a_missing_lidar_is_reported_missing_and_says_no_restart_is_needed(self):
        missing = lidar_part(False, {"phase": "searching", "message": "Looking for the LiDAR"})
        self.assertEqual(missing["state"], FAULT)
        self.assertIn("Not connected", missing["detail"])
        self.assertIn("no restart needed", missing["detail"])
        self.assertEqual(lidar_part(True, {"phase": "running"}), {"state": OK, "detail": "Scanning"})
        self.assertEqual(lidar_part(False, {"phase": "running"})["state"], CAUTION)
        failed = lidar_part(False, {"phase": "failed", "message": "LiDAR driver exited (code 3)"})
        self.assertEqual(failed, {"state": FAULT, "detail": "LiDAR driver exited (code 3)"})

    def test_the_sensor_board_names_the_sensors_without_a_valid_reading(self):
        readings = {"ultrasonic": 40.0, "mq4": 120, "mq137": -1, "mq135": 95}
        self.assertEqual(sensor_board_part(False, readings, SENSOR_SPECS)["state"], FAULT)
        partial = sensor_board_part(True, readings, SENSOR_SPECS)
        self.assertEqual(partial["state"], CAUTION)
        self.assertIn("MQ-137", partial["detail"])
        readings["mq137"] = 80
        self.assertEqual(sensor_board_part(True, readings, SENSOR_SPECS)["state"], OK)
        readings["ultrasonic"] = 999.0   # the board's own "no echo" sentinel
        self.assertIn("level", sensor_board_part(True, readings, SENSOR_SPECS)["detail"])


class BlindDirectionTests(unittest.TestCase):
    """Owner, 2026-12-24: the Activity tab warned about the LiDAR while the Map read fine. A flat
    thing 9 cm behind it, nearer than its 10 cm minimum, left the back without returns for hours."""

    def setUp(self):
        self.runtime = fixtures.load_runtime()
        self.node = self.runtime.LidarDistanceReader(None, queue.Queue())
        self.runtime._lidar_node_ref = self.node
        self.runtime.lidar_driver_status.set("running", "LiDAR driver running")
        self.now = 1000.0

    def scan(self, blind=()):
        scan = fixtures.RuntimeTests.scan()
        for degrees in blind:
            scan.ranges[degrees % 360] = 0.0
        with patch.object(self.runtime.time, "monotonic", return_value=self.now):
            self.node.scan_callback(scan)
            return self.runtime.current_parts()["pi"]["lidar"]

    def test_a_blind_direction_is_named_and_is_not_a_starting_or_dead_lidar(self):
        back = range(-30, 31)  # index 0 is straight behind
        self.assertEqual(self.scan()["state"], OK)
        self.now += 0.2
        self.assertEqual(self.scan(back)["state"], OK, "one empty scan is no warning")
        self.now += 4.0
        part = self.scan(back)
        self.assertEqual(part["state"], CAUTION)
        self.assertIn("Scanning", part["detail"])
        self.assertIn("blind at the back:", part["detail"])
        self.assertNotIn("Starting", part["detail"])
        self.assertTrue(self.runtime.collect_notice_health()["lidar"], "no 'LiDAR down' SMS for it")
        self.assertTrue(self.runtime.collect_health_status()["lidarHealthy"])
        self.assertIn("B=S", self.node.build_status_packets()[0], "motion still waits for that direction")
        self.now += 0.2
        self.assertEqual(self.scan(), {"state": OK, "detail": "Scanning"})

    def test_scans_that_stop_are_not_called_starting(self):
        self.scan()
        self.runtime.lidar_streaming.clear()
        self.assertIn("stopped arriving", self.runtime.current_parts()["pi"]["lidar"]["detail"])
        self.assertIn("waiting for its first scan", lidar_part(False, {"phase": "running"})["detail"])


class McuPartTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.tracker = PartTracker(clock=self.clock)

    def test_nothing_is_claimed_while_the_link_is_down(self):
        self.tracker.observe("[PARTS SIM=R MOT=1 LOAD=1]")
        self.tracker.observe("[TEST DATA:M=1:Y=0:W=0:H=0]")
        parts = self.tracker.mcu_parts(link_up=False)
        self.assertEqual(parts["link"]["state"], FAULT)
        self.assertEqual({states(parts)[key] for key in ("sim", "mpu", "motors", "loadCell")},
                         {UNKNOWN})

    def test_the_executor_report_names_each_part(self):
        self.tracker.observe("[PARTS SIM=R MOT=1 LOAD=1]")
        self.tracker.observe("[TEST DATA:M=1:Y=-120:W=1:H=35]")
        parts = self.tracker.mcu_parts(link_up=True)
        self.assertEqual(states(parts), {"link": OK, "sim": OK, "mpu": OK, "motors": OK,
                                         "loadCell": OK})
        self.assertIn("no driver feedback", parts["motors"]["detail"])
        for line, part, detail in (
                ("[PARTS SIM=N MOT=1 LOAD=1]", "sim", "not registered"),
                ("[PARTS SIM=X MOT=1 LOAD=1]", "sim", "not answering"),
                ("[PARTS SIM=R MOT=0 LOAD=1]", "motors", "did not start"),
                ("[PARTS SIM=R MOT=1 LOAD=0]", "loadCell", "HX711")):
            with self.subTest(line=line):
                self.tracker.observe(line)
                value = self.tracker.mcu_parts(link_up=True)[part]
                self.assertEqual(value["state"], FAULT)
                self.assertIn(detail, value["detail"])
        self.tracker.observe("[PARTS SIM=? MOT=1 LOAD=1]")
        self.assertEqual(self.tracker.mcu_parts(True)["sim"]["state"], CAUTION)

    def test_an_old_executor_build_reads_as_not_reported_not_as_broken(self):
        parts = self.tracker.mcu_parts(link_up=True)
        for name in ("sim", "motors", "loadCell"):
            self.assertEqual(parts[name]["state"], UNKNOWN)
            self.assertIn("STATUS-20261119", parts[name]["detail"])
        self.tracker.observe("[MOTION:MOTORS_UNAVAILABLE]")
        self.assertEqual(self.tracker.mcu_parts(True)["motors"]["state"], FAULT)

    def test_a_stale_report_or_a_restarted_executor_is_not_shown_as_current(self):
        self.tracker.observe("[PARTS SIM=R MOT=1 LOAD=1]")
        self.clock.now += REPORT_MAX_AGE_S + 1
        parts = self.tracker.mcu_parts(True)
        self.assertEqual(parts["sim"], {"state": UNKNOWN,
                                        "detail": "No recent report from the executor"})
        self.tracker.observe("[PARTS SIM=R MOT=1 LOAD=1]")
        self.tracker.observe("[MCU READY]")
        self.assertIn("Not reported", self.tracker.mcu_parts(True)["sim"]["detail"])

    def test_the_mpu_says_why_it_is_not_valid(self):
        self.assertEqual(self.tracker.mcu_parts(True)["mpu"]["state"], UNKNOWN)
        self.tracker.observe("[BRIDGE DIAG fw=X reset=POWERON up_s=5 drops=0 last_drop=0x0 "
                             "last_link_s=0 itvl_ms=15 sup_ms=420 mpu_faults=1 "
                             "mpu=NOT_FOUND/NONE uart_resync=0 notify_fail=0]")
        self.tracker.observe("[BRIDGE MPU INVALID bias=+0.000dps tilt=0.0deg refresh=0 "
                             "epoch=1 walls=0]")
        mpu = self.tracker.mcu_parts(True)["mpu"]
        self.assertEqual(mpu["state"], FAULT)
        self.assertIn("no MPU answered", mpu["detail"])
        # The S3 recovers; the executor then sees the heading stream.
        self.tracker.observe("[BRIDGE MPU VALID bias=+0.012dps tilt=1.0deg refresh=0 "
                             "epoch=1 walls=0]")
        self.assertEqual(self.tracker.mcu_parts(True)["mpu"]["state"], OK)
        self.tracker.observe("[TEST DATA:M=0:Y=0:W=0:H=0]")
        mpu = self.tracker.mcu_parts(True)["mpu"]
        self.assertEqual(mpu, {"state": FAULT, "detail": "No heading reaching the executor"})

    def test_details_carry_no_changing_numbers(self):
        # The mirror is rewritten when anything but its timestamp changes.
        first = self.tracker.mcu_parts(True)
        self.tracker.observe("[PARTS SIM=R MOT=1 LOAD=1]")
        self.tracker.observe("[TEST DATA:M=1:Y=10:W=0:H=0]")
        a = self.tracker.mcu_parts(True)
        self.clock.now += 3
        self.tracker.observe("[PARTS SIM=R MOT=1 LOAD=1]")
        self.tracker.observe("[TEST DATA:M=1:Y=-470:W=1:H=12]")
        self.assertEqual(a, self.tracker.mcu_parts(True))
        self.assertNotEqual(first, a)


if __name__ == "__main__":
    unittest.main()
