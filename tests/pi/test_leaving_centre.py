"""The leaving straight to the hallway centre (owner, 2026-11-20) on the Pi.

"Instead of having the step for it with 8200 let's just make the lidar work for it. Make use
of lidar to make sure that garby was center of the hallway for best accuracy." While the
executor's [LEG:..] notice names the leaving straight with STEP_TO_CENTRE, the Pi fits the wall
ahead as well as the wall behind and sends CX, the travel still to their midpoint, in the S
frame. The bridge forwards it as a C line and the executor ends the straight there
(tests/firmware/test_bridge.cpp, test_leaving_centre.cpp). Here: the geometry, when CX is sent
and when not, and that it changes no hold.
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import math
import queue
import unittest
from unittest.mock import patch

import test_runtime as fixtures
import test_hallway_geometry as wall_model
from hallway_geometry import ChassisGeometry
from rear_wall import RearWallFit, crossing_centre_cm
from station_mode import StationMode

TO_CENTRE = "[LEG:OF:1/7:S:21]"          # STEP_STATION | STEP_WALL_AHEAD_REV | STEP_TO_CENTRE
RETURN_TO_CENTRE = "[LEG:RF:1/7:S:21]"
OLD_LEAVING = "[LEG:OF:1/7:S:5]"         # an executor from before 2026-11-20
BUMPS = "[LEG:OF:0/7:B:5]"
WAY_BACK = "[LEG:OB:1/7:S:21]"           # the same step on the way back of a reverse run

# Crossing the hallway from the parking spot: the wall it parked against 40 cm behind the
# LiDAR, the far wall 120 cm ahead (a 160 cm hallway): the centre is 40 cm ahead.
CROSSING = [(-40.0, -400.0, -40.0, 400.0), (120.0, -400.0, 120.0, 400.0)]


class CentreGeometryTests(unittest.TestCase):
    def test_the_centre_is_midway_between_the_wall_ahead_and_the_wall_behind(self):
        geometry = ChassisGeometry()
        self.assertEqual(crossing_centre_cm(RearWallFit(120.0, 0.0), RearWallFit(40.0, 0.0), geometry), 40.0)
        self.assertEqual(crossing_centre_cm(RearWallFit(60.0, 0.0), RearWallFit(100.0, 0.0), geometry), -20.0)

    def test_the_travel_is_along_the_heading_and_to_the_spin_centre(self):
        skewed = crossing_centre_cm(RearWallFit(120.0, 5.0), RearWallFit(40.0, 5.0), ChassisGeometry())
        self.assertAlmostEqual(skewed, 40.0 / math.cos(math.radians(5.0)), delta=0.06)
        # The spin centre 6 cm ahead of the LiDAR reaches the midpoint 6 cm sooner.
        ahead = crossing_centre_cm(RearWallFit(120.0, 0.0), RearWallFit(40.0, 0.0),
                                   ChassisGeometry(rotation_x_cm=6.0))
        self.assertEqual(ahead, 34.0)

    def test_no_centre_without_both_parallel_walls_a_hallway_apart(self):
        geometry = ChassisGeometry()
        wall = RearWallFit(100.0, 0.0)
        self.assertIsNone(crossing_centre_cm(None, wall, geometry))
        self.assertIsNone(crossing_centre_cm(wall, None, geometry))
        self.assertIsNone(crossing_centre_cm(RearWallFit(100.0, 3.5), wall, geometry))  # not parallel
        self.assertIsNone(crossing_centre_cm(RearWallFit(50.0, 0.0), RearWallFit(40.0, 0.0), geometry))
        self.assertIsNone(crossing_centre_cm(RearWallFit(300.0, 0.0), RearWallFit(200.0, 0.0), geometry))


class RouteLegTests(unittest.TestCase):
    def leg(self, notice):
        station = StationMode()
        self.assertTrue(station.update_from_line(notice))
        return station.leg()

    def test_only_the_forward_leaving_straight_with_the_flag_asks_for_the_centre(self):
        self.assertTrue(self.leg(TO_CENTRE).to_centre)
        self.assertTrue(self.leg(RETURN_TO_CENTRE).to_centre)
        for notice in (OLD_LEAVING, BUMPS, WAY_BACK, "[LEG:OF:4/7:H:0]", "[LEG:OF:6/7:K:0]"):
            with self.subTest(notice=notice):
                self.assertFalse(self.leg(notice).to_centre)

    def test_the_flag_changes_none_of_the_leaving_rules(self):
        new, old = self.leg(TO_CENTRE), self.leg(OLD_LEAVING)
        self.assertEqual((new.station, new.leaving, new.movers_only), (old.station, old.leaving, old.movers_only))
        self.assertIn("hallway centre", new.describe())


class RuntimeCentreTests(unittest.TestCase):
    def setUp(self):
        self.runtime = fixtures.load_runtime()
        self.runtime.LIDAR_REFLECT_LEFT_RIGHT = False
        self.runtime.LIDAR_YAW_OFFSET_DEG = 0.0
        self.runtime.ble_connected.set()
        self.runtime.ble_notify_handler("[RUNNING]")

    def tearDown(self):
        self.runtime.ble_connected.clear()
        self.runtime.station_mode.invalidate()
        self.runtime.publish_robot_state("UNKNOWN")

    def scan(self, segments, angle=0.0):
        msg = fixtures.RuntimeTests.scan()
        data = wall_model.world_scan(segments, heading_deg=angle, noise_cm=0.2)
        for key, value in data.items():
            setattr(msg, key, value)
        msg.ranges = [v if v > 0 else math.inf for v in msg.ranges]
        return msg

    def packets(self, notice, segments=CROSSING, angle=0.0):
        if notice:
            self.runtime.ble_notify_handler(notice)
        else:
            self.runtime.station_mode.invalidate()
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(self.scan(segments, angle))
        path, sides = node.build_status_packets()
        fields = dict(item.split("=", 1) for item in sides.split("|")[1:] if "=" in item)
        return node, path, sides, fields

    def test_the_leaving_straight_gets_the_travel_to_the_centre(self):
        for angle in (-4.0, 0.0, 3.0):
            with self.subTest(angle=angle):
                _, _, sides, fields = self.packets(TO_CENTRE, angle=angle)
                self.assertIn("CX", fields, sides)
                self.assertAlmostEqual(float(fields["CX"]), 40.0 / math.cos(math.radians(angle)), delta=0.6)
                self.assertLessEqual(len(sides.encode("ascii")), self.runtime.BLE_STEERING_MAX_BYTES)

    def test_the_centre_behind_the_robot_is_negative(self):
        _, _, _, fields = self.packets(TO_CENTRE, [(-100.0, -400.0, -100.0, 400.0), (60.0, -400.0, 60.0, 400.0)])
        self.assertAlmostEqual(float(fields["CX"]), -20.0, delta=0.6)

    def test_no_centre_on_any_other_step_or_without_the_notice(self):
        for notice in (None, OLD_LEAVING, BUMPS, WAY_BACK, "[LEG:OF:4/7:H:0]"):
            with self.subTest(notice=notice):
                _, _, sides, fields = self.packets(notice)
                self.assertNotIn("CX", fields, sides)
                self.assertIn("RD", fields)   # the parking wall fit is unchanged

    def test_no_centre_without_the_far_wall(self):
        _, _, sides, fields = self.packets(TO_CENTRE, CROSSING[:1])
        self.assertNotIn("CX", fields, sides)
        self.assertIn("RD", fields)

    def test_the_station_mask_does_not_take_the_far_wall_out_of_the_fit(self):
        node, _, _, fields = self.packets(TO_CENTRE)
        self.assertTrue(node._station_walls)
        self.assertIn("CX", fields)

    def test_the_centre_changes_no_hold(self):
        # The same scan on the leaving straight of an older executor (no flag): the same path codes.
        _, old_path, _, _ = self.packets(OLD_LEAVING)
        _, new_path, _, _ = self.packets(TO_CENTRE)
        self.assertEqual(old_path.split("|", 1)[1], new_path.split("|", 1)[1])

    def test_a_failed_fit_leaves_the_scan_and_the_packets_intact(self):
        with patch.object(self.runtime, "fit_front_wall", side_effect=RuntimeError("bad fit")):
            with self.assertLogs(self.runtime.logger, level="ERROR"):
                _, path, _, fields = self.packets(TO_CENTRE)
        self.assertNotIn("CX", fields)
        self.assertIn("RD", fields)
        self.assertTrue(path.startswith("P:"))


if __name__ == "__main__":
    unittest.main()
