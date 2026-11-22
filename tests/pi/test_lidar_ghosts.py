"""Lone LiDAR returns that are not there: window glare (owner, 2026-11-21).

"There was a 'Green Dot' in front of garby, there was nothing actually there ... it was a
window reflection." Floor log 2026-11-21 (artifacts/ghost-rear-bumps-2026-11-21): the long
hallway run was held 15:28:50-15:30:11 by FRONT stops of ONE ray at 0.62-0.76 m, +19 deg,
while it stood, then 15:30:35-15:32:31 by single rays at 0.13-0.85 m, +4..+14 deg, while it
drove. The scans here have the X3's ~690 rays per turn; walls 95 cm either side.
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import math
import queue
import unittest
from unittest.mock import patch

import numpy as np

import test_runtime as fixtures
from test_hallway_geometry import wall, world_scan
from motion_tracker import EgoMotion
from scan_frame import build_scan_frame
import scan_speckle
from scan_speckle import SpeckleFilter

HALLWAY = [wall(95.0), wall(-95.0)]
RAYS = 690
STEP = 2.0 * math.pi / RAYS


def ray(bearing_deg):
    return int(round((math.radians(bearing_deg) + math.pi) / STEP))


def hallway_scan(extra=()):
    """The hallway with (bearing deg, range m) returns written over their rays."""
    data = world_scan(HALLWAY, rays=RAYS, noise_cm=0.3)
    for bearing, metres in extra:
        data["ranges"][ray(bearing)] = metres
    msg = fixtures.RuntimeTests.scan()
    for key, value in data.items():
        setattr(msg, key, value)
    return msg


class GhostThroughTheBridgeTests(unittest.TestCase):
    def setUp(self):
        self.runtime = fixtures.load_runtime()
        self.runtime.LIDAR_REFLECT_LEFT_RIGHT = False
        self.runtime.LIDAR_YAW_OFFSET_DEG = 0.0
        self.runtime.ego_motion.update_from_line("[DRIVE:S]")
        self.node = self.runtime.LidarDistanceReader(None, queue.Queue())

    def tearDown(self):
        self.runtime.ego_motion.invalidate()

    def feed(self, extra=()):
        self.node.scan_callback(hallway_scan(extra))
        path = self.node.build_status_packets()[0].split("|", 1)[1]
        return dict(item.split("=", 1) for item in path.split("|"))["F"]

    def map_has_return_near(self, bearing_deg, metres):
        frame = self.node._cloud_frame
        x = metres * 100.0 * math.cos(math.radians(bearing_deg))
        y = metres * 100.0 * math.sin(math.radians(bearing_deg))
        return bool(np.any(np.hypot(frame.xs - x, frame.ys - y) < 3.0))

    def test_clear_hallway_is_clear(self):
        for _ in range(4):
            self.assertEqual(self.feed(), "C")

    def test_a_flickering_single_ray_ghost_never_stops_the_robot(self):
        # 15:28:50-15:30:11: one ray, +19 deg, 0.62-0.76 m, coming and going.
        for _ in range(4):
            self.feed()
        for k, metres in enumerate((0.70, None, 0.65, None, None, 0.72, None, 0.68, None, 0.74)):
            extra = () if metres is None else ((19.0, metres),)
            with self.subTest(scan=k):
                self.assertEqual(self.feed(extra), "C")
                if metres is not None:
                    self.assertFalse(self.map_has_return_near(19.0, metres))

    def test_a_ghost_at_a_new_range_every_scan_never_stops_the_robot(self):
        # 15:30:35-15:32:31 while driving: 0.47, 0.35, 0.38, 0.62, 0.55, 0.26 m ...
        for _ in range(4):
            self.feed()
        for k, (bearing, metres) in enumerate(((4, 0.47), (6, 0.35), (6, 0.62), (8, 0.26),
                                               (11, 0.82), (6, 0.53), (9, 0.18), (13, 0.64))):
            with self.subTest(scan=k):
                self.assertEqual(self.feed(((bearing, metres),)), "C")

    def test_a_thin_rod_that_stays_holds_from_its_third_scan(self):
        for _ in range(4):
            self.feed()
        seen = [self.feed(((19.0, 0.70 + 0.004 * (k % 2)),)) for k in range(5)]
        self.assertEqual(seen, ["C", "C", "O", "O", "O"])
        self.assertTrue(self.map_has_return_near(19.0, 0.70))

    def test_two_rays_hold_from_the_second_scan_and_three_at_once(self):
        for rays, expected in ((2, ["C", "O"]), (3, ["O", "O"])):
            with self.subTest(rays=rays):
                self.setUp()
                for _ in range(4):
                    self.feed()
                thing = tuple((19.0 + 0.52 * i, 0.70) for i in range(rays))
                self.assertEqual([self.feed(thing) for _ in range(2)], expected)

    def test_with_no_scans_before_every_return_counts(self):
        # The first scan, or the first after a gap: nothing to compare with, so nothing is
        # taken out. Missing history never removes stop evidence.
        self.assertEqual(self.feed(((19.0, 0.70),)), "O")

    def test_a_gap_in_the_scans_starts_the_history_again(self):
        for _ in range(4):
            self.feed()
        self.node._speckle._history[-1] = (self.node._speckle._history[-1][0] - 5.0,
                                           *self.node._speckle._history[-1][1:])
        self.assertEqual(self.feed(((19.0, 0.70),)), "O")

    def test_a_filter_fault_keeps_every_return(self):
        for _ in range(4):
            self.feed()
        with patch.object(SpeckleFilter, "apply", side_effect=RuntimeError("test")), \
                self.assertLogs(self.runtime.logger, level="ERROR"):
            self.assertEqual(self.feed(((19.0, 0.70),)), "O")

    def test_the_log_names_the_ghosts_once_a_minute(self):
        for _ in range(4):
            self.feed()
        self.node._last_speckle_log -= 61.0
        with self.assertLogs(self.runtime.logger, level="INFO") as logs:
            self.feed(((19.0, 0.70),))
        line = [entry for entry in logs.output if "LiDAR ghost returns" in entry]
        self.assertEqual(len(line), 1)
        self.assertIn("1 lone return(s) within 2 m", line[0])
        self.assertIn("nearest 0.70 m at +19 deg", line[0])
        self.assertTrue(line[0].startswith("INFO:"))
        with self.assertLogs(self.runtime.logger, level="INFO") as logs:
            self.runtime.logger.info("marker")
            self.feed(((40.0, 0.50),))
        self.assertFalse(any("LiDAR ghost returns" in entry for entry in logs.output))

    def test_the_monitor_map_leaves_the_ghost_out_too(self):
        captured = {}
        real = self.runtime.build_lidar_map_snapshot

        def spy(ranges, **kwargs):
            captured["ranges"] = list(ranges)
            return real(ranges, **kwargs)

        for _ in range(4):
            self.feed()
        with patch.object(self.runtime, "build_lidar_map_snapshot", spy):
            self.feed(((19.0, 0.70),))
        self.assertTrue(math.isnan(captured["ranges"][ray(19.0)]))


class SpeckleFilterTests(unittest.TestCase):
    """The filter alone, with the robot's own motion between scans."""

    @staticmethod
    def frame(points):
        """A 690-ray scan with returns at (x, y) cm, one ray each, the rest empty."""
        ranges = [0.0] * RAYS
        for x, y in points:
            ranges[ray(math.degrees(math.atan2(y, x)))] = math.hypot(x, y) / 100.0
        return ranges, build_scan_frame(ranges, angle_min=-math.pi, angle_increment=STEP,
                                        range_min=0.1, range_max=8.0)

    def run_scans(self, positions, ego, dt=0.174):
        f = SpeckleFilter()
        kept = []
        for k, points in enumerate(positions):
            t = 100.0 + k * dt
            ranges, frame = self.frame(points)
            ego_now = ego if ego is None else EgoMotion(ego.mode, ego.speed_cm_s, ego.turn_dps, t)
            kept.append(len(f.apply(ranges, frame, t, ego_now, now=t).frame))
        return kept

    def test_a_still_rod_ahead_of_a_driving_robot_is_kept_from_its_third_scan(self):
        # 42 cm/s ([DRIVE:F] as floor speed): the rod comes 7.3 cm nearer every scan.
        rod = [[(150.0 - 42.0 * 0.174 * k, 10.0)] for k in range(6)]
        self.assertEqual(self.run_scans(rod, EgoMotion("F", 42.0, 0.0)), [1, 1, 1, 1, 1, 1])
        rod_seen_late = [[]] * 3 + rod
        self.assertEqual(self.run_scans(rod_seen_late, EgoMotion("F", 42.0, 0.0))[3:], [0, 0, 1, 1, 1, 1])

    def test_a_rod_beside_a_spinning_robot_is_kept(self):
        # 54 deg/s ([HEADING TURN spd=54.4]): a rod 80 cm away slides 13 cm per scan.
        turn = math.radians(54.0) * 0.174
        rod = [[(80.0 * math.cos(1.0 - turn * k), 80.0 * math.sin(1.0 - turn * k))] for k in range(6)]
        self.assertEqual(self.run_scans([[]] * 2 + rod, EgoMotion("T", 0.0, 54.0))[2:],
                         [0, 0, 1, 1, 1, 1])
        # No [DRIVE] report: any spin up to UNKNOWN_TURN_DPS is allowed for.
        self.assertEqual(self.run_scans([[]] * 2 + rod, None)[2:], [0, 0, 1, 1, 1, 1])

    def test_a_ghost_that_jumps_more_than_the_robot_moves_is_left_out(self):
        ghost = [[(70.0, 24.0)], [(55.0, 19.0)], [(78.0, 27.0)], [(40.0, 14.0)], [(64.0, 22.0)]]
        self.assertEqual(self.run_scans([[]] * 2 + ghost, EgoMotion("S", 0.0, 0.0))[2:],
                         [0, 0, 0, 0, 0])

    def test_the_rule_is_what_the_module_says(self):
        self.assertEqual(scan_speckle.CONFIRM_SCANS, {1: 2, 2: 1})
        self.assertEqual(scan_speckle.MATCH_CM, 6.0)


if __name__ == "__main__":
    unittest.main()
