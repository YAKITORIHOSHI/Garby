"""Only moving objects hold GARBY outside the long hallway (owner, 2026-11-19 evening).

"LiDar also reads the wall when running towards the center from the Base. Again, lidar must
only detects moving objects or humans when moving at the center and only consider the
blockage when running the hallway"; for parking "the lidars reading on rear was for moving
object ... Moving object at the area will make garby stops if it was near but keep parking
when it was safe ... don't mind the wall". It widens that afternoon's centre-turn rule
(CENTRE_TURN, replaced test_centre_turn.py) to every step of a forward run but the long
hallway: leaving the spot, both turns and the backing.

Floor log 2026-11-19 (artifacts/janitor-run-2026-11-19): 18:23:13 the leaving straight was
held by FRONT_BOX; 18:31:12-18:32:00 the turn at the hallway end was held by the end wall
(FRONT, FRONT_BOX) until the operator switched front read-only on; 18:32:20-18:32:58 the
parking was held by LEFT_BAND_REAR and REAR_BOX. Geometry and packet codes only.
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import queue
import unittest

import test_runtime as fixtures
import test_reverse_parking as parking
from motion_tracker import MotionAssessment
from station_mode import StationMode

LEAVING_BUMPS = "[LEG:OF:0/7:B:5]"    # outbound step 1: STEP_STATION | STEP_WALL_AHEAD_REV
LEAVING = "[LEG:OF:1/7:S:5]"          # outbound step 2, the straight to the centre
RETURN_LEAVING = "[LEG:RF:1/7:S:5]"
CENTRE_TURN = "[LEG:OF:2/7:L:8]"      # the executor's STEP_CENTRE_TURN
END_TURN = "[LEG:OF:5/7:L:0]"         # the turn at the end of the hallway, before parking
HALLWAY = "[LEG:OF:4/7:H:0]"
HALLWAY_BUMPS = "[LEG:OF:3/7:B:0]"
BACKING = "[LEG:OF:6/7:K:0]"
BACKING_AT_STATION = "[LEG:RF:6/7:K:1]"
REVERSE_RUN = "[LEG:OB:1/7:S:5]"      # the way back of a reverse run keeps every rule
# Facing the far hallway wall from the centre: it is 85 cm ahead of the LiDAR, inside
# the 95 cm front box and outside the 50.4 cm spin circle; the station wall behind.
AT_CENTRE = [(85, -300, 85, 300), (-105, -300, -105, 300)]
# Too near the far wall: it is inside the circle the body sweeps.
OVERSHOT = [(45, -300, 45, 300), (-145, -300, -145, 300)]
# A bin standing 15 cm ahead of the front edge (the default 30 cm LiDAR-to-front).
BIN_AHEAD = [(45, -12, 45, 12)]
# A bin 30 cm ahead of the front edge: inside the front box, outside the contact guard. On a
# station step the far wall itself is masked as station wall, so this is what tells the
# ordinary limits from the movers-only rule while leaving.
BIN_IN_BOX = [(60, -12, 60, 12)]
# Parking: the wall 2 cm behind the rear edge, and something 1 cm beside the rear half.
WALL_BEHIND = [(-32, -150, -32, 150)]
BESIDE_REAR = [(-25, 30.8, -5, 30.8)]


class MoversOnlyNoticeTests(unittest.TestCase):
    def leg(self, line):
        mode = StationMode(clock=lambda: 10.0)
        mode.update_from_line(line)
        return mode.leg()

    def test_every_step_but_the_long_hallway_is_movers_only(self):
        for line, kind in ((LEAVING_BUMPS, "leave"), (LEAVING, "leave"), (RETURN_LEAVING, "leave"),
                           (CENTRE_TURN, "turn"), (END_TURN, "turn"), ("[LEG:OF:2/7:R:8]", "turn"),
                           (BACKING, "back"), (BACKING_AT_STATION, "back"),
                           (HALLWAY, ""), (HALLWAY_BUMPS, ""), (REVERSE_RUN, ""), ("[LEG:0]", ""),
                           ("[LEG:OB:2/7:L:8]", ""), ("[LEG:RB:6/7:K:1]", "")):
            with self.subTest(line=line):
                self.assertEqual(self.leg(line).movers_only, kind)

    def test_the_five_step_routes_without_bumps_keep_the_same_rules(self):
        # Executor GHOST-20261121 (owner, 2026-11-21: the calibration bumps are off the routes):
        # leaving straight, centre turn, long hallway, end turn, backing.
        for line, kind in (("[LEG:OF:0/5:S:21]", "leave"), ("[LEG:RF:0/5:S:21]", "leave"),
                           ("[LEG:OF:1/5:L:8]", "turn"), ("[LEG:OF:2/5:H:0]", ""),
                           ("[LEG:OF:3/5:L:0]", "turn"), ("[LEG:OF:4/5:K:0]", "back"),
                           ("[LEG:RF:4/5:K:1]", "back"), ("[LEG:OB:0/5:S:21]", "")):
            with self.subTest(line=line):
                self.assertEqual(self.leg(line).movers_only, kind)
        self.assertIn("step 1 of 5: straight", self.leg("[LEG:OF:0/5:S:21]").describe())

    def test_the_description_says_what_holds(self):
        self.assertIn("leaving: LiDAR checks moving objects", self.leg(LEAVING).describe())
        self.assertIn("turn: only the spin circle and moving objects", self.leg(END_TURN).describe())
        self.assertIn("parking: only moving objects", self.leg(BACKING).describe())
        self.assertNotIn("only", self.leg(HALLWAY).describe())

    def test_a_stale_notice_ends_the_rule(self):
        now = [10.0]
        mode = StationMode(clock=lambda: now[0])
        mode.update_from_line(LEAVING)
        now[0] += 4.0
        self.assertEqual(mode.leg().movers_only, "")


class MoversOnlyPathTests(unittest.TestCase):
    def setUp(self):
        self.runtime = fixtures.load_runtime()
        self.runtime.LIDAR_REFLECT_LEFT_RIGHT = False
        self.runtime.LIDAR_YAW_OFFSET_DEG = 0.0
        self.runtime.ble_connected.set()
        self.runtime.ble_notify_handler("[RUNNING]")
        self.runtime.ego_motion.update_from_line("[DRIVE:S]")

    def tearDown(self):
        self.runtime.ble_connected.clear()
        self.runtime.station_mode.invalidate()
        self.runtime.ego_motion.invalidate()
        self.runtime.publish_robot_state("UNKNOWN")

    def codes(self, segments, notice=CENTRE_TURN, motion=None):
        if notice:
            self.runtime.ble_notify_handler(notice)
        else:
            self.runtime.station_mode.invalidate()
        node = self.runtime.LidarDistanceReader(None, queue.Queue())
        node.scan_callback(parking.RearWallEvidenceTests.scan(None, segments))
        if motion is not None:
            node._motion = motion
        path = node.build_status_packets()[0].split("|", 1)[1]
        return node, dict(item.split("=", 1) for item in path.split("|"))

    # ---- turns ----
    def test_the_far_wall_does_not_hold_either_route_turn(self):
        for notice in (CENTRE_TURN, END_TURN, "[LEG:RF:5/7:L:0]"):
            with self.subTest(notice=notice):
                node, codes = self.codes(AT_CENTRE, notice)
                self.assertEqual(codes["F"], "C")   # not even the slow zone: only a mover slows
                self.assertEqual(codes["T"], "C")
                self.assertEqual(node.obstacle_hold_reason(), "")
                self.assertIn("TURN_MOVERS_ONLY", node._active_zones())

    def test_without_a_notice_the_far_wall_holds_as_before(self):
        node, codes = self.codes(AT_CENTRE, None)
        self.assertEqual(codes["F"], "O")
        self.assertRegex(node.obstacle_hold_reason(),
                         r"^Front clearance blocked \((FRONT|FRONT_BOX)\)$")

    def test_a_wall_inside_the_spin_circle_still_holds_a_turn(self):
        for notice in (CENTRE_TURN, END_TURN):
            with self.subTest(notice=notice):
                self.assertEqual(self.codes(OVERSHOT, notice)[1]["T"], "O")

    def test_something_beside_the_body_holds_a_turn_through_the_spin_sweep(self):
        beside = [(5, 31, 25, 31)]   # 1 cm beside the front half: inside the spin circle
        _, codes = self.codes(AT_CENTRE + beside)
        self.assertEqual(codes["T"], "O")
        self.assertEqual(codes["F"], "C")   # the side band no longer holds the straight part

    def test_a_moving_object_still_holds_a_turn(self):
        node, codes = self.codes(AT_CENTRE, motion=MotionAssessment(stop=True, reason="test"))
        self.assertEqual(codes["F"], "O")
        self.assertEqual(node.obstacle_hold_reason(), "Front clearance blocked (MOVING)")
        _, codes = self.codes(AT_CENTRE, motion=MotionAssessment(turn_stop=True, reason="test"))
        self.assertEqual(codes["T"], "O")

    # ---- leaving ----
    def test_leaving_ignores_the_far_wall_and_static_returns_beside(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:40]")
        for notice in (LEAVING_BUMPS, LEAVING, RETURN_LEAVING):
            with self.subTest(notice=notice):
                node, codes = self.codes(AT_CENTRE + BIN_IN_BOX + [(5, 31, 25, 31)], notice)
                self.assertEqual(codes["F"], "C")
                self.assertEqual(node.obstacle_hold_reason(), "")
                self.assertIn("LEAVING_MOVERS_ONLY", node._active_zones())

    def test_leaving_still_stops_for_something_right_at_the_front(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:40]")
        node, codes = self.codes(AT_CENTRE + BIN_AHEAD, LEAVING)
        self.assertEqual(codes["F"], "O")
        self.assertEqual(node.obstacle_hold_reason(), "Front clearance blocked (FRONT_CONTACT)")

    def test_the_contact_guard_sees_a_far_wall_the_station_mask_takes_out(self):
        # 2026-11-20: both leaving steps are station steps, and a clean straight far wall is
        # a "long straight piece" the station mask takes out of every consumer, the swept
        # gap included. The guard ("anything within 25 cm of the front edge") was then blind
        # to the one wall a leaving robot drives at, e.g. after it was set down by hand
        # further out than its own parking leaves it. Normal leaving ends 45-75 cm short.
        self.runtime.ego_motion.update_from_line("[DRIVE:F:40]")
        for notice in (LEAVING_BUMPS, LEAVING, RETURN_LEAVING):
            with self.subTest(notice=notice):
                near = [(50, -300, 50, 300), (-140, -300, -140, 300)]   # 20 cm from the front edge
                node, codes = self.codes(near, notice)
                self.assertIn("STATION_WALLS_IGNORED", node._active_zones())
                self.assertEqual(codes["F"], "O")
                self.assertEqual(node.obstacle_hold_reason(),
                                 "Front clearance blocked (FRONT_CONTACT)")
                node, codes = self.codes(AT_CENTRE, notice)   # 55 cm: as on the floor
                self.assertEqual(codes["F"], "C")
                self.assertEqual(codes["T"], "C")

    def test_the_contact_guard_can_be_switched_off(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:40]")
        self.runtime.LEAVING_CONTACT_CM = 0.0
        try:
            self.assertEqual(self.codes(AT_CENTRE + BIN_AHEAD, LEAVING)[1]["F"], "C")
        finally:
            self.runtime.LEAVING_CONTACT_CM = 25.0

    def test_leaving_still_stops_for_a_moving_object(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:40]")
        node, codes = self.codes(AT_CENTRE, LEAVING, MotionAssessment(stop=True, reason="test"))
        self.assertEqual(codes["F"], "O")
        self.assertEqual(node.obstacle_hold_reason(), "Front clearance blocked (MOVING)")

    def test_the_long_hallway_and_a_reverse_run_keep_every_limit(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:40]")
        for notice in (HALLWAY, HALLWAY_BUMPS, REVERSE_RUN):
            with self.subTest(notice=notice):
                node, codes = self.codes(AT_CENTRE + BIN_IN_BOX, notice)
                self.assertEqual(codes["F"], "O")
                self.assertNotIn("LEAVING_MOVERS_ONLY", node._active_zones())

    # ---- parking ----
    def test_parking_ignores_the_wall_behind_and_the_bands_beside(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:-25]")
        for notice in (BACKING, BACKING_AT_STATION):
            with self.subTest(notice=notice):
                node, codes = self.codes(WALL_BEHIND + BESIDE_REAR, notice)
                self.assertEqual(codes["R"], "C")
                self.assertEqual(codes["B"], "C")
                self.assertEqual(node.obstacle_hold_reason(), "")
                self.assertIn("PARKING_MOVERS_ONLY", node._active_zones())

    def test_parking_stops_for_a_moving_object_near_garby(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:-25]")
        node, codes = self.codes(WALL_BEHIND, BACKING, MotionAssessment(stop=True, reason="test"))
        self.assertEqual(codes["R"], "O")
        self.assertEqual(node.obstacle_hold_reason(), "Rear travel clearance blocked (MOVING)")

    def test_squaring_the_rear_before_backing_is_a_movers_only_spin(self):
        # 2026-11-20: the backing step starts with one squaring spin at the turn spot
        # (alignRearForParking, between [TURN:START]/[TURN:END]). Its [DRIVE:T] report used
        # to end the movers-only rule: standing still the step was clear (GO), spinning it
        # was held by a still thing ahead (STOP), so the squaring would stop and start.
        ahead = [(-76, -300, -76, 300), (60, -12, 60, 12)]   # parking wall behind, a bin ahead
        for drive in ("[DRIVE:S]", "[DRIVE:T:30]", "[DRIVE:T:-12]"):
            for notice in (BACKING, BACKING_AT_STATION):
                with self.subTest(drive=drive, notice=notice):
                    self.runtime.ego_motion.update_from_line(drive)
                    node, codes = self.codes(ahead, notice)
                    self.assertEqual(codes["F"], "C")
                    self.assertEqual(codes["T"], "C")
                    self.assertEqual(codes["B"], "C")
                    self.assertIn("PARKING_MOVERS_ONLY", node._active_zones())

    def test_the_squaring_spin_still_stops_for_its_circle_and_for_movers(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:T:30]")
        inside = [(-76, -300, -76, 300), (40, -12, 40, 12)]   # a bin inside the 50.4 cm circle
        self.assertEqual(self.codes(inside, BACKING)[1]["T"], "O")
        _, codes = self.codes([(-76, -300, -76, 300)], BACKING,
                              MotionAssessment(turn_stop=True, reason="test"))
        self.assertEqual(codes["T"], "O")
        node, codes = self.codes([(-76, -300, -76, 300)], BACKING,
                                 MotionAssessment(stop=True, reason="test"))
        self.assertEqual(codes["F"], "O")
        self.assertEqual(codes["R"], "O")
        self.assertIn("(MOVING)", node.obstacle_hold_reason())

    def test_without_the_notice_the_rear_band_holds_as_before(self):
        self.runtime.ego_motion.update_from_line("[DRIVE:F:-25]")
        _, codes = self.codes(WALL_BEHIND + BESIDE_REAR, None)
        self.assertEqual(codes["R"], "O")

    # ---- the [DRIVE] cross-check, the link and the route ----
    def test_a_drive_report_that_disagrees_with_the_step_ends_the_rule(self):
        for drive, notice in (("[DRIVE:F:20]", CENTRE_TURN), ("[DRIVE:T:40]", LEAVING),
                              ("[DRIVE:F:-25]", LEAVING), ("[DRIVE:F:20]", BACKING)):
            with self.subTest(drive=drive, notice=notice):
                self.runtime.ego_motion.update_from_line(drive)
                segments = WALL_BEHIND + BESIDE_REAR if notice == BACKING else AT_CENTRE + BIN_IN_BOX
                _, codes = self.codes(segments, notice)
                self.assertEqual(codes["R" if notice == BACKING else "F"], "O")
        self.runtime.ego_motion.invalidate()
        self.assertEqual(self.codes(AT_CENTRE)[1]["F"], "O")
        self.runtime.ego_motion.update_from_line("[DRIVE:T:40]")
        self.assertEqual(self.codes(AT_CENTRE)[1]["F"], "C")

    def test_without_the_link_or_a_route_the_rule_is_off(self):
        self.runtime.ble_connected.clear()
        self.assertEqual(self.codes(AT_CENTRE)[1]["F"], "O")
        self.runtime.ble_connected.set()
        self.runtime.publish_robot_state("IDLE")
        self.assertEqual(self.codes(AT_CENTRE)[1]["F"], "O")


if __name__ == "__main__":
    unittest.main()
