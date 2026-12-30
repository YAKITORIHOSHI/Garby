"""Moving-object prediction against a ray-cast model of the owner's hallway.

The model is the EAC hallway from the owner's measurements (2026-11-12): walls
95 cm either side of the centre line, pillars 13 cm deep (82 cm), an open door
to a room 345 cm away, a door leaf swung into the hallway. People are 40 cm
torsos (the LiDAR is at chest height on top of the bin). It is a geometric
model with Gaussian range noise and dropped rays; it cannot show real people,
real stopping distance or the X3's behaviour on dark clothing.
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import math
from pathlib import Path
import random
import sys
import motion_tracker
import unittest
from unittest.mock import patch

import numpy as np

from hallway_geometry import ChassisGeometry, analyze_hallway
from motion_tracker import (DRIVE_SPEED_SCALE, EgoMotion, EgoMotionState, MotionTracker,
                            STOP_TTC_S, build_segments, detect_objects)
from scan_frame import build_scan_frame

SCAN_HZ = 5.75
STEP = math.radians(0.53)
COUNT = int(round(2 * math.pi / STEP))
ANGLE_MIN = -math.pi
RANGE_MAX_M = 8.0


class Hallway:
    """World frame: x along the hallway, y left. The robot drives along y = 0."""

    def __init__(self, seed=7, noise_cm=1.0, dropout=0.03):
        self.rng = random.Random(seed)
        self.noise_cm = noise_cm
        self.dropout = dropout
        self.half_width = 95.0
        self.pillars = [(x0, side) for x0 in range(-800, 3000, 400) for side in (1, -1)]
        self.door_gap = (520.0, 610.0)       # open door on the right, room wall at 345
        self.room_wall = 345.0
        self.leaf = ((900.0, 95.0), (964.0, 31.0))  # a left door leaf swung 45 degrees in
        self.people = []                    # [x, y, vx, vy, radius]

    def add_person(self, x, y, vx, vy, radius=20.0):
        self.people.append([x, y, vx, vy, radius])

    def step_people(self, dt):
        for person in self.people:
            person[0] += person[2] * dt
            person[1] += person[3] * dt

    def scan(self, robot_x, robot_y=0.0, heading_deg=0.0):
        """Robot-frame ranges (metres) for a robot at (robot_x, robot_y), heading + = left."""
        angles = ANGLE_MIN + np.arange(COUNT) * STEP + math.radians(heading_deg)
        c, s = np.cos(angles), np.sin(angles)
        best = np.full(COUNT, np.inf)
        with np.errstate(divide="ignore", invalid="ignore"):
            # Side walls, with the open door on the right.
            t_left = np.where(s > 1e-9, (self.half_width - robot_y) / s, np.inf)
            t_right = np.where(s < -1e-9, (-self.half_width - robot_y) / s, np.inf)
            x_right = robot_x + t_right * c
            in_door = (x_right >= self.door_gap[0]) & (x_right <= self.door_gap[1])
            t_room = np.where(s < -1e-9, (-self.room_wall - robot_y) / s, np.inf)
            t_right = np.where(in_door, t_room, t_right)
        best = np.minimum(best, np.minimum(t_left, t_right))
        # Pillars: 40 cm along the wall, 13 cm deep.
        for x0, side in self.pillars:
            y_lo, y_hi = (82.0, 95.0) if side > 0 else (-95.0, -82.0)
            best = np.minimum(best, _ray_box(robot_x, robot_y, c, s, x0, x0 + 40.0, y_lo, y_hi))
        # Door leaf (a thin segment).
        best = np.minimum(best, _ray_segment(robot_x, robot_y, c, s, *self.leaf))
        for px, py, _, _, radius in self.people:
            best = np.minimum(best, _ray_circle(robot_x, robot_y, c, s, px, py, radius))
        ranges = best / 100.0
        noise = np.array([self.rng.gauss(0.0, self.noise_cm / 100.0) for _ in range(COUNT)])
        ranges = ranges + noise
        drop = np.array([self.rng.random() < self.dropout for _ in range(COUNT)])
        ranges[drop | (ranges > RANGE_MAX_M) | ~np.isfinite(ranges)] = np.inf
        return ranges.tolist()


def _ray_box(ox, oy, c, s, x_lo, x_hi, y_lo, y_hi):
    with np.errstate(divide="ignore", invalid="ignore"):
        tx1, tx2 = (x_lo - ox) / c, (x_hi - ox) / c
        ty1, ty2 = (y_lo - oy) / s, (y_hi - oy) / s
    t_enter = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    t_exit = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    hit = (t_exit >= t_enter) & (t_enter > 0)
    return np.where(hit, t_enter, np.inf)


def _ray_segment(ox, oy, c, s, a, b):
    (ax, ay), (bx, by) = a, b
    ex, ey = bx - ax, by - ay
    denom = c * ey - s * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((ax - ox) * ey - (ay - oy) * ex) / denom
        u = ((ax - ox) * s - (ay - oy) * c) / denom
    hit = np.isfinite(t) & (t > 0) & (u >= 0) & (u <= 1)
    return np.where(hit, t, np.inf)


def _ray_circle(ox, oy, c, s, px, py, radius):
    dx, dy = px - ox, py - oy
    along = dx * c + dy * s
    closest2 = dx * dx + dy * dy - along * along
    half = np.sqrt(np.maximum(radius * radius - closest2, 0.0))
    t = along - half
    return np.where((closest2 <= radius * radius) & (t > 0), t, np.inf)


GEOMETRY = ChassisGeometry()


def wall_heading(scan):
    """H as the Pi computes it for this scan (None without walls)."""
    hallway = analyze_hallway(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                              range_min=0.10, range_max=RANGE_MAX_M, geometry=GEOMETRY)
    return None if hallway is None else hallway.heading_deg


def run(world, *, seconds, robot_speed, ego_mode="F", report=True, start_x=0.0,
        stop_on_stop=False, heading=None, walls=True, ground_speed=None):
    """Drive the robot through the world; returns per-scan (t, robot_x, assessment).

    heading: function of elapsed seconds giving the robot's heading (deg, + left).
    walls: feed the tracker the wall heading of each scan, as final_w_serial does.
    ground_speed: how fast the robot really covers the ground when that differs
    from the wheel speed it reports (0.0 = wheels lifted on the bench).
    """
    tracker = MotionTracker(GEOMETRY)
    dt = 1.0 / SCAN_HZ
    robot_x = start_x
    speed = robot_speed
    history = []
    for k in range(int(seconds * SCAN_HZ)):
        t = 100.0 + k * dt
        if not report:
            ego = EgoMotion()
        elif ego_mode == "F":
            ego = EgoMotion("F" if speed else "S", speed, 0.0, t)
        else:
            ego = EgoMotion(ego_mode, 0.0, 55.0 if ego_mode == "T" else 0.0, t)
        scan = world.scan(robot_x, 0.0, heading(k * dt) if heading else 0.0)
        result = tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                                range_min=0.10, range_max=RANGE_MAX_M, scan_time=t, ego=ego,
                                heading_deg=wall_heading(scan) if walls else None)
        history.append((t, robot_x, result))
        if stop_on_stop and result.stop:
            speed = 0.0
        robot_x += (speed if ground_speed is None else ground_speed) * dt
        world.step_people(dt)
    return history


def swing(amplitude_deg=5.0, rate_dps=4.0):
    """A heading that sweeps +-amplitude at a constant rate, as centring does."""
    period = 4.0 * amplitude_deg / rate_dps

    def heading(elapsed):
        phase = (elapsed % period) / period
        return amplitude_deg * (4.0 * phase - 1.0 if phase < 0.5 else 3.0 - 4.0 * phase)
    return heading


def still_cylinders(world):
    """Eight still posts and bins beside and inside the hallway."""
    for i, (x, y) in enumerate(((300, 60), (450, -55), (700, 50), (900, -60), (1200, 55),
                                (1500, -50), (1800, 60), (2200, -55))):
        world.add_person(x, y, 0.0, 0.0, radius=12 + (i % 3) * 4)


def first_stop(history, world_person_x0, person_vx):
    """(time from start, person-to-robot distance) at the first STOP."""
    t0 = history[0][0]
    for t, robot_x, result in history:
        if result.stop:
            person_x = world_person_x0 + person_vx * (t - t0)
            return t - t0, person_x - robot_x
    return None


class StillWorldTest(unittest.TestCase):
    def test_empty_hallway_has_no_objects(self):
        world = Hallway()
        detections = detect_objects(world.scan(-200.0), angle_min=ANGLE_MIN, angle_increment=STEP,
                                    range_min=0.10, range_max=RANGE_MAX_M,
                                    body=(30.0, 30.0, 30.0))
        for det in detections:  # pillar faces may appear; walls never do
            self.assertLessEqual(det.extent, 90.0)
            self.assertGreaterEqual(abs(det.y), 60.0)

    def test_driving_past_pillars_doors_and_a_leaf_is_never_a_moving_object(self):
        for report in (True, False):
            with self.subTest(drive_reports=report):
                world = Hallway(noise_cm=2.0, dropout=0.05)
                history = run(world, seconds=14.0, robot_speed=71.0, report=report, start_x=-300.0)
                self.assertFalse(any(r.stop or r.slow for _, _, r in history))
                self.assertEqual(max(r.moving_count for _, _, r in history), 0)

    def test_starting_and_braking_with_late_drive_reports_never_stops_for_still_things(self):
        # The executor reports wheel speed on a change of 8 cm/s or more, at most
        # every 150 ms, and BLE adds ~100 ms: during a ramp the Pi's figure lags.
        for seed in range(4):
            with self.subTest(seed=seed):
                world = Hallway(noise_cm=2.0, dropout=0.05, seed=seed)
                tracker = MotionTracker(GEOMETRY)
                dt = 1.0 / SCAN_HZ
                robot_x, speed, reported, sent_at = -150.0, 0.0, 0.0, 49.0
                bad = known = scans = 0
                for k in range(int(16 * SCAN_HZ)):
                    t = 50.0 + k * dt
                    phase = k * dt
                    target = 71.0 if (1.0 < phase < 6.0 or 8.0 < phase < 14.0) else 0.0
                    rate = 61.0 if target > speed else 178.0   # 4800 / 14000 steps/s^2
                    speed = min(target, speed + rate * dt) if target > speed else max(target, speed - rate * dt)
                    # On a change (>= 8 cm/s, >= 150 ms apart) or every 2 s, as the executor.
                    if ((abs(speed - reported) >= 8.0 and t - sent_at >= 0.15)
                            or t - sent_at >= 2.0):
                        reported, sent_at = speed, t
                    # Stamped on arrival at the Pi, 250 ms later: often after this
                    # scan's acquisition time.
                    mode = "S" if reported < 1.0 else "F"
                    ego = EgoMotion(mode, reported, 0.0, sent_at + 0.25)
                    known += ego.fresh(t)
                    result = tracker.update(world.scan(robot_x), angle_min=ANGLE_MIN,
                                            angle_increment=STEP, range_min=0.10,
                                            range_max=RANGE_MAX_M, scan_time=t, ego=ego)
                    bad += result.stop or result.slow
                    scans += 1
                    robot_x += speed * dt
                self.assertEqual(bad, 0)
                # The report that arrived after a scan was acquired still counts.
                self.assertGreaterEqual(known, 0.95 * scans)

    def test_a_thin_object_lost_and_another_found_nearby_is_not_a_mover(self):
        # A general guard for objects dropping out and appearing nearby. (The real
        # case of this kind is replayed from the bench recording below.)
        for seed in range(6):
            with self.subTest(seed=seed):
                world = Hallway(noise_cm=1.0, dropout=0.02, seed=seed)
                leg_a = [383.0, 44.0, 0.0, 0.0, 2.5]
                tracker = MotionTracker(GEOMETRY)
                dt = 1.0 / SCAN_HZ
                bad = 0
                for k in range(int(8 * SCAN_HZ)):
                    t = 90.0 + k * dt
                    if k == 6:
                        world.people.append(leg_a)                    # A: a young track
                    if k == 10:
                        world.people.remove(leg_a)                    # A drops out
                    if k == 12:
                        world.people.append([325.0, 43.0, 0.0, 0.0, 2.5])  # B appears
                    if k == 16:
                        world.people.append(leg_a)                    # A is back
                    result = tracker.update(world.scan(300.0), angle_min=ANGLE_MIN,
                                            angle_increment=STEP, range_min=0.10,
                                            range_max=RANGE_MAX_M, scan_time=t,
                                            ego=EgoMotion("S", 0.0, 0.0, t))
                    bad += result.stop or result.slow or result.turn_stop or result.moving_count > 0
                self.assertEqual(bad, 0)

    def test_standing_still_for_a_long_time_stays_quiet(self):
        world = Hallway(noise_cm=2.0, dropout=0.08, seed=11)
        history = run(world, seconds=40.0, robot_speed=0.0, start_x=850.0)
        self.assertFalse(any(r.stop or r.slow or r.turn_stop for _, _, r in history))


class PeopleTest(unittest.TestCase):
    # How near a head-on walker is stopped for: NearOnlyTest (owner, 2026-11-21). Until then
    # prediction stopped the robot for a walker 3-4 m away.

    def test_walker_is_still_stopped_when_the_robots_own_speed_is_unknown(self):
        # No [DRIVE] reports (older executor, or within 2 s of a reconnect).
        world = Hallway()
        world.add_person(700.0, 0.0, -140.0, 0.0)
        history = run(world, seconds=6.0, robot_speed=71.0, report=False)
        hit = first_stop(history, 700.0, -140.0)
        self.assertIsNotNone(hit)
        assert hit is not None
        self.assertGreater(person_gap_cm(hit[1], 0.0, 0.0), 0.0)
        self.assertLessEqual(person_gap_cm(hit[1], 0.0, 0.0), 100.0)

    def test_runner_is_stopped_before_contact(self):
        # The owner's 1 m (2026-11-21) leaves a runner closing at 4.9 m/s about 0.2 s.
        world = Hallway()
        world.add_person(760.0, 10.0, -450.0, 0.0)
        history = run(world, seconds=3.0, robot_speed=FLOOR_SPEED)
        hit = first_stop(history, 760.0, -450.0)
        self.assertIsNotNone(hit)
        assert hit is not None
        elapsed, distance = hit
        gap = person_gap_cm(distance, 10.0, 0.0)
        print(f"INFO runner 4.5 m/s head-on: STOP after {elapsed:.2f} s, "
              f"{gap / 100:.2f} m from the body")
        self.assertGreater(gap, 0.0)
        self.assertLessEqual(gap, 100.0)

    def test_person_crossing_into_the_robots_path_stops_it(self):
        # In the path from 0.2 s to 1.3 s; the robot's nose would reach that line at 1.1 s.
        world = Hallway()
        world.add_person(150.0, 90.0, 0.0, -120.0)
        history = run(world, seconds=3.0, robot_speed=71.0)
        self.assertTrue(any(r.stop for _, _, r in history))

    def test_person_crossing_well_ahead_does_not_stop_the_robot(self):
        # Gone from the path 1.7 s before the robot gets there: a slow-down at most.
        world = Hallway()
        world.add_person(260.0, 85.0, 0.0, -120.0)
        history = run(world, seconds=3.0, robot_speed=71.0)
        self.assertFalse(any(r.stop for _, _, r in history))

    def test_person_walking_away_ahead_neither_stops_nor_slows(self):
        world = Hallway()
        world.add_person(300.0, 0.0, 130.0, 0.0)
        history = run(world, seconds=6.0, robot_speed=71.0)
        self.assertFalse(any(r.stop or r.slow for _, _, r in history))
        self.assertGreater(max(r.moving_count for _, _, r in history), 0)

    def test_person_passing_beside_the_robot_neither_stops_nor_slows_it(self):
        # Centre 69 cm left: body edge 19 cm from the robot's side, 6 cm from the wall.
        # Until 2026-11-21 any mover closing within 2.5 m slowed the robot.
        world = Hallway()
        world.add_person(650.0, 69.0, -130.0, 0.0)
        history = run(world, seconds=5.0, robot_speed=71.0)
        self.assertFalse(any(r.stop or r.slow for _, _, r in history))

    def test_person_walking_against_the_wall_does_not_stop_the_robot(self):
        # Touching the wall the body merges with it in the scan until close; it
        # must never read as an object on course.
        world = Hallway()
        world.add_person(650.0, 72.0, -130.0, 0.0)
        history = run(world, seconds=6.0, robot_speed=71.0)
        self.assertFalse(any(r.stop for _, _, r in history))

    def test_person_catching_up_from_behind_holds_only_when_fast_and_near(self):
        # Until 2026-11-21 nothing catching up from behind ever held a forward-driving robot.
        # The owner's rear rule (RearMoversTest): one coming at it fast (1 m/s closing) does,
        # within 1 m; 0.89 m/s closing never does.
        for speed, stops in ((160.0, False), (200.0, True)):
            with self.subTest(person_speed=speed):
                world = Hallway()
                world.add_person(-300.0, 0.0, speed, 0.0)
                history = run(world, seconds=3.0, robot_speed=71.0)
                t0 = history[0][0]
                for t, robot_x, result in history:
                    gap = person_gap_cm(-300.0 + speed * (t - t0), 0.0, robot_x)
                    if gap > 100.0 + 2.0:
                        self.assertFalse(result.stop, f"gap {gap:.0f} cm")
                self.assertEqual(any(r.stop for _, _, r in history), stops)

    def test_stop_releases_once_the_person_has_passed(self):
        world = Hallway()
        world.add_person(500.0, 47.0, -130.0, 0.0)   # passes close beside the robot
        history = run(world, seconds=9.0, robot_speed=71.0, stop_on_stop=True)
        stops = [r.stop for _, _, r in history]
        self.assertTrue(any(stops))
        self.assertFalse(any(stops[-8:]), "STOP must clear after the person is behind the robot")

    def test_a_spin_without_drive_reports_never_holds_the_robot(self):
        # An older executor sends no [DRIVE] lines: the predictor cannot know the
        # robot is spinning, and every still object sweeps past sideways.
        for seed in range(3):
            with self.subTest(seed=seed):
                world = Hallway(noise_cm=2.0, dropout=0.05, seed=seed)
                tracker = MotionTracker(GEOMETRY)
                dt = 1.0 / SCAN_HZ
                bad = 0
                for k in range(int(12 * SCAN_HZ)):
                    t = 70.0 + k * dt
                    heading = (55.0 * k * dt) % 360.0 if (k * dt) % 4.0 < 2.0 else 0.0
                    result = tracker.update(world.scan(300.0, 0.0, heading), angle_min=ANGLE_MIN,
                                            angle_increment=STEP, range_min=0.10,
                                            range_max=RANGE_MAX_M, scan_time=t, ego=EgoMotion())
                    bad += result.stop or result.slow or result.turn_stop
                self.assertEqual(bad, 0)

    def test_spinning_resets_tracking(self):
        world = Hallway()
        world.add_person(400.0, 0.0, -140.0, 0.0)
        history = run(world, seconds=2.0, robot_speed=0.0, ego_mode="T")
        self.assertTrue(all(not r.tracks for _, _, r in history))


class RobotRotationTest(unittest.TestCase):
    """The robot's own rotation must not turn still things into movers (2026-11-14).

    Before the tracks were turned back by the wall heading, a 4 deg/s heading
    correction made still cylinders read as movers (3 mover sightings in 30 s of
    this model; artifacts/work-2026-11-14/proof_rotation.txt).
    """

    def test_heading_corrections_past_still_objects_never_make_a_mover(self):
        for rate in (4.0, 8.0):
            with self.subTest(rate_dps=rate):
                world = Hallway(seed=3)
                still_cylinders(world)
                history = run(world, seconds=60, robot_speed=71.0, heading=swing(5.0, rate))
                self.assertEqual(sum(r.moving_count for _, _, r in history), 0)
                self.assertEqual(sum(r.person_count for _, _, r in history), 0)
                self.assertFalse(any(r.stop or r.slow or r.turn_stop for _, _, r in history))

    def test_the_same_without_walls_or_drive_reports_never_makes_a_person(self):
        for report, walls in ((True, False), (False, True), (False, False)):
            with self.subTest(drive_reports=report, walls=walls):
                world = Hallway(seed=5)
                still_cylinders(world)
                history = run(world, seconds=40, robot_speed=71.0, heading=swing(5.0, 4.0),
                              report=report, walls=walls)
                self.assertEqual(sum(r.person_count for _, _, r in history), 0)
                self.assertFalse(any(r.stop for _, _, r in history))

    def test_a_walker_is_still_found_while_the_robot_corrects_its_heading(self):
        world = Hallway(seed=11)
        world.add_person(900.0, 10.0, -140.0, 0.0)
        history = run(world, seconds=5, robot_speed=71.0, heading=swing(5.0, 4.0),
                      stop_on_stop=True)
        stop = first_stop(history, 900.0, -140.0)
        self.assertIsNotNone(stop)
        assert stop is not None
        # Within 1 m of the body since 2026-11-21 (NearOnlyTest), before contact.
        self.assertGreater(person_gap_cm(stop[1], 10.0, 0.0), 0.0)
        self.assertLessEqual(person_gap_cm(stop[1], 10.0, 0.0), 100.0)

    def test_a_wall_fit_that_jumps_is_not_taken_for_a_rotation(self):
        tracker = MotionTracker(GEOMETRY)
        world = Hallway(seed=2)
        still_cylinders(world)
        dt = 1.0 / SCAN_HZ
        movers = 0
        for k in range(60):
            t = 100.0 + k * dt
            # The reported heading flips between two fits 5 degrees apart.
            result = tracker.update(world.scan(k * 71.0 * dt), angle_min=ANGLE_MIN,
                                    angle_increment=STEP, range_min=0.10, range_max=RANGE_MAX_M,
                                    scan_time=t, ego=EgoMotion("F", 71.0, 0.0, t),
                                    heading_deg=0.0 if k % 2 else 5.0)
            movers += result.moving_count
        self.assertEqual(movers, 0)


class LikelyPersonTest(unittest.TestCase):
    """"Likely person": person-sized, proven to move over the ground, not a panel."""

    @staticmethod
    def kinds(history):
        return [track.kind for _, _, result in history for track in result.tracks]

    def test_a_walker_is_labelled_a_person_within_about_a_second(self):
        for speed, robot in ((-140.0, 71.0), (-140.0, 0.0), (120.0, 71.0)):
            with self.subTest(person_cm_s=speed, robot_cm_s=robot):
                world = Hallway(seed=4)
                world.add_person(600.0 if speed < 0 else 250.0, 20.0, speed, 0.0)
                history = run(world, seconds=3, robot_speed=robot)
                first = next((t - history[0][0] for t, _, r in history if r.person_count), None)
                self.assertIsNotNone(first)
                self.assertLessEqual(first, 1.6)

    def test_still_objects_are_not_labelled_while_the_wheels_turn_in_the_air(self):
        # Owner, 2026-11-16: objects marked as people "during the run, maybe because
        # garby itself were running?". Wheels lifted: the executor reports 71 cm/s,
        # the robot stays put, and every still post and bin drifts at 71 cm/s in the
        # ground frame. Before the scene-drift rule each of these labelled 2-4 of them.
        for robot_x, seed in ((150.0, 0), (400.0, 1), (1100.0, 2)):
            with self.subTest(robot_x=robot_x, seed=seed):
                world = Hallway(noise_cm=2.0, dropout=0.05, seed=seed)
                still_cylinders(world)
                history = run(world, seconds=8.0, robot_speed=71.0, start_x=robot_x,
                              ground_speed=0.0)
                self.assertNotIn("person", self.kinds(history))

    @staticmethod
    def walker_label(history, walker):
        """(seconds until the walker's own track is labelled or None, other labelled ids)."""
        x0, y0, vx, vy = walker
        t0 = history[0][0]
        first, others = None, set()
        for t, robot_x, result in history:
            wx, wy = x0 + vx * (t - t0) - robot_x, y0 + vy * (t - t0)
            for track in result.tracks:
                if track.kind != "person":
                    continue
                if math.hypot(track.x_cm - wx, track.y_cm - wy) < 45.0:
                    first = t - t0 if first is None else first
                else:
                    others.add(track.track_id)
        return first, others

    def test_a_walker_is_still_labelled_while_the_wheels_turn_in_the_air(self):
        # Same-direction and crossing walkers keep their label time (1.04 s here, as
        # before the scene-drift rule). A head-on walker is the weak case with the
        # wheels lifted: the believed ground speed hides half its speed even from the
        # moving rule, so it may be labelled late. On the floor nothing changes.
        for seed, walker in ((0, (520.0, -10.0, 120.0, 0.0)), (1, (650.0, -85.0, 0.0, 110.0))):
            with self.subTest(seed=seed, walker=walker):
                world = Hallway(noise_cm=2.0, dropout=0.05, seed=seed)
                still_cylinders(world)
                world.add_person(*walker)
                history = run(world, seconds=3.0, robot_speed=71.0, start_x=400.0,
                              ground_speed=0.0)
                first, others = self.walker_label(history, walker)
                self.assertIsNotNone(first)
                self.assertLessEqual(first, 1.6)
                self.assertEqual(others, set())

    def test_a_walker_among_still_clutter_is_labelled_while_driving(self):
        for seed, walker in ((1, (1000.0, 10.0, -140.0, 0.0)), (0, (520.0, -10.0, 120.0, 0.0)),
                             (3, (650.0, -85.0, 0.0, 110.0))):
            with self.subTest(seed=seed, walker=walker):
                world = Hallway(noise_cm=2.0, dropout=0.05, seed=seed)
                still_cylinders(world)
                world.add_person(*walker)
                history = run(world, seconds=3.0, robot_speed=71.0, start_x=400.0)
                first, others = self.walker_label(history, walker)
                self.assertIsNotNone(first)
                self.assertLessEqual(first, 1.8)
                self.assertEqual(others, set())

    def test_a_person_crossing_the_hallway_is_labelled(self):
        world = Hallway(seed=4)
        world.add_person(350.0, -80.0, 0.0, 110.0)
        history = run(world, seconds=1.4, robot_speed=0.0)
        self.assertGreater(sum(r.person_count for _, _, r in history), 0)

    def test_a_person_who_stops_walking_stays_labelled(self):
        world = Hallway(seed=6)
        world.add_person(600.0, 15.0, -120.0, 0.0)
        tracker = MotionTracker(GEOMETRY)
        dt = 1.0 / SCAN_HZ
        labelled = []
        for k in range(int(8 * SCAN_HZ)):
            t = 100.0 + k * dt
            if k * dt >= 2.0:
                world.people[0][2] = 0.0   # stands still from 2 s on
            scan = world.scan(0.0)
            result = tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                                    range_min=0.10, range_max=RANGE_MAX_M, scan_time=t,
                                    ego=EgoMotion("S", 0.0, 0.0, t),
                                    heading_deg=wall_heading(scan))
            labelled.append(result.person_count)
            world.step_people(dt)
        self.assertEqual(labelled[-1], 1)
        self.assertTrue(all(labelled[int(2.0 * SCAN_HZ):]))

    def walked_track(self):
        """A continuously observed walker that has earned the display label."""
        world = Hallway(seed=6, noise_cm=0.3, dropout=0.0)
        world.add_person(600.0, 15.0, -120.0, 0.0)
        tracker = MotionTracker(GEOMETRY)
        dt = 1.0 / SCAN_HZ
        for k in range(12):
            t = 100.0 + k * dt
            scan = world.scan(0.0)
            result = tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                                    range_min=0.10, range_max=RANGE_MAX_M, scan_time=t,
                                    ego=EgoMotion("S", 0.0, 0.0, t),
                                    heading_deg=wall_heading(scan))
            world.step_people(dt)
        people = [track for track in result.tracks if track.kind == "person"]
        self.assertEqual(len(people), 1)
        return world, tracker, people[0], t

    def test_a_person_label_is_not_transferred_to_a_reacquired_panel(self):
        world, tracker, person, t = self.walked_track()
        dt = 1.0 / SCAN_HZ
        world.people.clear()
        # Two scans lose the walker; its old track can still be associated
        # with something near the predicted position on the following scan.
        for _ in range(2):
            t += dt
            scan = world.scan(0.0)
            tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                           range_min=0.10, range_max=RANGE_MAX_M, scan_time=t,
                           ego=EgoMotion("S", 0.0, 0.0, t), heading_deg=wall_heading(scan))
        # The static board's surface is slightly nearer than the old torso's
        # estimated centre, as a LiDAR centroid normally is.
        board_x = person.x_cm + person.vx_cm_s * 3 * dt - 15.0
        board_y = person.y_cm + person.vy_cm_s * 3 * dt
        world.leaf = ((board_x, board_y - 20), (board_x, board_y + 20))
        t += dt
        scan = world.scan(0.0)
        result = tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                                range_min=0.10, range_max=RANGE_MAX_M, scan_time=t,
                                ego=EgoMotion("S", 0.0, 0.0, t), heading_deg=wall_heading(scan))
        rematched = next(track for track in result.tracks if track.track_id == person.track_id)
        self.assertNotEqual(rematched.kind, "person")

    def test_a_person_label_is_not_transferred_to_a_merged_large_panel(self):
        world, tracker, person, t = self.walked_track()
        dt = 1.0 / SCAN_HZ
        world.people.clear()
        # A large flat segment replaces a small round one without a scan gap:
        # this is the split/merge identity change seen beside clutter.
        board_x = person.x_cm + person.vx_cm_s * dt - 20.0
        board_y = person.y_cm + person.vy_cm_s * dt
        world.leaf = ((board_x, board_y - 38), (board_x, board_y + 38))
        t += dt
        scan = world.scan(0.0)
        result = tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                                range_min=0.10, range_max=RANGE_MAX_M, scan_time=t,
                                ego=EgoMotion("S", 0.0, 0.0, t), heading_deg=wall_heading(scan))
        rematched = next(track for track in result.tracks if track.track_id == person.track_id)
        self.assertNotEqual(rematched.kind, "person")

    def test_persistent_flat_evidence_retires_a_mistaken_person_label(self):
        world, tracker, person, t = self.walked_track()
        dt = 1.0 / SCAN_HZ
        world.people.clear()
        # Same extent and no missing scan: nearest-neighbour association can
        # keep this track ID even though it is now observing a flat object.
        board_x = person.x_cm + person.vx_cm_s * dt - 15.0
        world.leaf = ((board_x, person.y_cm - 20), (board_x, person.y_cm + 20))
        for _ in range(12):
            t += dt
            scan = world.scan(0.0)
            result = tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                                    range_min=0.10, range_max=RANGE_MAX_M, scan_time=t,
                                    ego=EgoMotion("S", 0.0, 0.0, t), heading_deg=wall_heading(scan))
        rematched = next(track for track in result.tracks if track.track_id == person.track_id)
        self.assertNotEqual(rematched.kind, "person")

    def test_person_shape_evidence_cannot_change_motion_permission(self):
        world = Hallway(seed=4)
        world.add_person(600.0, 20.0, -140.0, 0.0)
        classified = MotionTracker(GEOMETRY)
        generic = MotionTracker(GEOMETRY)
        had_person = had_stop = False
        for k in range(22):   # within 1 m of the body (2026-11-21) from about scan 19
            t = 100.0 + k / SCAN_HZ
            scan = world.scan(0.0)
            arguments = dict(angle_min=ANGLE_MIN, angle_increment=STEP, range_min=0.10,
                             range_max=RANGE_MAX_M, scan_time=t,
                             ego=EgoMotion("S", 0.0, 0.0, t), heading_deg=wall_heading(scan))
            labelled = classified.update(scan, **arguments)
            # The same real consumer with person-shape evidence unavailable:
            # every generic prediction and moving track must be identical.
            with patch("motion_tracker._rounded_profile", return_value=False):
                unlabelled = generic.update(scan, **arguments)
            self.assertEqual((labelled.stop, labelled.slow, labelled.turn_stop),
                             (unlabelled.stop, unlabelled.slow, unlabelled.turn_stop))
            self.assertEqual([{key: value for key, value in vars(track).items() if key != "kind"}
                              for track in labelled.tracks],
                             [{key: value for key, value in vars(track).items() if key != "kind"}
                              for track in unlabelled.tracks])
            self.assertEqual(unlabelled.person_count, 0)
            had_person |= labelled.person_count > 0
            had_stop |= labelled.stop
            world.step_people(1.0 / SCAN_HZ)
        self.assertTrue(had_person)
        self.assertTrue(had_stop)

    def test_a_still_person_sized_object_is_never_labelled(self):
        world = Hallway(seed=8)
        world.add_person(350.0, 0.0, 0.0, 0.0)
        for speed in (0.0, 71.0):
            with self.subTest(robot_cm_s=speed):
                history = run(world, seconds=20, robot_speed=speed, start_x=-1500.0)
                self.assertNotIn("person", self.kinds(history))
                self.assertNotIn("moving", self.kinds(history))

    def test_a_moving_flat_panel_is_a_moving_object_not_a_person(self):
        """A 60 cm board carried broadside (a cart side, a door being moved)."""
        class Board(Hallway):
            def scan(self, robot_x, robot_y=0.0, heading_deg=0.0):
                self.leaf = ((self.board_x, -30.0), (self.board_x, 30.0))
                return super().scan(robot_x, robot_y, heading_deg)
        world = Board(seed=9)
        tracker = MotionTracker(GEOMETRY)
        dt = 1.0 / SCAN_HZ
        kinds = set()
        for k in range(int(3 * SCAN_HZ)):
            t = 100.0 + k * dt
            world.board_x = 380.0 - 100.0 * k * dt
            scan = world.scan(0.0)
            result = tracker.update(scan, angle_min=ANGLE_MIN, angle_increment=STEP,
                                    range_min=0.10, range_max=RANGE_MAX_M, scan_time=t,
                                    ego=EgoMotion("S", 0.0, 0.0, t),
                                    heading_deg=wall_heading(scan))
            kinds.update(track.kind for track in result.tracks)
        self.assertIn("moving", kinds)
        self.assertNotIn("person", kinds)

    def test_a_moving_box_corner_is_an_object_not_a_person(self):
        from test_hallway_geometry import world_scan
        tracker = MotionTracker(GEOMETRY)
        kinds = set()
        for k in range(24):
            t = 100.0 + k / SCAN_HZ
            x = 550.0 - 100.0 * k / SCAN_HZ
            scan = world_scan([(x - 20, -25, x + 15, 15), (x + 15, 15, x + 45, -20)],
                              rays=720, noise_cm=0.3)
            result = tracker.update(scan_time=t, ego=EgoMotion("S", 0.0, 0.0, t),
                                    heading_deg=0.0, **scan)
            kinds.update(track.kind for track in result.tracks)
        self.assertIn("moving", kinds)
        self.assertNotIn("person", kinds)

    def test_a_reused_segmentation_gives_the_same_detections(self):
        world = Hallway(seed=4)
        world.add_person(400.0, 20.0, 0.0, 0.0)
        scan = world.scan(0.0)
        body = (GEOMETRY.front_cm, GEOMETRY.rear_cm, GEOMETRY.half_width_cm)
        direct = detect_objects(scan, angle_min=ANGLE_MIN, angle_increment=STEP, range_min=0.10,
                                range_max=RANGE_MAX_M, lidar_y_cm=GEOMETRY.lidar_y_cm, body=body)
        frame = build_scan_frame(scan, angle_min=ANGLE_MIN, angle_increment=STEP, range_min=0.10,
                                 range_max=RANGE_MAX_M, lidar_y_cm=GEOMETRY.lidar_y_cm)
        self.assertEqual(direct, detect_objects(segments=build_segments(frame, body)))
        self.assertTrue(direct)


class GeometryTest(unittest.TestCase):
    def test_time_to_box(self):
        box = (-40.0, 70.0, -65.0, 65.0)
        self.assertAlmostEqual(MotionTracker.time_to_box(270.0, 0.0, -100.0, 0.0, box), 2.0)
        self.assertIsNone(MotionTracker.time_to_box(270.0, 80.0, -100.0, 0.0, box))
        self.assertIsNone(MotionTracker.time_to_box(270.0, 0.0, 100.0, 0.0, box))
        self.assertEqual(MotionTracker.time_to_box(0.0, 0.0, 0.0, 0.0, box), 0.0)

    def test_time_to_circle(self):
        self.assertAlmostEqual(MotionTracker.time_to_circle(150.0, 0.0, -50.0, 0.0, 0.0, 50.0), 2.0)
        self.assertIsNone(MotionTracker.time_to_circle(150.0, 80.0, -50.0, 0.0, 0.0, 50.0))
        self.assertEqual(MotionTracker.time_to_circle(10.0, 0.0, 0.0, 0.0, 0.0, 50.0), 0.0)

    def test_stop_ttc_matches_the_stopping_budget(self):
        # Detection ~0.35 s + BLE/bridge ~0.2 s + braking 0.4 s at 14000 steps/s^2.
        self.assertGreaterEqual(STOP_TTC_S, 0.35 + 0.2 + 0.4)


class EgoMotionStateTest(unittest.TestCase):
    def test_parses_drive_lines(self):
        clock = [10.0]
        state = EgoMotionState(clock=lambda: clock[0])
        self.assertTrue(state.update_from_line("[DRIVE:F:71]"))
        self.assertEqual(state.snapshot(), EgoMotion("F", 71.0 * DRIVE_SPEED_SCALE, 0.0, 10.0))
        self.assertTrue(state.update_from_line("[DRIVE:T:-48]"))
        self.assertEqual(state.snapshot().mode, "T")
        self.assertTrue(state.update_from_line("[DRIVE:S]"))
        self.assertTrue(state.snapshot().fresh(12.0))
        self.assertFalse(state.snapshot().fresh(20.0))
        # A report that arrived just after the scan was acquired still applies to it.
        self.assertTrue(state.snapshot().fresh(9.7))
        self.assertFalse(state.snapshot().fresh(9.0))
        for bad in ("[DRIVE:F]", "[DRIVE:F:x]", "[DRIVE:Q:1]", "DRIVE:S", "[DRIVE:F:9999]",
                    "[DRIVE:S:1]", "[DRIVE:T:1.5]"):
            self.assertFalse(state.update_from_line(bad), bad)
        state.invalidate()
        self.assertIsNone(state.snapshot().mode)

    def test_drive_speed_is_taken_as_the_floor_speed(self):
        # The executor turns its step rate into cm/s with the calculated 78.4 steps per cm
        # (1600 steps/rev, 65 mm wheel); the floor takes 147 (2026-11-19 parkings 146-149,
        # the 2026-11-21 13:23 leaving-centre fit 148.3). MAX_SPEED 6160 steps/s reports 79.
        state = EgoMotionState(clock=lambda: 10.0)
        self.assertTrue(state.update_from_line("[DRIVE:F:79]"))
        self.assertAlmostEqual(state.snapshot().speed_cm_s, 6160 / 147.0, delta=0.4)
        self.assertTrue(state.update_from_line("[DRIVE:F:-25]"))
        self.assertAlmostEqual(state.snapshot().speed_cm_s, -25 * 78.36 / 147.0, delta=0.2)


def person_gap_cm(person_x, person_y, robot_x, radius=20.0):
    """True gap (cm) from a modelled torso to the 60 x 60 cm body around the LiDAR."""
    x, y = person_x - robot_x, abs(person_y)
    dx = max(0.0, x - GEOMETRY.front_cm, -GEOMETRY.rear_cm - x)
    dy = max(0.0, y - GEOMETRY.half_width_cm)
    return math.hypot(dx, dy) - radius


# The robot's real floor speed at the executor's MAX_SPEED (6160 steps/s at the floor's 147
# steps per cm, 2026-11-19 parkings and the 2026-11-21 leaving-centre fit).
FLOOR_SPEED = 42.0


class NearOnlyTest(unittest.TestCase):
    """Owner, 2026-11-21: "Person walking beside was not walking on it's pathway yet it still
    detects as obstacle problem ... the walking person on the rear of garby won't collide to
    it so no need to stop or collide unless if the person was so near - if the person was not
    on its pathway make still run. It keeps stopping even if there was no one blocking its way
    or even the person was far away. Make the collision/obstacle break near like 1meter."

    A moving object holds GARBY only on its path (the body width plus the front box's 10 cm
    each side) and only within 1 m of the body; it slows it only on its path within 2 m.
    """

    def test_a_person_walking_past_beside_the_path_neither_stops_nor_slows_it(self):
        # The owner's hallway is 183-189 cm wide with a 60 cm robot in the middle: a person
        # passing walks 11-14 cm off the robot's side (torso 40 cm, 9-11 cm off the wall).
        for y in (62.0, 64.0, -62.0, -64.0):
            for seed in (7, 8):
                with self.subTest(y=y, seed=seed):
                    world = Hallway(seed=seed)
                    world.add_person(650.0, y, -130.0, 0.0)
                    history = run(world, seconds=6.0, robot_speed=FLOOR_SPEED)
                    self.assertGreater(max(r.moving_count for _, _, r in history), 0)
                    self.assertFalse(any(r.stop or r.slow for _, _, r in history))

    def test_a_walker_head_on_is_stopped_only_once_within_a_metre(self):
        for seed in (7, 8, 9):
            with self.subTest(seed=seed):
                world = Hallway(seed=seed)
                world.add_person(700.0, 0.0, -140.0, 0.0)
                history = run(world, seconds=6.0, robot_speed=FLOOR_SPEED)
                hit = first_stop(history, 700.0, -140.0)
                self.assertIsNotNone(hit)
                assert hit is not None
                gap = person_gap_cm(hit[1], 0.0, 0.0)
                print(f"INFO walker 1.4 m/s head-on (seed {seed}): STOP "
                      f"{gap / 100:.2f} m from the body")
                self.assertLessEqual(gap, 100.0)
                # One scan at 1.8 m/s closing is 32 cm: the first STOP lands inside 1 m.
                self.assertGreater(gap, 100.0 - 35.0)

    def test_a_walker_toward_a_stopped_robot_holds_it_only_within_a_metre(self):
        world = Hallway()
        world.add_person(500.0, 5.0, -100.0, 0.0)
        history = run(world, seconds=4.5, robot_speed=0.0)
        t0 = history[0][0]
        circle = math.hypot(30.0, 30.0) + GEOMETRY.turn_margin_cm
        for t, robot_x, result in history:
            person_x = 500.0 - 100.0 * (t - t0)
            gap = person_gap_cm(person_x, 5.0, robot_x)
            if gap > 100.0 + 2.0:
                self.assertFalse(result.stop, f"gap {gap:.0f} cm")
            # A spin would be held from 1 m of the circle it sweeps (20 cm past the nose).
            if math.hypot(person_x - robot_x, 5.0) - circle - 20.0 > 100.0 + 2.0:
                self.assertFalse(result.turn_stop, f"gap {gap:.0f} cm")
        self.assertTrue(any(r.stop for _, _, r in history))

    def test_a_person_walking_up_behind_a_robot_about_to_turn_holds_only_within_a_metre(self):
        # Standing still, about to spin: the spin circle is round the spin centre. 1.2 m/s is
        # coming at it fast (REAR_MOVER_MIN_CLOSING_CM_S): since 2026-11-21 it also stops
        # the robot, from 1 m of the body (until then nothing behind ever did).
        world = Hallway()
        world.add_person(-450.0, 0.0, 120.0, 0.0)
        history = run(world, seconds=3.8, robot_speed=0.0)
        t0 = history[0][0]
        for t, robot_x, result in history:
            person_x = -450.0 + 120.0 * (t - t0)
            gap = abs(person_x) - GEOMETRY.turn_radius_cm - 20.0
            if gap > 100.0 + 2.0:
                self.assertFalse(result.turn_stop, f"gap {gap:.0f} cm")
            if person_gap_cm(person_x, 0.0, robot_x) > 100.0 + 2.0:
                self.assertFalse(result.stop)
        self.assertTrue(any(r.turn_stop for _, _, r in history))
        self.assertTrue(any(r.stop for _, _, r in history))

    def test_a_person_behind_a_backing_robot_holds_it_only_within_a_metre(self):
        # Reverse parking: the robot is the one closing in, so a walker behind it counts,
        # but only near (the executor's BACKING_SPEED is about 13 cm/s on the floor).
        world = Hallway()
        world.add_person(-420.0, 0.0, 90.0, 0.0)
        history = run(world, seconds=4.5, robot_speed=-13.0)
        t0 = history[0][0]
        for t, robot_x, result in history:
            gap = person_gap_cm(-420.0 + 90.0 * (t - t0), 0.0, robot_x)
            if gap > 100.0 + 2.0:
                self.assertFalse(result.stop, f"gap {gap:.0f} cm")
        self.assertTrue(any(r.stop for _, _, r in history))

    def test_a_person_crossing_two_metres_ahead_does_not_stop_the_robot(self):
        world = Hallway()
        world.add_person(260.0, 90.0, 0.0, -120.0)
        history = run(world, seconds=3.0, robot_speed=FLOOR_SPEED)
        self.assertFalse(any(r.stop for _, _, r in history))


class RearMoversTest(unittest.TestCase):
    """Owner, 2026-11-21: "Rear lidar reading should not consider those was moving slow and
    only the one who walks fast. Some people was walking on the same phase as garby while
    others walks faster than garby. Regardless, please work on the rear and it was okay if the
    person was near and only consider that one that goes the going towards garby."

    Behind the spin centre a mover holds GARBY only on a course into the body itself while it
    closes on it (the spin circle, for a turn) at REAR_MOVER_MIN_CLOSING_CM_S (1 m/s) or faster
    relative to GARBY, and then only within 1 m (slow: 2 m). Backing into a parking spot keeps
    its own rule.
    """

    def never_held(self, history):
        self.assertFalse(any(r.stop or r.slow or r.turn_stop for _, _, r in history))

    def test_a_person_walking_behind_at_garbys_pace_never_holds_it(self):
        # 66 cm from the rear edge and 1.2 m: near, but going nowhere relative to GARBY.
        for gap_behind in (110.0, 160.0):
            with self.subTest(behind=gap_behind):
                world = Hallway()
                world.add_person(-gap_behind, 0.0, FLOOR_SPEED, 0.0)
                history = run(world, seconds=6.0, robot_speed=FLOOR_SPEED)
                self.never_held(history)

    def test_a_slow_walker_behind_a_standing_garby_never_holds_it_even_near(self):
        # 0.75 m/s at its back, from 3 m to 40 cm from the rear edge: a mover to the tracker,
        # but slow. Until 2026-11-21 it held the spin from 1 m of the circle.
        world = Hallway()
        world.add_person(-300.0, 0.0, 75.0, 0.0)
        history = run(world, seconds=3.2, robot_speed=0.0)
        self.assertGreater(max(r.moving_count for _, _, r in history), 0)
        self.never_held(history)

    def test_a_walker_faster_than_garby_but_not_fast_never_holds_it(self):
        # 0.95 m/s behind GARBY at 42 cm/s: 53 cm/s closing.
        world = Hallway()
        world.add_person(-300.0, 0.0, 95.0, 0.0)
        history = run(world, seconds=5.0, robot_speed=FLOOR_SPEED)
        self.assertGreater(max(r.moving_count for _, _, r in history), 0)
        self.assertFalse(any(r.stop or r.slow for _, _, r in history))

    def test_a_faster_walker_passing_close_beside_the_rear_half_does_not_stop_it(self):
        # 1.4 m/s overtaking with its torso 2-12 cm off the 60 cm body's side (inside the
        # path's 10 cm margin): near, but going past GARBY, not at it. Until 2026-11-21 it
        # stopped GARBY as it drew level with the rear half.
        for y in (52.0, -52.0, 58.0, 62.0):
            with self.subTest(y=y):
                world = Hallway()
                world.add_person(-250.0, y, 140.0, 0.0)
                history = run(world, seconds=4.0, robot_speed=FLOOR_SPEED)
                self.assertGreater(max(r.moving_count for _, _, r in history), 0)
                self.assertFalse(any(r.stop for _, _, r in history))

    def test_a_fast_walker_coming_straight_at_its_back_stops_it_within_a_metre(self):
        # 1.6 m/s behind GARBY driving at 42 cm/s: 1.2 m/s closing.
        for seed in (7, 8):
            with self.subTest(seed=seed):
                world = Hallway(seed=seed)
                world.add_person(-400.0, 0.0, 160.0, 0.0)
                history = run(world, seconds=3.5, robot_speed=FLOOR_SPEED)
                t0 = history[0][0]
                for t, robot_x, result in history:
                    gap = person_gap_cm(-400.0 + 160.0 * (t - t0), 0.0, robot_x)
                    if gap > 100.0 + 2.0:
                        self.assertFalse(result.stop, f"gap {gap:.0f} cm")
                self.assertTrue(any(r.stop for _, _, r in history))

    def test_a_backing_robot_keeps_its_parking_rule(self):
        # Reverse parking: a walker behind closing slower than the rear rule's 1 m/s is still
        # held for, near (GARBY is the one closing in).
        world = Hallway()
        world.add_person(-300.0, 0.0, 75.0, 0.0)
        history = run(world, seconds=4.5, robot_speed=-13.0)
        self.assertTrue(any(r.stop for _, _, r in history))

    def test_a_parking_step_keeps_its_rule_while_it_stands_between_moves(self):
        # [DRIVE:S] between the squaring spin and the backing move, or held: a 0.75 m/s walker
        # at its back is held for near, as while it backs (motion_tracker.parking).
        for parking, stops in ((True, True), (False, False)):
            with self.subTest(parking=parking):
                world = Hallway()
                world.add_person(-300.0, 0.0, 75.0, 0.0)
                tracker = MotionTracker(GEOMETRY)
                tracker.parking = parking
                with patch.object(sys.modules[__name__], "MotionTracker", lambda geometry: tracker):
                    history = run(world, seconds=3.2, robot_speed=0.0)
                self.assertEqual(any(r.stop for _, _, r in history), stops)

    def test_body_closing_counts_only_motion_toward_the_outline(self):
        tracker = MotionTracker(GEOMETRY)
        # Behind: motion along the robot. Beside: sideways motion only.
        self.assertAlmostEqual(tracker._body_closing(-80.0, 0.0, 90.0, 0.0), 90.0)
        self.assertAlmostEqual(tracker._body_closing(-80.0, 0.0, 0.0, 0.0), 0.0)
        self.assertAlmostEqual(tracker._body_closing(-10.0, 52.0, 140.0, 0.0), 0.0)
        self.assertAlmostEqual(tracker._body_closing(-10.0, 52.0, 0.0, -50.0), 50.0)
        self.assertAlmostEqual(tracker._body_closing(-10.0, -52.0, 0.0, -50.0), -50.0)
        self.assertEqual(motion_tracker.REAR_MOVER_MIN_CLOSING_CM_S, 100.0)


RECORDING = (raspi_path.ROOT /
             "artifacts/obstacle-sweep-hold-2026-11-12/bench/scans-bench-static.npz")


@unittest.skipUnless(RECORDING.exists(), "bench recording not deployed with RasPi/")
class RealBenchRecordingTest(unittest.TestCase):
    """440 real X3 scans of the owner's cluttered desk (isolated run, 2026-11-12).

    Nothing moved on purpose. A 5 cm table leg dropped out for three scans and its
    young track was re-matched to another object 60 cm nearer: before the
    re-acquisition rule that read as a 1 m/s mover (and a turn hold).
    """

    def test_a_still_cluttered_scene_never_produces_a_mover_or_a_hold(self):
        from lidar_geometry import robot_scan_angles
        data = np.load(RECORDING)
        for ego_known in (True, False):
            with self.subTest(drive_reports=ego_known):
                tracker = MotionTracker(GEOMETRY)
                events = 0
                for row, length, meta in zip(data["ranges"], data["lengths"], data["meta"]):
                    angle_min, increment, range_min, range_max, _stamp, received = meta
                    amin, inc = robot_scan_angles(angle_min, increment, yaw_offset_deg=0.0,
                                                  reflect_left_right=True)
                    ego = EgoMotion("S", 0.0, 0.0, received) if ego_known else EgoMotion()
                    result = tracker.update(row[:int(length)].tolist(), angle_min=amin,
                                            angle_increment=inc, range_min=range_min,
                                            range_max=range_max, scan_time=received, ego=ego)
                    events += (result.stop or result.slow or result.turn_stop
                               or result.moving_count > 0)
                self.assertEqual(events, 0)


if __name__ == "__main__":
    unittest.main()
