#pragma once
// MPU heading control and gyro/LiDAR wall fusion for the executor. Merged from
// the calibrated MPU_and_Motor-Latest/Calib test (2026-11-11), with the hallway
// fusion of the 2026-11-11 navigation review. Include after the motor constants
// in MAIN_EXECUTOR_CODE.h.
//
// The S3 bridge sends on the existing UART, never ACKed:
//   M,<seq>,<heading cdeg>,<rate cdeg/s>,<epoch>,<allow>*<xor hex>   50 Hz
//   MPU:FAULT
//   W,<acq>,<age ms>,<flags>,<left mm>,<right mm>,<H cdeg>*<xor hex>  per LiDAR scan
//   D,<acq>,<age ms>,<valid>,<rear mm>,<rear H cdeg>*<xor hex>           per LiDAR scan
//   C,<acq>,<age ms>,<valid>,<to centre mm>*<xor hex>                     per LiDAR scan
// C (2026-11-20) is the Pi's CX: on a leaving straight, the forward travel of the spin
// centre still to the midpoint between the wall ahead and the wall behind (- = past it).
// <epoch> numbers the S3 heading reference; a new one (S3 reboot or a sensor
// outage over 500 ms) reads 0 at an unknown chassis angle, so the executor then
// continues from its last heading plus the wheel rotation since that sample.
// <allow> bit 0 permits steering LEFT, bit 1 RIGHT; the bridge clears a bit when
// nearest-object clearance on that side is unsafe, and both while stopped.
// W carries the Pi's wall line fit: perpendicular distances of the left/right
// walls from the chassis centerline and the robot's heading relative to them
// (+ = rotated left); flags bit0/1/2 mark left/right/heading present. <age> is
// the time since that scan was acquired, so it is matched to the gyro heading
// of that moment, not of its arrival.
//
// These lines are heading evidence only. They never refresh path permission or
// link freshness and cannot release a STOP.
//
// Heading frame: + is LEFT. The executor keeps an unwrapped heading from boot.
// A route anchors its frame at start; each turn adds or subtracts its angle.
// Root cause of the off-centre runs (docs/navigation-2026-11-11.md): that frame
// is gyro-only, so its error at segment start and any residual gyro bias grow
// into a lateral error of distance x sin(error). The fusion below measures the
// hallway direction with the LiDAR walls, so the target is the hallway itself:
//   axis    = gyro heading at the scan - H     (hallway direction, gyro frame)
//   lateral = (right - left) / 2              (+ = left of centre)
//   target  = axis + centring term(lateral)   (bounded, deadband + hysteresis)
// Between scans and through wall gaps the gyro carries the axis, and step
// travel carries the lateral estimate for a bounded time. Steps are commanded
// pulses, not encoders: slip makes that dead reckoning approximate.
#include <Arduino.h>
#include <FastAccelStepper.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

class HeadingControl {
 public:
  // ---- stream ----
  static constexpr uint32_t LINK_TIMEOUT_MS = 250;
  static constexpr uint32_t CONTROL_INTERVAL_MS = 20;
  static constexpr uint8_t STARTUP_SAMPLES = 10;
  static constexpr uint32_t STARTUP_CONFIRM_MS = 180;
  static constexpr float RATE_FILTER_MS = 80.0f;
  static constexpr uint8_t ALLOW_LEFT = 0x01;
  static constexpr uint8_t ALLOW_RIGHT = 0x02;
  static constexpr uint32_t EDGE_MAX_AGE_MS = 500;

  // ---- straight heading hold (Calib values; probe measures the gain) ----
  static constexpr uint32_t DRIVE_SETTLE_MS = 1200;
  static constexpr uint32_t BASELINE_MS = 350;
  static constexpr uint32_t PROBE_MS = 400;
  static constexpr float FIRST_PROBE_CUT = 0.03f;
  static constexpr float SECOND_PROBE_CUT = 0.08f;
  static constexpr float MIN_PROBE_RESPONSE_DPS = 0.8f;
  static constexpr float MAX_SPEED_CUT = 0.30f;
  // Per 20 ms: 0.015 * 5600 steps/s = 84 steps/s, i.e. 4200 steps/s^2, inside
  // the 4800 steps/s^2 straight acceleration.
  static constexpr float MAX_CUT_CHANGE = 0.015f;
  static constexpr float MAX_TRIM_CUT = 0.10f;
  // Steering back grows with the tilt (owner, 2026-12-24: "depending on tilt of garby on halway
  // adjust its nudge intensity so that it can recover back to center"). MAX_SPEED_CUT was reached 9
  // degrees off, and a larger tilt got no more: 12 cm sideways from 20 degrees, 42 cm from 45. From
  // TILT_FROM_DEG off the heading it steers to the cut may now grow to TILT_SPEED_CUT at
  // STRAIGHT_RESPIN_DEG, the slowed wheel brakes at TILT_ACCELERATION, and past TILT_SLOW_DEG GARBY
  // drives at the caution speed. Past STRAIGHT_RESPIN_DEG off the hallway it stops and spins back in
  // place (driveStraight).
  static constexpr float TILT_FROM_DEG = 6.0f;
  static constexpr float TILT_SLOW_DEG = 8.0f;
  static constexpr float TILT_SPEED_CUT = 0.60f;
  static constexpr float TILT_CUT_CHANGE = 0.034f;  // per 20 ms as it grows: TILT_ACCELERATION at the caution speed
  static constexpr uint32_t TILT_ACCELERATION = 8500;  // braking only; RunStart's tested limit
  static constexpr float HEADING_GAIN_PER_S = 2.5f;
  static constexpr float LOOKAHEAD_S = 0.28f;
  static constexpr float TRIM_GAIN_PER_S2 = 0.15f;
  // Calib used 20000/40000 steps at 8000 steps/s: 2.5 s and 5 s of travel.
  // Kept in time, so the slower production cruise returns to its line alike.
  static constexpr float PATH_LOOKAHEAD_S = 2.5f;
  static constexpr float MAX_CROSS_TRACK_S = 5.0f;
  static constexpr float MAX_RETURN_HEADING_DEG = 12.0f;
  static constexpr uint32_t PROBE_RESERVE_EXTRA_MS = 300;

  // ---- gyro/LiDAR wall fusion (straights with centering enabled) ----
  static constexpr bool WALL_FUSION_ENABLED = true;
  static constexpr uint32_t WALL_MAX_AGE_MS = 900;       // older scans are not fused
  // Hallway direction: an alpha-beta filter per accepted scan (~5.75 Hz). The
  // gyro carries it between scans; the beta term learns residual gyro drift.
  static constexpr float AXIS_GAIN = 0.15f;              // ~1.2 s time constant
  static constexpr float DRIFT_GAIN = 0.01f;
  // The S3's still-window refresh may leave its bias up to 1 deg/s from the boot value; the boot
  // value itself read -0.56 deg/s on Dec 5 15:13 (+0.04 the rest of the day). 0.2 until then.
  static constexpr float MAX_DRIFT_DPS = 1.0f;
  static constexpr float AXIS_GATE_DEG = 4.0f;           // larger jumps are door leaves/clutter
  // Walls further than this from the hallway direction tracked so far (the route's before the
  // first) are not this hallway. Measured from the route's alone until 2026-12-05, a drifting gyro
  // turned every wall away after 15 degrees of drift.
  static constexpr float AXIS_MAX_FROM_ROUTE_DEG = 15.0f;
  static constexpr uint8_t AXIS_RESEED_REJECTS = 6;      // consecutive gated scans that replace the estimate
  // Lateral position: measured walls, carried by step travel between scans.
  static constexpr float LATERAL_GAIN = 0.5f;
  static constexpr float LATERAL_GATE_CM = 15.0f;
  static constexpr uint8_t LATERAL_RESEED_REJECTS = 4;
  static constexpr uint32_t LATERAL_HOLD_MS = 8000;      // dead-reckoning limit through a wall gap
  static constexpr float WIDTH_MIN_CM = 120.0f;
  static constexpr float WIDTH_MAX_CM = 450.0f;
  static constexpr float WIDTH_GAIN = 0.2f;
  static constexpr float WIDTH_GATE_CM = 25.0f;          // posts (164 cm) never retune a 190 cm width
  // Centring: target = axis - atan(excess / lookahead), excess beyond a deadband.
  // Engages beyond ENGAGE, releases inside RELEASE (hysteresis), never over MAX.
  static constexpr float CENTER_ENGAGE_CM = 5.0f;
  static constexpr float CENTER_RELEASE_CM = 2.0f;
  static constexpr float CENTER_DEADBAND_CM = 2.0f;
  static constexpr float CENTER_LOOKAHEAD_CM = 90.0f;    // lateral time constant = lookahead / speed; 120 until 2026-12-24
  static constexpr float MAX_CENTER_DEG = 5.0f;
  // The ToF nudge, and the way back to the centre line after it (owner, 2026-12-05: "Nudge away
  // just a little"; 2026-12-24: "improve nudging further"). 8 until Dec 5 and 4 until Dec 24, when
  // the slew was 4 degrees/s: GARBY had moved 3 cm aside after 60 cm of travel, and stood held
  // beside things its nudge was meant to pass.
  static constexpr float MAX_CLEARANCE_STEER_DEG = 6.0f;
  static constexpr float CENTER_SLEW_DEG_PER_S = 8.0f;
  // Stronger nudge the nearer the wall (owner, 2026-11-19: "Increase nudge intensity
  // when the wall was close ... depending on actual need"). Up to
  // CENTER_STRONG_FROM_CM off centre the bound stays MAX_CENTER_DEG; from there it
  // grows linearly to MAX_CENTER_NEAR_WALL_DEG at CENTER_STRONG_FULL_CM (the 44 cm body
  // in a 188 cm hallway then has about 37 cm to the wall). The angle itself is still atan(excess /
  // CENTER_LOOKAHEAD_CM), so it eases off as the robot nears the centre line. Only a
  // lateral position that CENTER_STRONG_CONFIRMATIONS consecutive wall scans agreed
  // with (not one fresh after a reseed) gets more than MAX_CENTER_DEG: a doorway
  // misread on 2026-11-19 (y=+38.4 for one window) must not swerve the robot 15 deg.
  static constexpr float CENTER_STRONG_FROM_CM = 10.0f;
  static constexpr float CENTER_STRONG_FULL_CM = 35.0f;
  static constexpr float MAX_CENTER_NEAR_WALL_DEG = 15.0f;
  static constexpr uint8_t CENTER_STRONG_CONFIRMATIONS = 3;
  // 1600 steps/rev and a 65 mm wheel (MAIN_EXECUTOR_CODE.h). Calculated, NOT measured.
  static constexpr float STEPS_PER_CM = STEPS_PER_REV / (3.14159265f * WHEEL_DIAMETER_MM * 0.1f);

  // ---- turns (Calib values) ----
  // Guess only: the first MPU turn checks it and swaps it if the chassis
  // rotates the wrong way. The steering probe also measures it.
  static constexpr bool MOTOR1_IS_LEFT_GUESS = true;
  // The old open-loop turnLeft(4900) was 90 degrees; refined by every clean turn.
  static constexpr float DEFAULT_STEPS_PER_DEG = 4900.0f / 90.0f;
  static constexpr uint32_t TURN_MAX_SPEED_HZ = 3000;  // ~55 deg/s, well inside +/-250 deg/s
  static constexpr uint32_t TURN_CORRECTION_SPEED_HZ = 800;
  static constexpr uint32_t TURN_MIN_SPEED_HZ = 300;
  static constexpr float TURN_PROFILE_DECEL_FRACTION = 0.6f;
  // Abort wheel queues at the estimated target; no early ramp-stop allowance.
  static constexpr float TURN_STOP_DEG = 0.0f;
  static constexpr float TURN_TOLERANCE_DEG = 1.0f;
  static constexpr float TURN_WRONG_WAY_DEG = 3.0f;
  static constexpr float TURN_STEP_LIMIT_FACTOR = 1.5f;
  static constexpr uint8_t TURN_MAX_PASSES = 5;
  static constexpr uint32_t TURN_SETTLE_MS = 250;
  static constexpr uint32_t TURN_DATA_TIMEOUT_MS = 100;  // 5 missed samples
  static constexpr uint32_t MPU_WAIT_MS = 1500;
  static constexpr uint32_t START_MPU_WAIT_MS = 5000;
  // Motion without heading feedback is not allowed. A stream missing this long
  // while the robot is held ends the route as a fault. Was 10 s until 2026-11-12:
  // an S3 brownout restart (logged on 2026-11-04 with up to two minutes without
  // advertising) then latched a route fault and the robot stayed stopped for good.
  // The wheels are stopped throughout; the hold drops to low power after 10 s.
  static constexpr uint32_t HEADING_RECOVERY_MS = 300000;
  // Recovery includes any required wall confirmation within the same deadline.
  // After a hold this long with a new S3 reference, two agreeing wall scans must
  // confirm the route direction before motion; missing walls keep it stopped.
  static constexpr uint32_t HEADING_VERIFY_AFTER_MS = 10000;
  static constexpr uint32_t HEADING_LOSS_HALT_MS = 300;
  static constexpr float S3_SAMPLE_LATENCY_S = 0.01f;
  // Wall alignment after each turn: two fresh scans taken after the spin stopped.
  static constexpr uint32_t ALIGN_WAIT_MS = 1500;
  static constexpr float ALIGN_TOLERANCE_DEG = 0.75f;
  // A route direction more than this off its right-angle grid after a heading
  // outage is not the expected hallway (recovery checks).
  static constexpr float ALIGN_MAX_CORRECTION_DEG = 8.0f;
  // How far the walls may correct a finished turn, and how far off the route the
  // walls may be for the pre-run centring (2026-11-18). The owner measured about
  // 100 degrees on the floor for a commanded 90: walls read ~10 degrees off the
  // gyro's target, beyond the old 8, so the turn was never squared to the hallway
  // and the centring was skipped. 15 covers that miss; the next hallway direction
  // a turn could see is 90 degrees away, and the wall fit itself accepts at most 20.
  static constexpr float TURN_ALIGN_MAX_CORRECTION_DEG = 15.0f;
  // A turn's gyro error grows with its angle: the floor's wall-squared 90-degree turns read
  // 93.6-100.3 gyro degrees (2026-11-21..12-05), so the 180-degree turn-around of Reverse to
  // start ended about 16 degrees short, beyond 15, and drove back off the hallway (owner,
  // 2026-12-05: "it was working before but not anymore"). The walls may move a turn's stop
  // by this share of it, never less than TURN_ALIGN_MAX_CORRECTION_DEG.
  static constexpr float TURN_ALIGN_MAX_FRACTION = 0.14f;
  static float turnAlignLimitDeg(float turnDeg) {
    return fmaxf(TURN_ALIGN_MAX_CORRECTION_DEG, TURN_ALIGN_MAX_FRACTION * fabsf(turnDeg));
  }
  static constexpr float ALIGN_AGREE_DEG = 1.5f;
  static constexpr uint8_t ALIGN_MAX_PASSES = 2;
  // LiDAR-led route turns (owner, 2026-11-19 evening: "I want to transition the turning of
  // garby (90-degrees turn) into the lidars reading. MPU will now focus on helping garby on
  // nudging function to keep it centered."). A route turn spins on the MPU only until it is
  // within TURN_LIDAR_WINDOW_DEG of its commanded heading. From there it turns at
  // TURN_LIDAR_SPEED_HZ (about 12 deg/s, some 2 degrees per LiDAR scan) and every fresh wall
  // scan moves the heading the spin stops at to where the walls say square is: the hallway's
  // side walls for an ordinary turn, the parking wall behind for the turn before parking.
  // The walls may move it at most TURN_ALIGN_MAX_CORRECTION_DEG from the command; the gyro
  // only carries the heading between scans. Without walls the turn ends on the MPU as before.
  // Floor log 2026-11-19 18:23-18:36: every gyro "90" ended 4-11 degrees short of the walls
  // (wall_before -4.2..-8.4, PARK err -9.3..-10.8) and needed a second correction spin.
  static constexpr float TURN_LIDAR_WINDOW_DEG = 25.0f;
  static constexpr uint32_t TURN_LIDAR_SPEED_HZ = 650;

  // Parking only: square the rear to its own wall, not the hallway/route yaw.
  static constexpr float PARK_ALIGN_DEG = 1.0f;
  static constexpr float PARK_DRIFT_DEG = 2.0f;
  static constexpr float PARK_SCAN_AGREE_DEG = 1.0f;
  static constexpr float PARK_DISTANCE_AGREE_CM = 3.0f;
  // 2026-11-18: was 8. With a ~100-degree floor turn the parking wall read about
  // 10 degrees off and the robot stood frozen mid-hallway (PARK:ALIGNMENT_UNCONFIRMED)
  // with its back already to its spot. The rear-wall fit accepts at most 20.
  static constexpr float PARK_MAX_CORRECTION_DEG = 15.0f;
  // Measured correction spins per attempt. A gyro scale error leaves a fraction
  // of each correction (10% of 10 degrees is 1): a few passes converge.
  static constexpr uint8_t PARK_MAX_PASSES = 4;
  // After PARK_MAX_PASSES the parking still accepts a result within
  // PARK_ACCEPT_DEG (inside the PARK_DRIFT_DEG the backing itself tolerates);
  // anything larger holds and is measured and corrected again after
  // PARK_RETRY_MS, never frozen for good on one bad attempt.
  static constexpr float PARK_ACCEPT_DEG = 1.5f;
  static constexpr uint32_t PARK_RETRY_MS = 5000;
  // Reverse parking (owner, 2026-11-19 evening, replacing that day's measured creep to
  // 1.5 cm and the 300 extra steps): "instead of reading the range of wall towards garby
  // let's just copy how run to center works - just reverse it 8200 steps too without
  // hesitation if the condition were met such as no person nearby and don't mind the wall
  // since you cannot read your own distance with that", "keeping the posture aligned
  // straight to the wall". The rear is squared to its wall once, at the turn spot before
  // any backing. A wall not measured within PARK_SQUARE_WAIT_MS (or one more than
  // PARK_MAX_CORRECTION_DEG off) leaves the heading the turn gave, instead of a robot
  // waiting beside its spot for good. Then the whole step backs in one move, both wheels
  // the same steps. Nothing measures the wall gap. The MPU still watches the chassis: turned
  // more than PARK_BACK_MAX_DRIFT_DEG while backing (a wheel caught or slipping), it stops
  // where it is. No spin there.
  static constexpr uint32_t PARK_SQUARE_WAIT_MS = 4000;
  static constexpr float PARK_BACK_MAX_DRIFT_DEG = 6.0f;
  // The one deviation from "don't mind the wall", with its measured cost: in the four complete floor
  // parkings of 2026-11-19 (artifacts/janitor-run-2026-11-19) the rear reached the wall after
  // 6340-6610 backing steps from the turn spot (wall 73.9-77.9 cm from the LiDAR there), so a
  // full 8200 would push the rear 11-13 cm into the wall. While backing, a fresh scan of the
  // parking wall that predicts the nearer rear corner within PARK_CONTACT_GUARD_CM of it at the
  // stop ends the parking there, in the same single move: no stop, no measuring, no creeping.
  // The prediction carries the scan's age at the floor's travel per step
  // (PARK_FLOOR_STEPS_PER_CM, from those parkings: 146-149 steps per cm of wall distance)
  // and the braking distance. A negative PARK_CONTACT_GUARD_CM switches it off: then the
  // backing is exactly its steps, wall or not.
  // PARK_REAR_EDGE_CM is the LiDAR-to-rear-edge distance, the same as the Pi's
  // GARBY_CHASSIS_REAR_CM, and must be changed with it. Not measured with a tape: 22 since
  // 2026-11-21 (owner: "Park near the wall and not 1 foot away"), the most the station
  // recording allows (2026-11-14, artifacts/manual-disposal-hold-2026-11-14: the robot sat
  // with the wall 22.1-22.3 cm behind the LiDAR, so nothing of it is further back). The 30 cm
  // assumed before stopped it 8 cm or more short of the wall. A measured edge nearer the
  // LiDAR parks it nearer still.
  static constexpr float PARK_CONTACT_GUARD_CM = 0.5f;
  static constexpr float PARK_FLOOR_STEPS_PER_CM = 147.0f;
  static constexpr int32_t PARK_BRAKE_STEPS = 150;   // BACKING_SPEED to rest at the safety decel
  static constexpr float PARK_REAR_EDGE_CM = 22.0f;
  // How far the backing goes (2026-11-21, owner: "Park near the wall and not 1 foot away", both
  // routes). Since 2026-11-20 the leaving straight stops at the hallway centre, so a turn spot
  // can stand on the centre line, ~92 cm from the wall, and 8200 steps (56 cm) left the rear
  // 14 cm or more off it. With the wall measured at the turn spot (the squaring pair, or a still
  // pair for a continued parking) it backs until the contact guard ends it at the wall, at most
  // the steps that measurement says reach the guard, PARK_BACK_SLIP of them and
  // PARK_BACK_EXTRA_CM more (wheels covering up to 7% less per step than PARK_FLOOR_STEPS_PER_CM
  // still reach the guard; a wall lost from view on the way cannot take it much further), and
  // never more than the route's PARK_BACK_MAX_STEPS. A wall further than that, or none measured:
  // the owner's PARK_BACK_BLIND_STEPS, as before.
  static constexpr int32_t PARK_BACK_MAX_STEPS = 12000;
  static constexpr int32_t PARK_BACK_BLIND_STEPS = 8200;
  static constexpr float PARK_BACK_SLIP = 0.07f;
  static constexpr float PARK_BACK_EXTRA_CM = 1.0f;
  // Standing short of the wall after that, it measures the wall again and backs the rest (2026-12-24).
  static constexpr uint8_t PARK_FINISH_LOOKS = 2;
  static constexpr float PARK_FINISH_CM = 1.0f;   // nearer than this to the guard is parked
  // Half the chassis width (the owner's 44 cm, chassis and motors, 2026-12-05; 60 until then;
  // GARBY_CHASSIS_WIDTH_CM): a chassis a degree off square brings one rear corner this x
  // sin(skew) nearer the wall.
  static constexpr float PARK_HALF_WIDTH_CM = 22.0f;

  // ---- leaving straight to the hallway centre (owner, 2026-11-20) ----
  // "Instead of having the step for it with 8200 let's just make the lidar work for it. Make
  // use of lidar to make sure that garby was center of the hallway for best accuracy. Keep the
  // long hallway run as is, make the parking as is." The route's leaving straight
  // (STEP_TO_CENTRE, RouteResume.h) ends where the LiDAR puts the hallway centre: the Pi fits
  // the wall ahead and the wall behind and sends CX, the travel of the spin centre still to
  // their midpoint (C lines). Each fresh scan pairs the wheels' mean position when it was
  // taken (the 50 Hz history) with its CX. A straight line through those pairs gives where CX
  // is zero, the centre in wheel steps, and its slope the floor's travel per step: wheel slip
  // does not move the stop. Until the scans span LEAVING_CENTRE_LEARN_CM the travel per step is
  // LEAVING_CENTRE_STEPS_PER_CM, the floor's while backing (2026-11-19, PARK_FLOOR_STEPS_PER_CM),
  // and a learned one is kept within LEAVING_CENTRE_RATE_MIN/MAX of it. A scan more than
  // LEAVING_CENTRE_AGREE_CM off the line is left out; LEAVING_CENTRE_RESEED_REJECTS in a row
  // start the line again from the latest. LEAVING_CENTRE_CONFIRM_VIEWS agreeing scans confirm
  // the centre (the straight looks for them standing still for at most LEAVING_CENTRE_WAIT_MS
  // and keeps looking while it drives). Then it drives to the centre, the last
  // LEAVING_CENTRE_SLOW_CM at LEAVING_CENTRE_SPEED_HZ so the scans keep moving the stop, even in
  // the final ramp (never to a point the wheels could not brake for). Never further than the
  // step's amount (8200, what the leaving straight drove before); no walls confirmed: all of
  // it, as before.
  static constexpr float LEAVING_CENTRE_STEPS_PER_CM = PARK_FLOOR_STEPS_PER_CM;
  static constexpr float LEAVING_CENTRE_LEARN_CM = 8.0f;
  static constexpr float LEAVING_CENTRE_RATE_MIN = 0.45f;   // x 147: below the header's no-slip 78.4
  static constexpr float LEAVING_CENTRE_RATE_MAX = 2.0f;
  static constexpr uint32_t LEAVING_CENTRE_SPEED_HZ = 1200;   // ~8 cm/s on the floor, ~1.4 cm per scan
  static constexpr float LEAVING_CENTRE_SLOW_CM = 10.0f;
  static constexpr float LEAVING_CENTRE_AGREE_CM = 6.0f;
  static constexpr uint8_t LEAVING_CENTRE_CONFIRM_VIEWS = 2;
  static constexpr uint8_t LEAVING_CENTRE_RESEED_REJECTS = 3;
  static constexpr uint32_t LEAVING_CENTRE_WAIT_MS = 1500;   // ~8 scans at 5.75 Hz
  static constexpr int32_t LEAVING_CENTRE_RETARGET_STEPS = 30; // a smaller move keeps the ramp's target

  // ---- start of a long hallway run (owner, 2026-11-19 evening) ----
  // "How about we run garby and while running, let's use the nudge to make it center of the
  // hallway": the stand-still sidesteps of 2026-11-12 (centerBeforeLongRun) are gone and the
  // straight's own wall centring brings the robot onto the centre line while it drives. The
  // run checks only that it is lined up with its hallway: facing more than
  // HALLWAY_START_MAX_ERROR_DEG off the route, or walls more than
  // TURN_ALIGN_MAX_CORRECTION_DEG off it in two agreeing still scans (looked for during at
  // most HALLWAY_CHECK_WAIT_MS), and the route stops with a fault instead of driving (since
  // 2026-11-21 it also straightens itself first: HALLWAY_STRAIGHT_DEG). On
  // 2026-11-19 16:47-16:49 a robot started away from its spot saw its walls 109 degrees off
  // the route and drove on the MPU into a wall, front read-only on. No walls: it drives on
  // the MPU and the nudge engages as soon as walls appear. LONG_RUN_MIN_STEPS keeps the check
  // off a continued run's short tail.
  static constexpr int32_t LONG_RUN_MIN_STEPS = 50000;
  static constexpr uint32_t HALLWAY_CHECK_WAIT_MS = 2500;   // ~14 scans at 5.75 Hz
  static constexpr float HALLWAY_START_MAX_ERROR_DEG = 20.0f;
  // Straight before the run (owner, 2026-11-21: "Adjust itself to make sure garby was straight
  // on its pathway regardless if it was centered as long as it was straight. Nudge itself on
  // the run to make it centered, make use of lidars map reading", both routes). Standing still,
  // a robot more than HALLWAY_STRAIGHT_DEG off the axis its walls give turns in place onto it
  // (full turn gates; a hold waits, it never gives up the straightening), at most
  // HALLWAY_STRAIGHT_MAX_SPINS spins, then the run's heading hold steers out what is left.
  // Within HALLWAY_STRAIGHT_DEG it does not move. It never moves sideways: the straight's
  // centring does that while it drives. The turn's own squaring gives up while anything holds
  // the robot (align=HALTED on the 2026-11-21 13:23 run); this does not.
  static constexpr float HALLWAY_STRAIGHT_DEG = 1.0f;
  static constexpr uint8_t HALLWAY_STRAIGHT_MAX_SPINS = 3;
  // A straight that starts or resumes this far off its route spins back in place first
  // (owner, 2026-12-05: tilted 45 degrees by hand, the cruise's steering barely turned it).
  // The hallway centring itself steers at most 15 degrees off the axis.
  static constexpr float STRAIGHT_RESPIN_DEG = 20.0f;

  enum class ProbeState : uint8_t { WAITING, BASELINE, PULSE, READY, FAILED };

  void attach(FastAccelStepper* motor1, FastAccelStepper* motor2) {
    m1_ = motor1;
    m2_ = motor2;
  }

  // ======================= stream =======================
  // Returns true when the line belongs to the heading stream.
  bool handleLine(const char* line, uint32_t now) {
    if (line == nullptr) return false;
    if (strcmp(line, "MPU:FAULT") == 0) {
      ++faultLines_;
      resetStream();
      return true;
    }
    if (line[0] == 'W' && line[1] == ',') {
      handleWallLine(line, now);
      return true;
    }
    if (line[0] == 'D' && line[1] == ',') {
      handleRearLine(line, now);
      return true;
    }
    if (line[0] == 'C' && line[1] == ',') {
      handleCentreLine(line, now);
      return true;
    }
    if (line[0] == 'E' && line[1] == ',') {
      handleEdgeLine(line, now);
      return true;
    }
    if (line[0] != 'M' || line[1] != ',') return false;
    char copy[96];
    const size_t length = strnlen(line, sizeof(copy));
    if (length >= sizeof(copy)) {
      ++rejected_;
      return true;
    }
    memcpy(copy, line, length + 1U);
    uint32_t sequence = 0, epoch = 0;
    float headingDeg = 0.0f, rateDps = 0.0f;
    uint8_t allow = 0;
    // One damaged/duplicate packet is ignored; the freshness timeout handles a
    // broken link without repeatedly erasing a valid steering calibration.
    if (!decodeSample(copy, &sequence, &headingDeg, &rateDps, &epoch, &allow)) {
      ++rejected_;
      return true;
    }
    if (haveSample_ && (int32_t)(sequence - lastSequence_) <= 0) return true;
    ++accepted_;
    if (haveSample_ && now - lastSampleMs_ > LINK_TIMEOUT_MS) resetStream();
    // Same S3 reference: add its change, even across a short UART outage (the
    // S3 kept integrating). A new reference continues from the last heading
    // plus the wheel rotation since that sample.
    const bool sameReference = headingAnchored_ && epoch == lastEpoch_ &&
        (int32_t)(sequence - lastSequence_) > 0;
    if (sameReference) {
      continuous_ += wrap180(headingDeg - lastRawDeg_);
    } else {
      continuous_ = estimatedHeading();
      if (headingAnchored_) ++reanchors_;
    }
    headingAnchored_ = true;
    lastRawDeg_ = headingDeg;
    lastEpoch_ = epoch;
    if (m1_ && m2_) {
      samplePos1_ = m1_->getCurrentPosition();
      samplePos2_ = m2_->getCurrentPosition();
    }
    if (!haveSample_) {
      firstSampleMs_ = now;
      startupSamples_ = 0;
      filteredRate_ = rateDps;
    } else {
      const float dtMs = (float)(now - lastSampleMs_);
      const float alpha = dtMs / (RATE_FILTER_MS + dtMs);
      filteredRate_ += alpha * (rateDps - filteredRate_);
    }
    if (startupSamples_ < STARTUP_SAMPLES) ++startupSamples_;
    lastSequence_ = sequence;
    latestRate_ = rateDps;
    lastSampleMs_ = now;
    haveSample_ = true;
    allow_ = allow;
    pushHistory(now, continuous_, meanPosition(samplePos1_, samplePos2_));
    return true;
  }

  void serviceLink(uint32_t now) {
    if (haveSample_ && now - lastSampleMs_ > LINK_TIMEOUT_MS) resetStream();
  }

  bool streamReady(uint32_t now) const {
    return haveSample_ && now - lastSampleMs_ <= LINK_TIMEOUT_MS &&
           startupSamples_ >= STARTUP_SAMPLES &&
           now - firstSampleMs_ >= STARTUP_CONFIRM_MS;
  }
  bool headingReady(uint32_t now) const { return headingAnchored_ && streamReady(now); }
  bool sampleFresh(uint32_t now, uint32_t maxAgeMs) const {
    return haveSample_ && headingAnchored_ && now - lastSampleMs_ <= maxAgeMs;
  }

  float heading() const { return continuous_; }
  float latestRate() const { return latestRate_; }

  // Last MPU heading plus wheel rotation since that sample. Without MPU data this
  // is wheel dead reckoning; slip makes it approximate.
  float estimatedHeading() const {
    if (!m1_ || !m2_) return continuous_;
    return continuous_ + wheelYawDeg(m1_->getCurrentPosition() - samplePos1_,
                                     m2_->getCurrentPosition() - samplePos2_);
  }

  // Gyro heading (continuous frame) at a past moment, from the 50 Hz history.
  bool headingAt(uint32_t ms, float* out) const {
    if (historyCount_ == 0 || out == nullptr) return false;
    const HeadingPoint& newest = history_[(uint8_t)(historyNext_ + HISTORY - 1U) % HISTORY];
    const int32_t ahead = (int32_t)(ms - newest.ms);
    if (ahead >= 0) {
      if (ahead > 150) return false;
      *out = newest.deg + latestRate_ * (float)ahead * 0.001f;
      return true;
    }
    for (uint8_t i = 1; i < historyCount_; ++i) {
      const HeadingPoint& later = history_[(uint8_t)(historyNext_ + HISTORY - i) % HISTORY];
      const HeadingPoint& earlier = history_[(uint8_t)(historyNext_ + HISTORY - i - 1U) % HISTORY];
      if ((int32_t)(ms - earlier.ms) >= 0) {
        const float span = (float)(later.ms - earlier.ms);
        const float t = span > 0.0f ? (float)(ms - earlier.ms) / span : 0.0f;
        *out = earlier.deg + t * (later.deg - earlier.deg);
        return true;
      }
    }
    return false;  // older than the history
  }

  // Mean wheel position at a past moment (a scan's time), from the 50 Hz history and the
  // wheels now. False without wheels or when the moment is older than the history.
  bool meanPositionAt(uint32_t ms, uint32_t now, int32_t* out) const {
    if (out == nullptr || !m1_ || !m2_) return false;
    const int32_t current = meanPosition(m1_->getCurrentPosition(), m2_->getCurrentPosition());
    if ((int32_t)(now - ms) <= 0) {
      *out = current;
      return true;
    }
    if (historyCount_ == 0) return false;
    const HeadingPoint& newest = history_[(uint8_t)(historyNext_ + HISTORY - 1U) % HISTORY];
    if ((int32_t)(ms - newest.ms) >= 0) {
      const int32_t span = (int32_t)(now - newest.ms);
      const float t = span > 0 ? (float)(int32_t)(ms - newest.ms) / (float)span : 1.0f;
      *out = newest.pos + (int32_t)lroundf(t * (float)(current - newest.pos));
      return true;
    }
    for (uint8_t i = 1; i < historyCount_; ++i) {
      const HeadingPoint& later = history_[(uint8_t)(historyNext_ + HISTORY - i) % HISTORY];
      const HeadingPoint& earlier = history_[(uint8_t)(historyNext_ + HISTORY - i - 1U) % HISTORY];
      if ((int32_t)(ms - earlier.ms) >= 0) {
        const int32_t span = (int32_t)(later.ms - earlier.ms);
        const float t = span > 0 ? (float)(int32_t)(ms - earlier.ms) / (float)span : 0.0f;
        *out = earlier.pos + (int32_t)lroundf(t * (float)(later.pos - earlier.pos));
        return true;
      }
    }
    return false;  // older than the history
  }

  // ======================= route frame =======================
  void beginRoute(uint32_t now) {
    routeTarget_ = headingReady(now) ? continuous_ : estimatedHeading();
  }
  void addTurn(float degrees) { routeTarget_ += degrees; }
  float routeTarget() const { return routeTarget_; }
  float routeError() const { return continuous_ - routeTarget_; }
  // A turn's wall alignment found the real hallway direction.
  void setRouteTarget(float degrees) { routeTarget_ = degrees; }

  // ======================= straights =======================
  void beginStraight(uint32_t now, bool centering) {
    centering_ = centering;
    straightActive_ = true;
    appliedCut_ = 0.0f;
    crossTrackSteps_ = 0.0f;
    pathReady_ = false;
    driveStartedMs_ = lastControlMs_ = lastPathMs_ = now;
    applied1_ = applied2_ = 0;
    // Each straight is a new hallway (a turn came before it). The learned gyro
    // drift is a property of the sensor and is kept.
    axisKnown_ = lateralKnown_ = widthKnown_ = centerActive_ = nudged_ = false;
    axisRejects_ = lateralRejects_ = lateralAgreed_ = 0;
    centerTargetDeg_ = 0.0f;
    lastRealignDeg_ = 0.0f;
    segmentAxisUpdates_ = segmentWallScans_ = 0;
  }

  // Cruise restarted from rest (segment start or after an obstacle hold). The
  // sideways estimate is kept: the robot did not move sideways while stopped.
  void resumeCruise(uint32_t now) {
    abortProbe(now);
    appliedCut_ = 0.0f;
    driveStartedMs_ = lastControlMs_ = lastPathMs_ = now;
    applied1_ = applied2_ = 0;
  }

  // A new base speed while cruising: the steering in progress carries on from it.
  void rebaseCruise(uint32_t now) { abortProbe(now); }

  // The caller brakes or hands the straight to the final ramp.
  void pauseCruise(uint32_t now) {
    abortProbe(now);
    appliedCut_ = 0.0f;
    applied1_ = applied2_ = 0;
  }

  // Returns true when the walls realigned the route frame to the hallway.
  bool endStraight(uint32_t now) {
    pauseCruise(now);
    bool realigned = false;
    if (straightActive_ && centering_ && axisKnown_ && now - axisAtMs_ <= 3000U) {
      const float axis = axisAt(now);
      lastRealignDeg_ = axis - routeTarget_;
      routeTarget_ = axis;
      realigned = true;
    }
    straightActive_ = false;
    centering_ = false;
    return realigned;
  }

  // Every loop while cruising. Applies both wheel speeds; base1/base2 already
  // include the motor trim. Returns false if a motor rejected a speed.
  bool serviceCruise(uint32_t now, uint32_t base1, uint32_t base2,
                     int32_t remainingSteps, uint32_t acceleration,
                     float clearanceOffsetCm, uint8_t localAllow) {
    if (!m1_ || !m2_) return false;
    remaining_ = remainingSteps;
    base1_ = base1;
    base2_ = base2;
    servicePathEstimate(now);
    if (localAllow == (ALLOW_LEFT | ALLOW_RIGHT)) serviceProbe(now, acceleration);
    else abortProbe(now);
    if (!serviceSteering(now, clearanceOffsetCm, allow_ & localAllow)) {
      // Without a steering command, both wheels run their plain base speed.
      if (probeState_ != ProbeState::PULSE) {
        appliedCut_ = 0.0f;
        return applySpeeds(base1_, base2_, acceleration);
      }
      return true;
    }
    return applySpeeds(target1_, target2_, acceleration);
  }

  int32_t probeReserveSteps(uint32_t baseSpeed, int32_t finishSteps) const {
    return finishSteps + (int32_t)((uint64_t)baseSpeed *
        (BASELINE_MS + PROBE_MS + PROBE_RESERVE_EXTRA_MS) / 1000ULL);
  }
  void setProbeReserve(int32_t steps) { probeReserve_ = steps; }

  ProbeState probeState() const { return probeState_; }
  // Heading hold runs once the probe measured the steering, or once a turn has
  // proved which motor is the left wheel (gain from the measured spin geometry).
  bool steeringOn() const { return probeState_ == ProbeState::READY || turnSideConfirmed_; }
  float appliedCut() const { return appliedCut_; }
  float yawGain() const { return yawGain_; }
  float crossTrackSteps() const { return crossTrackSteps_; }
  uint8_t allowMask() const { return allow_; }
  uint8_t nearEdges(uint32_t now) const {
    return haveEdgeAcquisition_ && now - edgeAtMs_ <= EDGE_MAX_AGE_MS ? edgeMask_ : 0;
  }
  void resetEdgeEvidence() {
    haveEdgeAcquisition_ = false;
    edgeMask_ = 0;
  }
  bool motor1PositiveYaw() const { return motor1PositiveYaw_; }

  // ---- fusion state, for logs and tests ----
  bool axisKnown() const { return axisKnown_; }
  float axisAt(uint32_t ms) const {
    return axisDeg_ + driftDps_ * (float)(int32_t)(ms - axisAtMs_) * 0.001f;
  }
  float driftDps() const { return driftDps_; }
  bool lateralKnown(uint32_t now) const { return lateralKnown_ && now - lateralAtMs_ <= LATERAL_HOLD_MS; }
  float lateralCm() const { return lateralCm_; }
  bool widthKnown() const { return widthKnown_; }
  float widthCm() const { return widthCm_; }
  float centerTargetDeg() const { return centerTargetDeg_; }
  float lastRealignDeg() const { return lastRealignDeg_; }
  uint32_t wallLines() const { return wallLines_; }
  uint32_t wallRejected() const { return wallRejected_; }
  uint32_t axisReseeds() const { return axisReseeds_; }
  uint16_t segmentAxisUpdates() const { return segmentAxisUpdates_; }
  uint16_t segmentWallScans() const { return segmentWallScans_; }
  // The heading this straight is steering to (hallway axis + centring, or the route).
  float steeringTarget(uint32_t now) const {
    return lidarSteering() ? axisAt(now) + centerTargetDeg_ : routeTarget_;
  }
  // Parallel to the hallway: the walls' direction while they steer this straight, else the
  // route's. The route's is the gyro's at the last turn; a gyro bias 0.6 deg/s off moved it 65
  // degrees from the walls in a held minute (2026-12-05).
  float parallelHeading(uint32_t now) const { return lidarSteering() ? axisAt(now) : routeTarget_; }
  // GARBY's tilt in the hallway, degrees left of parallel.
  float tiltDeg(uint32_t now) const { return wrap180(continuous_ - parallelHeading(now)); }
  // The part of it GARBY does not want: off the heading it steers to.
  float steeringErrorDeg(uint32_t now) const { return wrap180(continuous_ - steeringTarget(now)); }

  // One line of fusion telemetry. Returns false outside a straight.
  bool fusionReport(uint32_t now, char* out, size_t size) const {
    if (!straightActive_ || out == nullptr || size == 0) return false;
    const bool lateral = lateralKnown(now);
    // Kept short: every 20 characters is one BLE notification on the way to the Pi.
    // lidar = steering to the walls; y = cm left(+) of centre; hdg = degrees left(+)
    // of the hallway; ctr = centring command; w = hallway width; drift = learned
    // gyro drift; n = wall scans seen/fused this segment; rej = rejected in total.
    snprintf(out, size,
             "[HEADING FUSE lidar=%d y=%+.1f hdg=%+.2f ctr=%+.2f w=%.0f drift=%+.3f n=%u/%u rej=%lu]",
             lidarSteering() ? 1 : 0, lateral ? lateralCm_ : 0.0f,
             axisKnown_ ? continuous_ - axisAt(now) : 0.0f, centerTargetDeg_,
             widthKnown_ ? widthCm_ : 0.0f, driftDps_, (unsigned)segmentWallScans_,
             (unsigned)segmentAxisUpdates_, (unsigned long)wallRejected_);
    return true;
  }

  // ======================= turns =======================
  FastAccelStepper* leftMotor() const { return motor1IsLeft_ ? m1_ : m2_; }
  FastAccelStepper* rightMotor() const { return motor1IsLeft_ ? m2_ : m1_; }
  bool motor1IsLeft() const { return motor1IsLeft_; }
  bool turnSideConfirmed() const { return turnSideConfirmed_; }
  void swapTurnSides() { motor1IsLeft_ = !motor1IsLeft_; }
  void confirmTurnSides() { turnSideConfirmed_ = true; }
  float stepsPerDeg() const { return stepsPerDeg_; }

  // Chassis rotation implied by wheel STEP travel (+ = left).
  float wheelYawDeg(int32_t delta1, int32_t delta2) const {
    const float left = (float)(motor1IsLeft_ ? delta1 : delta2);
    const float right = (float)(motor1IsLeft_ ? delta2 : delta1);
    return 0.5f * (right - left) / stepsPerDeg_;
  }

  uint32_t turnProfileSpeed(float remainingDeg, uint32_t maxSpeedHz,
                            uint32_t acceleration) const {
    const float remainingSteps = fmaxf(remainingDeg, 0.0f) * stepsPerDeg_;
    const float speed = sqrtf(2.0f * (float)acceleration *
                              TURN_PROFILE_DECEL_FRACTION * remainingSteps);
    const uint32_t limited = (uint32_t)constrain(speed, (float)TURN_MIN_SPEED_HZ,
                                                 (float)maxSpeedHz);
    if (limited == maxSpeedHz) return maxSpeedHz;  // keep a non-round speed setting (2351 Hz) exact
    return (limited / 10U) * 10U;  // avoid re-sending tiny speed changes
  }

  // Heading at the MPU sample, wheel travel since then and the S3 sample age.
  float turnHeadingNow() const {
    return estimatedHeading() + latestRate_ * S3_SAMPLE_LATENCY_S;
  }

  // Learn wheel steps per chassis degree from a clean MPU-measured turn.
  void learnStepsPerDeg(float turnedDeg, int32_t delta1, int32_t delta2) {
    if (fabsf(turnedDeg) < 30.0f) return;
    const float spunSteps = wheelYawDeg(delta1, delta2) * stepsPerDeg_;
    const float measured = spunSteps / turnedDeg;
    if (measured > 0.5f * DEFAULT_STEPS_PER_DEG && measured < 2.0f * DEFAULT_STEPS_PER_DEG) {
      stepsPerDeg_ = 0.5f * (stepsPerDeg_ + measured);
    }
  }

  // The newest wall scan acquired at or after sinceMs, with the gyro heading at
  // its acquisition. For measurements while standing still (pre-run centring).
  struct WallView {
    uint32_t acquisition = 0, scanMs = 0;
    uint8_t flags = 0;              // bit0 left, bit1 right, bit2 heading
    float leftCm = 0.0f, rightCm = 0.0f, wallHeadingDeg = 0.0f, gyroThenDeg = 0.0f;
    bool both() const { return (flags & (WALL_LEFT | WALL_RIGHT)) == (WALL_LEFT | WALL_RIGHT); }
    bool hasHeading() const { return (flags & WALL_HEADING) != 0; }
    float lateralCm() const { return 0.5f * (rightCm - leftCm); }   // + = left of centre
    float widthCm() const { return leftCm + rightCm; }
    float axisDeg() const { return gyroThenDeg - wallHeadingDeg; }  // hallway, gyro frame
  };
  bool wallViewSince(uint32_t sinceMs, uint32_t now, WallView* out) const {
    if (!wall_.valid || out == nullptr) return false;
    if ((int32_t)(wall_.scanMs - sinceMs) < 0 || now - wall_.scanMs > WALL_MAX_AGE_MS) return false;
    float headingThen = 0.0f;
    if (!headingAt(wall_.scanMs, &headingThen)) return false;
    out->acquisition = wall_.acquisition;
    out->scanMs = wall_.scanMs;
    out->flags = wall_.flags;
    out->leftCm = wall_.leftCm;
    out->rightCm = wall_.rightCm;
    out->wallHeadingDeg = wall_.headingDeg;
    out->gyroThenDeg = headingThen;
    return true;
  }

  // Hallway direction (gyro frame) from the newest wall scan acquired at or
  // after sinceMs, for the post-turn alignment. False without a usable scan.
  bool wallAxisSince(uint32_t sinceMs, uint32_t now, float* axisDeg, uint32_t* acquisition) const {
    if (!wall_.valid || !(wall_.flags & WALL_HEADING) || axisDeg == nullptr) return false;
    if ((int32_t)(wall_.scanMs - sinceMs) < 0 || now - wall_.scanMs > WALL_MAX_AGE_MS) return false;
    float headingThen = 0.0f;
    if (!headingAt(wall_.scanMs, &headingThen)) return false;
    *axisDeg = headingThen - wall_.headingDeg;
    if (acquisition != nullptr) *acquisition = wall_.acquisition;
    return true;
  }

  // ======================= diagnostics =======================
  // The latest fresh C line (the Pi's CX), heading-free: the travel still to the centre.
  struct CentreView {
    uint32_t acquisition = 0, scanMs = 0;
    float offsetCm = 0.0f;
  };
  // A new Pi process numbers its scans from the start again.
  void resetCentreEvidence() { centreValid_ = haveCentreAcquisition_ = false; }
  bool centreViewSince(uint32_t sinceMs, uint32_t now, CentreView* out) const {
    if (!centreValid_ || !out || (int32_t)(centre_.scanMs - sinceMs) < 0 ||
        now - centre_.scanMs > WALL_MAX_AGE_MS) return false;
    *out = centre_;
    return true;
  }
  struct RearView {
    uint32_t acquisition = 0, scanMs = 0;
    float distanceCm = 0.0f, axisDeg = 0.0f;
  };
  void resetRearEvidence() {
    rearValid_ = haveRearAcquisition_ = false;
    ++rearGeneration_;
  }
  uint32_t rearGeneration() const { return rearGeneration_; }
  bool rearViewSince(uint32_t sinceMs, uint32_t now, RearView* out) const {
    if (!rearValid_ || !out || (int32_t)(rear_.scanMs - sinceMs) < 0 ||
        now - rear_.scanMs > WALL_MAX_AGE_MS) return false;
    float gyroThen = 0.0f;
    if (!headingAt(rear_.scanMs, &gyroThen)) return false;
    *out = rear_;
    out->axisDeg = gyroThen - rearHeadingDeg_;
    return true;
  }

  // Raw LiDAR wall measurement, independent of MPU readiness. Diagnostic only.
  bool wallMeasurement(uint32_t now, float* degrees) const {
    if (degrees == nullptr || !wall_.valid || !(wall_.flags & WALL_HEADING) || now - wall_.scanMs > WALL_MAX_AGE_MS)
      return false;
    *degrees = wall_.headingDeg;
    return true;
  }
  uint32_t accepted() const { return accepted_; }
  uint32_t rejected() const { return rejected_; }
  uint32_t faultLines() const { return faultLines_; }
  uint32_t reanchors() const { return reanchors_; }

  static float wrap180(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
  }

  // Where the hallway centre lies on a leaving straight, as a mean wheel position (see
  // LEAVING_CENTRE_* above): a straight line through (CX, wheel position) pairs. Measurement
  // only: it never grants or holds motion.
  class CentreGuide {
   public:
    // One fresh scan: the wheels' mean position when it was taken and the Pi's CX. True when
    // it is a new acquisition.
    bool addView(uint32_t acquisition, int32_t positionAtScan, float offsetCm) {
      if (haveAcquisition_ && (int32_t)(acquisition - lastAcquisition_) <= 0) return false;
      haveAcquisition_ = true;
      lastAcquisition_ = acquisition;
      ++views_;
      lastOffsetCm_ = offsetCm;
      if (n_ > 0) {
        const float rate = stepsPerCm();
        const float own = (float)(positionAtScan - origin_) + offsetCm * rate;  // this scan's centre
        if (fabsf(own - centreFromOrigin()) > LEAVING_CENTRE_AGREE_CM * rate) {
          ++rejected_;
          if (++rejectsInRow_ < LEAVING_CENTRE_RESEED_REJECTS) return true;
          ++reseeds_;
          n_ = 0;  // three in a row agree with each other, not with the line: start again
        }
      }
      if (n_ == 0) {
        origin_ = positionAtScan;
        sumX_ = sumY_ = sumXX_ = sumXY_ = 0.0;
        minX_ = maxX_ = offsetCm;
      }
      rejectsInRow_ = 0;
      const double x = offsetCm, y = (double)(positionAtScan - origin_);
      ++n_;
      sumX_ += x;
      sumY_ += y;
      sumXX_ += x * x;
      sumXY_ += x * y;
      if (offsetCm < minX_) minX_ = offsetCm;
      if (offsetCm > maxX_) maxX_ = offsetCm;
      return true;
    }
    bool confirmed() const { return n_ >= LEAVING_CENTRE_CONFIRM_VIEWS; }
    // Wheel steps per centimetre of CX: learned from the scans once they span
    // LEAVING_CENTRE_LEARN_CM, the floor's figure before that.
    float stepsPerCm() const {
      if (n_ < 3 || maxX_ - minX_ < LEAVING_CENTRE_LEARN_CM) return LEAVING_CENTRE_STEPS_PER_CM;
      const double meanX = sumX_ / n_, meanY = sumY_ / n_;
      const double spread = sumXX_ / n_ - meanX * meanX;
      if (spread <= 1e-6) return LEAVING_CENTRE_STEPS_PER_CM;
      float rate = (float)(-(sumXY_ / n_ - meanX * meanY) / spread);
      const float low = LEAVING_CENTRE_STEPS_PER_CM * LEAVING_CENTRE_RATE_MIN;
      const float high = LEAVING_CENTRE_STEPS_PER_CM * LEAVING_CENTRE_RATE_MAX;
      if (!(rate >= low)) rate = low;   // also a NaN
      if (rate > high) rate = high;
      return rate;
    }
    int32_t centrePosition() const { return origin_ + (int32_t)lroundf(centreFromOrigin()); }
    uint16_t views() const { return views_; }
    uint16_t rejected() const { return rejected_; }
    uint16_t reseeds() const { return reseeds_; }
    float lastOffsetCm() const { return lastOffsetCm_; }

   private:
    // The line's wheel position where CX is zero, from the first used scan's position.
    float centreFromOrigin() const {
      if (n_ == 0) return 0.0f;
      return (float)(sumY_ / n_ + (double)stepsPerCm() * (sumX_ / n_));
    }
    bool haveAcquisition_ = false;
    uint32_t lastAcquisition_ = 0;
    int32_t origin_ = 0;
    uint16_t n_ = 0;
    double sumX_ = 0.0, sumY_ = 0.0, sumXX_ = 0.0, sumXY_ = 0.0;
    float minX_ = 0.0f, maxX_ = 0.0f;
    uint8_t rejectsInRow_ = 0;
    uint16_t views_ = 0, rejected_ = 0, reseeds_ = 0;
    float lastOffsetCm_ = 0.0f;
  };

 private:
  static constexpr uint8_t HISTORY = 64;  // 1.28 s at 50 Hz: covers the oldest fused scan
  static constexpr uint8_t WALL_LEFT = 0x01, WALL_RIGHT = 0x02, WALL_HEADING = 0x04;
  struct HeadingPoint { uint32_t ms; float deg; int32_t pos; };  // pos: mean wheel position
  struct WallSample {
    bool valid = false;
    uint32_t acquisition = 0, scanMs = 0;
    uint8_t flags = 0;
    float leftCm = 0.0f, rightCm = 0.0f, headingDeg = 0.0f;
  };

  FastAccelStepper* m1_ = nullptr;
  FastAccelStepper* m2_ = nullptr;
  // stream
  bool haveSample_ = false;
  bool headingAnchored_ = false;
  uint32_t lastSequence_ = 0, lastEpoch_ = 0, lastSampleMs_ = 0, firstSampleMs_ = 0;
  uint8_t startupSamples_ = 0;
  float continuous_ = 0.0f, lastRawDeg_ = 0.0f;
  int32_t samplePos1_ = 0, samplePos2_ = 0;
  float latestRate_ = 0.0f, filteredRate_ = 0.0f;
  uint8_t allow_ = 0;
  uint32_t accepted_ = 0, rejected_ = 0, faultLines_ = 0, reanchors_ = 0;
  HeadingPoint history_[HISTORY] = {};
  uint8_t historyNext_ = 0, historyCount_ = 0;
  // walls
  WallSample wall_;
  bool haveWallAcquisition_ = false;
  uint32_t lastWallAcquisition_ = 0, wallLines_ = 0, wallRejected_ = 0;
  bool haveEdgeAcquisition_ = false;
  uint32_t lastEdgeAcquisition_ = 0, edgeAtMs_ = 0;
  uint8_t edgeMask_ = 0;
  RearView rear_;
  bool rearValid_ = false, haveRearAcquisition_ = false;
  uint32_t lastRearAcquisition_ = 0;
  uint32_t rearGeneration_ = 0;
  float rearHeadingDeg_ = 0.0f;
  CentreView centre_;
  bool centreValid_ = false, haveCentreAcquisition_ = false;
  uint32_t lastCentreAcquisition_ = 0;
  // fusion
  bool axisKnown_ = false, lateralKnown_ = false, widthKnown_ = false, centerActive_ = false;
  float tilt_ = 0.0f;    // 0 to 1: how much of the tilt's extra steering applies
  bool nudged_ = false;  // a nudge's offset applied, and not yet back within 10 cm of the centre line
  float axisDeg_ = 0.0f, driftDps_ = 0.0f, lateralCm_ = 0.0f, widthCm_ = 0.0f;
  float centerTargetDeg_ = 0.0f, lastRealignDeg_ = 0.0f;
  uint32_t axisAtMs_ = 0, lateralAtMs_ = 0, axisReseeds_ = 0;
  uint8_t axisRejects_ = 0, lateralRejects_ = 0;
  uint8_t lateralAgreed_ = 0;   // consecutive gated wall updates since the lateral was (re)seeded
  uint16_t segmentAxisUpdates_ = 0, segmentWallScans_ = 0;
  // route
  float routeTarget_ = 0.0f;
  // straight
  bool straightActive_ = false, centering_ = false, pathReady_ = false;
  uint32_t driveStartedMs_ = 0, lastControlMs_ = 0, lastPathMs_ = 0;
  int32_t remaining_ = 0, probeReserve_ = 0;
  uint32_t base1_ = 0, base2_ = 0, target1_ = 0, target2_ = 0, applied1_ = 0, applied2_ = 0;
  float crossTrackSteps_ = 0.0f, appliedCut_ = 0.0f;
  // probe
  ProbeState probeState_ = ProbeState::WAITING;
  uint32_t probeStartedMs_ = 0, probeLastSequence_ = 0, probeBaseSpeed_ = 0;
  float yawGain_ = 0.0f, trimDps_ = 0.0f;
  float baselineRate_ = 0.0f, baselineStdErrorSq_ = 0.0f, activeProbeCut_ = FIRST_PROBE_CUT;
  float rateSum_ = 0.0f, rateSumSquares_ = 0.0f;
  uint16_t rateCount_ = 0;
  uint8_t probeAttempts_ = 0;
  bool motor1PositiveYaw_ = false;
  // turns
  float stepsPerDeg_ = DEFAULT_STEPS_PER_DEG;
  bool motor1IsLeft_ = MOTOR1_IS_LEFT_GUESS;
  bool turnSideConfirmed_ = false;

  bool lidarSteering() const { return centering_ && WALL_FUSION_ENABLED && axisKnown_; }

  static int32_t meanPosition(int32_t position1, int32_t position2) {
    return (int32_t)(((int64_t)position1 + (int64_t)position2) / 2);
  }

  void pushHistory(uint32_t ms, float deg, int32_t pos) {
    history_[historyNext_] = {ms, deg, pos};
    historyNext_ = (uint8_t)((historyNext_ + 1U) % HISTORY);
    if (historyCount_ < HISTORY) ++historyCount_;
  }

  void resetStream() {
    haveSample_ = false;
    startupSamples_ = 0;
    filteredRate_ = latestRate_ = 0.0f;
    allow_ = 0;
    pathReady_ = false;
    crossTrackSteps_ = 0.0f;
    // A probe needs an uninterrupted rate record; a measured gain survives.
    if (probeState_ == ProbeState::BASELINE || probeState_ == ProbeState::PULSE) {
      if (probeState_ == ProbeState::PULSE && probeAttempts_ > 0) --probeAttempts_;
      probeState_ = ProbeState::WAITING;
      rateCount_ = 0;
    }
  }

  static bool parseUnsigned(char** field, char terminator, unsigned long* value) {
    if (**field < '0' || **field > '9') return false;
    char* end = nullptr;
    errno = 0;
    *value = strtoul(*field, &end, 10);
    if (errno == ERANGE || *end != terminator) return false;
    *field = end + 1;
    return true;
  }

  static bool parseSigned(char** field, char terminator, long* value) {
    const char* digit = **field == '-' ? *field + 1 : *field;
    if (*digit < '0' || *digit > '9') return false;
    char* end = nullptr;
    errno = 0;
    *value = strtol(*field, &end, 10);
    if (errno == ERANGE || *end != terminator) return false;
    *field = end + 1;
    return true;
  }

  static int hexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  }

  // Verifies and strips "*XX". Returns the first field after "<letter>,".
  static char* checkedFields(char* line) {
    char* star = strchr(line, '*');
    if (!star || strlen(star) != 3) return nullptr;
    const int high = hexDigit(star[1]);
    const int low = hexDigit(star[2]);
    if (high < 0 || low < 0) return nullptr;
    uint8_t check = 0;
    for (char* p = line; p < star; ++p) check ^= (uint8_t)*p;
    if (check != (uint8_t)((high << 4) | low)) return nullptr;
    *star = '\0';
    return line + 2;
  }

  static bool decodeSample(char* line, uint32_t* sequence, float* heading, float* rate,
                           uint32_t* epoch, uint8_t* allow) {
    char* field = checkedFields(line);
    if (field == nullptr) return false;
    unsigned long number = 0, referenceEpoch = 0, allowBits = 0;
    long headingCdeg = 0, rateCdps = 0;
    if (!parseUnsigned(&field, ',', &number) ||
        !parseSigned(&field, ',', &headingCdeg) ||
        !parseSigned(&field, ',', &rateCdps) ||
        !parseUnsigned(&field, ',', &referenceEpoch) ||
        !parseUnsigned(&field, '\0', &allowBits)) return false;
    if (number == 0 || referenceEpoch == 0 || allowBits > 3UL ||
        headingCdeg < -18000 || headingCdeg > 18000 ||
        rateCdps < -25000 || rateCdps > 25000) return false;
    *sequence = (uint32_t)number;
    *heading = headingCdeg * 0.01f;
    *rate = rateCdps * 0.01f;
    *epoch = (uint32_t)referenceEpoch;
    *allow = (uint8_t)allowBits;
    return true;
  }

  void handleWallLine(const char* line, uint32_t now) {
    char copy[96];
    const size_t length = strnlen(line, sizeof(copy));
    if (length >= sizeof(copy)) {
      ++wallRejected_;
      return;
    }
    memcpy(copy, line, length + 1U);
    char* field = checkedFields(copy);
    unsigned long acquisition = 0, ageMs = 0, flags = 0;
    long leftMm = 0, rightMm = 0, headingCdeg = 0;
    if (field == nullptr ||
        !parseUnsigned(&field, ',', &acquisition) || !parseUnsigned(&field, ',', &ageMs) ||
        !parseUnsigned(&field, ',', &flags) || !parseSigned(&field, ',', &leftMm) ||
        !parseSigned(&field, ',', &rightMm) || !parseSigned(&field, '\0', &headingCdeg) ||
        flags == 0 || flags > 7UL || ageMs > WALL_MAX_AGE_MS ||
        leftMm < 0 || leftMm > 4000 || rightMm < 0 || rightMm > 4000 ||
        headingCdeg < -4500 || headingCdeg > 4500 ||
        ((flags & WALL_LEFT) && leftMm == 0) || ((flags & WALL_RIGHT) && rightMm == 0)) {
      ++wallRejected_;
      return;
    }
    // A repeated scan earns nothing; an older one arriving late is ignored.
    if (haveWallAcquisition_ && (int32_t)((uint32_t)acquisition - lastWallAcquisition_) <= 0) return;
    haveWallAcquisition_ = true;
    lastWallAcquisition_ = (uint32_t)acquisition;
    ++wallLines_;
    wall_.valid = true;
    wall_.acquisition = (uint32_t)acquisition;
    wall_.scanMs = now - (uint32_t)ageMs;
    wall_.flags = (uint8_t)flags;
    wall_.leftCm = leftMm * 0.1f;
    wall_.rightCm = rightMm * 0.1f;
    wall_.headingDeg = headingCdeg * 0.01f;
    if (straightActive_ && centering_ && WALL_FUSION_ENABLED) fuseWall(now);
  }

  void handleRearLine(const char* line, uint32_t now) {
    char copy[96];
    const size_t length = strnlen(line, sizeof(copy));
    if (length >= sizeof(copy)) { rearValid_ = false; ++rearGeneration_; return; }
    memcpy(copy, line, length + 1U);
    char* field = checkedFields(copy);
    unsigned long acquisition = 0, age = 0, valid = 0;
    long distance = 0, angle = 0;
    if (!field || !parseUnsigned(&field, ',', &acquisition) ||
        !parseUnsigned(&field, ',', &age) || !parseUnsigned(&field, ',', &valid) ||
        !parseSigned(&field, ',', &distance) || !parseSigned(&field, '\0', &angle) ||
        valid > 1 || age > WALL_MAX_AGE_MS || distance < 0 || distance > 3000 ||
        angle < -2000 || angle > 2000 || (valid && distance < 100)) {
      rearValid_ = false;
      ++rearGeneration_;
      return;
    }
    if (haveRearAcquisition_ && (int32_t)((uint32_t)acquisition - lastRearAcquisition_) <= 0) return;
    haveRearAcquisition_ = true;
    lastRearAcquisition_ = (uint32_t)acquisition;
    rearValid_ = valid != 0;
    if (!rearValid_) ++rearGeneration_;
    rear_.acquisition = (uint32_t)acquisition;
    rear_.scanMs = now - (uint32_t)age;
    rear_.distanceCm = distance * 0.1f;
    rearHeadingDeg_ = angle * 0.01f;
  }

  // C,<acq>,<age ms>,<valid>,<to centre mm>. A damaged line or one that is not valid
  // withdraws the view; a repeated or older acquisition is ignored.
  void handleCentreLine(const char* line, uint32_t now) {
    char copy[96];
    const size_t length = strnlen(line, sizeof(copy));
    if (length >= sizeof(copy)) { centreValid_ = false; return; }
    memcpy(copy, line, length + 1U);
    char* field = checkedFields(copy);
    unsigned long acquisition = 0, age = 0, valid = 0;
    long offsetMm = 0;
    if (!field || !parseUnsigned(&field, ',', &acquisition) ||
        !parseUnsigned(&field, ',', &age) || !parseUnsigned(&field, ',', &valid) ||
        !parseSigned(&field, '\0', &offsetMm) ||
        valid > 1 || age > WALL_MAX_AGE_MS || offsetMm < -3000 || offsetMm > 3000) {
      centreValid_ = false;
      return;
    }
    if (haveCentreAcquisition_ && (int32_t)((uint32_t)acquisition - lastCentreAcquisition_) <= 0) return;
    haveCentreAcquisition_ = true;
    lastCentreAcquisition_ = (uint32_t)acquisition;
    centreValid_ = valid != 0;
    centre_.acquisition = (uint32_t)acquisition;
    centre_.scanMs = now - (uint32_t)age;
    centre_.offsetCm = offsetMm * 0.1f;
  }

  // E,<acquisition>,<scan age ms>,<near-edge mask>*<xor>. Like W this
  // supplies geometry only. The separate M permission still vetoes steering.
  void handleEdgeLine(const char* line, uint32_t now) {
    char copy[40];
    const size_t length = strnlen(line, sizeof(copy));
    if (length == sizeof(copy)) { edgeMask_ = 0; return; }
    memcpy(copy, line, length + 1U);
    char* field = checkedFields(copy);
    unsigned long acquisition = 0, age = 0, mask = 0;
    if (!field || !parseUnsigned(&field, ',', &acquisition) ||
        !parseUnsigned(&field, ',', &age) || !parseUnsigned(&field, '\0', &mask) ||
        age > EDGE_MAX_AGE_MS || mask > (ALLOW_LEFT | ALLOW_RIGHT)) {
      edgeMask_ = 0;
      return;
    }
    if (haveEdgeAcquisition_ && (int32_t)((uint32_t)acquisition - lastEdgeAcquisition_) <= 0) return;
    haveEdgeAcquisition_ = true;
    lastEdgeAcquisition_ = (uint32_t)acquisition;
    edgeAtMs_ = now - (uint32_t)age;
    edgeMask_ = (uint8_t)mask;
  }

  void fuseWall(uint32_t now) {
    float headingThen = 0.0f;
    if (!headingAnchored_ || !headingAt(wall_.scanMs, &headingThen)) {
      ++wallRejected_;
      return;
    }
    ++segmentWallScans_;
    if (wall_.flags & WALL_HEADING) {
      const float measured = headingThen - wall_.headingDeg;
      const float expected = axisKnown_ ? axisAt(wall_.scanMs) : routeTarget_;
      if (fabsf(wrap180(measured - expected)) > AXIS_MAX_FROM_ROUTE_DEG) {
        ++wallRejected_;  // not the hallway this route is driving along
      } else if (!axisKnown_) {
        axisDeg_ = measured;
        axisAtMs_ = wall_.scanMs;
        axisKnown_ = true;
        axisRejects_ = 0;
        ++segmentAxisUpdates_;
      } else {
        const float predicted = axisAt(wall_.scanMs);
        const float innovation = wrap180(measured - predicted);
        if (fabsf(innovation) <= AXIS_GATE_DEG) {
          const float dt = fmaxf(0.05f, (float)(int32_t)(wall_.scanMs - axisAtMs_) * 0.001f);
          axisDeg_ = predicted + AXIS_GAIN * innovation;
          driftDps_ = constrain(driftDps_ + DRIFT_GAIN * innovation / dt, -MAX_DRIFT_DPS, MAX_DRIFT_DPS);
          axisAtMs_ = wall_.scanMs;
          axisRejects_ = 0;
          ++segmentAxisUpdates_;
        } else if (++axisRejects_ >= AXIS_RESEED_REJECTS) {
          axisDeg_ = measured;
          axisAtMs_ = wall_.scanMs;
          axisRejects_ = 0;
          ++axisReseeds_;
        } else {
          ++wallRejected_;
        }
      }
    }
    float measuredLateral = 0.0f;
    bool haveLateral = false;
    const bool left = (wall_.flags & WALL_LEFT) != 0, right = (wall_.flags & WALL_RIGHT) != 0;
    if (left && right) {
      const float width = wall_.leftCm + wall_.rightCm;
      if (width >= WIDTH_MIN_CM && width <= WIDTH_MAX_CM) {
        const bool widthAgrees = !widthKnown_ || fabsf(width - widthCm_) <= WIDTH_GATE_CM;
        if (!widthKnown_) {
          widthCm_ = width;
          widthKnown_ = true;
        } else if (widthAgrees) {
          widthCm_ += WIDTH_GAIN * (width - widthCm_);
        }
        measuredLateral = 0.5f * (wall_.rightCm - wall_.leftCm);
        // 2026-11-19: a width off the known one means one side is not the hallway
        // wall here (a doorway or alcove reads farther, a post nearer). Halving the
        // two walls then put the robot up to half that recess off its real place,
        // and four such scans reseeded the estimate there: the centring then steered
        // toward the other wall. Of the two-wall middle and each wall alone (with the
        // known width), take the one nearest the current estimate; posts on both
        // sides still give the middle.
        if (!widthAgrees && lateralKnown(now)) {
          const float fromLeft = 0.5f * widthCm_ - wall_.leftCm;
          const float fromRight = wall_.rightCm - 0.5f * widthCm_;
          if (fabsf(fromLeft - lateralCm_) < fabsf(measuredLateral - lateralCm_)) measuredLateral = fromLeft;
          if (fabsf(fromRight - lateralCm_) < fabsf(measuredLateral - lateralCm_)) measuredLateral = fromRight;
        }
        haveLateral = true;
      }
    } else if (left && widthKnown_) {
      measuredLateral = 0.5f * widthCm_ - wall_.leftCm;
      haveLateral = true;
    } else if (right && widthKnown_) {
      measuredLateral = wall_.rightCm - 0.5f * widthCm_;
      haveLateral = true;
    }
    if (!haveLateral) {
      lateralAgreed_ = 0;
      return;
    }
    if (!lateralKnown(now)) {
      lateralCm_ = measuredLateral;
      lateralKnown_ = true;
      lateralRejects_ = 0;
      lateralAgreed_ = 0;
    } else if (fabsf(measuredLateral - lateralCm_) <= LATERAL_GATE_CM) {
      lateralCm_ += LATERAL_GAIN * (measuredLateral - lateralCm_);
      lateralRejects_ = 0;
      if (lateralAgreed_ < 255) ++lateralAgreed_;
    } else {
      lateralAgreed_ = 0;
      if (++lateralRejects_ >= LATERAL_RESEED_REJECTS) {
        lateralCm_ = measuredLateral;
        lateralRejects_ = 0;
      } else {
        return;  // a single odd scan neither moves nor refreshes the estimate
      }
    }
    lateralAtMs_ = now;
  }

  float speedRatio() const {
    const uint32_t base = (base1_ + base2_) / 2U;
    return probeBaseSpeed_ > 0 ? (float)base / (float)probeBaseSpeed_ : 1.0f;
  }
  float lookaheadSteps() const {
    return fmaxf(1.0f, 0.5f * (float)(base1_ + base2_) * PATH_LOOKAHEAD_S);
  }

  // FastAccelStepper reports ramp-generator speed, not wheel encoder data.
  // Without wall fusion, integrating forward travel * sin(yaw error) estimates
  // displacement from the segment's line, so a disturbed heading is followed by
  // a return to it. With fusion, the same travel carries the measured lateral
  // position between scans.
  void servicePathEstimate(uint32_t now) {
    if (now - lastPathMs_ < CONTROL_INTERVAL_MS) return;
    const uint32_t elapsedMs = now - lastPathMs_;
    lastPathMs_ = now;
    if (!m1_ || !m2_ || !headingReady(now) || elapsedMs > 60) {
      pathReady_ = false;
      return;
    }
    if (!pathReady_) {
      pathReady_ = true;
      return;
    }
    const float speed1 = fabsf((float)m1_->getCurrentSpeedInMilliHz(false)) * 0.001f;
    const float speed2 = fabsf((float)m2_->getCurrentSpeedInMilliHz(false)) * 0.001f;
    const float forwardSteps = 0.5f * (speed1 + speed2) * (elapsedMs * 0.001f);
    // Arduino's DEG_TO_RAD/RAD_TO_DEG are doubles: the conversions back to float are written out.
    crossTrackSteps_ += forwardSteps * sinf((float)((continuous_ - routeTarget_) * DEG_TO_RAD));
    const float limit = 0.5f * (float)(base1_ + base2_) * MAX_CROSS_TRACK_S;
    crossTrackSteps_ = constrain(crossTrackSteps_, -limit, limit);
    if (lateralKnown(now)) {
      const float axis = axisKnown_ ? axisAt(now) : routeTarget_;
      lateralCm_ += forwardSteps / STEPS_PER_CM * sinf((float)((continuous_ - axis) * DEG_TO_RAD));
    }
  }

  // Centring term with deadband and hysteresis, slewed so it is never a step.
  void serviceCentering(uint32_t now, float dt, float clearanceOffsetCm) {
    // A nudge, and the way back from it to the centre line, keep the nudge's bound (owner,
    // 2026-12-05: "just a little"); the stronger centring is for a near wall, not for that.
    if (clearanceOffsetCm != 0.0f) nudged_ = true;
    else if (!lateralKnown(now) || fabsf(lateralCm_) <= CENTER_STRONG_FROM_CM) nudged_ = false;
    float desired = 0.0f;
    if (lateralKnown(now)) {
      const float errorCm = lateralCm_ - clearanceOffsetCm;
      const float magnitude = fabsf(errorCm);
      if (!centerActive_ && magnitude > CENTER_ENGAGE_CM) centerActive_ = true;
      else if (centerActive_ && magnitude < CENTER_RELEASE_CM) centerActive_ = false;
      if (centerActive_) {
        const float excess = copysignf(fmaxf(magnitude - CENTER_DEADBAND_CM, 0.0f), errorCm);
        const float bound = nudged_ ? MAX_CLEARANCE_STEER_DEG : centerBoundDeg();
        desired = (float)constrain(-atanf(excess / CENTER_LOOKAHEAD_CM) * RAD_TO_DEG, -bound, bound);
      }
    } else {
      centerActive_ = false;
    }
    const float step = CENTER_SLEW_DEG_PER_S * dt;
    centerTargetDeg_ += constrain(desired - centerTargetDeg_, -step, step);
    if (nudged_) centerTargetDeg_ = constrain(centerTargetDeg_, -MAX_CLEARANCE_STEER_DEG, MAX_CLEARANCE_STEER_DEG);
  }

 public:
  // The centring bound for the present lateral estimate: MAX_CENTER_DEG near the
  // centre line, more the nearer a wall (2026-11-19), for a confirmed estimate only.
  float centerBoundDeg() const {
    const float magnitude = fabsf(lateralCm_);
    if (lateralAgreed_ < CENTER_STRONG_CONFIRMATIONS || magnitude <= CENTER_STRONG_FROM_CM)
      return MAX_CENTER_DEG;
    const float fraction = fminf(1.0f, (magnitude - CENTER_STRONG_FROM_CM) /
                                           (CENTER_STRONG_FULL_CM - CENTER_STRONG_FROM_CM));
    return MAX_CENTER_DEG + fraction * (MAX_CENTER_NEAR_WALL_DEG - MAX_CENTER_DEG);
  }
  uint8_t lateralAgreed() const { return lateralAgreed_; }

 private:

  void clearRateAverage(uint32_t now) {
    probeStartedMs_ = now;
    probeLastSequence_ = lastSequence_;
    rateSum_ = rateSumSquares_ = 0.0f;
    rateCount_ = 0;
  }

  void abortProbe(uint32_t now) {
    if (probeState_ != ProbeState::BASELINE && probeState_ != ProbeState::PULSE) return;
    if (probeState_ == ProbeState::PULSE && probeAttempts_ > 0) --probeAttempts_;
    probeState_ = ProbeState::WAITING;
    clearRateAverage(now);
  }

  bool setSpeed(FastAccelStepper* motor, uint32_t speed, uint32_t acceleration) {
    if (speed == 0 || motor->setSpeedInHz(speed) != 0) return false;
    motor->setAcceleration(acceleration);
    motor->applySpeedAcceleration();
    return true;
  }

  bool applySpeeds(uint32_t speed1, uint32_t speed2, uint32_t acceleration) {
    const auto running = [](FastAccelStepper* motor) {
      return (uint32_t)(fabsf((float)motor->getCurrentSpeedInMilliHz(false)) * 0.001f);
    };
    const uint32_t now1 = running(m1_), now2 = running(m2_), faster = max(speed1, speed2);
    const bool gathering = now1 < speed1 && now2 < speed2 && max(now1, now2) < faster - faster / 20U;
    const uint32_t hard = TILT_ACCELERATION;  // a copy: C++11 cannot take the constant's address
    const auto rate = [&](uint32_t now, uint32_t speed) -> uint32_t {
      // Tilted, a wheel slows harder. It never speeds up harder: that is where a stepper loses steps.
      if (now > speed) return tilt_ > 0.0f && acceleration < hard ? hard : acceleration;
      // While both gather speed, each in proportion to its own, so the steering acts from the first
      // steps. At one rate for both, GARBY drove about 9 cm straight on after every hold.
      return gathering ? (uint32_t)((uint64_t)acceleration * speed / faster) : acceleration;
    };
    if (speed1 != applied1_) {
      if (!setSpeed(m1_, speed1, rate(now1, speed1))) return false;
      applied1_ = speed1;
    }
    if (speed2 != applied2_) {
      if (!setSpeed(m2_, speed2, rate(now2, speed2))) return false;
      applied2_ = speed2;
    }
    return true;
  }

  // Slow motor 1 briefly while cruising. The change in gyro rate gives the
  // physical motor side and deg/s per fractional wheel-speed cut. Not needed
  // once a turn has proved the motor sides: the spin geometry gives the gain.
  void serviceProbe(uint32_t now, uint32_t acceleration) {
    if (probeState_ == ProbeState::READY || probeState_ == ProbeState::FAILED ||
        turnSideConfirmed_ ||
        !m1_->isRunning() || !m2_->isRunning() || !streamReady(now)) return;
    if (probeState_ == ProbeState::WAITING) {
      if (now - driveStartedMs_ < DRIVE_SETTLE_MS || now - probeStartedMs_ < 800 ||
          remaining_ < probeReserve_) return;
      probeState_ = ProbeState::BASELINE;
      clearRateAverage(now);
      return;
    }
    if (lastSequence_ != probeLastSequence_) {
      probeLastSequence_ = lastSequence_;
      // Ignore the first part of each window while motor speed and filter settle.
      const uint32_t settleMs = probeState_ == ProbeState::PULSE ? 150 : 100;
      if (now - probeStartedMs_ >= settleMs) {
        rateSum_ += filteredRate_;
        rateSumSquares_ += filteredRate_ * filteredRate_;
        ++rateCount_;
      }
    }
    if (probeState_ == ProbeState::BASELINE && now - probeStartedMs_ >= BASELINE_MS) {
      if (rateCount_ < 8) {
        probeState_ = ProbeState::WAITING;
        return;
      }
      baselineRate_ = rateSum_ / rateCount_;
      const float variance = fmaxf(0.0f, rateSumSquares_ / rateCount_ - baselineRate_ * baselineRate_);
      baselineStdErrorSq_ = variance / rateCount_;
      activeProbeCut_ = probeAttempts_ == 0 ? FIRST_PROBE_CUT : SECOND_PROBE_CUT;
      probeBaseSpeed_ = (base1_ + base2_) / 2U;
      const uint32_t probeSpeed = (uint32_t)lroundf(base1_ * (1.0f - activeProbeCut_));
      if (!setSpeed(m1_, probeSpeed, acceleration)) {
        probeState_ = ProbeState::FAILED;
        return;
      }
      applied1_ = probeSpeed;
      ++probeAttempts_;
      probeState_ = ProbeState::PULSE;
      clearRateAverage(now);
    } else if (probeState_ == ProbeState::PULSE && now - probeStartedMs_ >= PROBE_MS) {
      if (!setSpeed(m1_, base1_, acceleration)) {
        probeState_ = ProbeState::FAILED;
        return;
      }
      applied1_ = base1_;
      const float probeRate = rateCount_ ? rateSum_ / rateCount_ : 0.0f;
      const float variance = rateCount_ ? fmaxf(0.0f,
          rateSumSquares_ / rateCount_ - probeRate * probeRate) : 0.0f;
      const float standardError = rateCount_ ?
          sqrtf(baselineStdErrorSq_ + variance / rateCount_) : 1000.0f;
      const float response = probeRate - baselineRate_;
      const float measuredGain = fabsf(response) / activeProbeCut_;
      if (rateCount_ >= 8 &&
          fabsf(response) >= fmaxf(MIN_PROBE_RESPONSE_DPS, 4.0f * standardError) &&
          measuredGain >= 10.0f && measuredGain <= 500.0f) {
        // Slowing motor 1 made positive (left) yaw iff it is the left wheel.
        motor1PositiveYaw_ = response > 0.0f;
        if (!turnSideConfirmed_) motor1IsLeft_ = motor1PositiveYaw_;
        yawGain_ = measuredGain;
        trimDps_ = constrain(baselineRate_, -MAX_TRIM_CUT * measuredGain,
                             MAX_TRIM_CUT * measuredGain);
        probeState_ = ProbeState::READY;
        lastControlMs_ = now;
        Serial.printf("[HEADING] PROBE ok: hold ON, gain %.0f deg/s per cut, motor1 = %s wheel\n",
                      measuredGain, motor1PositiveYaw_ ? "left" : "right");
      } else {
        probeState_ = probeAttempts_ >= 2 ? ProbeState::FAILED : ProbeState::WAITING;
        probeStartedMs_ = now;
        if (probeState_ == ProbeState::FAILED)
          Serial.println("[HEADING] PROBE failed: straights run WITHOUT heading hold");
      }
    }
  }

  // Computes target1_/target2_. Returns false when no steering applies.
  bool serviceSteering(uint32_t now, float clearanceOffsetCm, uint8_t steeringAllow) {
    const bool probeReady = probeState_ == ProbeState::READY;
    if ((!probeReady && !turnSideConfirmed_) || !headingReady(now)) return false;
    if (now - lastControlMs_ < CONTROL_INTERVAL_MS) {
      target1_ = applied1_ ? applied1_ : base1_;
      target2_ = applied2_ ? applied2_ : base2_;
      return true;
    }
    const float dt = fminf((now - lastControlMs_) * 0.001f, 0.04f);
    lastControlMs_ = now;
    // Probe-measured gain, or the spin geometry: slowing one wheel by a fraction
    // c of base speed V turns the chassis at 0.5 * c * V / steps-per-degree.
    const float baseSpeed = 0.5f * (float)(base1_ + base2_);
    const float gain = probeReady ? fmaxf(yawGain_ * speedRatio(), 1.0f)
                                  : fmaxf(0.5f * baseSpeed / stepsPerDeg_, 1.0f);
    const bool motor1Positive = probeReady ? motor1PositiveYaw_ : motor1IsLeft_;

    // + cut steers RIGHT, - cut steers LEFT. Unsafe nearest-object clearance or a near edge on a
    // side vetoes it: the heading GARBY steers to may point toward that side no further than
    // parallel to the hallway, and with both sides vetoed it is parallel (owner, 2026-12-05
    // evening: "Maintain the posture of garby during the whole run"). Until then a command toward
    // a vetoed side was dropped, so GARBY kept the angle it had: on the 17:37 floor run 5 degrees
    // toward a wall for 6 s, 34 cm across the hallway. A veto never turns it past parallel the other way.
    const bool rightVetoed = (steeringAllow & ALLOW_RIGHT) == 0;
    const bool leftVetoed = (steeringAllow & ALLOW_LEFT) == 0;
    const auto permitted = [rightVetoed, leftVetoed](float offParallelDeg) {
      return (offParallelDeg < 0.0f && rightVetoed) || (offParallelDeg > 0.0f && leftVetoed) ? 0.0f : offParallelDeg;
    };
    float returnHeadingDeg = 0.0f;
    bool vetoed = false;
    if (lidarSteering()) {
      serviceCentering(now, dt, clearanceOffsetCm);
      vetoed = permitted(centerTargetDeg_) != centerTargetDeg_;
      centerTargetDeg_ = permitted(centerTargetDeg_);  // a released veto slews back like any command
    } else {
      // Lead predicts where the heading is going; the slow trim cancels steady
      // wheel mismatch without an on/off threshold that weaves on long runs.
      const float wanted = (float)constrain(-atanf(crossTrackSteps_ / lookaheadSteps()) * RAD_TO_DEG,
                                            -MAX_RETURN_HEADING_DEG, MAX_RETURN_HEADING_DEG);
      returnHeadingDeg = permitted(wanted);
      vetoed = returnHeadingDeg != wanted;
    }
    const float targetHeading = steeringTarget(now);
    const float errorDeg = constrain(continuous_ - targetHeading - returnHeadingDeg, -30.0f, 30.0f);
    const float predictedDeg = errorDeg + LOOKAHEAD_S * filteredRate_;
    const float rawCut = (HEADING_GAIN_PER_S * predictedDeg + trimDps_) / gain;
    if (clearanceOffsetCm == 0.0f && !vetoed &&
        (fabsf(rawCut) < MAX_SPEED_CUT || errorDeg * rawCut < 0.0f)) {
      trimDps_ += TRIM_GAIN_PER_S2 * errorDeg * dt;
      trimDps_ = constrain(trimDps_, -MAX_TRIM_CUT * gain, MAX_TRIM_CUT * gain);
    }
    tilt_ = (float)constrain((fabsf(errorDeg) - TILT_FROM_DEG) / (STRAIGHT_RESPIN_DEG - TILT_FROM_DEG), 0.0f, 1.0f);
    const float maxCut = MAX_SPEED_CUT + tilt_ * (TILT_SPEED_CUT - MAX_SPEED_CUT);
    const float targetCut = constrain((HEADING_GAIN_PER_S * predictedDeg + trimDps_) / gain, -maxCut, maxCut);
    // A turn already under way toward a vetoed side stops at once rather than at the slew.
    if (rightVetoed && appliedCut_ > fmaxf(targetCut, 0.0f)) appliedCut_ = fmaxf(targetCut, 0.0f);
    if (leftVetoed && appliedCut_ < fminf(targetCut, 0.0f)) appliedCut_ = fminf(targetCut, 0.0f);
    const bool harder = tilt_ > 0.0f && fabsf(targetCut) > fabsf(appliedCut_);
    const float change = harder ? TILT_CUT_CHANGE : MAX_CUT_CHANGE;
    appliedCut_ += constrain(targetCut - appliedCut_, -change, change);
    // At most one wheel slows at a time.
    const bool slowMotor1 = appliedCut_ > 0.0f ? !motor1Positive : motor1Positive;
    const float keep = 1.0f - fabsf(appliedCut_);
    const bool none = fabsf(appliedCut_) < 0.0001f;
    target1_ = none || !slowMotor1 ? base1_ : (uint32_t)lroundf(base1_ * keep);
    target2_ = none || slowMotor1 ? base2_ : (uint32_t)lroundf(base2_ * keep);
    return true;
  }
};
