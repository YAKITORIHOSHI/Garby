// Closed-loop navigation: the real executor firmware against a kinematic hallway.
//
// Covers the 2026-11-11 navigation review: MPU turns checked against the walls,
// gyro/LiDAR fusion for hallway centring, wall gaps, steering vetoes, the LiDAR
// caution zone, and the rule that the robot never moves without heading feedback.
// hallway_sim.h states what this model cannot show.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O1")
#endif
#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"
#include "tof_fixture.h"
#include "hallway_sim.h"

static FastAccelStepper wheelA, wheelB;
static hallway_sim::Plant plant;
static int failures = 0;
static void check(bool ok, const std::string& label) {
  if (ok) { std::printf("PASS %s\n", label.c_str()); return; }
  std::fprintf(stderr, "FAIL %s\n", label.c_str());
  failures++;
}

static void freshRobot() {
  tickHook = nullptr; backgroundHook = nullptr;
  fakeNow = 5000;
  operatorStopMarker = 0;
  operatorEmergencyLatched = operatorManualStartRequired = false;
  operatorSonarEnabled = false;  // obstacle sonar is covered by test_controller
  operatorRebootScheduled = false;
  wheelA = FastAccelStepper(); wheelB = FastAccelStepper();
  stepper1 = &wheelA; stepper2 = &wheelB;
  fullReset();
  garbyState = GarbyState::RUNNING;
  sonarHallwayRun = false;
  heading = HeadingControl();
  lidarSlowActive = false; lidarNormalGoCount = 0;
  uartRxBuffer = ""; ESP_Serial.rx.clear(); ESP_Serial.tx.clear();
  uartDiscardUntilNewline = uartCarriageReturnSeen = false;
  frontObstacleLatched = frontEmergencyActive = false;
  resetTofFixture();
  plant = hallway_sim::Plant();
  plant.attach(&wheelA, &wheelB, &ESP_Serial.rx);
  plant.backing = &backingActive;
  backgroundHook = []() { plant.tick(); };
}
static void settle(uint32_t ms) {
  for (uint32_t i = 0; i < ms; ++i) { delay(1); pollESP(); }
}
static bool sent(const char* text) { return ESP_Serial.tx.find(text) != std::string::npos; }
// Hallway direction in the executor's (gyro) frame, from the plant's truth.
static double axisInGyroFrame() { return plant.gyroDeg - plant.headingVsHallway(); }

static void checkTurnEndpointStop() {
  for (int dir : {1, -1}) {
    const std::string side = dir > 0 ? "left" : "right";
    freshRobot(); plant.walls = false;
    settle(400); beginRouteHeading(); heading.confirmTurnSides();
    // A normal stop leaves these pulses to run; an immediate stop cancels them.
    // The old default stub stopped instantly even on stopMove(), hiding run-out.
    wheelA.stopRunoutSteps = wheelB.stopRunoutSteps = 80;
    wheelA.normalStops = wheelB.normalStops = 0;
    wheelA.forcedStops = wheelB.forcedStops = 0;
    const float target = heading.heading() + dir * 90.0f;
    const SpinResult result = spinToward(target, HeadingControl::TURN_MAX_SPEED_HZ);
    std::printf("INFO %s target stop: target=%+.3f estimate=%+.3f chassis=%+.3f\n",
                side.c_str(), target, heading.turnHeadingNow(), plant.thetaDeg);
    check(result == SpinResult::REACHED, side + " 90 degree spin reaches its heading target");
    // This plant delivers gyro samples without S3 sample latency. Account for
    // the existing compensation when comparing its truth with the stop target.
    const double expectedChassis = target - heading.latestRate() * HeadingControl::S3_SAMPLE_LATENCY_S;
    check(std::fabs(heading.turnHeadingNow() - target) < 0.03f &&
          std::fabs(plant.thetaDeg - expectedChassis) < 0.03,
          side + " spin stops at the estimated target without early cutoff or normal-stop run-out");
    check(wheelA.forcedStops == 1 && wheelB.forcedStops == 1 &&
          wheelA.normalStops == 0 && wheelB.normalStops == 0,
          side + " endpoint aborts both wheel queues without requesting a decelerating stop");
    const long stopped1 = wheelA.getCurrentPosition(), stopped2 = wheelB.getCurrentPosition();
    settle(300);
    check(!wheelA.isRunning() && !wheelB.isRunning() &&
          wheelA.getCurrentPosition() == stopped1 && wheelB.getCurrentPosition() == stopped2 &&
          stopped1 != 0 && stopped2 != 0,
          side + " immediate stop preserves wheel coordinates and leaves no queued pulses");
    check(!operatorEmergencyLatched && !routeFaultLatched && !shouldStop,
          side + " successful turn stop does not latch an emergency or prevent the next route step");
  }

  freshRobot(); settle(400); beginRouteHeading(); heading.confirmTurnSides();
  wheelA.normalStops = wheelB.normalStops = 0;
  wheelA.forcedStops = wheelB.forcedStops = 0;
  bool obstacle = false;
  tickHook = [&]() {
    if (!obstacle && heading.turnHeadingNow() > 89.8f) {
      obstacle = true;
      processESPMessage("STOP:TURN");
    }
  };
  check(spinToward(90.0f, HeadingControl::TURN_MAX_SPEED_HZ) == SpinResult::HALTED && obstacle &&
        wheelA.normalStops > 0 && wheelB.normalStops > 0 &&
        wheelA.forcedStops == 0 && wheelB.forcedStops == 0 &&
        !wheelA.isRunning() && !wheelB.isRunning(),
        "an obstacle at the turn endpoint still takes the safety hold path, not successful completion");
  tickHook = nullptr;
}

static void checkTurns() {
  // Gyro reads 3% low (inside the MPU6050 tolerance): a gyro-only 90 becomes 92.8.
  freshRobot(); plant.gyroScale = 0.97; plant.walls = false;
  settle(400);
  check(beginRouteHeading(), "route frame anchors on a confirmed MPU stream");
  check(turnLeft(90) && std::fabs(plant.thetaDeg - 90.0 / 0.97) < 1.0 && sent("align=NO_WALLS"),
        "without walls a turn ends where the gyro says, scale error included, and says so");
  check(sent("[HEADING TURN cmd=+90.0 gyro=+") && sent("wall_before=") && sent("wall_after="),
        "each turn reports commanded angle, gyro-measured angle and the wall check");

  // Since 2026-11-19 evening the walls lead the end of the spin (TURN_LIDAR_WINDOW_DEG): the
  // spin itself stops square to them, and the still check after it has nothing left to fix.
  freshRobot(); plant.gyroScale = 0.97;
  settle(400); beginRouteHeading();
  check(turnLeft(90) && std::fabs(plant.thetaDeg - 90.0) < 1.2 && !sent("lidar=0 ") &&
        sent("lidar=") && (sent("align=OK") || sent("align=CORRECTED")),
        "the walls end a 90 degree turn square to the hallway despite a 3% gyro scale error");
  check(std::fabs(heading.routeTarget() - axisInGyroFrame()) < 1.0,
        "after alignment the route frame is the measured hallway direction");
  ESP_Serial.tx.clear();
  check(turnRight(90) && std::fabs(plant.thetaDeg) < 1.2,
        "the next turn starts from the aligned frame and lands on the hallway again");

  freshRobot(); settle(400); beginRouteHeading();
  check(turnRight(90) && std::fabs(plant.thetaDeg + 90.0) < 1.2 && sent("align=OK"),
        "an accurate gyro turn is confirmed by the walls without a correction spin");
  check(turnLeft(180) && std::fabs(plant.thetaDeg - 90.0) < 1.5,
        "a 180 degree turn is measured and wall-checked the same way");

  // The motor-side guess is wrong: the first spin backs off and swaps.
  freshRobot(); plant.motor1IsLeft = false; settle(400); beginRouteHeading();
  check(turnLeft(90) && std::fabs(plant.thetaDeg - 90.0) < 1.2 && !heading.motor1IsLeft() &&
        heading.turnSideConfirmed(),
        "a wrong motor-side guess is detected by the MPU, swapped, and the turn still lands");

  // The owner's floor turn (2026-11-18): about 100 degrees for a commanded 90, so
  // the gyro reads 10% low. The walls are then ~10 degrees off the gyro's target,
  // beyond the old 8-degree limit, and the turn used to stay 10 degrees off.
  freshRobot(); plant.gyroScale = 0.90;
  settle(400); beginRouteHeading();
  check(turnLeft(90) && std::fabs(plant.thetaDeg - 90.0) < 1.2 && !sent("lidar=0 ") &&
        sent("spins=1 "),
        "a gyro 10% off (100 for a commanded 90) still ends square to the hallway walls, in one spin");
  {
    const size_t at = ESP_Serial.tx.find("[HEADING TURN");
    std::printf("INFO %s\n", at == std::string::npos ? "no turn report"
                : ESP_Serial.tx.substr(at, ESP_Serial.tx.find(']', at) - at + 1).c_str());
  }
  ESP_Serial.tx.clear();
  check(turnLeft(90) && std::fabs(plant.thetaDeg - 180.0) < 1.2,
        "the next long turn is squared from the corrected frame as well");

  // Walls far off the commanded direction are not this hallway: no correction.
  freshRobot(); settle(400); beginRouteHeading();
  plant.wallHeadingErrorDeg = 18.0;  // the only line in view is 18 degrees off the hallway
  check(turnLeft(90) && std::fabs(plant.thetaDeg - 90.0) < 1.0 && sent("align=INCONSISTENT"),
        "walls more than the correction limit from the commanded heading are not followed");
}

static void checkNoHeadingNoMotion() {
  freshRobot(); plant.streamMpu = false; settle(400);
  const long before1 = wheelA.getCurrentPosition(), before2 = wheelB.getCurrentPosition();
  check(!beginRouteHeading() && sent("[HEADING ROUTE:NO_MPU"),
        "a route does not start without the MPU heading stream");
  check(wheelA.getCurrentPosition() == before1 && wheelB.getCurrentPosition() == before2,
        "refusing the route moves no wheel");

  freshRobot(); settle(400); beginRouteHeading();
  plant.streamMpu = false; settle(300);
  const uint32_t started = fakeNow;
  const long turn1 = wheelA.getCurrentPosition(), turn2 = wheelB.getCurrentPosition();
  check(!turnLeft(90) && fakeNow - started >= HeadingControl::HEADING_RECOVERY_MS &&
        sent("[HEADING LOST fault]"),
        "a turn without heading data holds, then fails the route instead of turning by step count");
  check(wheelA.getCurrentPosition() == turn1 && wheelB.getCurrentPosition() == turn2,
        "no wheel step is commanded while the heading is missing");

  freshRobot(); settle(400); beginRouteHeading();
  plant.streamMpu = false; settle(300);
  const uint32_t outage = fakeNow;
  tickHook = [&]() { if (fakeNow - outage >= 2500) plant.streamMpu = true; };
  check(turnLeft(90) && std::fabs(plant.thetaDeg - 90.0) < 1.2 && sent("[HEADING LOST recovered]"),
        "a turn waits out a short heading outage and then completes by MPU");
  tickHook = nullptr;

  // Mid-straight outage: brake, wait, re-confirm the path, finish the same distance.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  bool cut = false, stoppedDuringOutage = false; uint32_t cutAt = 0;
  tickHook = [&]() {
    if (!cut && plant.xCm > 150) { cut = true; cutAt = fakeNow; plant.streamMpu = false; }
    if (cut && fakeNow - cutAt > 600 && fakeNow - cutAt < 1900 &&
        !wheelA.isRunning() && !wheelB.isRunning()) stoppedDuringOutage = true;
    if (cut && fakeNow - cutAt >= 2000) plant.streamMpu = true;
  };
  const long start1 = wheelA.getCurrentPosition(), start2 = wheelB.getCurrentPosition();
  check(safeMoveDistance(40000, false, true) && stoppedDuringOutage,
        "losing the heading stream mid-straight brakes the robot until it returns");
  check(std::labs((wheelA.getCurrentPosition() - start1) + (wheelB.getCurrentPosition() - start2) - 80000) <= 1,
        "after the outage the straight completes its commanded mean distance (to the half step)");
  tickHook = nullptr;

  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  cut = false;
  tickHook = [&]() { if (!cut && plant.xCm > 150) { cut = true; plant.streamMpu = false; } };
  check(!safeMoveDistance(40000, false, true) && !wheelA.isRunning() && !wheelB.isRunning() &&
        plant.xCm < 400.0,
        "a heading stream that stays lost ends the straight stopped, as a route failure");
  tickHook = nullptr;
}

struct StraightResult { bool ok; double endY, endHeading, maxY; };
static StraightResult drive(int32_t steps, bool centering) {
  heading.confirmTurnSides();  // a turn has already proved the motor sides
  settle(400);
  beginRouteHeading();
  const bool ok = safeMoveDistance(steps, false, centering);
  return {ok, plant.yCm, plant.headingVsHallway(), plant.maxAbsY};
}

static void checkCentering() {
  // The reported failure: starts 3 degrees off the hallway, gyro drifting, wheels unequal.
  const auto disturbed = []() {
    freshRobot();
    plant.thetaDeg = 3.0; plant.gyroDeg = 0.0; plant.yCm = 0.0;
    plant.gyroBiasDps = 0.05; plant.leftWheelScale = 1.004;
  };
  disturbed();
  StraightResult gyroOnly = drive(120000, false);
  check(gyroOnly.ok && std::fabs(gyroOnly.endY) > 60.0,
        "ROOT CAUSE reproduced: gyro-only heading hold from a 3 degree start error drifts over 60 cm in 15 m");
  std::printf("INFO gyro-only: end y %+.1f cm, heading vs hallway %+.2f deg\n", gyroOnly.endY, gyroOnly.endHeading);

  disturbed();
  StraightResult fused = drive(120000, true);
  check(fused.ok && std::fabs(fused.endY) < 5.0 && std::fabs(fused.endHeading) < 1.5,
        "with wall fusion the same run ends within 5 cm of centre and 1.5 degrees of the hallway");
  check(fused.maxY < 20.0, "the fused run never strays 20 cm from centre on the way");
  check(std::labs(wheelA.getCurrentPosition() + wheelB.getCurrentPosition() - 240000) <= 1 &&
        std::labs(wheelA.getCurrentPosition() - wheelB.getCurrentPosition()) > 50,
        "the steered straight keeps its wheel differential and ends on its mean distance (to the half step)");
  check(std::fabs(heading.routeTarget() - axisInGyroFrame()) < 1.0 && sent("realign="),
        "the straight hands the measured hallway direction to the route frame for the next turn");
  std::printf("INFO fused: end y %+.1f cm, heading %+.2f deg, max |y| %.1f cm, drift estimate %+.3f dps\n",
              fused.endY, fused.endHeading, fused.maxY, heading.driftDps());

  // Starts well off centre but parallel: bounded, hysteretic centring.
  freshRobot(); plant.yCm = 30.0; plant.maxAbsY = 30.0;
  double minHeading = 0.0;
  tickHook = [&]() { minHeading = std::min(minHeading, plant.headingVsHallway()); };
  StraightResult offset = drive(120000, true);
  tickHook = nullptr;
  check(offset.ok && std::fabs(offset.endY) < 5.0 && offset.maxY <= 31.0,
        "a 30 cm lateral offset is steered back to centre without overshooting the far side");
  check(minHeading > -(HeadingControl::MAX_CENTER_NEAR_WALL_DEG + 1.5),
        "the centring heading never exceeds its bound");

  for (const double initial : {-35.0, 35.0}) {
    freshRobot(); plant.yCm = initial; plant.maxAbsY = std::fabs(initial);
    double largest = 0;
    tickHook = [&]() { largest = std::max(largest, (double)std::fabs(heading.centerTargetDeg())); };
    StraightResult near = drive(120000, true);
    tickHook = nullptr;
    check(near.ok && std::fabs(near.endY) < 5 && near.maxY < 36 && largest > 5 && largest <= 15.01,
          "a near-wall offset on either side receives stronger centring and converges without crossing the opposite wall");
  }

  // Inside the deadband nothing is asked of the wheels.
  freshRobot(); plant.yCm = 1.5; plant.distanceNoiseCm = 0.3; plant.headingNoiseDeg = 0.1;
  double maxCenter = 0.0;
  tickHook = [&]() { maxCenter = std::max(maxCenter, (double)std::fabs(heading.centerTargetDeg())); };
  StraightResult centred = drive(60000, true);
  tickHook = nullptr;
  check(centred.ok && maxCenter == 0.0 && std::fabs(centred.endY) < 4.0,
        "a robot already centred gets no centring command at all");

  // A wheel-ramp endpoint that stops early must continue to the same absolute
  // mean travel. The original exit returned false and faulted this route.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  bool early = false;
  tickHook = [&]() {
    if (!early && wheelA.target < 1000000000 && wheelA.target > wheelA.getCurrentPosition() &&
        wheelA.getCurrentPosition() > 17000) {
      early = true;
      wheelA.running = wheelB.running = false;
    }
  };
  check(safeMoveDistance(20000, false, true) && early &&
        std::labs(wheelA.getCurrentPosition() + wheelB.getCurrentPosition() - 40000) <= 1 &&
        sent("restarts=1]"),
        "an early final-ramp stop resumes only the missing mean travel instead of faulting the straight");
  tickHook = nullptr;

  freshRobot(); settle(400); beginRouteHeading();
  early = false;
  tickHook = [&]() {
    if (!early && wheelA.getCurrentPosition() > 30) {
      early = true;
      wheelA.running = wheelB.running = false;
    }
  };
  check(safeMoveDistance(100, true, false) && early &&
        wheelA.getCurrentPosition() == 100 && wheelB.getCurrentPosition() == 100,
        "an early short-move stop continues to its original two wheel targets");
  tickHook = nullptr;

  // Forward route travel must not be undone by the stop-short recovery. A
  // stopped wheel already past its target faults in place instead of reversing.
  freshRobot(); settle(400); beginRouteHeading();
  bool overshot = false, reversedAfterOvershoot = false;
  tickHook = [&]() {
    if (!overshot && wheelA.getCurrentPosition() > 30) {
      overshot = true;
      wheelA.position = wheelB.position = 110;
      wheelA.running = wheelB.running = false;
    } else if (overshot &&
               (wheelA.getCurrentPosition() < 110 || wheelB.getCurrentPosition() < 110)) {
      reversedAfterOvershoot = true;
    }
  };
  check(!safeMoveDistance(100, true, false) && overshot && !reversedAfterOvershoot &&
        wheelA.getCurrentPosition() == 110 && wheelB.getCurrentPosition() == 110,
        "a forward plain move stopped past its targets faults without reversing to recover them");
  tickHook = nullptr;

  // Wall gaps: open doors on both sides for 4 m. The gyro carries the hallway axis.
  freshRobot(); plant.gyroBiasDps = 0.05; plant.leftWheelScale = 1.004;
  plant.leftGaps = {{300.0, 700.0}}; plant.rightGaps = {{300.0, 700.0}};
  StraightResult gap = drive(120000, true);
  check(gap.ok && gap.maxY < 15.0 && std::fabs(gap.endY) < 6.0,
        "a 4 m stretch with no walls is crossed on the gyro and re-centred afterwards");

  // One side open (the measured open door): the other wall and the known width centre it.
  freshRobot(); plant.yCm = 15.0; plant.rightGaps = {{150.0, 1200.0}};
  StraightResult oneWall = drive(120000, true);
  check(oneWall.ok && std::fabs(oneWall.endY) < 6.0,
        "with one wall missing the remaining wall and the learned width keep centring");

  // No walls at all: plain gyro heading hold, never a fault.
  freshRobot(); plant.walls = false;
  StraightResult open = drive(60000, true);
  check(open.ok && !heading.axisKnown() && std::fabs(open.endY) < 3.0,
        "missing walls remove centring evidence, not the MPU heading hold");

  // A door leaf or clutter: wall headings that jump are gated, not followed.
  freshRobot();
  uint32_t jumps = 0;
  tickHook = [&]() {
    // 0.7 s of scans 9 degrees off the real walls, then normal again
    plant.wallHeadingErrorDeg = (plant.xCm > 300.0 && plant.xCm < 350.0) ? 9.0 : 0.0;
    if (plant.wallHeadingErrorDeg != 0.0) ++jumps;
  };
  StraightResult clutter = drive(80000, true);
  tickHook = nullptr;
  check(clutter.ok && jumps > 0 && clutter.maxY < 8.0 && heading.axisReseeds() == 0,
        "a short run of wall headings 9 degrees off is rejected by the gate");
}

static void checkStraightLifecycle() {
  // Long straights are bracketed for the bridge; short and adjustment moves are not steered.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading(); ESP_Serial.tx.clear();
  check(safeMoveDistance(20000, false, true), "a long straight completes for the notice check");
  const size_t start = ESP_Serial.tx.find("[HEADING:START:");
  check(start != std::string::npos && ESP_Serial.tx.rfind("[HEADING:END]") != std::string::npos &&
        ESP_Serial.tx.rfind("[HEADING:END]") > start && sent("[HEADING STRAIGHT steps=20000"),
        "a long straight sends START with its route error, END, and its straight report");
  ESP_Serial.tx.clear();
  const long a0 = wheelA.getCurrentPosition(), b0 = wheelB.getCurrentPosition();
  check(safeMoveDistance(100, true, false) && !sent("[HEADING:START") &&
        wheelA.getCurrentPosition() - a0 == 100 && wheelB.getCurrentPosition() - b0 == 100,
        "an adjustment move is one plain ramp: no heading segment, both wheels the same distance");
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading(); ESP_Serial.tx.clear();
  wheelB.rejectNext = true;
  check(!safeMoveDistance(20000, false, true) && sent("[HEADING:START:") &&
        ESP_Serial.tx.rfind("[HEADING:END]") > ESP_Serial.tx.find("[HEADING:START:") &&
        !wheelA.isRunning() && !wheelB.isRunning(),
        "a rejected wheel command stops both wheels and still ends the heading segment");

  // A path STOP in the middle of a straight halts it; fresh GO finishes the same distance.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  bool stopped = false, halted = false; uint32_t stopAt = 0;
  tickHook = [&]() {
    if (!stopped && plant.xCm > 100.0) {
      stopped = true; stopAt = fakeNow; plant.sendGo = false; ESP_Serial.rx += "STOP\n";
    }
    if (stopped && fakeNow - stopAt > 900 && fakeNow - stopAt < 1500 &&
        !wheelA.isRunning() && !wheelB.isRunning()) halted = true;
    if (stopped && fakeNow - stopAt >= 1500) plant.sendGo = true;
  };
  check(safeMoveDistance(40000, false, true) && stopped && halted &&
        std::labs(wheelA.getCurrentPosition() + wheelB.getCurrentPosition() - 80000) <= 1,
        "a path STOP mid-straight halts the robot; after fresh GO it finishes the remaining distance (to the half step)");
  tickHook = nullptr;

  // Routine steering does not write the USB console every control tick.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading(); plant.yCm = 20.0;
  Serial.tx.clear();
  check(safeMoveDistance(120000, false, true) && Serial.tx.size() < 1500,
        "a 15 m steered straight writes only its summary to the USB console");

  // A stalled wheel inside an MPU turn.
  freshRobot(); settle(400); beginRouteHeading(); wheelB.frozen = true;
  check(!turnLeft(90) && routeFaultLatched && !wheelA.isRunning() && !wheelB.isRunning(),
        "a stalled wheel during an MPU turn stops both wheels and faults the route");

  // A reset that lands during the wall check ends the turn as not completed.
  freshRobot(); settle(400); beginRouteHeading();
  bool resetSent = false;
  tickHook = [&]() {
    if (!resetSent && std::fabs(plant.thetaDeg - 90.0) < 1.5 && !wheelA.isRunning() && !wheelB.isRunning()) {
      resetSent = true; resetQueued = true;
    }
  };
  check(!turnLeft(90) && resetSent, "a reset during the post-turn wall check reports the turn as not completed");
  tickHook = nullptr;
}

// Turned by a push or a slipping wheel while it drives (owner, 2026-12-24: "This is vital, depending on
// tilt of garby on halway adjust its nudge intensity so that it can recover back to center"). The
// steering grew only up to 9 degrees off, so a 35-degree push took GARBY 28 cm toward the wall and a
// 45-degree one 43. Now it grows with the tilt, and past 20 degrees GARBY stops and turns back in
// place. The wheels follow their commands at their set acceleration, on the floor's 147 steps/cm.
struct Push { bool ok = false, respun = false; double side = 0.0, cut = 0.0; int swings = 0; };
static Push pushedWhileDriving(double degrees, uint32_t seed) {
  freshRobot();
  plant.stepsPerCm = 147.0;
  plant.seed(seed);
  wheelA.ramp = wheelB.ramp = true;
  heading.confirmTurnSides(); settle(400); beginRouteHeading();
  Push push;
  double given = 0.0;
  uint32_t last = fakeNow, steadySince = 0;
  int lastSign = 0;
  tickHook = [&]() {
    const double ms = fakeNow - last; last = fakeNow;
    if (plant.xCm < 200.0) return;
    if (std::fabs(given) < std::fabs(degrees)) {  // 200 ms, which the gyro sees
      const double step = std::copysign(std::min(std::fabs(degrees) - std::fabs(given), std::fabs(degrees) * ms / 200.0), degrees);
      given += step; plant.thetaDeg += step; plant.gyroDeg += step;
      return;
    }
    const double h = plant.headingVsHallway();
    push.side = std::max(push.side, std::fabs(plant.yCm));
    push.cut = std::max(push.cut, (double)std::fabs(heading.appliedCut()));
    const int sign = h > 1.5 ? 1 : h < -1.5 ? -1 : 0;
    if (sign && sign != lastSign) { push.swings += lastSign != 0; lastSign = sign; }
    if (std::fabs(h) >= 2.0 || std::fabs(plant.yCm) >= 5.0) steadySince = 0;
    else if (!steadySince) steadySince = fakeNow;
  };
  push.ok = safeMoveDistance(10 * 14700, false, true) && steadySince && fakeNow - steadySince > 1000;
  tickHook = nullptr;
  push.respun = sent("[HEADING STRAIGHT respin");
  return push;
}
static void checkPushedWhileDriving() {
  struct Case { double degrees, side; bool respun; };
  double cut5 = 0.0, cut15 = 0.0;
  for (const Case& c : {Case{5.0, 5.0, false}, Case{15.0, 8.5, false}, Case{25.0, 6.0, true}, Case{35.0, 8.0, true}, Case{45.0, 10.0, true}}) {
    double side = 0.0;
    bool ok = true;
    int swings = 0;
    for (uint32_t seed : {12345u, 777u, 4242u}) for (double way : {1.0, -1.0}) {
      const Push push = pushedWhileDriving(way * c.degrees, seed);
      ok = ok && push.ok && push.respun == c.respun;
      side = std::max(side, push.side);
      swings = std::max(swings, push.swings);
      if (c.degrees == 5.0) cut5 = std::max(cut5, push.cut);
      if (c.degrees == 15.0) cut15 = std::max(cut15, push.cut);
    }
    char label[200];
    std::snprintf(label, sizeof(label), "pushed %.0f degrees round at full speed, GARBY recovers to the centre line%s, "
                  "%.1f cm off it at most (%d swing(s))", c.degrees, c.respun ? " after turning back in place" : "", side, swings);
    check(ok && side <= c.side && swings <= 2, label);
  }
  char label[160];
  std::snprintf(label, sizeof(label), "the steering back grows with the tilt: a %.2f cut from 5 degrees, %.2f from 15", cut5, cut15);
  check(cut5 <= HeadingControl::MAX_SPEED_CUT + 0.01 && cut15 >= 0.4, label);
}

// The steering gives each wheel its own acceleration. The ramp that ends the straight must brake both
// alike: pushed round just before it, one wheel kept 8500 steps/s2 and GARBY swerved while stopping.
static void checkFinalRampBrakesBothAlike() {
  bool ok = true, seen = false, alike = true;
  for (double way : {1.0, -1.0}) {
    freshRobot();
    plant.stepsPerCm = 147.0;
    wheelA.ramp = wheelB.ramp = true;
    heading.confirmTurnSides(); settle(400); beginRouteHeading();
    const long goal = wheelA.position + wheelB.position + 2L * 3 * 14700;
    double given = 0.0;
    uint32_t last = fakeNow;
    tickHook = [&]() {
      const double ms = fakeNow - last; last = fakeNow;
      if ((goal - wheelA.position - wheelB.position) / 2 < FINISH_STEPS + 1600 && given < 15.0) {
        const double step = std::min(15.0 - given, 15.0 * ms / 100.0);
        given += step; plant.thetaDeg += way * step; plant.gyroDeg += way * step;
      }
      if (wheelA.running && wheelB.running && wheelA.target < 1000000000 && wheelB.target < 1000000000) {
        seen = true;
        alike = alike && wheelA.acceleration == ACCELERATION && wheelB.acceleration == ACCELERATION;
      }
    };
    ok = safeMoveDistance(3 * 14700, false, true) && ok;
    tickHook = nullptr;
  }
  check(ok && seen && alike, "pushed round just before the end, the last ramp still brakes both wheels alike");
}

// Setting off while tilted, as after every hold: both wheels gathered speed at one rate, so the slowed
// one kept pace with the other and GARBY drove about 9 cm on before it began to turn (2026-12-24).
static void checkSteersFromTheFirstSteps() {
  freshRobot();
  plant.stepsPerCm = 147.0;
  wheelA.ramp = wheelB.ramp = true;
  heading.confirmTurnSides(); settle(400); beginRouteHeading();
  plant.thetaDeg += 12.0; plant.gyroDeg += 12.0;  // left: the left wheel is to run faster
  double after = NAN, worst = 0.0;
  tickHook = [&]() {
    worst = std::max(worst, plant.headingVsHallway());
    if (std::isnan(after) && plant.xCm >= 10.0) after = plant.headingVsHallway();
  };
  const bool ok = safeMoveDistance(3 * 14700, false, true);
  tickHook = nullptr;
  char label[200];
  std::snprintf(label, sizeof(label), "setting off 12 degrees left of the hallway, GARBY has turned back to %.1f after 10 cm, "
                "never more than %.1f off", after, worst);
  check(ok && after < 9.5 && worst < 12.5, label);
}

// Turned 45 degrees right by hand while held (owner, 2026-12-05: "we tried to intentionally
// tilt garby at 45-degrees right to test its nudge but it does not actually nudging"). The
// gyro sees the turn. GARBY turns back in place before driving on, instead of crossing the
// hallway on the cruise's gentle steering.
static void checkTiltedWhileHeld() {
  freshRobot(); plant.walls = false; heading.confirmTurnSides(); settle(400); beginRouteHeading();
  bool stopped = false, released = false;
  uint32_t stopAt = 0;
  double yAtRelease = 0.0, maxSideways = 0.0, tilted = 0.0;
  tickHook = [&]() {
    if (!stopped && plant.xCm > 100.0) {
      stopped = true; stopAt = fakeNow; plant.sendGo = false; ESP_Serial.rx += "STOP\n";
    }
    if (stopped && fakeNow - stopAt > 1000) {  // 45 degrees in 1 s
      const double want = -45.0 * std::min(1.0, (fakeNow - stopAt - 1000) / 1000.0);
      plant.thetaDeg += want - tilted; plant.gyroDeg += (want - tilted) * plant.gyroScale;
      tilted = want;
    }
    if (stopped && !released && fakeNow - stopAt >= 3000) {
      released = true; plant.sendGo = true; yAtRelease = plant.yCm;
    }
    if (released) maxSideways = std::max(maxSideways, std::fabs(plant.yCm - yAtRelease));
  };
  const bool ok = safeMoveDistance(40000, false, true);
  tickHook = nullptr;
  std::printf("INFO tilted 45 degrees while held: %.1f cm sideways after the release, heading %+.2f deg at the end\n",
              maxSideways, plant.headingVsHallway());
  check(ok && released && sent("[HEADING STRAIGHT respin") && maxSideways < 5.0 &&
        std::fabs(plant.headingVsHallway()) < 3.0,
        "tilted 45 degrees while held, GARBY turns back in place and drives on less than 5 cm off its line");
}

// Reverse to start turns around on the spot (owner, 2026-12-05: "return on start ... was
// working before but not anymore"; that run's turn-around logged align=INCONSISTENT and drove
// back 10-15 degrees off the hallway). The floor's gyro reads about 10 % more turn than the
// walls (100.3 gyro degrees for a 91.5-degree turn that day): the walls square the turn-around.
static void checkTurnAroundSquaredByWalls() {
  freshRobot(); plant.gyroScale = 1.096; heading.confirmTurnSides(); settle(400); beginRouteHeading();
  settle(1500);  // wall scans
  const bool ok = spinToRouteHeading(heading.routeTarget() + 180.0f, true);
  const size_t turn = ESP_Serial.tx.rfind("[HEADING TURN cmd=");
  const std::string line = turn == std::string::npos ? "" : ESP_Serial.tx.substr(turn, ESP_Serial.tx.find(']', turn) - turn + 1);
  std::printf("INFO turn-around, the gyro 9.6 %% high: %s; chassis %+.1f deg (square: 180)\n", line.c_str(),
              plant.thetaDeg);
  check(ok && std::fabs(hallway_sim::Plant::wrap(plant.thetaDeg - 180.0)) < 2.0 &&
        line.find("align=INCONSISTENT") == std::string::npos,
        "the walls square a 180-degree turn-around although the gyro reads 9.6 % high");
  // A 90-degree turn still accepts at most 15 degrees from the walls.
  check(HeadingControl::turnAlignLimitDeg(90.0f) == HeadingControl::TURN_ALIGN_MAX_CORRECTION_DEG &&
        HeadingControl::turnAlignLimitDeg(-180.0f) > 25.0f,
        "the walls may move a 90-degree turn 15 degrees, a turn-around 25");
}

static void checkVetoAndSlow() {
  // Robot right of centre must steer LEFT; the bridge permits only RIGHT. A vetoed side stops
  // steering toward it past parallel to the hallway (2026-12-05; until then any cut toward it).
  freshRobot(); plant.yCm = -20.0; plant.allow = HeadingControl::ALLOW_RIGHT;
  double leftmost = 0.0;
  tickHook = [&]() { leftmost = std::max(leftmost, plant.headingVsHallway()); };
  StraightResult vetoed = drive(40000, true);
  tickHook = nullptr;
  check(vetoed.ok && leftmost < 0.5 && vetoed.endY < -15.0,
        "nearest-object clearance on the left vetoes steering toward it past parallel");
  // Permitted, it steers back to the centre line. Turning back to parallel there is allowed
  // although the right is vetoed: until 2026-12-05 it could not, and drove on across the
  // hallway (y +20.7 cm and 5.8 degrees toward the left wall at the end).
  freshRobot(); plant.yCm = -20.0; plant.allow = HeadingControl::ALLOW_LEFT;
  double rightmost = 0.0;
  tickHook = [&]() { rightmost = std::min(rightmost, plant.headingVsHallway()); };
  StraightResult allowed = drive(40000, true);
  tickHook = nullptr;
  check(allowed.ok && allowed.endY > -10.0 && allowed.endY < 10.0 && std::fabs(allowed.endHeading) < 2.0 &&
        rightmost > -0.5,
        "the same correction runs when that side is permitted, straightens at the centre line and never "
        "steers past parallel toward the vetoed side");
  // No permission bits: GARBY holds parallel to the hallway and the centring does not move it
  // (owner, 2026-12-05 evening: "Maintain the posture of garby during the whole run"). Until then
  // the wheels were never steered, and the heading drifted with whatever turned it.
  freshRobot(); plant.yCm = -20.0; plant.allow = 0; plant.leftWheelScale = 1.004;
  double steepest = 0.0;
  tickHook = [&]() { steepest = std::max(steepest, std::fabs(plant.headingVsHallway())); };
  StraightResult none = drive(40000, true);
  tickHook = nullptr;
  std::printf("INFO no permission bits, wheels 0.4 %% unequal: steepest %.2f deg, end y %+.1f cm\n", steepest, none.endY);
  check(none.ok && steepest < 1.0 && none.endY < -17.0 && none.endY > -23.0,
        "with no permission bits GARBY runs parallel to the hallway and moves toward neither side");

  // LiDAR caution zone.
  freshRobot();
  bool sawCaution = false, sawFullAgain = false, sawFullFirst = false;
  tickHook = [&]() {
    const uint32_t top = std::max(wheelA.speed, wheelB.speed);
    plant.slowZone = plant.xCm > 150.0 && plant.xCm < 350.0;
    if (plant.xCm > 50.0 && plant.xCm < 140.0 && top == MAX_SPEED) sawFullFirst = true;
    if (plant.xCm > 220.0 && plant.xCm < 340.0 && top == CAUTION_SPEED) sawCaution = true;
    if (plant.xCm > 500.0 && plant.xCm < 600.0 && top == MAX_SPEED) sawFullAgain = true;
  };
  StraightResult slow = drive(80000, true);
  tickHook = nullptr;
  check(slow.ok && sawFullFirst && sawCaution && sawFullAgain,
        "GO:SLOW drops the straight to caution speed and plain GO restores full speed");
}

// Pointed at the far wall with the near side vetoed (owner, 2026-12-05: "the turn was too
// aggressive to the point that it actual turn going to the wall"). At 15:16:43 GARBY turned 20
// degrees toward the left wall beside a person on the right; the veto on the right then kept it
// from turning back (y +7 -> +22 cm in 3 s). A vetoed side now stops steering toward it only past
// parallel to the hallway: turning back to parallel is allowed. Both vetoed: back to parallel and no
// further (2026-12-05 evening: until then no steering at all, and at 17:37:43-17:37:55 GARBY ran 5
// degrees toward a wall for 12 s with a door leaf on one side and a bin on the other).
static void checkVetoedSideStraightens() {
  freshRobot(); plant.thetaDeg = 10.0; plant.gyroDeg = 0.0; plant.allow = HeadingControl::ALLOW_LEFT;
  double rightmost = 0.0;
  tickHook = [&]() { rightmost = std::min(rightmost, plant.headingVsHallway()); };
  StraightResult r = drive(40000, true);
  tickHook = nullptr;
  std::printf("INFO 10 degrees toward the left wall, right vetoed: heading %+.2f deg at the end, max y %.1f cm, "
              "rightmost %+.2f deg\n", r.endHeading, r.maxY, rightmost);
  check(r.ok && std::fabs(r.endHeading) < 1.0 && r.maxY < 15.0,
        "aimed 10 degrees at the far wall with the near side vetoed, GARBY turns back to parallel");
  check(rightmost > -1.0, "and never turns past parallel toward the vetoed side");
  freshRobot(); plant.thetaDeg = 10.0; plant.gyroDeg = 0.0; plant.allow = 0;
  double rightmostBoth = 0.0;
  tickHook = [&]() { rightmostBoth = std::min(rightmostBoth, plant.headingVsHallway()); };
  StraightResult both = drive(40000, true);
  tickHook = nullptr;
  std::printf("INFO 10 degrees toward the left wall, both sides vetoed: heading %+.2f deg at the end, max y %.1f cm, "
              "rightmost %+.2f deg\n", both.endHeading, both.maxY, rightmostBoth);
  check(both.ok && std::fabs(both.endHeading) < 1.0 && both.maxY < 15.0 && rightmostBoth > -1.0,
        "both sides vetoed: GARBY turns back to parallel and no further");
}

// The start of a long hallway run (owner, 2026-11-19 evening: "let's use the nudge to make it
// center of the hallway"). No stand-still sidesteps any more: the run checks it is lined up
// with its hallway, standing still, and the straight's own wall centring does the rest while
// it drives. Until then centerBeforeLongRun() sidestepped onto the centre line first.
static long wheelSum() { return wheelA.getCurrentPosition() + wheelB.getCurrentPosition(); }
static void checkHallwayStart() {
  const auto afterTurn = [](double lateralCm, double headingDeg) {
    freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
    plant.yCm = lateralCm; plant.maxAbsY = std::fabs(lateralCm); plant.thetaDeg = headingDeg;
  };
  // Owner, 2026-11-21: "Adjust itself to make sure garby was straight on its pathway regardless
  // if it was centered as long as it was straight. Nudge itself on the run to make it centered,
  // make use of lidars map reading". 22 cm off centre and 3 degrees off the hallway axis: it
  // turns in place onto the axis the walls give, and does not move sideways.
  afterTurn(22.0, 3.0);
  long a0 = wheelA.getCurrentPosition(), b0 = wheelB.getCurrentPosition();
  bool ok = checkHallwayBeforeLongRun();
  const long da = wheelA.getCurrentPosition() - a0, db = wheelB.getCurrentPosition() - b0;
  std::printf("INFO straightened from 3 deg: heading vs hallway %+.2f deg, y %+.1f cm\n",
              plant.thetaDeg, plant.yCm);
  check(ok && std::fabs(plant.thetaDeg) <= 1.0 && std::fabs(plant.yCm - 22.0) < 1.5 &&
            da * db < 0 && sent("[HEADING HALLWAY straightening") && sent("[HEADING HALLWAY ok") &&
            !sent("[HEADING CENTER"),
        "22 cm off centre and 3 degrees off the axis: it spins in place onto the axis, no sidestep");
  check(std::fabs(heading.routeTarget() - axisInGyroFrame()) < 1.0,
        "the route frame is the measured hallway axis when the long straight starts");
  // Already straight ("let garby know that it was already straight"): it does not move at all.
  afterTurn(22.0, 0.4);
  a0 = wheelA.getCurrentPosition(); b0 = wheelB.getCurrentPosition();
  ok = checkHallwayBeforeLongRun();
  check(ok && wheelA.getCurrentPosition() == a0 && wheelB.getCurrentPosition() == b0 &&
            sent("[HEADING HALLWAY ok") && !sent("straightening"),
        "22 cm off centre but straight on its hallway: the run starts with no spin and no sidestep");
  long before = wheelSum();

  // Facing far off its route (the robot was carried or turned by hand while stopped).
  afterTurn(0.0, 0.0);
  heading.setRouteTarget(heading.routeTarget() + 30.0f);
  before = wheelSum();
  check(!checkHallwayBeforeLongRun() && wheelSum() == before && sent("fault=FACING_OFF_ROUTE"),
        "a robot facing 30 degrees off its route refuses the long run instead of steering round");

  // The walls say it is not lined up with its hallway: 2026-11-19 16:47 it started away from
  // its spot and drove on the MPU into a wall.
  afterTurn(0.0, 18.0);
  plant.gyroDeg = 0.0;
  heading = HeadingControl(); settle(400); beginRouteHeading(); heading.confirmTurnSides();
  before = wheelSum();
  check(!checkHallwayBeforeLongRun() && wheelSum() == before && sent("fault=WALLS_OFF_ROUTE"),
        "walls 18 degrees off the route stop the route before the long run, nothing moves");

  // No walls: drive on the MPU; the nudge engages when walls appear. Nothing moves here.
  afterTurn(15.0, 0.0);
  plant.walls = false;
  before = wheelSum();
  check(checkHallwayBeforeLongRun() && wheelSum() == before && sent("[HEADING HALLWAY walls=NONE]"),
        "without walls the start check passes and nothing moves");

  // The nudge centres the robot while it drives, from where the leaving step left it.
  for (double start : {-22.0, 12.0, 30.0}) {
    afterTurn(start, 0.0);
    double nearestWallCm = 1e9;
    tickHook = [&]() {
      nearestWallCm = std::min(nearestWallCm, plant.widthCm / 2 - 30.0 - std::fabs(plant.yCm));
    };
    ok = checkHallwayBeforeLongRun() && safeMoveDistance(160000, false, true);
    tickHook = nullptr;
    std::printf("INFO nudge from y %+.0f cm: y %+.1f cm after 160000 steps, nearest the body came to a "
                "wall %.1f cm\n", start, plant.yCm, nearestWallCm);
    // Within CENTER_ENGAGE_CM the centring rests by design; at 8000 steps/s (2026-12-05) the
    // -22 cm start crosses the line once and settles 3.4-4.4 cm past it.
    check(ok && std::fabs(plant.yCm) < HeadingControl::CENTER_ENGAGE_CM && nearestWallCm > 0.0,
          "starting " + std::to_string((int)start) + " cm off centre, the nudge brings it to the centre "
          "line while driving and never brings the body to a wall");
  }
}

// A bridge restart longer than 10 s in the middle of a turn (2026-11-12): the heading
// returns as a new S3 reference and the walls in view may still be the old hallway's,
// 90 degrees from the turn's target. The check compares with the nearest right angle.
static void checkLongOutageMidTurn() {
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  bool cut = false, restored = false;
  uint32_t cutAt = 0;
  tickHook = [&]() {
    if (!cut && plant.thetaDeg > 12.0) {
      cut = true; cutAt = fakeNow; plant.streamMpu = false; plant.sendGo = false;
      ESP_Serial.rx += "STOP:MPU\n";
    }
    if (cut && !restored && fakeNow - cutAt >= 12000) {
      restored = true; plant.epoch += 1; plant.streamMpu = true; plant.sendGo = true;
    }
  };
  const bool ok = turnLeft(90);
  tickHook = nullptr;
  std::printf("INFO long outage mid-turn: ok=%d heading %.2f deg, verify %s\n", (int)ok, plant.thetaDeg,
              sent("[HEADING LOST verify=OK") ? "OK" : sent("verify=NO_WALLS") ? "NO_WALLS" : "other");
  check(cut && restored && ok && !routeFaultLatched && std::fabs(plant.thetaDeg - 90.0) < 1.5 &&
        sent("[HEADING LOST verify=OK"),
        "a 12 s outage 12 degrees into a turn is verified against the old hallway's walls and the turn completes");
}

static void checkHeadingRecoveryOnEveryResume() {
  // A real S3 outage carries STOP:MPU. GO may return later than heading/walls.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  bool cut = false, restored = false, movedBeforeClear = false;
  bool lowPowerSeen = false; uint32_t cutAt = 0;
  long held1 = 0, held2 = 0;
  const long start1 = wheelA.getCurrentPosition(), start2 = wheelB.getCurrentPosition();
  tickHook = [&]() {
    if (!cut && plant.xCm > 150) {
      cut = true; cutAt = fakeNow; plant.streamMpu = plant.sendGo = false;
      ESP_Serial.rx += "STOP:MPU\n";
    }
    if (!cut) return;
    lowPowerSeen = lowPowerSeen || lowPowerActive;
    const uint32_t age = fakeNow - cutAt;
    if (age > 1000 && held1 == 0) {
      held1 = wheelA.getCurrentPosition(); held2 = wheelB.getCurrentPosition();
    }
    if (held1 != 0 && age < 20000 &&
        (wheelA.getCurrentPosition() != held1 || wheelB.getCurrentPosition() != held2)) movedBeforeClear = true;
    if (!restored && age >= 12000) { restored = true; plant.epoch++; plant.streamMpu = true; }
    if (age >= 20000) plant.sendGo = true;
  };
  const bool ok = safeMoveDistance(40000, false, true);
  tickHook = nullptr;
  check(ok && cut && restored && lowPowerSeen && !lowPowerActive && !movedBeforeClear &&
        sent("[HEADING LOST holding]") && sent("[HEADING LOST verify=OK"),
        "STOP:MPU recovery verifies the new reference and still waits for later GO before resuming");
  check(std::labs((wheelA.getCurrentPosition() - start1) + (wheelB.getCurrentPosition() - start2) - 80000) <= 1,
        "STOP:MPU recovery retains the original straight's remaining mean distance");

  // Heading can fail after an ordinary obstacle hold has already begun.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  cut = false; uint32_t blockedAt = 0;
  tickHook = [&]() {
    if (!cut && plant.xCm > 150) {
      cut = true; blockedAt = fakeNow; plant.sendGo = false; ESP_Serial.rx += "STOP:OBSTACLE\n";
    }
    if (cut && fakeNow - blockedAt >= 1500) plant.streamMpu = false;
  };
  const bool completed = safeMoveDistance(40000, false, true);
  tickHook = nullptr;
  check(!completed && cut && fakeNow - blockedAt >= HeadingControl::HEADING_RECOVERY_MS &&
        fakeNow - blockedAt < HeadingControl::HEADING_RECOVERY_MS + 4000 &&
        sent("[HEADING LOST fault]") && !wheelA.isRunning() && !wheelB.isRunning() &&
        !headingHoldActive && !lowPowerActive,
        "an MPU outage inside an existing obstacle STOP cannot bypass the five-minute fault deadline");

  // New reference after 12 s: missing walls cannot authorize recovery.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  plant.walls = plant.streamMpu = false; settle(300);
  uint32_t started = fakeNow; restored = false; lowPowerSeen = false;
  const long before1 = wheelA.getCurrentPosition(), before2 = wheelB.getCurrentPosition();
  tickHook = [&]() {
    lowPowerSeen = lowPowerSeen || lowPowerActive;
    if (!restored && fakeNow - started >= 12000) { restored = true; plant.epoch++; plant.streamMpu = true; }
  };
  const bool accepted = holdForHeading();
  tickHook = nullptr;
  check(!accepted && restored && lowPowerSeen && fakeNow - started >= HeadingControl::HEADING_RECOVERY_MS &&
        fakeNow - started < HeadingControl::HEADING_RECOVERY_MS + 50 &&
        sent("verify=WAIT_WALLS") && sent("[HEADING LOST fault]") &&
        !sent("verify=OK") && !headingHoldActive && !lowPowerActive &&
        wheelA.getCurrentPosition() == before1 && wheelB.getCurrentPosition() == before2,
        "missing recovery walls keep both wheels still and fault within the original five-minute budget");

  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  plant.walls = plant.streamMpu = false; settle(300);
  started = fakeNow; restored = false;
  tickHook = [&]() {
    if (!restored && fakeNow - started >= 12000) { restored = true; plant.epoch++; plant.streamMpu = true; }
    if (fakeNow - started >= 25000) plant.walls = true;
  };
  const bool wallsRecovered = holdForHeading();
  tickHook = nullptr;
  check(wallsRecovered && fakeNow - started >= 25000 && sent("verify=WAIT_WALLS") &&
        sent("verify=OK") && !headingHoldActive && !lowPowerActive,
        "walls arriving after the MPU release recovery only after two fresh agreeing scans");

  // Ordinary wall gaps/obstacles never start the heading deadline if the stream
  // remains valid, even when the obstacle hold exceeds five minutes.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  plant.walls = plant.sendGo = false; processESPMessage("STOP:OBSTACLE");
  started = fakeNow;
  tickHook = [&]() { if (fakeNow - started >= HeadingControl::HEADING_RECOVERY_MS + 1000) plant.sendGo = true; };
  const bool obstacleCleared = waitUntilMotionPermitted("regression obstacle");
  tickHook = nullptr;
  check(obstacleCleared && fakeNow - started > HeadingControl::HEADING_RECOVERY_MS &&
        !sent("[HEADING LOST holding]") && !routeFaultLatched,
        "a long ordinary obstacle hold with continuous heading and no walls still resumes normally");

  // The short/reverse path uses the same recovery gate as a cruise.
  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  cut = false; restored = false;
  tickHook = [&]() {
    if (!cut && plant.xCm < -30) { cut = true; cutAt = fakeNow; plant.streamMpu = false; }
    if (cut && !restored && fakeNow - cutAt >= 1000) { restored = true; plant.streamMpu = true; }
  };
  const bool reverseCompleted = safeMoveDistance(-10000, false, false);
  tickHook = nullptr;
  check(reverseCompleted && cut && restored && sent("[HEADING LOST holding]"),
        "reverse/plain moves brake and wait for heading feedback before resuming their targets");

  freshRobot(); heading.confirmTurnSides(); settle(400); beginRouteHeading();
  plant.walls = plant.streamMpu = false; settle(300);
  started = fakeNow; restored = false;
  tickHook = [&]() {
    if (!restored && fakeNow - started >= 12000) { restored = true; plant.epoch++; plant.streamMpu = true; }
    if (fakeNow - started >= 18000) processESPMessage("[OP:900:ESTOP]");
  };
  const bool stopped = holdForHeading();
  tickHook = nullptr;
  check(!stopped && operatorEmergencyLatched && !wheelA.isRunning() && !wheelB.isRunning() &&
        !headingHoldActive && !lowPowerActive,
        "operator emergency stop aborts recovery while required walls are still absent");
}

// Owner, 2026-11-19: sonar gates only the long hallway straight, with LiDAR
// retaining the route's centring and spin gates. Developer tests retain their
// explicit sensor selection.
static void checkSpinFloorCheck() {
  freshRobot(); operatorSonarEnabled = true; heading.confirmTurnSides(); settle(400); beginRouteHeading();
  bool held = false;
  tickHook = [&]() {
    // A box beside the right front corner: 10 cm from the sensor at every bearing.
    tofReads(10.0f);
    held = held || haltWaitingForClearance;
  };
  const bool ok = turnLeft(90);
  tickHook = nullptr;
  check(ok && !held && std::fabs(plant.thetaDeg - 90.0) < 1.5,
        "route turns leave sonar echoes out and complete behind LiDAR and MPU gates");

  // A wall 40 cm ahead of the sonar is outside the circle: it never holds a spin.
  freshRobot(); operatorSonarEnabled = true; heading.confirmTurnSides(); settle(400); beginRouteHeading();
  held = false;
  tickHook = [&]() {
    tofReads(40.0f);  // 40 cm everywhere
    held = held || haltWaitingForClearance;
  };
  check(turnLeft(90) && !held, "objects outside the spin circle (40 cm from the sonar) do not hold a turn");
  tickHook = nullptr;

  freshRobot(); operatorSonarEnabled = true; plant.yCm = 22;
  heading.confirmTurnSides(); settle(400); beginRouteHeading();
  tickHook = [&]() {
    tofReads(10.0f);
  };
  check(checkHallwayBeforeLongRun() && wheelA.getCurrentPosition() == 0 && !haltWaitingForClearance,
        "the hallway start check stands still and leaves the sonar out");
  tickHook = nullptr;

  freshRobot(); operatorSonarEnabled = true;
  heading.confirmTurnSides(); settle(400); beginRouteHeading();
  frontCm(10);
  bool objectThere = true, movedWhileThere = false;
  uint32_t heldAt = 0;
  tickHook = [&]() {
    tofReads(objectThere ? 10.0f : 0.0f);
    if (objectThere && (wheelA.getCurrentPosition() != 0 || wheelB.getCurrentPosition() != 0))
      movedWhileThere = true;
    if (haltWaitingForClearance && heldAt == 0) heldAt = fakeNow;
    if (heldAt && fakeNow - heldAt > 1000) objectThere = false;
  };
  check(safeMoveDistance(20000, false, true) && heldAt && !movedWhileThere && !sonarHallwayRun,
        "the long hallway still waits for sonar clearance and unwinds its sonar scope afterwards");
  tickHook = nullptr;

  freshRobot(); operatorSonarEnabled = true; frontCm(10);
  garbyState = GarbyState::TESTING; developerExecuting = true; developerSensors = TEST_SONAR;
  check(frontObstacleDetected(), "a developer test that selects sonar keeps its local obstacle gate");
  developerSensors = 0;
  check(!frontObstacleDetected(), "a developer test that omits sonar keeps its own scoped bypass");
  developerExecuting = false;
}

static void checkWholeRoute() {
  // The production outbound route with every imperfection at once.
  freshRobot();
  plant.gyroScale = 0.98; plant.gyroBiasDps = 0.03; plant.leftWheelScale = 1.003;
  plant.thetaDeg = 2.0; plant.gyroDeg = 0.0;
  size_t turnsSeen = 0;
  double maxCentring = 0.0;
  tickHook = [&]() {
    maxCentring = std::max(maxCentring, (double)std::fabs(heading.centerTargetDeg()));
    // Each ROUTE turn (90 or 180 degrees, not a centring sidestep's spin) leaves
    // the robot 6 cm off the new hallway's centre line.
    size_t count = 0;
    for (const char* turn : {"[HEADING TURN cmd=+90.0", "[HEADING TURN cmd=-90.0", "[HEADING TURN cmd=+180.0"}) {
      for (size_t at = ESP_Serial.tx.find(turn); at != std::string::npos;
           at = ESP_Serial.tx.find(turn, at + 1)) ++count;
    }
    if (count != turnsSeen) { turnsSeen = count; plant.enterHallway(6.0); }
    if (ESP_Serial.tx.size() > 60000) ESP_Serial.tx.erase(0, 30000), turnsSeen = 0, count = 0;
  };
  settle(400);
  const bool ok = runStart();
  tickHook = nullptr;
  // Commanded: L90, L90, R90, R90, L180 from a 2 degree start = hallway direction 180.
  const double endError = hallway_sim::Plant::wrap(plant.thetaDeg - 180.0);
  std::printf("INFO route: ok=%d end heading error %+.2f deg, last hallway y %+.1f cm, "
              "largest centring command on the long run %.2f deg\n",
              (int)ok, endError, plant.yCm, maxCentring);
  check(ok, "the whole outbound route completes with a 2% gyro scale error, drift and unequal wheels");
  check(maxCentring <= HeadingControl::MAX_CENTER_DEG,
        "with no pre-run sidesteps the long run centres itself from 6 cm off within the ordinary "
        "5-degree bound (no weaving, no strong nudge)");
  check(std::fabs(endError) < 2.0,
        "the route ends within 2 degrees of the true final direction (gyro-only would be off by its scale error and drift)");
}

int main() {
  checkTurnEndpointStop();
  checkTurns();
  checkNoHeadingNoMotion();
  checkCentering();
  checkStraightLifecycle();
  checkVetoAndSlow();
  checkVetoedSideStraightens();
  checkTiltedWhileHeld();
  checkPushedWhileDriving();
  checkSteersFromTheFirstSteps();
  checkFinalRampBrakesBothAlike();
  checkTurnAroundSquaredByWalls();
  checkHallwayStart();
  checkSpinFloorCheck();
  checkLongOutageMidTurn();
  checkHeadingRecoveryOnEveryResume();
  checkWholeRoute();
  if (failures) { std::fprintf(stderr, "%d navigation check(s) failed\n", failures); return 1; }
  return 0;
}
