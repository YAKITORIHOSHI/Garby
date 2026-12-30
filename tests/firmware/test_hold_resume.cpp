// Obstacle holds must end in a resumed route, never a permanent stop (2026-11-12).
//
// The owner reported runs that "completely declared itself stuck/blocked forever".
// These scenarios drive the real executor firmware through the paths that did it:
//  * an optical obstacle that leaves an open hallway with usable no-return shots;
//  * a STOP arriving while the start gate waits for a sonar sample, which made the
//    segment return false and latched a route fault;
//  * a bridge (MPU) restart longer than 10 s in the middle of a straight;
//  * the servo, which was only ever commanded to the forward view.
#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"
#include "tof_fixture.h"
#include <set>

static FastAccelStepper leftWheel, rightWheel;
static uint32_t mpuSequence = 0;
static bool mpuStreaming = true;
static uint32_t mpuEpoch = 1;
static void mpuLine(uint32_t at) {
  char payload[64];
  std::snprintf(payload, sizeof(payload), "M,%lu,0,0,%lu,3", (unsigned long)++mpuSequence,
                (unsigned long)mpuEpoch);
  uint8_t x = 0;
  for (const char* c = payload; *c; ++c) x ^= (uint8_t)*c;
  char line[72];
  std::snprintf(line, sizeof(line), "%s*%02X", payload, (unsigned)x);
  heading.handleLine(line, at);
}
static void feedMpu() {
  static uint32_t last = 0;
  if (mpuStreaming && fakeNow - last >= 20) { last = fakeNow; mpuLine(fakeNow); }
}
static void primeMpu() { for (int k = 12; k >= 0; --k) mpuLine(fakeNow - (uint32_t)k * 20U); }

static void resetFixture() {
  tickHook = nullptr; backgroundHook = feedMpu; mpuStreaming = true; mpuEpoch = 1;
  heading = HeadingControl();
  fakeNow = 1000;
  operatorStopMarker = 0;
  operatorEmergencyLatched = operatorManualStartRequired = false;
  operatorSonarEnabled = true;
  operatorRebootScheduled = false;
  leftWheel = FastAccelStepper(); rightWheel = FastAccelStepper();
  stepper1 = &leftWheel; stepper2 = &rightWheel;
  fullReset();
  garbyState = GarbyState::RUNNING;
  sonarHallwayRun = true;  // local sonar holds apply on the long hallway run
  uartRxBuffer = ""; ESP_Serial.rx.clear(); ESP_Serial.tx.clear();
  uartDiscardUntilNewline = uartCarriageReturnSeen = false;
  resetTofFixture();
  frontRangeEvidenceSequence = 0;
  heading.confirmTurnSides();
}
static void clearPath() { processESPMessage("GO"); fakeNow += 100; processESPMessage("GO"); primeMpu(); }

static int failures = 0;
static void check(bool ok, const char* label) {
  if (!ok) { std::fprintf(stderr, "FAIL %s\n", label); failures++; }
  else std::printf("PASS %s\n", label);
}

// LiDAR keeps sending the given path command every 100 ms.
struct PathFeed {
  uint32_t last = 0;
  void tick(const char* command) {
    if (fakeNow - last >= 100) { last = fakeNow; processESPMessage(command); }
  }
};

int main() {
  // 1. A low obstacle goes away. Completed no-return shots can release its latch.
  {
    resetFixture(); clearPath();
    frontCm(30);
    for (int angle = -50; angle <= 50; angle += 10)
      frontRangeSweep.record(DEFAULT_VIEW + angle, angle == 0 ? 300 : 0, fakeNow, 0, frontRangePath());
    PathFeed feed; const uint32_t started = fakeNow; bool gaveUp = false;
    tickHook = [&]() {
      feed.tick("GO");
      tofReads(0);
      if (fakeNow - started > 20000 && !gaveUp) { gaveUp = true; resetQueued = true; }
    };
    haltAndWait("SONIC:BLOCKED ahead");
    tickHook = nullptr;
    check(!gaveUp && fakeNow - started < 5000,
          "an obstacle that leaves an open hallway (no echo) releases the sonar hold");
  }

  // 2. Re-enabling the sonar in an open hallway must not hold the robot forever.
  {
    resetFixture();
    garbyState = GarbyState::IDLE;
    manualStartLinkReady = lastConnected = true; lastBridgeRxMs = fakeNow;
    processESPMessage("[OP:11:SONAR_OFF]");
    processESPMessage("[OP:12:SONAR_ON]");
    garbyState = GarbyState::RUNNING;
    clearPath();
    PathFeed feed; const uint32_t started = fakeNow; bool gaveUp = false;
    tickHook = [&]() {
      feed.tick("GO");
      lastBridgeRxMs = fakeNow;
      if (fakeNow - started > 20000 && !gaveUp) { gaveUp = true; resetQueued = true; }
    };
    haltAndWait("SONIC:REARM");
    tickHook = nullptr;
    check(!gaveUp, "a re-enabled sonar with nothing in range releases its rearm latch");
  }

  // 3. A STOP that arrives while the start gate waits for a sonar sample holds the
  //    robot; it must not fail the segment and latch a route fault.
  {
    resetFixture(); clearPath();
    PathFeed feed; const uint32_t started = fakeNow; bool stopped = false, gaveUp = false;
    tickHook = [&]() {
      if (!stopped && !shouldStop && fakeNow - started >= 4) { stopped = true; processESPMessage("STOP"); }
      feed.tick("GO");
      tofReads(0);
      if (fakeNow - started > 30000 && !gaveUp) { gaveUp = true; resetQueued = true; }
    };
    const bool ok = safeMoveDistance(2000, false, true);
    tickHook = nullptr;
    check(ok && stopped && !gaveUp && !routeFaultLatched && leftWheel.position == 2000 &&
          rightWheel.position == 2000,
          "a STOP during the start gate is held and the segment completes");
  }

  // 4. A bridge (MPU) restart that takes 30 s in the middle of a straight. The robot
  //    is stopped the whole time; two independent walls confirm the new reference
  //    before it finishes. Missing recovery walls are covered in test_navigation.
  {
    resetFixture(); clearPath(); beginRouteHeading();
    PathFeed feed; bool cut = false, gaveUp = false, stoppedDuringOutage = true;
    uint32_t cutAt = 0, lastWall = 0, wallAcquisition = 0;
    const long start1 = leftWheel.getCurrentPosition();
    tickHook = [&]() {
      feed.tick("GO");
      tofReads(0);
      if (!cut && leftWheel.getCurrentPosition() - start1 > 4000) {
        cut = true; cutAt = fakeNow; mpuStreaming = false;
      }
      if (cut && fakeNow - cutAt > 1000 && fakeNow - cutAt < 29000 &&
          (leftWheel.isRunning() || rightWheel.isRunning())) stoppedDuringOutage = false;
      if (cut && !mpuStreaming && fakeNow - cutAt >= 30000) { mpuEpoch = 2; mpuStreaming = true; }
      if (cut && mpuStreaming && fakeNow - lastWall >= 200) {
        lastWall = fakeNow;
        char payload[64], line[72];
        std::snprintf(payload, sizeof(payload), "W,%lu,0,7,950,950,0", (unsigned long)++wallAcquisition);
        uint8_t checksum = 0; for (const char* p = payload; *p; ++p) checksum ^= (uint8_t)*p;
        std::snprintf(line, sizeof(line), "%s*%02X", payload, (unsigned)checksum);
        heading.handleLine(line, fakeNow);
      }
      if (cut && fakeNow - cutAt > 120000 && !gaveUp) { gaveUp = true; resetQueued = true; }
    };
    const bool ok = safeMoveDistance(20000, false, true);
    tickHook = nullptr;
    check(cut && ok && !gaveUp && stoppedDuringOutage && !routeFaultLatched &&
          ESP_Serial.tx.find("[HEADING LOST verify=OK") != std::string::npos,
          "a 30 s bridge/MPU outage mid-straight holds stopped and then completes the straight");
  }

  // 5. The servo sweeps: while driving a straight it looks to both sides of forward.
  {
    resetFixture(); clearPath(); beginRouteHeading();
    PathFeed feed; std::set<int> angles;
    tickHook = [&]() {
      feed.tick("GO");
      tofReads(0);
      angles.insert(servo.angle);
    };
    const bool ok = safeMoveDistance(30000, false, true);
    tickHook = nullptr;
    const bool left = std::any_of(angles.begin(), angles.end(), [](int a) { return a > DEFAULT_VIEW; });
    const bool right = std::any_of(angles.begin(), angles.end(), [](int a) { return a < DEFAULT_VIEW; });
    check(ok && left && right, "the sonar servo sweeps both sides of forward while driving");
  }

  // 6. Path and spin geometry have separate envelopes.
  {
    check(FrontRangeSweep::pathDistanceCm(0, 500) < FRONT_RANGE_STOP_DISTANCE_CM &&
          FrontRangeSweep::pathDistanceCm(30, 500) < FRONT_RANGE_STOP_DISTANCE_CM,
          "a reading at 50 cm in front or at a front corner enters the path");
    check(!isfinite(FrontRangeSweep::pathDistanceCm(70, 1010)) &&
          !isfinite(FrontRangeSweep::pathDistanceCm(-50, 1240)) &&
          !isfinite(FrontRangeSweep::pathDistanceCm(70, 870)),
          "side wall and pillar returns beside the corridor are outside the path");

    FrontRangeSweep survey;
    const FrontRangeSweep::Path path{0, 147.0f, -1.0f};
    int first = 0, last = 0;
    FrontRangeSweep::span(FrontRangeSweep::Pattern::SURVEY, &first, &last);
    for (unsigned i = 0; i < FrontRangeSweep::SECTOR_COUNT; ++i)
      survey.record(DEFAULT_VIEW + FrontRangeSweep::bearing(i), 400, 1000, 0, path);
    check(DEFAULT_VIEW + first == SCAN_RIGHT && DEFAULT_VIEW + last == SCAN_LEFT,
          "the stationary spin survey sweeps all fifteen bearings");
    check(survey.spinClearance(1000, 1100) == FrontRangeSweep::Spin::CLEAR &&
          survey.spinClearance(1001, 1100) == FrontRangeSweep::Spin::UNKNOWN,
          "the spin survey needs every bearing acquired after the survey began");
    survey.record(SCAN_RIGHT, 250, 1100, 0, path);
    check(survey.spinClearance(1000, 1100) == FrontRangeSweep::Spin::BLOCKED,
          "a low obstacle at a front corner enters the spin circle");
  }

  // 7. Something low at the body's corner (+30 bearing) while driving: brake, hold,
  //    resume when it is gone, finish the commanded distance.
  {
    resetFixture(); clearPath(); beginRouteHeading();
    PathFeed feed; bool obstacle = true; uint32_t heldAt = 0;
    const long start1 = leftWheel.getCurrentPosition(), start2 = rightWheel.getCurrentPosition();
    tof.beforeRead = [&]() {
      const bool corner = std::abs(tofBearing() - 30) <= 5;
      tofReads(obstacle && corner && leftWheel.getCurrentPosition() - start1 > 3000 ? 50.0f : 0.0f);
    };
    tickHook = [&]() {
      feed.tick("GO");
      const bool progressed = leftWheel.getCurrentPosition() - start1 > 3000;
      if (heldAt == 0 && progressed && haltWaitingForClearance) heldAt = fakeNow;
      if (fakeNow > 25000) resetQueued = true;
      if (heldAt != 0 && fakeNow - heldAt > 3000) obstacle = false;
    };
    const bool ok = safeMoveDistance(30000, false, true);
    tickHook = nullptr;
    tof.beforeRead = nullptr;
    const long mean = ((leftWheel.getCurrentPosition() - start1) + (rightWheel.getCurrentPosition() - start2)) / 2;
    check(ok && heldAt != 0 && !obstacle && !routeFaultLatched && std::labs(mean - 30000) <= 1,
          "a low object at the body's corner holds the straight, which resumes and completes once it is gone");
  }

  // 8. A centred robot in the 190 cm hallway: the sweep sees the side walls and the
  //    open hallway ahead, and none of it holds or slows the robot.
  {
    resetFixture(); clearPath(); beginRouteHeading();
    PathFeed feed; bool moved = false, held = false, slowed = false;
    tofScene([](int bearing) {
      const int offset = std::abs(bearing);
      const float cm = offset == 0 ? 0.0f : 95.0f / std::sin(offset * 0.0174533f);
      return cm <= 130.0f ? cm : 0.0f;
    });
    tickHook = [&]() {
      feed.tick("GO");
      moved = moved || motorsRunning();
      held = held || (moved && haltWaitingForClearance);
      slowed = slowed || (moved && motionBaseSpeed != MAX_SPEED);
      if (fakeNow > 25000) resetQueued = true;
    };
    const bool ok = safeMoveDistance(30000, false, true);
    tickHook = nullptr;
    tof.beforeRead = nullptr;
    check(ok && !held && !slowed, "hallway walls at the sweep's side bearings never hold or slow a straight");
  }

  // 8b. An empty cruise fan keeps its coverage while held at normal or low power.
  for (const uint32_t cadence : {1U, 5U}) {
    resetFixture(); clearPath(); beginRouteHeading();
    uint32_t previous[FrontRangeSweep::SECTOR_COUNT] = {};
    uint32_t worst = 0, measured = 0, ready = 0;
    const uint32_t start = fakeNow;
    tof.beforeRead = [&]() {
      const long index = lroundf((tofBearing() + 70) / 10.0f);
      if (index < (long)FrontRangeSweep::CRUISE_FIRST || index > (long)FrontRangeSweep::CRUISE_LAST) return;
      if (previous[index] && fakeNow - previous[index] > 100) { worst = std::max(worst, fakeNow - previous[index]); ++measured; }
      previous[index] = fakeNow;
    };
    while (fakeNow - start < 5000) {
      serviceFrontRange();
      if (frontRangeCoverageFresh() && !ready) ready = fakeNow;
      if (ready && !frontRangeCoverageFresh()) break;
      delay(cadence);
    }
    tof.beforeRead = nullptr;
    std::printf("INFO cruise cadence %lu ms, full coverage after %lu ms, worst revisit %lu ms\n",
                (unsigned long)cadence, (unsigned long)(ready - start), (unsigned long)worst);
    check(ready && fakeNow - start >= 5000 && measured >= 50 && worst < FrontRangeSweep::CRUISE_FRESH_MS,
          "each cruise bearing stays fresh across reversals at moving and held service rates");
  }

  // 9. Buzzer: a beep every 1.2 s while driving, two chirps while held, sparse in
  //    low power, silent at idle and under the emergency stop.
  {
    check(buzzerPatternLevel(BuzzerPattern::RUNNING, 0) && !buzzerPatternLevel(BuzzerPattern::RUNNING, 200) &&
          buzzerPatternLevel(BuzzerPattern::RUNNING, BUZZER_RUN_PERIOD_MS + 10) &&
          buzzerPatternLevel(BuzzerPattern::HOLDING, 0) &&
          !buzzerPatternLevel(BuzzerPattern::HOLDING, BUZZER_HOLD_ON_MS + 10) &&
          buzzerPatternLevel(BuzzerPattern::HOLDING, BUZZER_HOLD_ON_MS + BUZZER_HOLD_GAP_MS + 10) &&
          !buzzerPatternLevel(BuzzerPattern::HOLDING, 600) &&
          buzzerPatternLevel(BuzzerPattern::LOW_POWER, 10) && !buzzerPatternLevel(BuzzerPattern::LOW_POWER, 1000) &&
          !buzzerPatternLevel(BuzzerPattern::OFF, 0),
          "buzzer patterns: beep per period driving, double chirp held, sparse chirp in low power, OFF silent");
    resetFixture(); clearPath(); pollESP();
    const bool running = currentBuzzerPattern() == BuzzerPattern::RUNNING;
    garbyState = GarbyState::IDLE; pollESP();
    const bool idle = currentBuzzerPattern() == BuzzerPattern::OFF;
    garbyState = GarbyState::RUNNING; outboundComplete = true; pollESP();
    const bool parked = currentBuzzerPattern() == BuzzerPattern::OFF;
    outboundComplete = false; operatorEmergencyLatched = true; pollESP();
    const bool stopped = currentBuzzerPattern() == BuzzerPattern::OFF;
    operatorEmergencyLatched = false;
    check(running && idle && parked && stopped,
          "the buzzer runs during a route and is silent idle, parked at the destination and emergency-stopped");
  }

  // 10. A long LiDAR hold drops to low power, chirps sparsely, and restores normal
  //     power on the first clear evidence, before the robot moves again.
  {
    resetFixture(); clearPath(); processESPMessage("STOP");
    PathFeed feed; const uint32_t started = fakeNow;
    bool sawHolding = false, sawLowPattern = false, sawLow = false;
    uint32_t lowAt = 0, normalAt = 0;
    tickHook = [&]() {
      const bool blocked = fakeNow - started < 15000;
      feed.tick(blocked ? "STOP" : "GO");
      tofReads(0);
      sawHolding = sawHolding || currentBuzzerPattern() == BuzzerPattern::HOLDING;
      sawLowPattern = sawLowPattern || currentBuzzerPattern() == BuzzerPattern::LOW_POWER;
      if (lowPowerHoldActive() && lowAt == 0) lowAt = fakeNow;
      if (lowAt != 0 && !lowPowerHoldActive() && normalAt == 0) normalAt = fakeNow;
      sawLow = sawLow || lowPowerHoldActive();
      if (fakeNow - started > 60000) resetQueued = true;
    };
    haltAndWait("PATH:BLOCKED from LiDAR");
    tickHook = nullptr;
    const size_t low = ESP_Serial.tx.find("[POWER:LOW]");
    const size_t normal = ESP_Serial.tx.find("[POWER:NORMAL]");
    std::printf("INFO low power from %+ld ms to %+ld ms of the hold; it ended at %+ld ms\n",
                (long)(lowAt - started), (long)(normalAt - started), (long)(fakeNow - started));
    check(!resetQueued && sawHolding && sawLow && sawLowPattern && !lowPowerHoldActive() &&
          low != std::string::npos && normal != std::string::npos && normal > low &&
          lowAt - started >= LOW_POWER_AFTER_MS && normalAt != 0 && fakeNow - normalAt >= 150 &&
          fakeNow - started >= 15000,
          "a long hold enters low power after 10 s, and the first clear evidence restores normal power "
          "well before the hold releases");
    pollESP();
    check(currentBuzzerPattern() == BuzzerPattern::RUNNING, "after the hold the running beep returns");
  }

  // 11. The Pi learns what the wheels are doing ([DRIVE] lines) to tell the robot's
  //     own motion from a person's.
  {
    resetFixture(); clearPath(); beginRouteHeading(); ESP_Serial.tx.clear();
    PathFeed feed;
    tickHook = [&]() { feed.tick("GO"); tofReads(0); };
    const bool ok = safeMoveDistance(20000, false, true);
    for (int i = 0; i < 30; ++i) { delay(10); pollESP(); }
    tickHook = nullptr;
    const long cruise = lroundf((float)MAX_SPEED / HeadingControl::STEPS_PER_CM);
    char expected[32];
    std::snprintf(expected, sizeof(expected), "[DRIVE:F:%ld]", cruise);
    const size_t forward = ESP_Serial.tx.find(expected);
    const size_t stopped = ESP_Serial.tx.rfind("[DRIVE:S]");
    check(ok && forward != std::string::npos && stopped != std::string::npos && stopped > forward,
          "drive reports give the straight's speed in cm/s and the stop that follows");
  }

  if (failures) {
    std::fprintf(stderr, "%d hold/resume check(s) failed\n", failures);
    return 1;
  }
  std::printf("Hold/resume checks PASS\n");
  return 0;
}
