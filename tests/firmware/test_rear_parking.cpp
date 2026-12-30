// Reverse parking against the wall BEHIND the robot (owner, 2026-11-16; one fixed move since
// the evening of 2026-11-19: "just reverse it 8200 steps too without hesitation if the
// condition were met such as no person nearby and don't mind the wall", "keeping the posture
// aligned straight to the wall"). Exercise the actual executor and UART parser with the
// kinematic plant; this cannot prove physical wall alignment, braking or the real gap.
// Replaces that day's creep-to-1.5-cm and 300-extra-steps checks (kept in
// artifacts/janitor-run-2026-11-19/before).
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O1")
#endif
#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"
#include "hallway_sim.h"
#include <climits>

static FastAccelStepper a, b;
static hallway_sim::Plant plant;
static int failures = 0;
static void check(bool ok, const char* label) {
  std::printf("%s %s\n", ok ? "PASS" : "FAIL", label);
  if (!ok) ++failures;
}
static void fresh() {
  tickHook = backgroundHook = nullptr;
  fakeNow = 5000;
  operatorStopMarker = 0;
  operatorEmergencyLatched = operatorManualStartRequired = false;
  operatorSonarEnabled = false;
  a = FastAccelStepper(); b = FastAccelStepper(); stepper1 = &a; stepper2 = &b;
  fullReset(); garbyState = GarbyState::RUNNING;
  heading = HeadingControl();
  plant = hallway_sim::Plant(); plant.walls = false; plant.rearWall = false;
  plant.attach(&a, &b, &ESP_Serial.rx); plant.backing = &backingActive;
  ESP_Serial.rx.clear(); ESP_Serial.tx.clear();
  backgroundHook = [] { plant.tick(); };
  for (int i = 0; i < 400; ++i) { delay(1); pollESP(); }
  beginRouteHeading(); heading.confirmTurnSides();
}
static void rear(uint32_t acquisition, double angle, unsigned age = 0, bool valid = true,
                 long distanceMm = 1600) {
  char payload[80], line[96];
  std::snprintf(payload, sizeof(payload), "D,%lu,%u,%u,%ld,%ld",
                (unsigned long)acquisition, age, valid ? 1U : 0U, distanceMm, std::lround(angle * 100));
  unsigned char sum = 0;
  for (const char* p = payload; *p; ++p) sum ^= (unsigned char)*p;
  std::snprintf(line, sizeof(line), "%s*%02X\n", payload, sum);
  ESP_Serial.rx += line;
}
static bool sent(const char* text) { return ESP_Serial.tx.find(text) != std::string::npos; }
static size_t count(const char* text) {
  size_t n = 0;
  for (size_t at = ESP_Serial.tx.find(text); at != std::string::npos; at = ESP_Serial.tx.find(text, at + 1)) ++n;
  return n;
}
static long wheels() { return a.getCurrentPosition() + b.getCurrentPosition(); }  // -2 x mean backing

int main() {
  // 1. Square to the wall first, then the whole step in one move: no stop, no creep.
  fresh();
  plant.rearWall = true;
  plant.thetaDeg = 4.0;  // the gyro's route target is zero, but the rear wall says +4
  bool backedBeforeAligned = false;
  uint32_t t0 = fakeNow;
  tickHook = [&] {
    if (wheels() < -10 && std::fabs(plant.thetaDeg) > 1.1) backedBeforeAligned = true;
    if (fakeNow - t0 > 30000) resetQueued = true;
  };
  bool ok = backIntoPlace(2000);
  check(ok && !backedBeforeAligned && std::fabs(plant.thetaDeg) <= 1.1 && sent("[PARK rear=ALIGNED"),
        "the rear wall squares the chassis before reversing, despite the gyro route reference");
  check(wheels() == -4000 && count("[BACK:START]") == 1 && sent("[PARK back=START steps=2000 of=2000") && sent("square=WALL]") &&
        !sent("CLOSING") && !sent("EXTRA_BACK"),
        "then it backs the whole step in a single move, with no measuring stops or creeping");

  // 2. No parking wall at all: at most PARK_SQUARE_WAIT_MS of looking, then the whole step on
  // the heading the turn gave (owner: "without hesitation").
  fresh();
  t0 = fakeNow;
  uint32_t firstMove = 0;
  tickHook = [&] {
    if (!firstMove && wheels() < 0) firstMove = fakeNow;
    if (fakeNow - t0 > 30000) resetQueued = true;
  };
  ok = backIntoPlace(2000);
  std::printf("INFO no wall: first backing step after %lu ms\n", (unsigned long)(firstMove - t0));
  check(ok && wheels() == -4000 && sent("[PARK rear=NO_WALL") && sent("square=TURN_NO_WALL") &&
        firstMove - t0 <= HeadingControl::PARK_SQUARE_WAIT_MS + 1500U,
        "with no rear wall in view it looks for at most 4 s, then backs the whole step");

  // 2b. The wall-led turn left the robot square but 9 degrees from the gyro's route target, and
  // the wall then cannot be measured: it backs on the heading it stands at, not "drifted".
  fresh();
  plant.thetaDeg = 9.0;  // the turn stopped where the walls said, 9 degrees past the command
  plant.gyroDeg = 9.0;
  for (int i = 0; i < 100; ++i) { delay(1); pollESP(); }
  t0 = fakeNow;
  tickHook = [&] { if (fakeNow - t0 > 30000) resetQueued = true; };
  ok = backIntoPlace(2000);
  check(ok && wheels() == -4000 && !sent("DRIFTED") && sent("square=TURN_NO_WALL"),
        "after a wall-led turn with no wall to square to, it backs the whole step on the heading it stands at");

  // 2c. A moving object holds the squaring spin for longer than PARK_SQUARE_WAIT_MS (owner:
  // "Moving object at the area will make garby stops if it was near but keep parking when it was
  // safe"). That wait is not time without the wall: once safe it still squares, then backs.
  fresh();
  plant.rearWall = true;
  plant.thetaDeg = 6.0;
  uint32_t squareHeldAt = 0, lastStop = 0;
  t0 = fakeNow;
  tickHook = [&] {
    if (!squareHeldAt && sent("[PARK rear=CORRECTING")) { squareHeldAt = fakeNow; plant.sendGo = false; }
    if (squareHeldAt && fakeNow - squareHeldAt < 6000 && fakeNow - lastStop >= 150) {
      lastStop = fakeNow;
      ESP_Serial.rx += "STOP\n";
    }
    if (squareHeldAt && fakeNow - squareHeldAt >= 6000) plant.sendGo = true;
    if (fakeNow - t0 > 40000) resetQueued = true;
  };
  ok = backIntoPlace(2000);
  std::printf("INFO squaring held 6 s: theta %+.2f deg\n", plant.thetaDeg);
  check(ok && squareHeldAt && sent("[PARK rear=ALIGNED") && sent("square=WALL]") &&
        std::fabs(plant.thetaDeg) <= 1.1 && wheels() == -4000,
        "a mover holding the squaring spin past 4 s does not cost the squaring: it squares once safe, then backs");

  // 3. Evidence that is not a measured wall never squares the robot: repeated acquisition IDs,
  // stale source ages and disagreeing scans all leave the turn's heading (no spin to them).
  struct BadCase { const char* label; int kind; };
  const BadCase bad[] = {{"repeated acquisition IDs never square the robot; it backs on the turn's heading", 0},
                         {"stale rear scans (901 ms) never square the robot; it backs on the turn's heading", 1},
                         {"disagreeing rear scans never square the robot; it backs on the turn's heading", 2}};
  for (const BadCase& c : bad) {
    fresh();
    uint32_t scanMs = fakeNow, acq = 100;
    t0 = fakeNow;
    tickHook = [&] {
      if (fakeNow - scanMs >= 174) {
        scanMs = fakeNow;
        if (c.kind == 0) rear(1, 8.0);
        else if (c.kind == 1) rear(++acq, 8.0, 901);
        else { ++acq; rear(acq, acq % 2 ? 6.0 : -6.0); }
      }
      if (fakeNow - t0 > 30000) resetQueued = true;
    };
    ok = backIntoPlace(2000);
    check(ok && !sent("[PARK rear=CORRECTING") && sent("[PARK rear=NO_WALL") &&
          std::fabs(plant.thetaDeg) < 0.2 && wheels() == -4000, c.label);
  }

  // 4. Rear evidence is heading evidence only.
  fresh();
  shouldStop = true;
  const uint32_t pathTime = lastPathCommandMs;
  rear(1000, 0); pollESP();
  HeadingControl::RearView view;
  check(shouldStop && lastPathCommandMs == pathTime,
        "rear wall evidence never grants GO or refreshes path permission");
  const float continuousHeading = heading.heading();
  processESPMessage("[BLE CONNECTION ESTABLISHED]");
  rear(1, 0); pollESP();
  check(heading.rearViewSince(fakeNow, fakeNow, &view) && view.acquisition == 1 &&
        heading.heading() == continuousHeading,
        "a restarted Pi scan sequence is accepted without resetting continuous heading");
  ESP_Serial.rx += "D,2,0,1,1600,0*00\n"; pollESP();
  check(!heading.rearViewSince(fakeNow, fakeNow, &view),
        "a damaged rear UART checksum withdraws rear alignment evidence");

  // 5. A wall further off than a correction may turn is not followed: no spin to it.
  fresh();
  plant.rearWall = true;
  plant.rearHeadingErrorDeg = 20.0;
  t0 = fakeNow;
  tickHook = [&] { if (fakeNow - t0 > 30000) resetQueued = true; };
  ok = backIntoPlace(2000);
  check(ok && !sent("[PARK rear=CORRECTING") && sent("[PARK rear=UNCONFIRMED") &&
        sent("square=TURN_OFF_WALL") && std::fabs(plant.thetaDeg) < 0.2 && wheels() == -4000,
        "a wall 20 degrees off is never spun to; the robot backs on the turn's heading");

  // 6. A moving object near the robot (the Pi's R=O: STOP:BACK) holds the backing; once it is
  // safe again the rest is backed, with no second squaring spin.
  fresh();
  plant.rearWall = true;
  plant.thetaDeg = 3.0;
  uint32_t heldAt = 0;
  long heldPosition = LONG_MIN;
  bool stayedStill = true;
  t0 = fakeNow;
  tickHook = [&] {
    if (!heldAt && wheels() < -3000) { heldAt = fakeNow; plant.rearClear = false; }
    if (heldAt && fakeNow - heldAt > 600 && fakeNow - heldAt < 3000) {
      if (heldPosition == LONG_MIN) heldPosition = wheels();
      stayedStill = stayedStill && wheels() == heldPosition;
    }
    if (heldAt && fakeNow - heldAt >= 3000) plant.rearClear = true;
    if (fakeNow - t0 > 40000) resetQueued = true;
  };
  ok = backIntoPlace(4000);
  check(ok && heldAt && stayedStill && wheels() == -8000 && count("[PARK rear=CORRECTING") == 1,
        "a moving object near the robot holds the backing; safe again, it backs the rest without "
        "squaring again");

  // 7. The contact guard (the one deviation from "don't mind the wall"): the floor's turn spot,
  // the wall 74-78 cm from the LiDAR, wheels covering about half the header's distance per
  // step. The full 8200 steps would push the rear 11-13 cm into the wall; the guard ends the
  // same single move at the wall.
  struct WallCase { double wallCm, stepsPerCm; const char* label; };
  const WallCase walls[] = {
    {74.1, 147.0, "the floor's turn spot at B (wall 74.1 cm, 147 steps/cm)"},
    {77.9, 156.7, "wall 77.9 cm, the wheels at exactly half the assumed travel (3200 steps/rev)"},
    {73.9, 140.0, "wall 73.9 cm, wheels 5% further per step than the floor's"},
  };
  for (const WallCase& c : walls) {
    fresh();
    plant.rearWall = true;
    plant.stepsPerCm = c.stepsPerCm;
    plant.rearWallXCm = plant.xCm - c.wallCm;
    plant.minRearGapCm = 1e9;
    t0 = fakeNow;
    tickHook = [&] { if (fakeNow - t0 > 40000) resetQueued = true; };
    ok = backIntoPlace(PARK_BACK_STEPS);
    std::printf("INFO %s: rear corner stopped %.1f cm from the wall (nearest %.1f) after %ld steps\n",
                c.label, plant.rearGapCm(), plant.minRearGapCm, -wheels() / 2);
    check(ok && sent("[PARK back=WALL_GUARD") && plant.minRearGapCm > 0.0 && plant.rearGapCm() < 3.5 &&
          count("[BACK:START]") == 1, c.label);
  }
  // A deep spot: the wall further than the route's step reaches is not the spot's wall: the
  // owner's 8200 steps, the guard never trips.
  fresh();
  plant.rearWall = true;
  plant.stepsPerCm = 147.0;
  plant.rearWallXCm = plant.xCm - 120.0;
  t0 = fakeNow;
  tickHook = [&] { if (fakeNow - t0 > 60000) resetQueued = true; };
  ok = backIntoPlace(PARK_BACK_STEPS);
  std::printf("INFO deep spot: rear corner %.1f cm from the wall after the full step\n", plant.rearGapCm());
  check(ok && wheels() == -2 * 8200 && !sent("WALL_GUARD") && plant.rearGapCm() > 0.0,
        "a wall deeper than the step reaches: the owner's 8200 steps");

  // 8. A parking continued part-way (Continue after a stop beside the wall): no squaring spin
  // beside the wall, only the rest (3000 steps left; the wall 50 cm behind the LiDAR is
  // further than they reach).
  fresh();
  plant.rearWall = true;
  plant.thetaDeg = 3.0;
  plant.stepsPerCm = 147.0;
  plant.rearWallXCm = plant.xCm - 50.0;
  t0 = fakeNow;
  tickHook = [&] { if (fakeNow - t0 > 30000) resetQueued = true; };
  ok = backIntoPlace(3000, true);
  check(ok && !sent("[PARK rear=CORRECTING") && !sent("[PARK rear=ALIGNED") && wheels() == -6000 &&
        sent("square=CONTINUED"),
        "a continued parking backs only the rest, without a squaring spin beside the wall");
  // The same with no wall in view: 4000 steps were backed blind, so 4200 more make the 8200.
  fresh();
  t0 = fakeNow;
  tickHook = [&] { if (fakeNow - t0 > 30000) resetQueued = true; };
  ok = backIntoPlace(PARK_BACK_STEPS - 4000, true);
  check(ok && wheels() == -2 * 4200 && sent("square=CONTINUED"),
        "a continued parking with no wall in view keeps the whole backing to the owner's 8200 steps");

  // 9. The MPU sees the chassis turn while backing (a wheel caught or slipping): it stops there.
  fresh();
  plant.leftWheelScale = 0.6;
  t0 = fakeNow;
  tickHook = [&] { if (fakeNow - t0 > 30000) resetQueued = true; };
  ok = backIntoPlace(8200);
  check(ok && sent("[PARK back=DRIFTED") && wheels() > -16400 && std::fabs(plant.thetaDeg) < 9.0,
        "turning more than 6 degrees while backing stops the parking where it stands, with no spin");

  // 10. The heading stream lost mid-backing brakes; it backs the rest once the stream is back.
  fresh();
  uint32_t lostAt = 0;
  long lostPosition = LONG_MIN;
  bool stillWhileLost = true;
  t0 = fakeNow;
  tickHook = [&] {
    if (!lostAt && wheels() < -4000) { lostAt = fakeNow; plant.streamMpu = false; }
    if (lostAt && fakeNow - lostAt > 400 && fakeNow - lostAt < 2500) {
      if (lostPosition == LONG_MIN) lostPosition = wheels();
      stillWhileLost = stillWhileLost && wheels() == lostPosition;
    }
    if (lostAt && fakeNow - lostAt >= 2500) plant.streamMpu = true;
    if (fakeNow - t0 > 60000) resetQueued = true;
  };
  ok = backIntoPlace(6000);
  check(ok && lostAt && stillWhileLost && wheels() == -12000,
        "losing the heading stream brakes the backing; it resumes the rest when the stream returns");

  // 11. Owner, 2026-11-21: "Park near the wall and not 1 foot away", on both routes. The robot is
  // modelled as the station recording bounds it (2026-11-14: it sat with the wall 22.1-22.3 cm
  // behind the LiDAR, so its rear edge is at most ~22 cm behind it). Since 2026-11-20 the leaving
  // straight stops at the hallway centre, so the return's turn spot can stand on the centre line,
  // about 92 cm from A's wall; B's stood 74-78 cm from its wall. The route's own backing step
  // must reach the wall from both.
  struct ParkCase { double wallCm; const char* label; };
  const ParkCase parks[] = {
    {76.7, "B's turn spot on 2026-11-21 (wall 76.7 cm), rear edge 22 cm"},
    {92.0, "a turn spot on the hallway centre line (wall 92 cm), rear edge 22 cm"},
  };
  for (const ParkCase& c : parks) {
    fresh();
    plant.rearWall = true;
    plant.stepsPerCm = 147.0;
    plant.rearEdgeCm = 22.0;
    plant.rearWallXCm = plant.xCm - c.wallCm;
    plant.minRearGapCm = 1e9;
    t0 = fakeNow;
    tickHook = [&] { if (fakeNow - t0 > 60000) resetQueued = true; };
    ok = backIntoPlace(PARK_BACK_STEPS);
    std::printf("INFO %s: rear corner stopped %.1f cm from the wall (nearest %.1f) after %ld steps\n",
                c.label, plant.rearGapCm(), plant.minRearGapCm, -wheels() / 2);
    check(ok && sent("[PARK back=WALL_GUARD") && plant.minRearGapCm > 0.0 && plant.rearGapCm() < 2.5,
          c.label);
  }
  // A real rear edge nearer the LiDAR than 22 cm (not measured yet): it stops short, never touches.
  {
    fresh();
    plant.rearWall = true;
    plant.stepsPerCm = 147.0;
    plant.rearEdgeCm = 12.0;
    plant.rearWallXCm = plant.xCm - 92.0;
    plant.minRearGapCm = 1e9;
    t0 = fakeNow;
    tickHook = [&] { if (fakeNow - t0 > 60000) resetQueued = true; };
    ok = backIntoPlace(PARK_BACK_STEPS);
    std::printf("INFO rear edge 12 cm behind the LiDAR, wall 92 cm: rear stopped %.1f cm from the wall\n",
                plant.rearGapCm());
    check(ok && plant.minRearGapCm > 0.0 && plant.rearGapCm() < 13.0,
          "a rear edge nearer the LiDAR than the 22 cm assumed stops short of the wall, never into it");
  }
  // 12. No wall measured at the turn spot: the owner's 8200 steps, never the longer limit.
  fresh();
  t0 = fakeNow;
  tickHook = [&] { if (fakeNow - t0 > 60000) resetQueued = true; };
  ok = backIntoPlace(PARK_BACK_STEPS);
  check(ok && wheels() == -2 * 8200 && sent("square=TURN_NO_WALL"),
        "with no wall measured the route's backing is the owner's 8200 steps");

  // 13. The 2026-12-05 17:39 Collection parking: the wall measured 1.5 degrees off ([PARK
  // rear=CORRECTING err=-1.50]), then the check after the correction did not come within the 4 s
  // (a person behind GARBY). The measured wall was dropped and it backed the blind 8200 steps,
  // "far from the wall again". The wall it measured still sets the travel; it is in view again
  // while backing, so the contact guard ends the move at it.
  fresh();
  plant.rearWall = true;
  plant.stepsPerCm = 147.0;
  plant.rearEdgeCm = 22.0;
  plant.rearWallXCm = plant.xCm - 95.4;
  plant.minRearGapCm = 1e9;
  plant.thetaDeg = 1.5;
  t0 = fakeNow;
  tickHook = [&] {
    if (sent("[PARK rear=CORRECTING")) plant.rearValid = sent("[PARK back=START");
    if (fakeNow - t0 > 60000) resetQueued = true;
  };
  ok = backIntoPlace(PARK_BACK_STEPS);
  std::printf("INFO wall measured once, the check after the correction missed: rear stopped %.1f cm from the wall "
              "after %ld steps\n", plant.rearGapCm(), -wheels() / 2);
  check(ok && sent("[PARK rear=NO_WALL") && sent("square=TURN_NO_WALL") && !sent("wall=-1.0") &&
        sent("[PARK back=WALL_GUARD") && plant.minRearGapCm > 0.0 && plant.rearGapCm() < 2.5,
        "a wall measured before the squaring check missed still takes the backing to the wall");

  // 14. Someone behind GARBY hides the wall for as long as it squares up and backs (Collection
  // parking, 2026-12-05 17:39; owner, 2026-12-24: "The parking was far again from the wall for
  // Collection Point"). The blind 8200 steps end about 17 cm short. Standing there, GARBY sees the
  // wall again and backs the rest to it. The same when the wheels cover a third less than expected.
  for (const bool hidden : {true, false}) {
    fresh();
    plant.rearWall = true;
    plant.stepsPerCm = hidden ? 147.0 : 172.0;
    plant.rearWallXCm = plant.xCm - (hidden ? 95.4 : 85.0);
    plant.minRearGapCm = 1e9;
    bool backed = false;
    double firstGap = 0.0;
    t0 = fakeNow;
    tickHook = [&] {
      if (!backed && count("[BACK:END]") == 1) { backed = true; firstGap = plant.rearGapCm(); }
      // Seen while it squares up in the second case, and in both once the first move has ended.
      plant.rearValid = backed || (!hidden && !sent("[PARK back=START"));
      if (fakeNow - t0 > 60000) resetQueued = true;
    };
    ok = backIntoPlace(PARK_BACK_STEPS);
    std::printf("INFO %s: the first move ended %.1f cm from the wall, the parking %.1f cm (nearest %.1f) after %ld steps\n",
                hidden ? "wall hidden until GARBY stands" : "wheels covering less than expected, the wall lost on the way",
                firstGap, plant.rearGapCm(), plant.minRearGapCm, -wheels() / 2);
    check(ok && firstGap > 3.0 && sent("[PARK back=WALL_GUARD") && plant.minRearGapCm > 0.0 && plant.rearGapCm() < 2.5 &&
          -wheels() / 2 <= PARK_BACK_STEPS,
          hidden ? "a wall hidden until GARBY stands short of it: it backs the rest to the wall"
                 : "wheels that covered less than expected: it backs the rest to the wall");
  }

  if (failures) { std::fprintf(stderr, "%d rear parking check(s) failed\n", failures); return 1; }
  std::printf("Rear parking checks PASS\n");
  return 0;
}
