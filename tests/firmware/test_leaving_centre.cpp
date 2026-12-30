// The leaving straight to the hallway centre (owner, 2026-11-20: "instead of having the step
// for it with 8200 let's just make the lidar work for it. Make use of lidar to make sure that
// garby was center of the hallway for best accuracy. Keep the long hallway run as is, make the
// parking as is for now since it was not tested yet").
//
// The real executor and UART parser drive the route's leaving straight (OUTBOUND_ROUTE[0])
// through the kinematic plant of hallway_sim.h, which sends the Pi's CX (the travel still to
// the midpoint between the wall ahead and the wall behind) as the bridge's C lines, delayed
// like the real Pi -> BLE -> bridge path. The plant's wheels never slip and its stepper has no
// ramp: this shows where the executor puts its stop, not where a real robot comes to rest.
//
// LEAVING_CENTRE_BEFORE_CHANGE compiles only the first check, which uses interfaces that
// existed before the change, to show it failing on the unchanged executor.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O1")
#endif
#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"
#include "hallway_sim.h"
#include <climits>
#include <functional>

static FastAccelStepper a, b;
static hallway_sim::Plant plant;
static int failures = 0;
static void check(bool ok, const char* label) {
  std::printf("%s %s\n", ok ? "PASS" : "FAIL", label);
  if (!ok) ++failures;
}
static bool sent(const char* text) { return ESP_Serial.tx.find(text) != std::string::npos; }
static long mean() { return (a.getCurrentPosition() + b.getCurrentPosition()) / 2; }

static void fresh(double stepsPerCm = 147.0) {
  tickHook = backgroundHook = nullptr;
  fakeNow = 5000;
  operatorStopMarker = 0;
  operatorEmergencyLatched = operatorManualStartRequired = false;
  operatorSonarEnabled = false;
  a = FastAccelStepper(); b = FastAccelStepper(); stepper1 = &a; stepper2 = &b;
  fullReset(); garbyState = GarbyState::RUNNING;
  heading = HeadingControl();
  uartRxBuffer = "";
  plant = hallway_sim::Plant(); plant.walls = false; plant.rearWall = false;
  plant.stepsPerCm = stepsPerCm;   // the floor's 2026-11-19 travel per step, unless a case says
  plant.attach(&a, &b, &ESP_Serial.rx); plant.backing = &backingActive;
  ESP_Serial.rx.clear(); ESP_Serial.tx.clear();
  backgroundHook = [] { plant.tick(); };
  for (int i = 0; i < 400; ++i) { delay(1); pollESP(); }
  beginRouteHeading(); heading.confirmTurnSides();
}

// What a run of the leaving straight did, watched every tick.
struct Watch {
  uint32_t maxSpeed = 0, speedNearCentre = 0, firstMoveMs = 0;
  bool wentBack = false, beyondLimit = false;
};
static Watch watch;
static std::function<void()> during;
static int beyondLimit = 0, backwards = 0;   // over every case: past the step's amount, wheels reversed

// The route's leaving straight with the hallway centre centreCm ahead (NaN: no C lines).
static bool leave(double centreCm, int32_t amount = OUTBOUND_ROUTE[0].amount) {
  if (!std::isnan(centreCm)) plant.centreXCm = plant.xCm + centreCm;
  watch = Watch();
  const uint32_t t0 = fakeNow;
  long last = mean();
  const long limit = mean() + amount;
  tickHook = [t0, last, limit]() mutable {
    if (fakeNow - t0 > 60000) resetQueued = true;
    const long now = mean();
    if (now > limit) watch.beyondLimit = true;
    if (now < last) watch.wentBack = true;
    if (!watch.firstMoveMs && now != last) watch.firstMoveMs = fakeNow - t0;
    last = now;
    if (a.isRunning()) {
      if (a.speed > watch.maxSpeed) watch.maxSpeed = a.speed;
      if (!std::isnan(plant.centreXCm) && std::fabs(plant.centreXCm - plant.xCm) < 5.0 &&
          a.speed > watch.speedNearCentre) watch.speedNearCentre = a.speed;
    }
    if (during) during();
  };
  const bool ok = runRouteStep(OUTBOUND_ROUTE[0], amount, false);
  tickHook = nullptr;
  during = nullptr;
  if (watch.beyondLimit) ++beyondLimit;
  if (watch.wentBack) ++backwards;
  const size_t at = ESP_Serial.tx.rfind("[HEADING CENTRE");
  if (at != std::string::npos)
    std::printf("INFO %s\n", ESP_Serial.tx.substr(at, ESP_Serial.tx.find(']', at) - at + 1).c_str());
  return ok;
}
static double offCentre() { return plant.xCm - plant.centreXCm; }  // + = past the centre
// One checksummed C line, as the bridge sends it.
static std::string centreLine(unsigned long acquisition, unsigned age, long offsetMm,
                              bool damaged = false) {
  char payload[64], line[80];
  std::snprintf(payload, sizeof(payload), "C,%lu,%u,1,%ld", acquisition, age, offsetMm);
  unsigned char sum = 0;
  for (const char* p = payload; *p; ++p) sum ^= (unsigned char)*p;
  std::snprintf(line, sizeof(line), "%s*%02X\n", payload, damaged ? (unsigned char)(sum ^ 0x55) : sum);
  return line;
}

int main() {
  // 1. The floor's spot: the centre 40 cm out (5880 steps at 147 steps/cm). The old fixed
  // 8200 steps ended 15.8 cm past it (the floor saw 2-21 cm).
  fresh();
  bool ok = leave(40.0);
  std::printf("INFO centre 40 cm out: stopped %+.2f cm from the centre after %ld steps\n",
              offCentre(), mean());
  check(ok && std::fabs(offCentre()) <= 1.5 && mean() < 8200 && !watch.wentBack,
        "the leaving straight stops within 1.5 cm of the hallway centre the LiDAR measures");

#ifndef LEAVING_CENTRE_BEFORE_CHANGE
  check(sent("[HEADING CENTRE end=LIDAR"), "and says the LiDAR ended it");
  check(watch.speedNearCentre > 0 &&
        watch.speedNearCentre <= HeadingControl::LEAVING_CENTRE_SPEED_HZ * 21 / 20,
        "it covers its last centimetres slowly");
  // These wheels take a new speed at once (no ramp): the route speed shows only where its brake
  // to the slow speed fits before the last 10 cm. On the floor the ramp reaches about 4700
  // steps/s in 40 cm, whatever MAX_SPEED is (2026-12-05: 8000).
  fresh();
  leave(55.0);
  std::printf("INFO centre 55 cm out: top %u, within 5 cm of the centre %u steps/s\n",
              (unsigned)watch.maxSpeed, (unsigned)watch.speedNearCentre);
  check(watch.maxSpeed >= MAX_SPEED * 9 / 10 && watch.speedNearCentre > 0 &&
        watch.speedNearCentre <= HeadingControl::LEAVING_CENTRE_SPEED_HZ * 21 / 20 &&
        std::fabs(offCentre()) <= 1.5,
        "with room to brake (the centre 55 cm out) it sets off at the route speed and ends slowly");

  // 2. Wheels covering more or less than the assumed 147 steps per cm.
  const double rates[] = {140.0, 156.7, 78.4};
  for (double rate : rates) {
    fresh(rate);
    ok = leave(40.0);
    char label[160];
    std::snprintf(label, sizeof(label), "with the wheels at %.1f steps/cm it still stops within "
                  "1.5 cm of the centre (%+.2f cm)", rate, offCentre());
    check(ok && std::fabs(offCentre()) <= 1.5 && !watch.wentBack, label);
  }

  // 3. No walls: it looks for at most LEAVING_CENTRE_WAIT_MS standing still, then drives the
  // whole amount, as the leaving straight did before.
  fresh();
  ok = leave(NAN);
  std::printf("INFO no walls: first step after %lu ms\n", (unsigned long)watch.firstMoveMs);
  check(ok && mean() == 8200 && sent("[HEADING CENTRE end=NO_WALLS steps=8200 of=8200") &&
        watch.firstMoveMs <= HeadingControl::LEAVING_CENTRE_WAIT_MS + 1000U,
        "with no centre measured it drives its full 8200 steps after a short look");

  // 4. The centre further than the step allows: never more than its 8200 steps.
  fresh();
  ok = leave(70.0);
  check(ok && mean() == 8200 && sent("[HEADING CENTRE end=LIMIT"),
        "a centre beyond the step's 8200 steps stops it at 8200, never further");

  // 5. The walls lost once it is under way: the last centre and the wheels finish it.
  fresh();
  during = [] { if (plant.xCm > 15.0) plant.centreValid = false; };
  ok = leave(40.0);
  check(ok && std::fabs(offCentre()) <= 1.5,
        "walls lost part-way: the centre measured before and the wheel travel still end it there");

  // 6. Walls only in view after 10 cm: no standing confirmation, it sets off on its full
  // amount, confirms the centre while driving and still stops there.
  fresh();
  plant.centreFromXCm = 10.0;
  ok = leave(40.0);
  check(ok && std::fabs(offCentre()) <= 1.5 && sent("end=LIDAR"),
        "walls that come into view while it drives still end it at the centre");

  // 7. A hold part-way (a mover, STOP for 2 s): it waits, resumes and still stops at the centre.
  fresh();
  uint32_t heldAt = 0, lastStop = 0;
  long heldPosition = LONG_MIN;
  bool stillWhileHeld = true;
  during = [&] {
    if (!heldAt && plant.xCm > 20.0) { heldAt = fakeNow; plant.sendGo = false; }
    if (heldAt && fakeNow - heldAt < 2000 && fakeNow - lastStop >= 150) {
      lastStop = fakeNow;
      ESP_Serial.rx += "STOP\n";
    }
    if (heldAt && fakeNow - heldAt > 400 && fakeNow - heldAt < 2000) {
      if (heldPosition == LONG_MIN) heldPosition = mean();
      stillWhileHeld = stillWhileHeld && mean() == heldPosition;
    }
    if (heldAt && fakeNow - heldAt >= 2000) plant.sendGo = true;
  };
  ok = leave(40.0);
  check(ok && heldAt && stillWhileHeld && std::fabs(offCentre()) <= 1.5 && !watch.wentBack,
        "a hold part-way waits standing still, then it still stops at the centre");

  // 8. Already at the centre, or past it: it does not drive on, and never backwards.
  fresh();
  ok = leave(0.3);
  check(ok && mean() < 300 && !watch.wentBack, "standing at the centre it hardly moves");
  fresh();
  ok = leave(-6.0);
  check(ok && mean() == 0 && !watch.wentBack && sent("end=LIDAR steps=0"),
        "past the centre it does not move at all (the turn comes next), and never reverses");

  // 9. One wrong scan (a fixture fitted instead of the far wall, 30 cm off) does not move the
  // stop: it disagrees with the centre already measured.
  fresh();
  uint32_t biasAt = 0;
  during = [&] {
    if (!biasAt && plant.xCm > 15.0) { biasAt = fakeNow; plant.centreBiasCm = -30.0; }
    if (biasAt && fakeNow - biasAt >= 174) plant.centreBiasCm = 0.0;
  };
  ok = leave(40.0);
  check(ok && biasAt && std::fabs(offCentre()) <= 1.5 && sent("rejected=1"),
        "a single scan 30 cm off is rejected and the stop stays at the centre");

  // 10. A Continue part-way in: the rest of the step (3000 steps) still ends at the centre.
  fresh();
  plant.centreXCm = plant.xCm + 10.0;
  ok = leave(NAN, 3000);
  check(ok && std::fabs(offCentre()) <= 1.5 && mean() < 3000,
        "a continued leaving straight stops at the centre, not at the rest of its steps");

  // 11. Evidence that is not a fresh measurement never ends the straight: a repeated
  // acquisition ID and over-age scans leave it driving its full steps.
  struct BadCase { const char* label; bool stale; };
  const BadCase bad[] = {{"repeated C acquisition IDs never confirm a centre", false},
                         {"over-age C scans (901 ms) never confirm a centre", true}};
  for (const BadCase& c : bad) {
    fresh();
    uint32_t scanMs = fakeNow, acquisition = 50;
    during = [&] {
      if (fakeNow - scanMs < 174) return;
      scanMs = fakeNow;
      ESP_Serial.rx += centreLine(c.stale ? ++acquisition : 1, c.stale ? 901U : 0U, 200);
    };
    ok = leave(NAN);
    check(ok && mean() == 8200 && sent("end=NO_WALLS"), c.label);
  }

  // 12. C lines are position evidence only.
  fresh();
  shouldStop = true;
  const unsigned long pathTime = lastPathCommandMs;
  ESP_Serial.rx += centreLine(900, 0, 250);
  pollESP();
  HeadingControl::CentreView view;
  check(shouldStop && lastPathCommandMs == pathTime && heading.centreViewSince(fakeNow - 100, fakeNow, &view) &&
        std::fabs(view.offsetCm - 25.0f) < 0.01f,
        "a C line is parsed but never grants GO or refreshes path permission");
  ESP_Serial.rx += centreLine(901, 0, 250, true); pollESP();
  check(!heading.centreViewSince(fakeNow - 100, fakeNow, &view),
        "a damaged C checksum withdraws the centre");
  processESPMessage("[BLE CONNECTION ESTABLISHED]");
  ESP_Serial.rx += centreLine(1, 0, -40);
  pollESP();
  check(heading.centreViewSince(fakeNow - 100, fakeNow, &view) && view.acquisition == 1 &&
        std::fabs(view.offsetCm + 4.0f) < 0.01f,
        "a restarted Pi scan sequence is accepted after the reconnect");
  check(beyondLimit == 0 && backwards == 0,
        "in no case did the leaving straight drive past its step's amount or turn a wheel backwards");
#endif

  if (failures) { std::fprintf(stderr, "%d leaving centre check(s) failed\n", failures); return 1; }
  std::printf("Leaving centre checks PASS\n");
  return 0;
}
