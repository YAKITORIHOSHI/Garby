#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"
#include "hallway_sim.h"
#include "tof_fixture.h"
#include <functional>

static FastAccelStepper leftWheel, rightWheel;
static hallway_sim::Plant plant;
static int failures = 0;

static void check(bool ok, const char* label) {
  std::printf("%s %s\n", ok ? "PASS" : "FAIL", label);
  if (!ok) ++failures;
}

static void readyRobot(bool walls) {
  tickHook = nullptr;
  backgroundHook = nullptr;
  fakeNow = 5000;
  operatorEmergencyLatched = false;
  operatorSonarEnabled = true;
  leftWheel = FastAccelStepper();
  rightWheel = FastAccelStepper();
  stepper1 = &leftWheel;
  stepper2 = &rightWheel;
  fullReset();
  garbyState = GarbyState::RUNNING;
  ESP_Serial.rx.clear();
  ESP_Serial.tx.clear();
  resetTofFixture();
  heading = HeadingControl();
  heading.attach(stepper1, stepper2);
  heading.confirmTurnSides();
  plant = hallway_sim::Plant();
  plant.stepsPerCm = 147.0;
  plant.walls = walls;
  plant.attach(stepper1, stepper2, &ESP_Serial.rx);
  backgroundHook = []() { plant.tick(); noteBridgeRx(); };
  for (int i = 0; i < 400; ++i) {
    delay(1);
    pollESP();
  }
  beginRouteHeading();
}

// The far wall on the leaving straight (owner, 2026-12-03): with no LiDAR centre at
// all, a still wall across the whole sweep lets the fallback travel run and holds
// only within 25 cm of its depth. TOFROUTE held here once the wall was within 60 cm.
static void checkLeavingFarWall() {
  readyRobot(false);
  plant.centreValid = false;
  routeLegBegin(RouteResume::OUTBOUND, false, 0, 5, RouteOp::STRAIGHT, STEP_STATION | STEP_TO_CENTRE, 0);
  const uint32_t started = fakeNow;
  bool heldAtWall = false;
  double nearestCm = 999.0;
  tofScene([](int bearing) { return (float)((62.0 - plant.xCm) / std::cos(bearing * DEG_TO_RAD)); });
  tickHook = [&]() {
    nearestCm = std::min(nearestCm, 62.0 - plant.xCm);
    heldAtWall = haltWaitingForClearance && !motorsRunning() && frontRangeCoverageFresh();
    if (fakeNow - started > 15000) resetQueued = true;
  };
  driveToHallwayCentre(8200);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  routeLegEnd();
  check(plant.xCm > 25.0 && nearestCm > 24.0 && heldAtWall,
        "a still far wall lets the leaving straight run on without the LiDAR centre and holds only within 25 cm");
}

static void checkLeavingChairFoot() {
  readyRobot(false);
  plant.centreXCm = 32.0;
  plant.centreNoiseCm = 0.0;
  routeLegBegin(RouteResume::OUTBOUND, false, 0, 5, RouteOp::STRAIGHT, STEP_STATION | STEP_TO_CENTRE, 0);
  const uint32_t started = fakeNow;
  bool heldForFoot = false, movedBeforeValidClear = false, thinReported = false;
  tof.beforeRead = [&]() {
    const auto elapsed = fakeNow - started;
    const bool foot = std::abs(tofBearing() - 20) <= 5;
    tofReads(foot && elapsed < 2600 ? 33.0f : 0.0f);
    if (foot && elapsed >= 2600 && elapsed < 4000) tof.ranging_data.range_status = VL53L1X::SigmaFail;
  };
  tickHook = [&]() {
    const auto elapsed = fakeNow - started;
    heldForFoot |= elapsed < 2600 && haltWaitingForClearance && frontRangeCoverageFresh();
    thinReported |= ESP_Serial.tx.find("[MOTION:LOCAL_THIN]") != std::string::npos;
    movedBeforeValidClear |= elapsed < 4000 && motorsRunning();
    if (elapsed > 15000) resetQueued = true;
  };
  const bool complete = driveToHallwayCentre(8200);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  routeLegEnd();
  check(heldForFoot && !movedBeforeValidClear && complete && std::fabs(plant.xCm - 32.0) < 0.5,
        "a chair-foot return on the leaving leg holds through unusable readings, then resumes to centre");
  check(thinReported, "the hold names a chair leg or foot");
}

static void checkNudge(uint8_t allow, bool expectNudge) {
  readyRobot(true);
  plant.allow = allow;
  const uint32_t started = fakeNow;
  bool requestedRight = false, steeredRight = false, requestedLeft = false;
  float excursion = 0.0f;
  // A wide low return on the left (a bin, not a leg) 50 cm beside the centre line,
  // outside the 30 cm stop corridor.
  tofScene([](int bearing) { return bearing >= 45 ? 50.0f / std::sin(bearing * DEG_TO_RAD) : 0.0f; });
  tickHook = [&]() {
    requestedRight |= tofNudge == 'R';
    steeredRight |= tofNudge == 'R' && heading.appliedCut() > 0.0f;
    requestedLeft |= tofNudge == 'L';
    if (tofNudge == 'R') excursion = fmaxf(excursion, fabsf(heading.centerTargetDeg()));
    if (fakeNow - started > 25000) resetQueued = true;
  };
  const bool complete = safeMoveDistance(50000, false, true);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  check(complete && !requestedLeft && requestedRight == expectNudge && steeredRight == expectNudge &&
        excursion <= HeadingControl::MAX_CLEARANCE_STEER_DEG,
        expectNudge ? "a left edge return requests a bounded right nudge when both sensors permit it" :
                      "the existing steering permission vetoes a nudge toward an uncleared side");
}

static void checkAcquisitionPose() {
  FrontRangeSweep sweep;
  FrontRangeSweep::Path path{0, 147.0f, -1.0f};
  sweep.record(DEFAULT_VIEW, 750, 1000, 0, path);
  check(!sweep.blocking(1000, path, true), "a 75 cm return starts beyond the stop threshold");
  path.position = 2940;
  check(sweep.blocking(1300, path, true), "the same return enters the stop threshold after 20 cm of wheel travel");
  int16_t profile[FrontRangeSweep::SECTOR_COUNT];
  sweep.profile(1300, path, true, profile);
  check(profile[FrontRangeSweep::CENTER_SECTOR] == 550, "the phone profile projects the return from the current wheel position");
}

// Shapes (owner, 2026-12-03). Each pass records sectors -60..+60 in order.
static void pass(FrontRangeSweep& sweep, uint32_t at, int32_t position, float horizonCm,
                 int16_t (*mm)(int bearing)) {
  const FrontRangeSweep::Path path{position, 147.0f, horizonCm};
  for (unsigned i = 1; i <= 13; ++i)
    sweep.record(DEFAULT_VIEW + FrontRangeSweep::bearing(i), mm(FrontRangeSweep::bearing(i)), at + i * 20, position, path);
}

static void checkShapes() {
  const FrontRangeSweep::Path straight{0, 147.0f, -1.0f};
  // 64 cm away at 40-50 degrees: beside the body's corridor.
  FrontRangeSweep leg, bin, legs;
  pass(leg, 1000, 0, -1.0f, [](int b) -> int16_t { return b == 40 || b == 50 ? 660 : 0; });
  pass(bin, 1000, 0, -1.0f, [](int b) -> int16_t { return b >= 40 ? 660 : 0; });
  pass(legs, 1000, 0, -1.0f, [](int b) -> int16_t { return abs(b) == 40 || abs(b) == 50 ? 660 : 0; });
  check(leg.shape(11, 1300, straight) == FrontRangeSweep::Shape::THIN && !leg.blocking(1300, straight, true),
        "a leg or foot beside the path is not in the way and does not hold");
  check(bin.shape(11, 1300, straight) == FrontRangeSweep::Shape::OTHER && !bin.blocking(1300, straight, true),
        "a wider return beside the path, such as a bin, keeps the body's corridor and does not hold");
  check(legs.blocking(1300, straight, true) && legs.thinHolding(1300, straight),
        "legs on both sides of the path may carry a seat across it and hold");

  // They stay held when the bearings beyond them stop answering (review, 2026-12-03),
  // long enough for their last usable readings to age out.
  for (uint32_t at = 1400; at <= 2600; at += 400)
    pass(legs, at, 0, -1.0f, [](int b) -> int16_t { return abs(b) == 40 || abs(b) == 50 ? 660 : abs(b) == 60 ? -1 : 0; });
  check(legs.shape(12, 2900, straight) == FrontRangeSweep::Shape::OTHER && legs.blocking(2900, straight, true) &&
        legs.thinHolding(2900, straight),
        "their hold keeps its wider corridor when their shape can no longer be told");

  FrontRangeSweep inPath;
  pass(inPath, 1000, 0, -1.0f, [](int b) -> int16_t { return b == 50 ? 400 : 0; });
  check(inPath.blocking(1300, straight, true) && inPath.thinHolding(1300, straight),
        "a narrow return inside the body corridor latches a thin hold");
  pass(inPath, 1400, 0, -1.0f, [](int b) -> int16_t { return b == 50 ? 400 : b == 60 ? -1 : 0; });
  check(inPath.blocking(1700, straight, true) && inPath.thinHolding(1700, straight),
        "checking an active thin hold inside the body corridor preserves its shape after a neighbour drops");
  pass(inPath, 1800, 0, -1.0f, [](int) -> int16_t { return 0; });
  check(inPath.blocking(2100, straight, true), "one clear pass does not release a thin hold");
  pass(inPath, 2200, 0, -1.0f, [](int) -> int16_t { return 0; });
  check(!inPath.blocking(2500, straight, true), "two clear passes release a thin hold");

  // A foot 35 degrees left that one shot a pass sees, now in one sector and now in the next: only a
  // clear look where it was counts toward the release, once a pass (2026-12-24: any two clear shots
  // of the sector did, and a simulated foot was let go and driven over).
  FrontRangeSweep edge;
  uint32_t at = 1000;
  const auto sweepBy = [&](float offset, bool foot) {  // a pass, a shot every 5 degrees
    for (float b = -60.0f + offset; b <= 61.0f; b += 5.0f)
      edge.record(DEFAULT_VIEW + b, foot && fabsf(b - 35.0f) <= 1.0f ? 450 : 0, at += 20, 0, straight);
  };
  bool kept = true;
  for (const float offset : {1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 0.0f}) {
    sweepBy(offset, true);
    kept = kept && edge.blocking(at, straight, true);
  }
  check(kept, "a foot one shot a pass sees, on either side of a sector's edge, keeps its hold");
  sweepBy(2.5f, false);
  check(edge.blocking(at, straight, true), "a pass that looks twice where the foot was counts once toward the release");
  sweepBy(2.5f, false);
  check(!edge.blocking(at, straight, true), "a second pass, clear there too, releases it");

  // A flat wall seen at every bearing: forward depth 50 cm, then the wheels close 26 cm.
  static float depthCm = 50.0f;
  auto wall = [](int b) -> int16_t { return (int16_t)lroundf((depthCm + 2.0f) / std::cos(b * DEG_TO_RAD) * 10.0f); };
  FrontRangeSweep leaving;
  pass(leaving, 1000, 0, 80.0f, wall);
  const bool heldFirst = leaving.blocking(1300, {0, 147.0f, 80.0f}, true);
  for (uint32_t at = 1400; at <= 3000; at += 400) pass(leaving, at, 0, 80.0f, wall);  // still, then cleared
  const bool wallKnown = leaving.shape(7, 3300, {0, 147.0f, 80.0f}) == FrontRangeSweep::Shape::WALL;
  const bool clearAt50 = !leaving.blocking(3300, {0, 147.0f, 80.0f}, true);
  depthCm = 30.0f;
  pass(leaving, 3400, 2940, 60.0f, wall);
  const bool clearAt30 = !leaving.blocking(3700, {2940, 147.0f, 60.0f}, true);
  depthCm = 24.0f;
  pass(leaving, 3800, 3822, 54.0f, wall);
  check(heldFirst && wallKnown && clearAt50 && clearAt30 && leaving.blocking(4100, {3822, 147.0f, 54.0f}, true),
        "a still wall across the sweep on the leaving straight holds only within 25 cm of its depth");
  check(leaving.shape(7, 4100, straight) != FrontRangeSweep::Shape::WALL,
        "the wall rule belongs to the leaving straight alone");

  // First held at 32 cm by the ordinary rule, then known as the wall: it releases.
  depthCm = 32.0f;
  FrontRangeSweep late;
  for (uint32_t at = 1000; at <= 3000; at += 400) pass(late, at, 0, 80.0f, wall);
  check(late.shape(7, 3300, {0, 147.0f, 80.0f}) == FrontRangeSweep::Shape::WALL && !late.blocking(3300, {0, 147.0f, 80.0f}, true),
        "a hold taken before the wall was known releases at the wall's own 25 cm");

  // The same surface closing in while the wheels stand still is not the wall, at
  // 10 cm a pass or at 4 cm (review, 2026-12-03: small steps once passed as still).
  for (const float step : {10.0f, 4.0f}) {
    FrontRangeSweep closing;
    static float perPass;
    perPass = step;
    for (uint32_t at = 1000; at <= 3000; at += 400) {
      depthCm = 60.0f - (at - 1000) / 400.0f * perPass;
      pass(closing, at, 0, 80.0f, wall);
    }
    check(closing.shape(7, 3300, {0, 147.0f, 80.0f}) != FrontRangeSweep::Shape::WALL && closing.blocking(3300, {0, 147.0f, 80.0f}, true),
          "a wide surface moving toward GARBY holds like any obstacle");
  }
}

// Nothing within Short mode's reach (owner, 2026-12-03): far returns came back out of
// bounds or wrapped, every route held at "Checking low front clearance" from its first
// second and the Map tab showed "No usable front reading".
static unsigned shotCount = 0;

static void checkOpenHallway() {
  readyRobot(true);
  shotCount = 0;
  tof.beforeRead = []() {
    tofReads(0.0f);
    tof.distanceMm = 2200;  // beyond reach, or aliased
    tof.ranging_data.range_status = ++shotCount % 2 ? VL53L1X::OutOfBoundsFail : VL53L1X::WrapTargetFail;
  };
  const uint32_t started = fakeNow;
  bool heldLate = false;
  tickHook = [&]() {
    heldLate |= fakeNow - started > 2000 && haltWaitingForClearance;
    if (fakeNow - started > 20000) resetQueued = true;
  };
  const bool complete = safeMoveDistance(20000, false, true);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  check(complete && !heldLate, "nothing within the front sensor's reach lets the long hallway run");
  check(ESP_Serial.tx.find("[MOTION:LOCAL_OBSTACLE]") == std::string::npos,
        "confirming the first coverage names no obstacle");
}

static void checkUnusableShots() {
  readyRobot(true);
  shotCount = 0;
  tof.beforeRead = []() {
    tofReads(0.0f);
    if (++shotCount % 4 == 0) tof.ranging_data.range_status = VL53L1X::SigmaFail;  // no distance
  };
  const uint32_t started = fakeNow;
  bool moved = false, heldAfterMoving = false;
  tickHook = [&]() {
    moved |= motorsRunning();
    heldAfterMoving |= moved && haltWaitingForClearance;
    if (fakeNow - started > 20000) resetQueued = true;
  };
  const bool complete = safeMoveDistance(20000, false, true);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  check(complete && !heldAfterMoving, "an occasional unusable shot neither erases a bearing's coverage nor holds the run");
}

// Low posts standing in the hallway (owner, 2026-12-04): a person's feet, an armchair's
// feet. Each result reads the nearest post the sensor's view takes in from where the
// simulated robot stands, the sensor 30 cm ahead of its centre. Across, the full window
// sees about 19 degrees and the look's 8 x 8 window about 14 (ST gives 27 and 20 degrees
// diagonally); a post shows once 1.5 degrees of it is in view. Short mode reaches about 1.3 m.
struct TofPost { double xCm, yCm, radiusCm; };
static std::vector<TofPost> posts;
// The full window's half-width across, and how far the look's window reaches. 13.5 degrees is
// the diagonal half-angle: the widest a route shot could see, servo lag included (estimate).
static double routeHalfDeg = 9.5, lookReachCm = 130.0;
// How far the full window gets 1.5 MCPS from a foot (0: any distance), the least the driver calls a
// target by itself. A thin upright thing's light falls with the cube of its distance, and the look's
// window gets half of it.
static double solidReachCm = 0.0;
// Each result the nearest point of a post anywhere in view (false), or the nearest hit of the rays
// across the window (true): a wide round thing beside the path then reads where the window meets it.
static bool rayCast = false;
// Moves the posts while a pass runs (feet shifting their weight); ms since the pass began.
static std::function<void(uint32_t)> movePosts;

static float postRangeCm(double bearingDeg) {
  const double rel = (plant.thetaDeg - plant.axisDeg) * DEG_TO_RAD;
  const double sx = plant.xCm + 30.0 * std::cos(rel), sy = plant.yCm + 30.0 * std::sin(rel);
  const double half = tof.roiWidth >= 16 ? routeHalfDeg : 7.1;
  const double reach = tof.roiWidth >= 16 ? 130.0 : lookReachCm;
  double nearest = 0.0;
  for (const TofPost& post : posts) {
    const double dx = post.xCm - sx, dy = post.yCm - sy, d = std::hypot(dx, dy);
    if (d <= post.radiusCm + 1.0) continue;
    const double centre = std::atan2(dy, dx) * RAD_TO_DEG - rel * RAD_TO_DEG;
    const double size = std::asin(post.radiusCm / d) * RAD_TO_DEG;
    const double overlap = std::min(centre + size, bearingDeg + half) - std::max(centre - size, bearingDeg - half);
    if (overlap < std::min(1.5, 2.0 * size)) continue;
    double range = d - post.radiusCm;
    if (rayCast) {  // the nearest of the rays across the window that meet the post
      range = 1e9;
      for (double a = bearingDeg - half; a <= bearingDeg + half + 1e-9; a += 0.25) {
        const double t = (a + rel * RAD_TO_DEG) * DEG_TO_RAD, ux = std::cos(t), uy = std::sin(t);
        const double along = ux * dx + uy * dy, disc = along * along - (d * d - post.radiusCm * post.radiusCm);
        if (disc >= 0.0 && along > 0.0) range = std::min(range, along - std::sqrt(disc));
      }
    }
    if (range <= reach && (nearest == 0.0 || range < nearest)) nearest = range;
  }
  return (float)nearest;
}

static void postShot() {
  const float cm = postRangeCm(tofBearing());
  tofReads(cm, solidReachCm > 0.0 && cm > 0.0f
      ? (float)(1.5 * std::pow(solidReachCm / cm, 3.0) * (tof.roiWidth >= 16 ? 1.0 : 0.5)) : 10.0f);
}

// The real body: 44 cm wide, chassis and motors (owner, 2026-12-05). Until then the
// firmware assumed 60. The scenes below keep each label's gap to this body's side.
static constexpr double BODY_HALF_CM = 22.0;

// The body's edge to a post's surface, sideways, while it is beside or ahead of the body.
static double bodyGapCm(const TofPost& post) {
  if (post.xCm < plant.xCm - 22.0 || post.xCm > plant.xCm + 30.0) return 1e9;
  return std::fabs(post.yCm - plant.yCm) - post.radiusCm - BODY_HALF_CM;
}

struct PassResult {
  bool complete = false;
  uint32_t longestHoldMs = 0;
  uint32_t longestHoldAfterStartMs = 0;  // once GARBY has set off
  double nearestGapCm = 1e9;
  bool nudgedRight = false, nudgedLeft = false, looked = false, thinHeld = false;
  int looks = 0;  // looks started
  double blockedLookXCm = -1.0;  // where it stood when a look first found its path blocked
};

// Where a run starts: the noise, the robot off the centre line and where the sweep happens
// to point. One start can hide a fault that others show.
struct PassStart { uint32_t seed; int servoDeg; int direction; double lateralCm; };
static const PassStart* passStart = nullptr;

// Drive the long hallway past `scene` from the centre line and see how it went.
static PassResult passPosts(const std::vector<TofPost>& scene, int32_t steps, uint32_t timeoutMs,
                            uint32_t removeAfterMs = 0) {
  readyRobot(true);
  if (passStart) {
    plant.seed(passStart->seed);
    plant.yCm = passStart->lateralCm;
    writeServo(servoPositionFor(passStart->servoDeg));
    sweepDirection = servoDirection = passStart->direction;
  }
  posts = scene;
  tof.beforeRead = postShot;
  PassResult result;
  const uint32_t started = fakeNow;
  uint32_t heldSince = 0;
  bool looking = false;
  tickHook = [&]() {
    if (movePosts) movePosts(fakeNow - started);
    if (lookPhase != LookPhase::OFF && !looking) ++result.looks;
    looking = lookPhase != LookPhase::OFF;
    result.thinHeld |= ESP_Serial.tx.find("[MOTION:LOCAL_THIN]") != std::string::npos;
    const bool held = haltWaitingForClearance && !motorsRunning();
    if (held && !heldSince) heldSince = fakeNow;
    if (!held) heldSince = 0;
    if (heldSince) result.longestHoldMs = std::max(result.longestHoldMs, fakeNow - heldSince);
    if (heldSince && plant.xCm > 1.0)
      result.longestHoldAfterStartMs = std::max(result.longestHoldAfterStartMs, fakeNow - heldSince);
    for (const TofPost& post : posts) result.nearestGapCm = std::min(result.nearestGapCm, bodyGapCm(post));
    result.nudgedRight |= tofNudge == 'R';
    result.nudgedLeft |= tofNudge == 'L';
    result.looked |= ESP_Serial.tx.find("[MOTION:LOCAL_LOOK]") != std::string::npos;
    if (result.blockedLookXCm < 0.0 && lookPhase == LookPhase::OFF &&
        (lookVerdict == FrontRangeSweep::Look::THIN || lookVerdict == FrontRangeSweep::Look::BLOCKED))
      result.blockedLookXCm = plant.xCm;
    if (removeAfterMs && fakeNow - started > removeAfterMs) posts.clear();
    if (fakeNow - started > timeoutMs) resetQueued = true;
  };
  result.complete = safeMoveDistance(steps, false, true);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  posts.clear();
  return result;
}

// A person standing still beside GARBY's path (owner, 2026-12-04: "it stops and never
// continue"). Their feet are 15 to 30 cm from the body's side: not in the way. The Dec 3
// floor log held 17:43:42-17:45:03 on "Chair leg or foot near the path" until the
// emergency stop.
// Owner, 2026-12-24: "it won't collide since the center were already cleared", and GARBY "was too
// alarmed on the objects/persons that was on the side of hallway and just standing": no stop at all.
static void checkPersonBeside() {
  const PassResult result = passPosts({{150.0, 43.0, 6.0}, {156.0, 58.0, 6.0}}, 36000, 40000);
  check(result.complete && result.longestHoldAfterStartMs == 0 && result.looks == 0,
        "a person standing still 15 cm beside the body does not stop GARBY");
  check(result.complete && result.nearestGapCm > 15.0 && result.nudgedRight && !result.nudgedLeft,
        "passing the person nudges away and keeps more than 15 cm from them");
}

// A person 35-50 cm from the body's side (owner, 2026-12-05: "like it was 0.5m away at the
// side", then "if the seating person was 0.35m above away then continue the run"). The route
// shots here see up to 13.5 degrees either side. GARBY drives past without stopping and without
// a look, whether the person stands shifting their weight or sits with both feet forward. With
// the 60 cm body the firmware assumed, and each foot judged at the bearing of the shot that saw it,
// feet 35 cm from the real 44 cm body held it.
static void checkPersonHalfAMetreAway() {
  routeHalfDeg = 13.5;
  // 30 cm: one look at most.
  const PassResult near = passPosts({{150.0, 58.0, 6.0}, {156.0, 73.0, 6.0}}, 36000, 40000);
  char nearLabel[160];
  std::snprintf(nearLabel, sizeof(nearLabel), "a person 30 cm beside the body: one look at most (%d look(s))", near.looks);
  check(near.complete && near.looks <= 1, nearLabel);
  for (double gapCm : {35.0, 40.0, 50.0}) {
    const double inner = BODY_HALF_CM + gapCm + 6.0;
    movePosts = [inner](uint32_t ms) {  // one foot steps 4 cm along and back every 1.5 s
      const bool stepped = (ms / 1500U) % 2U == 1U;
      posts[0].xCm = 150.0 + (stepped ? 4.0 : 0.0);
      posts[0].yCm = inner - (stepped ? 2.0 : 0.0);
    };
    const PassResult result = passPosts({{150.0, inner, 6.0}, {156.0, inner + 15.0, 6.0}}, 36000, 40000);
    movePosts = nullptr;
    char label[200];
    std::snprintf(label, sizeof(label), "a person standing %.0f cm beside the body, shifting their feet: no stop, "
                  "no look (held %u ms on the way, %d look(s)%s%s)", gapCm, (unsigned)result.longestHoldAfterStartMs,
                  result.looks, result.thinHeld ? ", thin hold" : "", result.complete ? "" : ", not complete");
    check(result.complete && result.looks == 0 && !result.thinHeld && result.longestHoldAfterStartMs == 0, label);
  }
  // Seated: both feet forward, side by side along the hallway.
  const double inner = BODY_HALF_CM + 35.0 + 6.0;
  const PassResult seated = passPosts({{150.0, inner, 6.0}, {170.0, inner, 6.0}}, 36000, 40000);
  char label[200];
  std::snprintf(label, sizeof(label), "a person seated 35 cm beside the body, feet forward: no stop, no look "
                "(held %u ms on the way, %d look(s)%s%s)", (unsigned)seated.longestHoldAfterStartMs, seated.looks,
                seated.thinHeld ? ", thin hold" : "", seated.complete ? "" : ", not complete");
  check(seated.complete && seated.looks == 0 && !seated.thinHeld && seated.longestHoldAfterStartMs == 0, label);
  routeHalfDeg = 9.5;
}

// A gyro bias 0.6 deg/s off (owner's floor run, 2026-12-05: the S3 started at 15:12:59 with
// -0.561 deg/s, +0.04 the rest of the day, and never refreshed it). A foot held GARBY on the long
// hallway for a minute. The executor turned the walls away once the heading had drifted 15 degrees
// from the route's, and on release spun 65.6, later 20 degrees "back", toward a wall (15:15:22,
// 15:16:43). The walls keep the hallway through the drift, and the resume needs no spin.
static void checkGyroDriftWhileHeld() {
  readyRobot(true);
  plant.gyroBiasDps = 0.6;
  posts = {{150.0, 15.0, 2.5}};
  tof.beforeRead = []() { tofReads(postRangeCm(tofBearing())); };
  const uint32_t started = fakeNow;
  bool released = false;
  double worst = 0.0;
  tickHook = [&]() {
    if (!released && fakeNow - started > 60000) {
      posts.clear();
      released = true;
    }
    if (released && motorsRunning()) worst = std::max(worst, std::fabs(plant.headingVsHallway()));
    if (fakeNow - started > 120000) resetQueued = true;
  };
  const bool complete = safeMoveDistance(36000, false, true);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  posts.clear();
  const bool respun = ESP_Serial.tx.find("[HEADING STRAIGHT respin") != std::string::npos;
  std::printf("INFO gyro 0.6 deg/s off, held 60 s: %s, %s, worst heading after the release %.1f deg, max |y| %.1f cm, "
              "learned drift %+.2f deg/s\n", complete ? "complete" : "not complete", respun ? "respun" : "no respin",
              worst, plant.maxAbsY, heading.driftDps());
  check(complete && !respun && worst < 5.0 && plant.maxAbsY < 15.0,
        "a gyro 0.6 deg/s off through a minute's hold: the walls keep the hallway and GARBY drives on without a spin");
  check(std::fabs(heading.driftDps() - 0.6f) < 0.15f, "the walls teach the executor the gyro's 0.6 deg/s");
}

// The Pi's edge bit, as its door-leaf rule sends it (E,<acquisition>,<age ms>,<mask>).
static uint32_t edgeAcquisition = 0;
static void sendEdges(unsigned mask) {
  char payload[40];
  std::snprintf(payload, sizeof(payload), "E,%lu,0,%u", (unsigned long)++edgeAcquisition, mask);
  uint8_t sum = 0;
  for (const char* p = payload; *p; ++p) sum ^= (uint8_t)*p;
  char line[48];
  std::snprintf(line, sizeof(line), "%s*%02X\n", payload, (unsigned)sum);
  ESP_Serial.rx += line;
}

// The Pi's edge bit on the right from 50 to 1150 cm (a door leaf ahead, or a LiDAR return beside
// the lane), steady or flickering: `onMs`/`offMs` of 0 is steady. Over 22 m it reports how far
// GARBY went, how it steered and how often it swung across the hallway (heading beyond 1.5 degrees
// one way, then the other).
struct EdgeRun {
  bool complete = false, nudged = false, letGo = false, wrongWay = false, straightAtFirst = false;
  double steepest = 0.0, farthest = 0.0;
  int swings = 0;
};
static EdgeRun driveBesideEdge(uint32_t onMs, uint32_t offMs) {
  readyRobot(true);
  tofScene([](int) { return 0.0f; });
  EdgeRun run;
  uint32_t lastEdge = 0;
  int lastSign = 0;
  const uint32_t started = fakeNow;
  tickHook = [&]() {
    const bool beside = plant.xCm > 50.0 && plant.xCm < 1150.0;
    const bool on = beside && (offMs == 0 || (fakeNow - started) % (onMs + offMs) < onMs);
    if (beside && fakeNow - lastEdge >= 100) {
      lastEdge = fakeNow;
      sendEdges(on ? HeadingControl::ALLOW_RIGHT : 0U);
    }
    run.steepest = std::max(run.steepest, (double)std::fabs(heading.centerTargetDeg()));
    run.wrongWay |= tofNudge == 'R';
    const double h = plant.headingVsHallway();
    const int sign = h > 1.5 ? 1 : h < -1.5 ? -1 : 0;
    if (sign != 0 && sign != lastSign) {
      if (lastSign != 0) ++run.swings;
      lastSign = sign;
    }
    if (beside) {
      if (tofNudge == 'L') run.nudged = true;
      else if (run.nudged && plant.xCm < 1100.0) run.letGo = true;
      run.farthest = std::max(run.farthest, plant.yCm);
      run.straightAtFirst |= std::fabs(plant.yCm - 10.0) <= 3.0 && std::fabs(h) < 1.0;
    }
  };
  run.complete = safeMoveDistance(323000, false, true);  // 22 m
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  return run;
}

// Something beside the path on the right (owner, 2026-12-05: "Nudge away just a little - tilt to
// run straight forward - Nudge away just a little again if needed. If the center or side was free
// then we can go make garby at center of hallway again"). The Pi's edge bit says only that: GARBY
// steps 10 cm away once, runs straight, keeps the step while it is beside the path, then comes back
// to the centre line, never steering more than the nudge's bound off the hallway. A flickering bit (the
// 17:37-17:39 floor run: a door leaf on for 1-6 s, off for 0-3 s) keeps the same one step: each
// flicker had dropped the step and taken a new one from where GARBY stood, and it zigzagged.
static void checkStepNudge() {
  const EdgeRun steady = driveBesideEdge(0, 0);
  std::printf("INFO edge bit beside the path: farthest %.1f cm left, steepest centring %.2f deg, end y %+.1f cm, "
              "%d swing(s)%s%s\n", steady.farthest, steady.steepest, plant.yCm, steady.swings,
              steady.letGo ? ", let go while beside" : "", steady.straightAtFirst ? ", straight at 10 cm" : "");
  check(steady.complete && steady.nudged && !steady.wrongWay && !steady.letGo,
        "something beside the path: GARBY nudges away and keeps away from it while beside it");
  check(steady.straightAtFirst && steady.farthest > 5.0 && steady.farthest < 14.0,
        "it steps 10 cm away and runs straight there");
  check(steady.steepest <= HeadingControl::MAX_CLEARANCE_STEER_DEG + 0.05f && steady.swings <= 1,
        "neither the nudge nor the way back steers beyond its bound, and GARBY swings back once");
  check(std::fabs(plant.yCm) < 5.0, "once the side is free GARBY is back on the centre line");
  const EdgeRun flicker = driveBesideEdge(2000, 2000);
  std::printf("INFO edge bit flickering 2 s on, 2 s off: farthest %.1f cm left, %d swing(s), end y %+.1f cm\n",
              flicker.farthest, flicker.swings, plant.yCm);
  check(flicker.complete && !flicker.wrongWay && flicker.farthest < 14.0 && flicker.swings <= 2 &&
        std::fabs(plant.yCm) < 5.0,
        "a flickering edge bit keeps one step: no zigzag, and back on the centre line after it");
}

// Low things beside the path on the right, along 8 m, 30 cm from the body's side: GARBY steps
// 10 cm, runs straight, and steps again while they are still beside it, 30 cm at most.
static void checkStepNudgeAgain() {
  std::vector<TofPost> row;
  for (double x = 200.0; x <= 1000.0; x += 25.0) row.push_back({x, -(BODY_HALF_CM + 30.0 + 3.0), 3.0});
  double farthest = 0.0;
  bool straightAtFirst = false;
  movePosts = [&](uint32_t) {
    farthest = std::max(farthest, plant.yCm);
    straightAtFirst |= std::fabs(plant.yCm - 10.0) <= 3.0 && std::fabs(plant.headingVsHallway()) < 1.0;
  };
  const PassResult result = passPosts(row, 220000, 120000);
  movePosts = nullptr;
  std::printf("INFO low things along the right, 30 cm from the body: farthest %.1f cm left, held %u ms, "
              "%d look(s)\n", farthest, (unsigned)result.longestHoldAfterStartMs, result.looks);
  check(result.complete && result.nudgedLeft && !result.nudgedRight && straightAtFirst &&
        farthest > 15.0 && farthest < 35.0,
        "low things still beside the path after a step: it steps again, 30 cm at most");
}

// The look's window sees less far than the route's full window: feet 6 cm from the body's side,
// beyond its reach when GARBY stops. The Dec 5 floor run held and looked five times in 35 s
// (13:14:36-13:15:11). A look that does not find what holds GARBY looks once more with the full
// window (2026-12-24), which places the feet beside the path. Feet on both sides of the path, and
// a foot in it, still hold, for as long as they stand there.
static void checkLookThatSeesNothing() {
  lookReachCm = 60.0;
  routeHalfDeg = 2.7;  // so dark that they fill little of the window
  const PassResult beside = passPosts({{150.0, 34.0, 6.0}, {156.0, 49.0, 6.0}}, 36000, 40000);
  char label[200];
  std::snprintf(label, sizeof(label), "feet 6 cm beside the body, too dark for the look's window: the full window finds "
                "them beside the path and GARBY passes (%d look(s), held %u ms)", beside.looks,
                (unsigned)beside.longestHoldAfterStartMs);
  check(beside.complete && beside.looks <= 1 && beside.longestHoldAfterStartMs < 9000 && beside.nudgedRight &&
        !beside.nudgedLeft && beside.nearestGapCm > 6.0, label);
  routeHalfDeg = 9.5;
  const PassResult seat = passPosts({{150.0, 45.0, 2.5}, {150.0, -45.0, 2.5}}, 36000, 20000);
  check(!seat.complete && seat.looked && plant.xCm + 30.0 < 150.0 - 2.5 - 20.0,
        "feet on both sides of the path, the look unable to reach them: GARBY stays short of the seat");
  const PassResult inPath = passPosts({{150.0, 15.0, 2.5}}, 36000, 20000);
  check(!inPath.complete && plant.xCm + 30.0 < 150.0 - 2.5 - 20.0,
        "a foot in the path, the look unable to reach it: GARBY stays at least 20 cm short");
  lookReachCm = 130.0;
}

// An armchair the LiDAR cannot see (owner, 2026-12-04): only its feet, thinner than a
// leg, 12 cm beside the body's path. GARBY keeps away while passing and does not stop for good.
static void checkArmchairBeside() {
  const PassResult result = passPosts({{150.0, -36.5, 2.5}, {205.0, -36.5, 2.5}}, 40000, 40000);
  check(result.complete && result.longestHoldAfterStartMs < 1500 && result.looks == 0,
        "an armchair's feet 12 cm beside the body do not hold GARBY for a look");
  check(result.complete && result.nudgedLeft && !result.nudgedRight, "GARBY nudges away from the armchair's feet");
  // 14.4 cm at worst over 108 start conditions (servo angle, noise, 2 cm either side).
  check(result.complete && result.nearestGapCm > 14.0,
        "the nudge takes the body more than 14 cm from feet that stood 12 cm from its side");
}

// A door leaf open into the hallway at 45 degrees from the right wall, its edge about 15 cm
// from the body's side (owner, 2026-12-04: "a little nudge away from it").
static void checkDoorLeafBeside() {
  std::vector<TofPost> leaf;
  for (double d = 0.0; d <= 80.0; d += 2.0) leaf.push_back({150.0 + d * 0.7071, -95.0 + d * 0.7071, 1.5});
  const PassResult result = passPosts(leaf, 36000, 40000);
  check(result.complete && result.nudgedLeft && !result.nudgedRight && result.nearestGapCm > 10.0,
        "a door leaf beside the path: GARBY nudges away and passes more than 10 cm clear");
}

// The same foot in the body's path: GARBY stops well before it and stays.
static void checkArmchairInPath() {
  const PassResult result = passPosts({{150.0, 15.0, 2.5}}, 36000, 20000);
  check(!result.complete && result.looked && result.nearestGapCm > 0.0 && plant.xCm + 30.0 < 150.0 - 2.5 - 20.0,
        "an armchair foot in the path holds GARBY at least 20 cm short of it");
  check(result.blockedLookXCm >= 0.0 && plant.xCm - result.blockedLookXCm < 0.5,
        "once a look finds the foot in its path, GARBY stays where it stood");
}

// The chair is moved away while GARBY waits for it: the next look finds the path clear.
// A still trash bin beside the hallway (owner, 2026-12-05 evening: "There was a trashbin at the side
// of the hallway and garby detects it then stop ... so that it won't stop time to time"): 40 cm
// across, 11 cm from the body's side. The route's wide window cannot tell 11 cm from 3 cm at 70 cm,
// so it stops once and looks; after the clear look the window's 7-degree allowance put the bin in
// the corridor again (17:37:19-17:37:24, two more stops and a second look). A foot that steps into
// the path after that look still holds GARBY short of it.
static void checkStillBinBeside() {
  routeHalfDeg = 13.5;
  rayCast = true;
  const std::vector<TofPost> bin = {{300.0, -(BODY_HALF_CM + 11.0 + 20.0), 20.0}};
  const PassResult passed = passPosts(bin, 147000, 90000);
  char label[200];
  std::snprintf(label, sizeof(label), "a still bin 11 cm beside the body: one stop and one look, then GARBY passes it "
                "(%d look(s), held %u ms at most)", passed.looks, (unsigned)passed.longestHoldAfterStartMs);
  check(passed.complete && passed.looks == 1 && passed.nearestGapCm > 10.0, label);
  double footX = 0.0;
  bool stepped = false;
  movePosts = [&](uint32_t) {
    if (!stepped && lookVerdict == FrontRangeSweep::Look::CLEAR && lookPhase == LookPhase::OFF) {
      stepped = true;
      footX = plant.xCm + 30.0 + 70.0;
      posts.push_back({footX, 8.0, 5.0});
    }
  };
  const PassResult held = passPosts(bin, 147000, 60000);
  movePosts = nullptr;
  std::printf("INFO a foot steps into the path after the clear look: the sensor stopped %.1f cm from it\n",
              footX - 5.0 - (plant.xCm + 30.0));
  check(stepped && !held.complete && footX - 5.0 - (plant.xCm + 30.0) > 20.0,
        "a foot that steps into the path after a clear look still holds GARBY short of it");
  rayCast = false;
  routeHalfDeg = 9.5;
}

static void checkFootTakenAway() {
  const PassResult result = passPosts({{150.0, 15.0, 2.5}}, 36000, 40000, 15000);
  check(result.complete && result.blockedLookXCm >= 0.0,
        "a foot taken out of the path while GARBY waits: the next look clears it and GARBY carries on");
}

// The same passes from 108 starts: servo angle and direction, noise, 2 cm either side.
// From one start a still foot at the end of the look read as moving in every look; from
// 13 of these 108 GARBY looked until the test gave up (2026-12-04).
static void checkFromManyStarts() {
  std::vector<TofPost> leaf;
  for (double d = 0.0; d <= 80.0; d += 2.0) leaf.push_back({150.0 + d * 0.7071, -95.0 + d * 0.7071, 1.5});
  // The door leaf, a wide still surface 16 cm from the body's side, needs no look: since
  // 2026-12-05 its returns are one surface, not thin pieces split by the travel between shots.
  struct Beside { std::vector<TofPost> posts; int32_t steps; double minGapCm; char away; int passed, looks; };
  Beside cases[] = {{{{150.0, 43.0, 6.0}, {156.0, 58.0, 6.0}}, 36000, 15.0, 'R', 0, 0},
                    {{{150.0, -36.5, 2.5}, {205.0, -36.5, 2.5}}, 40000, 14.0, 'L', 0, 0},
                    {leaf, 36000, 10.0, 'L', 0, 0}};
  int starts = 0, heldShort = 0, seatedClear = 0;
  const double seatedY = BODY_HALF_CM + 35.0 + 6.0;  // feet 35 cm from the body's side
  for (int servoDeg : {10, 40, 70, 100, 130, 160})
    for (int direction : {1, -1})
      for (uint32_t seed : {12345u, 777u, 4242u})
        for (double lateralCm : {-2.0, 0.0, 2.0}) {
          const PassStart start = {seed, servoDeg, direction, lateralCm};
          passStart = &start;
          ++starts;
          for (Beside& c : cases) {
            const PassResult r = passPosts(c.posts, c.steps, 40000);
            const bool away = c.away == 'L' ? r.nudgedLeft && !r.nudgedRight : r.nudgedRight && !r.nudgedLeft;
            c.passed += r.complete && r.longestHoldMs < 8000 && r.nearestGapCm > c.minGapCm && away;
            c.looks += r.looks;
          }
          const PassResult r = passPosts({{150.0, 15.0, 2.5}}, 36000, 20000);
          heldShort += !r.complete && r.blockedLookXCm >= 0.0 && plant.xCm - r.blockedLookXCm < 0.5 &&
                       plant.xCm + 30.0 < 150.0 - 2.5 - 20.0;
          const PassResult seated = passPosts({{150.0, seatedY, 6.0}, {170.0, seatedY, 6.0}}, 36000, 40000);
          seatedClear += seated.complete && seated.looks == 0 && !seated.thinHeld && seated.longestHoldAfterStartMs == 0;
          passStart = nullptr;
        }
  char label[200];
  std::snprintf(label, sizeof(label), "from %d starts, GARBY nudges away and passes a person (%d), an armchair (%d) and "
                "a door leaf (%d) beside the path", starts, cases[0].passed, cases[1].passed, cases[2].passed);
  check(cases[0].passed == starts && cases[1].passed == starts && cases[2].passed == starts, label);
  // Every one of these starts stopped for a look at the person and at the armchair until 2026-12-24.
  std::snprintf(label, sizeof(label), "from %d starts, looks at the person %d, the armchair %d, the door leaf %d: at most one in ten",
                starts, cases[0].looks, cases[1].looks, cases[2].looks);
  check(cases[0].looks <= starts / 10 && cases[1].looks <= starts / 10 && cases[2].looks <= starts / 10, label);
  std::snprintf(label, sizeof(label), "from %d starts, a foot in the path holds GARBY 20 cm short and it stays (%d)", starts, heldShort);
  check(heldShort == starts, label);
  // Owner, 2026-12-05: "if the seating person was 0.35m above away then continue the run". The
  // SIDEPASS executor stopped for them from 99 of these starts, 78 of them for a look.
  std::snprintf(label, sizeof(label), "from %d starts, a person seated 35 cm beside the body never stops GARBY (%d)",
                starts, seatedClear);
  check(seatedClear == starts, label);
}

// Really thin feet, 2 cm (owner, 2026-12-24: "ToF sensor should be able to detect an Armchair foot on
// the hallway, if the path were not blocked then continue and also the foot of the armchair on our
// school was real damn thin"). The full window gets the light the driver asks for from such a foot
// only within `solidReachCm`; the faint returns count from up to 1.44 times as far.
static void checkThinFeet() {
  solidReachCm = 45.0;
  int starts = 0, stopped = 0, touched = 0, passed = 0, looks = 0;
  double nearest = 1e9;
  for (int servoDeg : {10, 60, 110, 160})
    for (int direction : {1, -1})
      for (double lateralCm : {-15.0, -6.0, 6.0, 15.0}) {
        const PassStart start = {(uint32_t)(777 + servoDeg), servoDeg, direction, 0.0};
        passStart = &start;
        ++starts;
        const PassResult r = passPosts({{150.0, lateralCm, 1.0}}, 36000, 12000);
        const double ahead = 150.0 - 1.0 - (plant.xCm + 30.0);
        stopped += !r.complete && ahead > 5.0;
        touched += r.complete || ahead <= 0.0;
        nearest = std::min(nearest, ahead);
        const PassResult beside = passPosts({{150.0, std::copysign(38.0, lateralCm), 1.0}, {205.0, std::copysign(38.0, lateralCm), 1.0}}, 40000, 40000);
        passed += beside.complete && beside.longestHoldAfterStartMs < 9000 && beside.nearestGapCm > 12.0;
        looks += beside.looks;
        passStart = nullptr;
      }
  char label[200];
  std::snprintf(label, sizeof(label), "a 2 cm armchair foot in the path stops GARBY from %d of %d starts, %.0f cm short at the nearest",
                stopped, starts, nearest);
  check(stopped == starts && touched == 0, label);
  std::snprintf(label, sizeof(label), "such feet 15 cm beside the body: GARBY passes them from %d of %d starts (%d look(s))",
                passed, starts, looks);
  check(passed == starts, label);
  solidReachCm = 0.0;

  // The floor itself, faint at every bearing from 65 cm on: never a hold.
  readyRobot(true);
  tof.beforeRead = []() { tofReads(65.0f + (float)(fakeNow / 20U % 3U), 0.9f); };
  bool held = false;
  const uint32_t started = fakeNow;
  tickHook = [&]() {
    held |= haltWaitingForClearance && !motorsRunning() && plant.xCm > 1.0;
    if (fakeNow - started > 40000) resetQueued = true;
  };
  const bool complete = safeMoveDistance(36000, false, true);
  tickHook = nullptr;
  tof.beforeRead = nullptr;
  check(complete && !held, "a floor that reflects faintly at every bearing does not stop GARBY");
}

// A person sitting on the floor (owner, 2026-12-24: the ToF's purpose), their legs and body below
// the LiDAR: in the path GARBY stays short of them, beside it GARBY drives on.
static void checkPersonOnTheFloor() {
  const auto sitting = [](double innerCm) {
    return std::vector<TofPost>{{150.0, innerCm + 8.0, 8.0}, {152.0, innerCm + 26.0, 8.0}, {185.0, innerCm + 17.0, 17.0}};
  };
  const PassResult inPath = passPosts(sitting(5.0), 36000, 20000);
  check(!inPath.complete && 150.0 - 8.0 - (plant.xCm + 30.0) > 20.0,
        "a person sitting on the floor in the path holds GARBY at least 20 cm short of their legs");
  const PassResult beside = passPosts(sitting(BODY_HALF_CM + 15.0), 40000, 40000);
  check(beside.complete && beside.looks == 0 && beside.longestHoldAfterStartMs == 0 && beside.nudgedRight &&
        beside.nearestGapCm > 15.0,
        "a person sitting on the floor 15 cm beside the body: GARBY nudges away and drives past without a stop");
}

// Nobody has measured how far the servo trails its command (owner, 2026-12-24: the sweep's reading
// "were not accurate"): 10 ms off the estimate puts things 2.5 degrees to one side in one pass and to
// the other in the next. Standing before a scene, two opposite passes give the real figure.
static void checkServoLag() {
  bool learned = true;
  char label[200];
  int at = std::snprintf(label, sizeof(label), "at rest the sweep learns how far the servo trails it:");
  for (uint32_t trueMs : {10u, 30u, 50u, 65u}) {
    readyRobot(false);
    servoTrueLagMs = trueMs;
    posts = {{95.0, 45.0, 6.0}, {100.0, -50.0, 15.0}};
    tof.beforeRead = postShot;
    sonarHallwayRun = movingForward = true;
    for (int t = 0; t < 4000; ++t) { delay(1); pollESP(); serviceFrontRange(); }
    sonarHallwayRun = movingForward = false;
    learned &= std::fabs(sweepLag.ms() - (float)trueMs) <= 5.0f;
    at += std::snprintf(label + at, sizeof(label) - at, " %u ms as %.0f", (unsigned)trueMs, sweepLag.ms());
  }
  servoTrueLagMs = SERVO_LAG_MS;
  tof.beforeRead = nullptr;
  posts.clear();
  check(learned, label);
}

// The look's judgement from a robot standing at the hallway's start: each pass reads the
// scene through the look's window every 2.6 degrees.
// `skewDeg`: each shot points that far from where the executor puts it, the other way in
// each pass, as an error in the servo lag would.
static void lookAt(FrontRangeSweep& sweep, const std::vector<TofPost>& first, const std::vector<TofPost>& second,
                   double skewDeg = 0.0) {
  plant = hallway_sim::Plant();
  tof.roiWidth = tof.roiHeight = FrontRangeSweep::LOOK_WINDOW;
  sweep.beginLook();
  for (unsigned pass = 0; pass < 2; ++pass) {
    posts = pass ? second : first;
    for (double b = -70.0; b <= 70.0; b += 2.6) {
      const int bearing = (int)lround(b);
      sweep.recordLook(pass, bearing, (int16_t)lroundf(postRangeCm(bearing + (pass ? -skewDeg : skewDeg)) * 10.0f));
    }
  }
  posts.clear();
  tof.roiWidth = tof.roiHeight = 16;
}

static void checkLookVerdicts() {
  using Look = FrontRangeSweep::Look;
  const FrontRangeSweep::Path here{0, 147.0f, -1.0f};
  const std::vector<TofPost> person = {{70.0, 43.0, 6.0}, {76.0, 58.0, 6.0}};
  FrontRangeSweep beside;
  lookAt(beside, person, person);
  check(beside.finishLook(here) == Look::CLEAR && beside.mapCount() > 0 && !beside.blocking(0, here, true),
        "a look at feet 15 cm beside the body finds the path clear and maps them");
  float forward = 0.0f, left = 0.0f, nearestLeft = 99.0f;
  bool post = false, allPosts = true;
  for (unsigned i = 0; i < beside.mapCount(); ++i) {
    beside.mapped(i, here, &forward, &left, &post);
    nearestLeft = std::min(nearestLeft, left);
    allPosts = allPosts && post;
  }
  check(allPosts && nearestLeft > 32.0f && nearestLeft < 38.0f,
        "the mapped feet are posts within 5 cm of their inner edge (37 cm across)");

  // A route shot 10 degrees inside the foot, the wide window still on it: the ordinary
  // rule would hold it (a return 53 cm away could lie 30 degrees off the axis).
  posts = person;
  const int inside = (int)lround(std::atan2(43.0, 40.0) * RAD_TO_DEG) - 10;
  const int16_t footMm = (int16_t)lroundf(postRangeCm(inside) * 10.0f);
  posts.clear();
  FrontRangeSweep unmapped;
  unmapped.record(DEFAULT_VIEW + inside, footMm, 100, 0, here);
  beside.record(DEFAULT_VIEW + inside, footMm, 100, 0, here);
  check(unmapped.blocking(100, here, true) && !beside.blocking(100, here, true),
        "a route return the map accounts for does not hold");
  beside.record(DEFAULT_VIEW + inside, 400, 200, 0, here);
  check(beside.blocking(200, here, true), "a nearer return at the same bearing holds as before");

  FrontRangeSweep inPath;
  lookAt(inPath, {{90.0, 15.0, 2.5}}, {{90.0, 15.0, 2.5}});
  check(inPath.finishLook(here) == Look::THIN && inPath.blocking(0, here, true),
        "a look at a foot in the body's path keeps the hold");

  // An armchair across the path: its front feet 90 cm apart, both outside the body's
  // corridor. The seat between them holds, near or as GARBY comes near.
  const std::vector<TofPost> chair = {{95.0, 45.0, 2.5}, {95.0, -45.0, 2.5}};
  FrontRangeSweep near;
  lookAt(near, chair, chair);
  check(near.finishLook(here) == Look::THIN, "feet on both sides of the path carry a seat across it");
  const std::vector<TofPost> farChair = {{130.0, 45.0, 2.5}, {130.0, -45.0, 2.5}};
  FrontRangeSweep far;
  lookAt(far, farChair, farChair);
  const FrontRangeSweep::Path closer{(int32_t)(40 * 147), 147.0f, -1.0f};
  check(far.finishLook(here) == Look::CLEAR && !far.blocking(0, here, true) && far.blocking(0, closer, true),
        "a seat beyond the clear distance holds once GARBY comes within the stop distance");

  // Feet 35 cm from the body's side (2026-12-05): the look maps them too, so a route shot at the
  // edge of its window, which the overhang rule would hold, is accounted for.
  const std::vector<TofPost> wide = {{75.0, 63.0, 6.0}, {81.0, 78.0, 6.0}};
  FrontRangeSweep wideLook;
  lookAt(wideLook, wide, wide);
  check(wideLook.finishLook(here) == Look::CLEAR && wideLook.mapCount() > 0,
        "a look at feet 35 cm beside the body maps them");
  // 71 cm at 40 degrees: the foot, 14.5 degrees off, at the edge of the shot's window.
  const auto edgeShot = [](int b) -> int16_t { return b == 40 ? 734 : 0; };
  pass(wideLook, 300, 0, -1.0f, edgeShot);
  check(!wideLook.blocking(600, here, true), "a route shot of the mapped feet beside the path does not hold");

  FrontRangeSweep moving;
  lookAt(moving, person, {{58.0, 43.0, 6.0}, {76.0, 58.0, 6.0}});  // one foot stepped 12 cm closer
  check(moving.finishLook(here) == Look::MOVING && moving.mapCount() == 0,
        "a foot that moved between the passes is moving and is not mapped");

  // The servo lag is an estimate: each pass's bearings can be off the other way. And one
  // pass stops at each end of the look where the other starts. Neither makes still things move.
  FrontRangeSweep lagged;
  lookAt(lagged, {{135.0, 45.0, 2.5}}, {{135.0, 45.0, 2.5}}, 2.5);
  check(lagged.finishLook(here) == Look::CLEAR, "a still post 1.1 m away, the passes 5 degrees apart, is not moving");
  const std::vector<TofPost> atEnd = {{42.9, -48.3, 2.5}};  // 50 cm away, 75 degrees right
  FrontRangeSweep end;
  lookAt(end, atEnd, atEnd, 2.0);
  check(end.finishLook(here) == Look::CLEAR, "a still foot at the end of the look, seen by one pass only, is not moving");
  FrontRangeSweep step;
  lookAt(step, person, {{58.0, 43.0, 6.0}, {76.0, 58.0, 6.0}}, 2.5);
  check(step.finishLook(here) == Look::MOVING, "with the passes 5 degrees apart, a foot that stepped 12 cm is still moving");
}

// The map on the phone (owner, 2026-12-04: "map the object using the ToF").
static void checkMapReport() {
  readyRobot(true);
  bridgeLinkUp = true;
  posts = {{90.0, 51.0, 6.0}};
  tof.roiWidth = tof.roiHeight = FrontRangeSweep::LOOK_WINDOW;
  frontRangeSweep.beginLook();
  for (unsigned pass = 0; pass < 2; ++pass)
    for (int b = -70; b <= 70; b += 2) frontRangeSweep.recordLook(pass, b, (int16_t)lroundf(postRangeCm(b) * 10.0f));
  tof.roiWidth = tof.roiHeight = 16;
  posts.clear();
  frontRangeSweep.finishLook(frontRangePath());
  frontRangeMapChanged = true;
  ESP_Serial.tx.clear();
  serviceFrontRangeMapReport();
  const std::string tx = ESP_Serial.tx;
  int forward = 0, left = 0;
  const bool parsed = std::sscanf(tx.c_str(), "[TOFM:1:%d,%dp", &forward, &left) == 2;
  check(parsed && forward > 50 && forward < 66 && left > 40 && left < 50 && tx.back() == '\n',
        "the phone gets the mapped foot forward and left of the sensor");
  bridgeLinkUp = false;
}

// Idle, the servo parked forward: the reading the Map tab shows.

// Idle, the servo parked forward: the reading the Map tab shows.
template <class Shot> static bool idleForwardStaysFresh(Shot shot) {
  readyRobot(false);
  garbyState = GarbyState::IDLE;
  shotCount = 0;
  tof.beforeRead = shot;
  const uint32_t started = fakeNow;
  bool fresh = true;
  while (fakeNow - started < 4000) {
    ++fakeNow;
    serviceFrontRange();
    if (fakeNow - started > 700) fresh = fresh && frontDistanceFresh();
  }
  tof.beforeRead = nullptr;
  return fresh;
}

static void checkIdleForward() {
  check(idleForwardStaysFresh([]() {
          tofReads(0.0f);
          tof.distanceMm = 2200;
          tof.ranging_data.range_status = VL53L1X::OutOfBoundsFail;
        }),
        "idle, a wall beyond reach reads as nothing ahead rather than no reading");
  check(idleForwardStaysFresh([]() {
          tofReads(0.0f);
          if (++shotCount % 4 != 0) tof.ranging_data.range_status = VL53L1X::SigmaFail;
        }),
        "idle, the first usable shot of each interval keeps the forward reading fresh");
  check(readTofMillimetres(450, VL53L1X::SigmaFail) == 450 && readTofMillimetres(1000, VL53L1X::SigmaFail) < 0 &&
            readTofMillimetres(1800, VL53L1X::SigmaFail) == 0 && readTofMillimetres(0, VL53L1X::SigmaFail) < 0,
        "a weak return holds when near, says nothing ahead when beyond reach and is unknown in between");
}

// A Developer test that leaves the ToF + servo out parks it forward (owner, 2026-12-03:
// "full control of what to use or include on a testing").
static void checkLeftOutParks() {
  readyRobot(false);
  garbyState = GarbyState::TESTING;
  developerExecuting = true;
  developerSensors = TEST_SONAR;
  bool swept = false;
  for (int i = 0; i < 400; ++i) { ++fakeNow; serviceFrontRange(); swept |= servo.angle != DEFAULT_VIEW; }
  developerSensors = 0;
  bool movedAfter = false;
  for (int i = 0; i < 400; ++i) { ++fakeNow; serviceFrontRange(); movedAfter |= i > 0 && servo.angle != DEFAULT_VIEW; }
  check(swept && !movedAfter && !tofRanging, "a test without the ToF + servo parks the servo forward and stops ranging");
  developerExecuting = false;
  developerSensors = 0;
  garbyState = GarbyState::IDLE;
}

int main() {
  checkLeftOutParks();
  checkOpenHallway();
  checkUnusableShots();
  checkIdleForward();
  checkLeavingFarWall();
  checkLeavingChairFoot();
  checkNudge(HeadingControl::ALLOW_LEFT | HeadingControl::ALLOW_RIGHT, true);
  checkNudge(HeadingControl::ALLOW_LEFT, false);
  checkAcquisitionPose();
  checkShapes();
  checkPersonBeside();
  checkPersonHalfAMetreAway();
  checkGyroDriftWhileHeld();
  checkStepNudge();
  checkStepNudgeAgain();
  checkLookThatSeesNothing();
  checkArmchairBeside();
  checkDoorLeafBeside();
  checkArmchairInPath();
  checkFootTakenAway();
  checkStillBinBeside();
  checkFromManyStarts();
  checkThinFeet();
  checkPersonOnTheFloor();
  checkServoLag();
  checkLookVerdicts();
  checkMapReport();
  return failures != 0;
}
