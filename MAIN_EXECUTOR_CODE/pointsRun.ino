// .ino (Extension)
// ============================
// RUN DRAFT END-TO-END
// ============================

// The routes are step lists (2026-11-14) so the operator's "Continue run" can
// pick a route up at the step where the emergency stop interrupted it
// (RouteResume.h). The step counts and turn angles are the calibrated values of
// the earlier hand-written sequences, unchanged and in the same order.
//
// BUMPS n
//   Short calibration bumps, nudge disabled: n steps in moves of 100. No route uses them
//   since 2026-11-21 (owner: "We can disregard the bump calibrate, and focus on executing the
//   actual run. Just keep it on app only remove on the actual run and preserve its function
//   for future use"): the op, runCalibrationBumps and the RunStart list's "Bump calibrate"
//   (the app's and the monitor's) stay as they were; a route may list BUMPS again.
// STRAIGHT n
//   safeMoveDistance(n, false, false). Every straight longer than FINISH_STEPS
//   holds the MPU route heading.
// STRAIGHT n with STEP_TO_CENTRE (the leaving straight; owner, 2026-11-20: "instead of having
//   the step for it with 8200 let's just make the lidar work for it")
//   driveToHallwayCentre(n): it ends where the LiDAR puts the hallway centre, midway between
//   the wall ahead and the wall behind (the Pi's CX), the last 10 cm slowly. n is the most it
//   may drive, and what it drives when no walls are seen. Reverse to start drives back what
//   it really covered (RouteResume shortBy).
// LONG_HALLWAY n  (2026-11-12; no stand-still sidesteps since 2026-11-19 evening)
//   checkHallwayBeforeLongRun(): stand still and check the walls agree with the
//   route (a fault when the robot is not lined up with its hallway); since 2026-11-21
//   it also turns in place onto the axis the walls give when more than 1 degree off it
//   (owner: "make sure garby was straight on its pathway regardless if it was centered"),
//   never sideways. Then drive the straight with wall fusion: the nudge brings the robot
//   onto the centre line while it drives (owner: "let's use the nudge to make it center
//   of the hallway"). Both routes.
// TURN_LEFT / TURN_RIGHT degrees
//   Spins absolute along the route (2026-11-11: the old 4900/5000-step turns are 90
//   degrees, the 9800-step turn is 180). The MPU measures the spin; since 2026-11-19
//   evening the LiDAR walls decide where it ends (TURN_LIDAR_WINDOW_DEG): the hallway
//   walls, or the parking wall for the turn before a backing step. Two still wall scans
//   then confirm an ordinary turn.
// BACKING n  (reverse parking, owner 2026-11-16; fixed travel since 2026-11-19 evening)
//   backIntoPlace(n): square the rear to its own LiDAR wall from two still scans at
//   the turn spot, then BACKWARDS in one move at BACKING_SPEED, with the Pi's
//   rear clearance (R=, only a moving object near the robot holds it during this step)
//   required by the bridge: the owner's "just reverse it 8200 steps too without
//   hesitation ... don't mind the wall". Since 2026-11-21 ("Park near the wall and not
//   1 foot away") n is the most it backs: to the wall when the squaring measured it (the
//   contact guard ends the move there), 8200 when no wall was measured.
//
// Reverse parking (owner, 2026-11-16: "Add backwards movement for parking
// purposes", for both routes). Until then each route ended by turning toward its
// parking spot, driving at it and spinning 180 degrees beside it. Now the last
// turn goes the other way, with its back to the spot, and the robot reverses in
// by the same travel: the same final place and heading (right 90 then left 180
// is left 90), with no spin beside the wall. Outbound: right 90, 500 + 10600
// forward, left 180 became left 90, 11100 back. Return: right 90, 500 + 7000
// forward, left 180 became left 90, 7500 back. The turn is at the same spot.
//
// The 7-step routes (owner's edit, 2026-11-18): each route leaves its parking
// spot straight out to the hallway centre, turns onto the hallway, drives it,
// turns its back to the other spot and backs in. Outbound A (station) -> B
// (disposal area); return B -> A. 5 steps since 2026-11-21: the calibration bumps
// before the leaving straight and before the long hallway are gone (owner, above);
// the long hallway starts 500 steps (~3.4 cm) earlier, the leaving straight still
// ends at the LiDAR's hallway centre and the parking still backs to its wall.
//
// Station steps (owner, 2026-11-14): the station is at the hallway wall. The
// outbound route leaves it straight out to the hallway centre; the return route
// backs into it from there. Those steps carry STEP_STATION (RouteResume.h): the
// Pi leaves the station's walls out of its LiDAR holds while they run. The
// return's first steps leave B the same way and carry the same flags. On these
// leaving steps the forward sonar holds only what lies within the travel left
// before the turn (2026-11-18, owner: "you will not go forward and crash to that
// wall since it will take a turn after going at the center"): the far wall does
// not stop the robot short of the centre. STEP_WALL_AHEAD_REV marks where the
// sonar faces the station wall: driving the first steps on the way back of a
// reverse run. Both turns at the hallway centre are ordinary turns.
// (STEP_WALL_AHEAD_FWD marked the return's old forward approach; no step drives
// at the station wall forward any more.)

static const int32_t CALIBRATION_BUMP_STEPS = 100;
static const int32_t CALIBRATION_BUMPS = 5 * CALIBRATION_BUMP_STEPS;

static const uint8_t LEAVING_STATION = STEP_STATION | STEP_WALL_AHEAD_REV;
static const uint8_t PARKING_AT_STATION = STEP_STATION;
// The leaving straight to the hallway centre (2026-11-20). Its 8200 steps, the fixed travel
// it drove until then (2-21 cm past the centre on the 2026-11-19 floor runs), are now only the
// limit, and the travel without walls.
static const uint8_t LEAVING_TO_CENTRE = LEAVING_STATION | STEP_TO_CENTRE;
static const int32_t LEAVING_MAX_STEPS = 8200;

// The parking step (owner, 2026-11-19 evening: "just reverse it 8200 steps too"): the travel
// the leaving straight drove then (its limit since 2026-11-20). Unchanged on 2026-11-20 (owner:
// "make the parking as is for now since it was not tested yet"). Until 2026-11-19 the backing
// was 10400 steps with a measured creep to the wall. Since 2026-11-21 (owner: "Park near the
// wall and not 1 foot away", both routes) the step is the most it may back, 12000: with its
// wall measured at the turn spot it backs to the wall (the contact guard), with none the
// owner's 8200 (HeadingControl PARK_BACK_*). A turn spot on the hallway centre line stands
// ~92 cm from the wall, which 8200 steps (56 cm) no longer reached.
static const int32_t PARK_BACK_STEPS = HeadingControl::PARK_BACK_MAX_STEPS;

static const RouteStep OUTBOUND_ROUTE[] = {
  {RouteOp::STRAIGHT, LEAVING_MAX_STEPS, LEAVING_TO_CENTRE},
  {RouteOp::TURN_LEFT, 90},
  {RouteOp::LONG_HALLWAY, 615000},
  {RouteOp::TURN_LEFT, 90},
  {RouteOp::BACKING, PARK_BACK_STEPS},
};

// B -> A turns LEFT at both corners, like A -> B (owner's floor report, 2026-11-18:
// with two right turns the robot faced the station wall at A instead of backing
// in). The robot parks at B backwards, so it leaves B driving forward along the
// way it backed in: retracing A -> B from there takes the same turns, not mirrored
// ones (left 90 + left 90 from B's parked heading points back down the hallway,
// then puts its back to the station). The 13-step return before 2026-11-18 also
// turned left onto the hallway and left before backing into the station. Its last
// step backs into the station and is a station step again (PARKING_AT_STATION).
static const RouteStep RETURN_ROUTE[] = {
  {RouteOp::STRAIGHT, LEAVING_MAX_STEPS, LEAVING_TO_CENTRE},
  {RouteOp::TURN_LEFT, 90},
  {RouteOp::LONG_HALLWAY, 615000},
  {RouteOp::TURN_LEFT, 90},
  {RouteOp::BACKING, PARK_BACK_STEPS, PARKING_AT_STATION},
};

static const uint8_t OUTBOUND_STEPS = sizeof(OUTBOUND_ROUTE) / sizeof(OUTBOUND_ROUTE[0]);
static const uint8_t RETURN_STEPS = sizeof(RETURN_ROUTE) / sizeof(RETURN_ROUTE[0]);

static bool routePause(unsigned long durationMs = 100UL) {
  responsiveDelay(durationMs);
  return !resetQueued;
}

static void beginRouteLeg(int32_t steps, bool backward = false) {
  routeResume.beginLeg(steps, stepper1 ? stepper1->getCurrentPosition() : 0,
                       stepper2 ? stepper2->getCurrentPosition() : 0, backward);
}

static bool runCalibrationBumps(int32_t steps) {
  beginRouteLeg(steps);
  for (int32_t done = 0; done < steps; done += CALIBRATION_BUMP_STEPS) {
    const int32_t bump = steps - done < CALIBRATION_BUMP_STEPS ? steps - done : CALIBRATION_BUMP_STEPS;
    if (!safeMoveDistance(bump, true, false)) return false;
    responsiveDelay(2);
  }
  return true;
}

static bool runLongHallway(int32_t steps) {
  // No stand-still sidesteps (owner, 2026-11-19 evening): the straight's own wall centring
  // brings the robot onto the centre line while it drives. A long run first checks the robot
  // is lined up with its hallway; a continued run's short tail keeps its straight only.
  if (steps >= HeadingControl::LONG_RUN_MIN_STEPS && !checkHallwayBeforeLongRun()) return false;
  beginRouteLeg(steps);
  return safeMoveDistance(steps, false, true);
}

static bool runRouteStep(const RouteStep& step, int32_t amount, bool turnCommitted,
                         bool parkingNext = false, bool backingContinued = false) {
  switch (step.op) {
    case RouteOp::BUMPS:
      return runCalibrationBumps(amount);
    case RouteOp::STRAIGHT:
      beginRouteLeg(amount);
      if (amount <= 0) return true;
      return (step.flags & STEP_TO_CENTRE) ? driveToHallwayCentre(amount)
                                           : safeMoveDistance(amount, false, false);
    case RouteOp::LONG_HALLWAY:
      return amount <= 0 || runLongHallway(amount);
    // The turn before a backing step is led by the parking wall (rearLed), not the hallway's.
    case RouteOp::TURN_LEFT:
      return turnCommitted ? resumeRouteTurn(!parkingNext, parkingNext)
                           : safeTurnLeft((float)amount, !parkingNext, parkingNext);
    case RouteOp::TURN_RIGHT:
      return turnCommitted ? resumeRouteTurn(!parkingNext, parkingNext)
                           : safeTurnRight((float)amount, !parkingNext, parkingNext);
    case RouteOp::BACKING:
      beginRouteLeg(amount, true);
      return amount <= 0 || backIntoPlace(amount, backingContinued);
  }
  return false;
}

// Straight travel, forward or (BACKING) backwards.
static bool isStraightStep(const RouteStep& step) {
  return step.op == RouteOp::BUMPS || step.op == RouteOp::STRAIGHT ||
         step.op == RouteOp::LONG_HALLWAY || step.op == RouteOp::BACKING;
}

// STEP_CENTRE_TURN for the turn right after a route's leaving steps (a forward
// straight at the station), 0 for every other step. Notice telemetry only.
static uint8_t centreTurnFlag(const RouteStep* steps, uint8_t index) {
  const RouteStep& step = steps[index];
  if ((step.op != RouteOp::TURN_LEFT && step.op != RouteOp::TURN_RIGHT) || index == 0) return 0;
  const RouteStep& before = steps[index - 1];
  return ((before.flags & STEP_STATION) && isStraightStep(before) && before.op != RouteOp::BACKING)
             ? STEP_CENTRE_TURN : 0;
}

// The angle a step adds to the route heading (+ = left).
static float stepTurnDeg(const RouteStep& step) {
  if (step.op == RouteOp::TURN_LEFT) return (float)step.amount;
  if (step.op == RouteOp::TURN_RIGHT) return -(float)step.amount;
  return 0.0f;
}

// The route heading at the start of step `index`, relative to the route's start.
static float headingBeforeStep(const RouteStep* steps, uint8_t index) {
  float total = 0.0f;
  for (uint8_t i = 0; i < index; ++i) total += stepTurnDeg(steps[i]);
  return total;
}

// Straight travel toward the station wall that follows step `index` in the
// direction being driven (the sonar's expected-wall distance needs it).
static int32_t wallAheadBeyond(const RouteStep* steps, uint8_t count, uint8_t index, bool reverse) {
  int32_t total = 0;
  if (reverse) {
    for (int16_t i = (int16_t)index - 1; i >= 0; --i) {
      if (!isStraightStep(steps[i]) || !(steps[i].flags & STEP_WALL_AHEAD_REV)) break;
      total += steps[i].amount;
    }
  } else {
    for (uint8_t i = index + 1U; i < count; ++i) {
      if (!isStraightStep(steps[i]) || !(steps[i].flags & STEP_WALL_AHEAD_FWD)) break;
      total += steps[i].amount;
    }
  }
  return total;
}

// Leaving a parking spot (2026-11-18): for a forward station step, the straight
// travel after it before the route's next turn, which the forward sonar adds to
// the travel left on the step itself; -1 for every other step.
static int32_t leavingBeyond(const RouteStep* steps, uint8_t count, uint8_t index) {
  const RouteStep& step = steps[index];
  if (!(step.flags & STEP_STATION) || !isStraightStep(step) || step.op == RouteOp::BACKING) return -1;
  int32_t total = 0;
  for (uint8_t i = index + 1U; i < count; ++i) {
    if (!isStraightStep(steps[i]) || steps[i].op == RouteOp::BACKING) break;
    total += steps[i].amount;
  }
  return total;
}

// One route, from its first step or from the point "Continue run" armed.
static bool runRoute(uint8_t route, const RouteStep* steps, uint8_t count, const char* name) {
  const RouteResume::Point resume = routeResume.take(route);
  const bool continuing = resume.route == route && resume.anchored && resume.step <= count;
  const uint8_t first = continuing ? resume.step : 0;
  routeResume.beginRoute(route, false, steps, count);
  // What the steps before the continued one left undriven (the LiDAR-led leaving straight).
  if (continuing) routeResume.carryShortfalls(resume);
  discardRunCheckpoint();  // the wheels leave a RunStart list's saved place
  bool finished = false;
  struct LiveScope {
    bool* finished;
    ~LiveScope() {
      if (!*finished) routeResume.endRoute();
      routeLegEnd();
    }
  } scope{&finished};

  if (continuing) {
    Serial.printf("[%s] Continuing at step %u of %u (straight left %ld, turn set %d)\n", name,
                  (unsigned)first, (unsigned)count, (long)resume.remaining, resume.turnCommitted ? 1 : 0);
    ESP_Serial.printf("[ROUTE CONTINUE:%u/%u]\n", (unsigned)first, (unsigned)count);
  }

  // Request initial LiDAR/sensor status
  requestStatus();
  if (!routePause()) return false;
  if (first < count) {
    // No MPU heading: do not move. A continued route keeps its heading frame.
    if (continuing ? !resumeRouteHeading(resume.reanchors) : !beginRouteHeading()) return false;
  }
  routeResume.anchored();

  for (uint8_t i = first; i < count; ++i) {
    const bool resumed = continuing && i == first;
    const int32_t amount = resumed && resume.remaining >= 0 ? resume.remaining : steps[i].amount;
    routeResume.beginStep(i, amount, -headingBeforeStep(steps, i), stepTurnDeg(steps[i]));
    routeLegBegin(route, false, i, count, steps[i].op,
                  (uint8_t)(steps[i].flags | centreTurnFlag(steps, i)),
                  wallAheadBeyond(steps, count, i, false), leavingBeyond(steps, count, i));
    // Rear-wall alignment owns the parking direction, including continued turns.
    const bool parkingNext = i + 1U < count && steps[i + 1U].op == RouteOp::BACKING;
    // A backing step continued part-way in skips the squaring spin beside the wall.
    if (!runRouteStep(steps[i], amount, resumed && resume.turnCommitted, parkingNext,
                      resumed && amount < steps[i].amount)) return false;
    routeResume.stepEnded(stepper1->getCurrentPosition(), stepper2->getCurrentPosition());
    // A pause after every step but the last, as the hand-written routes had.
    if (i + 1U < count && !routePause()) return false;
  }
  routeResume.routeDone(count, -headingBeforeStep(steps, count));
  finished = true;
  return true;
}

// ============================
// REVERSE TO START (owner, 2026-11-14)
// ============================
// For calibration runs: "the step value did not reach the end point, therefore
// the purpose of this reverse is let garby go back to point A on itself to start
// over". After an emergency stop the robot turns around and drives FORWARD back
// along the travel it covered, step by step with every turn mirrored, then faces
// the way the route started. Every gate of a route applies (fresh GO, no STOP,
// sonar, MPU heading, spin sweep), and it keeps driving forward, so the forward
// sonar, the front box and the moving-object prediction all face the way it goes.
//
// Travel to undo: every completed straight step by what it covered (its full amount, but
// for the LiDAR-led leaving straight, which ends at the centre: RouteResume shortBy), and
// the interrupted one by what it had covered. Headings are absolute: each leg is driven at its
// heading on the way out plus 180 degrees, so a stop in the middle of a turn
// needs no special case. Calibration bumps are driven back as plain travel.
//
// It reaches the start only as well as the wheels repeat their steps: slip on
// the way out is not known and is not corrected.
//
// A BACKING step (reverse parking, 2026-11-16) moved the robot the way its back
// faced, so the way back over it is forward, facing the same way: no turn round,
// and the reverse run still only ever drives forward.
static float nearestHeading(float targetDeg) {
  return heading.heading() + HeadingControl::wrap180(targetDeg - heading.heading());
}

static bool runReverseRoute(uint8_t route, const RouteStep* steps, uint8_t count, const char* name) {
  const RouteResume::Point point = routeResume.takeReverse();
  if (point.route != route || !point.anchored) return false;
  routeResume.beginRoute(route, true, steps, count);
  routeResume.carryShortfalls(point);
  discardRunCheckpoint();
  bool finished = false;
  struct LiveScope {
    bool* finished;
    ~LiveScope() {
      routeResume.endRoute();
      routeLegEnd();
      (void)finished;
    }
  } scope{&finished};

  const uint8_t stoppedAt = point.step > count ? count : point.step;
  Serial.printf("[%s] Reversing from step %u of %u (straight left %ld)\n", name,
                (unsigned)stoppedAt, (unsigned)count, (long)point.remaining);
  ESP_Serial.printf("[ROUTE REVERSE:%u/%u]\n", (unsigned)stoppedAt, (unsigned)count);

  requestStatus();
  if (!routePause()) return false;
  // The heading frame of the stopped route; a new S3 reference needs the walls.
  if (!resumeRouteHeading(point.reanchors)) return false;
  routeResume.anchored();
  // The heading the route started with, in the present heading frame.
  float anchor = heading.routeTarget() + point.anchorFromTarget;

  for (int16_t j = (int16_t)(stoppedAt >= count ? count - 1 : stoppedAt); j >= 0; --j) {
    const RouteStep& step = steps[j];
    if (!isStraightStep(step)) continue;
    int32_t done = point.driven((uint8_t)j, step.amount);
    if ((uint8_t)j == point.step) {
      const int32_t left = point.remaining < 0 ? step.amount : point.remaining;
      done = step.amount - left;
    }
    if (done > step.amount) done = step.amount;
    if (done <= 0) continue;
    const float legOffset = headingBeforeStep(steps, (uint8_t)j);
    // The heading the way back is driven at, relative to the route's start.
    const float backOffset = legOffset + (step.op == RouteOp::BACKING ? 0.0f : 180.0f);
    const float target = nearestHeading(anchor + backOffset);
    // The record and the notice say where the robot is before anything moves.
    heading.setRouteTarget(target);
    routeResume.beginReverseStep((uint8_t)j, step.amount, step.amount - done, -backOffset);
    routeLegBegin(route, true, (uint8_t)j, count, step.op, step.flags,
                  wallAheadBeyond(steps, count, (uint8_t)j, true));
    if (fabsf(target - heading.heading()) > HeadingControl::TURN_TOLERANCE_DEG) {
      if (!spinToRouteHeading(target, !(step.flags & STEP_STATION))) return false;
      if (!routePause()) return false;
    }
    beginRouteLeg(done);
    if (!safeMoveDistance(done, false, step.op == RouteOp::LONG_HALLWAY)) return false;
    // The wall alignment and the straight may have corrected the route frame.
    anchor = heading.routeTarget() - backOffset;
    if (!routePause()) return false;
  }

  // Back at the start: face the way the route started.
  const float startHeading = nearestHeading(anchor);
  heading.setRouteTarget(startHeading);
  routeResume.beginReverseStep(0, isStraightStep(steps[0]) ? steps[0].amount : 0,
                               isStraightStep(steps[0]) ? steps[0].amount : 0, 0.0f);
  routeLegBegin(route, true, 0, count, steps[0].op, steps[0].flags, 0);
  if (fabsf(startHeading - heading.heading()) > HeadingControl::TURN_TOLERANCE_DEG &&
      !spinToRouteHeading(startHeading, !(steps[0].flags & STEP_STATION))) return false;
  finished = true;
  return true;
}

// The reverse run of whichever route the operator's "Reverse to start" armed.
bool runReverse(uint8_t* routeOut) {
  const uint8_t route = routeResume.reverseArmed() ? routeResume.saved().route
                                                   : (uint8_t)RouteResume::NONE;
  if (routeOut) *routeOut = route;
  Serial.println("[REVERSE] Entered runReverse()");
  if (route == RouteResume::OUTBOUND)
    return runReverseRoute(route, OUTBOUND_ROUTE, OUTBOUND_STEPS, "REVERSE");
  if (route == RouteResume::RETURN)
    return runReverseRoute(route, RETURN_ROUTE, RETURN_STEPS, "REVERSE");
  return false;
}

bool runStart() {
  Serial.println("[RUNSTART] Entered runStart()");   // confirms this function is actually reached
  if (!runRoute(RouteResume::OUTBOUND, OUTBOUND_ROUTE, OUTBOUND_STEPS, "RUNSTART")) return false;
  Serial.println("[RUNSTART] runStart() finished all moves");
  return true;
}

bool returnToPointB() {
  Serial.println("[RETURNTOB] Entered returnToPointB()");
  if (!runRoute(RouteResume::RETURN, RETURN_ROUTE, RETURN_STEPS, "RETURNTOB")) return false;
  Serial.println("[RETURNTOB] returnToPointB() finished all moves");
  return true;
}
