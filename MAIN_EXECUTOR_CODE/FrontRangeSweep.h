#pragma once

#include <Arduino.h>
#include <math.h>

// Low front VL53L1X. Bearings count left from the forward servo position.
// The servo sweeps without stopping and the sensor ranges back to back
// (owner, 2026-12-03). Each reading carries the bearing the servo had in the
// middle of its shot and is kept in the nearest 10-degree sector.
class FrontRangeSweep {
 public:
  enum class Pattern : uint8_t { FORWARD, CRUISE, SURVEY };
  enum class Spin : uint8_t { CLEAR, BLOCKED, UNKNOWN };
  // THIN: a leg or a foot. WALL: the far wall of the leaving straight.
  enum class Shape : uint8_t { OTHER, THIN, WALL };

  static constexpr unsigned SECTOR_COUNT = 15;
  static constexpr unsigned CENTER_SECTOR = 7;
  static constexpr int STEP_DEG = 10;
  // Holds use -50..+50 degrees. The cruise sweep reaches +-60 so a return at
  // +-50 has a neighbour to tell its width by (owner, 2026-12-03).
  static constexpr unsigned CRUISE_FIRST = 2, CRUISE_LAST = 12;
  // About 5 degrees of travel per 20 ms reading. A micro servo's rated
  // no-load speed is about 600 degrees/s, so it can follow this command.
  static constexpr float SWEEP_DEG_PER_S = 250.0f;
  static constexpr float FIELD_OF_VIEW_DEG = 27.0f;  // full 16 x 16 receive window (ST AN5191)
  // How much nearer the path than its bearing a return may lie: half the 5 degrees between two
  // shots, so an edge in the corridor always holds. The window itself already shows a thing 3 to 8
  // degrees before it points at it. 7 was the allowance of the old sweep, which stopped every 10
  // degrees: a bin or a person 20 cm beside the body held GARBY (owner, 2026-12-24: "it won't
  // collide since the center were already cleared").
  static constexpr float PATH_HALF_DEG = 2.5f;
  static constexpr float SPIN_HALF_DEG = 14.0f;
  static constexpr float SENSOR_AHEAD_OF_CENTRE_CM = 30.0f;
  // The body is 44 cm wide, chassis and motors (owner, 2026-12-05: "I mean the whole robot below
  // along with its chasis"); 60 was assumed until then, every corridor 8 cm too wide each side.
  static constexpr float HALF_WIDTH_CM = 22.0f;
  static constexpr float CORRIDOR_HALF_WIDTH_CM = HALF_WIDTH_CM + 8.0f;
  // What the look places on the floor is judged with less room beside the body: it sees finer, from a
  // robot standing still, and GARBY nudges away as it passes. With the full 8 cm a still thing 3 to 8
  // cm beside the body held GARBY for good (owner, 2026-12-24: "it won't collide since the center
  // were already cleared").
  static constexpr float MAPPED_HALF_WIDTH_CM = HALF_WIDTH_CM + 4.0f;
  // The nudge (owner, 2026-12-05: "Nudge away just a little - tilt to run straight forward -
  // Nudge away just a little again if needed"): one step at a time, the next once GARBY stands
  // within NUDGE_REACHED_CM of the last, runs within NUDGE_STRAIGHT_DEG of the hallway and the
  // thing is still beside it, NUDGE_MAX_OFFSET_CM at most.
  static constexpr float NUDGE_OFFSET_CM = 10.0f;
  static constexpr float NUDGE_REACHED_CM = 3.0f;
  static constexpr float NUDGE_STRAIGHT_DEG = 0.5f;
  static constexpr float NUDGE_MAX_OFFSET_CM = 30.0f;
  static constexpr float NUDGE_ZONE_CM = 20.0f;
  static constexpr float NUDGE_AHEAD_CM = 120.0f;
  // Shapes (owner, 2026-12-03). A foreground return no wider than THIN_MAX_CM
  // once the field of view is taken off is a chair leg or a foot. Something
  // wider stands above it (a chair's arm, a person), so its corridor grows by
  // THIN_OVERHANG_CM. A bin is wider and keeps the body's corridor. Both
  // values are estimates until the hallway chairs are measured.
  static constexpr float THIN_MAX_CM = 15.0f;
  static constexpr float THIN_OVERHANG_CM = 20.0f;
  static constexpr float SURFACE_STEP_CM = 8.0f;     // neighbouring returns this close are one surface
  static constexpr float SURFACE_STEP_FRACTION = 0.1f;
  // The leaving straight's far wall: one still surface across every cruise
  // bearing. Its distance shrinks only with the wheels and the LiDAR's hallway
  // centre ends the straight before it, so it holds only within
  // VERY_CLOSE_DISTANCE_CM of its forward depth.
  // Still: near one floor-frame depth for STILL_CONFIRM_MS, within a tolerance
  // that depends on range and wheel travel.
  static constexpr float STILL_CM = 6.0f;
  static constexpr float STILL_FRACTION = 0.08f;
  static constexpr float STILL_TRAVEL_FRACTION = 0.1f;  // wheel scale error (147 steps/cm until learned)
  static constexpr uint32_t STILL_CONFIRM_MS = 1000;
  // A +-50-degree sector is revisited within 960 ms (2 x 120 degrees at 250
  // degrees/s); a missed reading there still counts as fresh.
  static constexpr uint32_t CRUISE_FRESH_MS = 1450;
  static constexpr uint32_t PASS_APART_MS = 100;  // shots of one pass that look at a bearing come sooner
  static constexpr uint32_t SURVEY_FRESH_MS = 3000;
  static constexpr float STATION_PARK_GAP_CM = -1.0f;
  static constexpr float STATION_RANGE_MARGIN_CM = 15.0f;
  static constexpr float REAR_OF_CENTRE_CM = 22.0f;  // HeadingControl::PARK_REAR_EDGE_CM

  // The look (owner, 2026-12-04: "when stopped then read the area"). Held by a low
  // return on the long hallway with the wheels at rest, the sensor narrows to LOOK_WINDOW
  // and sweeps twice across +-70 degrees at LOOK_DEG_PER_S, one bin a degree.
  // Each pass places every return at its bearing trimmed into its run: the window
  // widens a return by about 7 degrees each side (ST: 20 diagonal), and
  // LOOK_TRIM_DEG takes less than that off, so a post keeps a margin (estimate).
  // 4 x 4 until 2026-12-24: a quarter of a thin foot's light, and a Dec 5 look mapped nothing
  // where the route sweep had just seen something (17:37:18).
  // UNSEEN: clear, but what holds GARBY is not among what it saw (a dark or very thin thing gives
  // the narrower window too little light). The caller looks once more with the full window, which
  // adds only what the first look missed. Until 2026-12-24 a dark foot 6 cm beside the body held
  // GARBY for good: each look said clear, and the route sweep saw the foot again.
  enum class Look : uint8_t { NONE, CLEAR, BLOCKED, THIN, MOVING, UNSEEN };
  static constexpr int LOOK_HALF_DEG = 70;
  static constexpr unsigned LOOK_BINS = 2 * LOOK_HALF_DEG + 1;
  static constexpr uint8_t LOOK_WINDOW = 8;
  static constexpr float LOOK_DEG_PER_S = 130.0f;  // 2.6 degrees per 20 ms shot; two passes in 2.2 s
  static constexpr float LOOK_TRIM_DEG = 4.5f;
  static constexpr float LOOK_FULL_TRIM_DEG = 2.5f;  // what only the full window sees fills little of it (estimate)
  static constexpr float FULL_HALF_DEG = 9.6f;       // the most it can widen a return by, each side (across; ST: 27 diagonal)
  static constexpr float LOOK_MOVE_CM = 8.0f;     // the second pass sees something new near the path
  // One pass stops at each end and the other starts there, already moving: within about
  // the window's half-width of an end, one pass may see what the other cannot.
  static constexpr float LOOK_EDGE_DEG = 8.0f;
  // Posts this close on both sides of the corridor may carry one seat or table across
  // it (estimate: an armchair's feet stand 60-80 cm apart).
  static constexpr float FURNITURE_SPAN_CM = 90.0f;
  // A route shot sees a mapped point within the full window across (FULL_HALF_DEG each
  // side), its own travel and the servo lag.
  static constexpr float VIEW_HALF_DEG = 14.0f;
  static constexpr unsigned MAP_POINTS = 24;
  // The map reaches as far beside the path as a route shot can still hold: the overhang
  // corridor seen from the edge of a 13.5-degree window (2026-12-05: points beyond 60 cm were
  // dropped, and their shots held again after a clear look).
  static constexpr float MAP_HALF_WIDTH_CM = 90.0f;
  // After a clear look, a thin return beside the path is judged by the body's corridor until
  // GARBY has driven this far: the look's map reaches 130 cm ahead (owner, 2026-12-05).
  static constexpr float LOOKED_CLEAR_CM = 120.0f;
  // A place on the floor: forward wheel travel and across the hallway, centimetres.
  struct MapPoint { float xCm, yCm; bool post; };

  struct Path {
    int32_t position;
    float stepsPerCm;
    float horizonCm;  // planned travel to the turn plus front margin, or -1 for a normal straight
    // For the look's map: sideways travel (+ = left) and the heading from the route's
    // (+ = left), both by odometry. A brace initialiser may leave them out: zero.
    float lateralCm;
    float headingDeg;

    float reach(float thresholdCm) const {
      return horizonCm < 0.0f ? thresholdCm : fminf(thresholdCm, horizonCm);
    }
    float travelSince(int32_t acquiredPosition) const {
      const int64_t steps = (int64_t)position - acquiredPosition;
      return steps > 0 ? (float)steps / stepsPerCm : 0.0f;
    }
  };

  static int bearing(unsigned sector) { return (int)sector * STEP_DEG - 70; }

  // The bearings a sweep pattern covers.
  static void span(Pattern pattern, int* first, int* last) {
    *first = pattern == Pattern::CRUISE ? bearing(CRUISE_FIRST - 1) : pattern == Pattern::SURVEY ? bearing(0) : 0;
    *last = -*first;
  }

  void reset() {
    for (Sector& sector : sectors_) sector = Sector{};
    forgetMap();
    nudgeUntil_[0] = nudgeUntil_[1] = INT32_MIN;
  }

  // `command` is the servo angle in degrees while the shot was taken.
  void record(float command, int16_t mm, uint32_t acquiredAt, int32_t acquiredPosition, const Path& path) {
    const float angle = command - DEFAULT_VIEW;
    const long index = lroundf((angle - bearing(0)) / STEP_DEG);
    if (index < 0 || index >= (long)SECTOR_COUNT) return;
    Sector& sector = sectors_[index];
    // An unusable shot neither refreshes nor erases the bearing's last usable reading,
    // which ages out as before. It only breaks a clear streak (owner, 2026-12-03).
    if (mm < 0) {
      for (Sector& hit : sectors_) if (looksAt(angle, hit)) hit.clearCount = 0;
      return;
    }
    const bool recent = sector.mm >= 0 && acquiredAt - sector.atMs <= CRUISE_FRESH_MS;
    // Forward distance in a frame fixed to the floor: unchanged while only the wheels
    // move. A reading that leaves the first one's tolerance starts the count again,
    // so a slow closer cannot pass by small steps.
    const float world = mm > 0 ? nearestRangeCm(mm) * cosf(angle * DEG_TO_RAD) +
                                 (float)acquiredPosition / path.stepsPerCm : NAN;
    const float tolerance = fmaxf(STILL_CM, STILL_FRACTION * nearestRangeCm(mm)) +
        STILL_TRAVEL_FRACTION * fabsf((float)(acquiredPosition - sector.worldPosition)) / path.stepsPerCm;
    if (!(recent && fabsf(world - sector.worldCm) <= tolerance)) {
      sector.worldCm = world;
      sector.worldAtMs = acquiredAt;
      sector.worldPosition = acquiredPosition;
    }
    sector.still = acquiredAt - sector.worldAtMs >= STILL_CONFIRM_MS;
    sector.mm = mm;
    sector.angle = angle;
    sector.headingDeg = path.headingDeg;
    sector.atMs = acquiredAt;
    sector.position = acquiredPosition;
    // A return the look's map accounts for is judged at the mapped places; the look
    // already weighed what may stand above them.
    Path at = path;
    at.position = acquiredPosition;
    sector.explained = mm > 0 && explained(at, angle, nearestRangeCm(mm), &sector.aheadCm, &sector.wideAheadCm);
    if (sector.explained) {
      sector.thinAheadCm = sector.aheadCm;
    } else {
      sector.aheadCm = pathDistanceCm(angle, mm, CORRIDOR_HALF_WIDTH_CM);
      sector.wideAheadCm = pathDistanceCm(angle, mm, CORRIDOR_HALF_WIDTH_CM + NUDGE_OFFSET_CM);
      // The overhang is judged where the shot pointed; the 7-degree allowance stays for the
      // body's corridor (owner, 2026-12-05: a person beside GARBY stopped it).
      sector.thinAheadCm = pathDistanceCm(angle, mm, CORRIDOR_HALF_WIDTH_CM + THIN_OVERHANG_CM, 0.0f);
      latchNudge(sector, path);
    }
    float stopCm = 0.0f;
    Shape shape = Shape::OTHER;
    const float ahead = stopAheadCm((unsigned)index, acquiredAt, path, &stopCm, &shape);
    const float left = ahead - path.travelSince(sector.position);
    if (left <= path.reach(stopCm)) latchHit(sector, ahead, shape);
    // A hold ends once two passes in a row look where its hit was and find the path clear. Any two
    // clear shots of the hit's sector ended it until 2026-12-24: an armchair foot 2 cm thick, seen by
    // one shot a pass now on one side of a sector's edge and now on the other, was let go and
    // driven over in simulation.
    for (Sector& hit : sectors_) {
      if (!looksAt(angle, hit)) continue;
      // A hit taken before the wall was known releases at the wall's own stop.
      const float clearCm = shape == Shape::WALL && hit.hitShape != Shape::WALL
          ? stopCm : stopCm + FRONT_RANGE_CLEAR_DISTANCE_CM - FRONT_RANGE_STOP_DISTANCE_CM;
      if (left < path.reach(clearCm) || acquiredAt - hit.clearAtMs > CRUISE_FRESH_MS) hit.clearCount = 0;
      if (left < path.reach(clearCm) || (hit.clearCount && acquiredAt - hit.clearAtMs < PASS_APART_MS)) continue;
      hit.clearAtMs = acquiredAt;
      if (++hit.clearCount >= 2) {
        hit.blocked = false;
        hit.clearCount = 0;
      }
    }
  }

  int16_t reading(unsigned sector, uint32_t now, uint32_t maxAgeMs) const {
    const Sector& sample = sectors_[sector];
    return now - sample.atMs <= maxAgeMs ? sample.mm : -1;
  }

  bool forwardKnown(uint32_t now) const {
    for (unsigned i = CENTER_SECTOR - 1; i <= CENTER_SECTOR + 1; ++i) {
      if (reading(i, now, FRONT_RANGE_SAMPLE_MAX_AGE_MS) >= 0) return true;
    }
    return false;
  }

  bool cruiseKnown(uint32_t now) const {
    if (!forwardKnown(now)) return false;
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      if (reading(i, now, CRUISE_FRESH_MS) < 0) return false;
    }
    return true;
  }

  // The shape a cruise sector's return belongs to (owner, 2026-12-03). For a thin one,
  // `edgeDeg` gets the bearing of its run's edge toward the path. The returns compared are up to a sweep
  // cycle apart (0.96 s, 30 cm of travel), so each is first seen from where GARBY stood for
  // sector i's and taken in that bearing order (2026-12-05: a foot 35 cm beside the body read as
  // a lone thin return, split from its neighbours by the travel between their shots).
  Shape shape(unsigned i, uint32_t now, const Path& path, float* edgeDeg = nullptr) const {
    if (i < CRUISE_FIRST || i > CRUISE_LAST || reading(i, now, CRUISE_FRESH_MS) <= 0) return Shape::OTHER;
    if (path.horizonCm >= 0.0f && wallAhead(now)) return Shape::WALL;
    struct View { float deg, cm; unsigned sector; };  // cm: INFINITY no target, NAN unknown
    View views[CRUISE_LAST - CRUISE_FIRST + 3];
    unsigned n = 0;
    for (unsigned j = CRUISE_FIRST - 1; j <= CRUISE_LAST + 1; ++j) {
      const int16_t mm = reading(j, now, CRUISE_FRESH_MS);
      View view{(float)bearing(j), NAN, j};
      if (mm >= 0) view.cm = seenFromCm(j, i, path.stepsPerCm, nearestRangeCm(sectors_[i].mm), &view.deg);
      unsigned k = n++;
      for (; k > 0 && views[k - 1].deg > view.deg; --k) views[k] = views[k - 1];
      views[k] = view;
    }
    const auto same = [](float a, float b) {  // no target and unknown never match
      return fabsf(a - b) <= fmaxf(SURFACE_STEP_CM, SURFACE_STEP_FRACTION * fminf(a, b));
    };
    unsigned first = 0;
    while (views[first].sector != i) ++first;
    unsigned last = first;
    float nearest = views[first].cm;
    while (first > 0 && same(views[first - 1].cm, views[first].cm)) nearest = fminf(nearest, views[--first].cm);
    while (last + 1 < n && same(views[last + 1].cm, views[last].cm)) nearest = fminf(nearest, views[++last].cm);
    // Only a foreground object has a width: the sweep sees past it on both sides, next to it. Two
    // sectors' shots are up to 2 * STEP_DEG apart; a return seen from farther back may lie beyond
    // that by now, and says nothing of the bearings in between. Unknown is not past.
    const auto past = [&views](unsigned edge, unsigned side) {
      return fabsf(views[side].deg - views[edge].deg) <= 2.0f * STEP_DEG &&
             views[side].cm - views[edge].cm > SURFACE_STEP_CM;
    };
    if (first == 0 || last + 1 == n || !past(first, first - 1) || !past(last, last + 1)) return Shape::OTHER;
    const float spanDeg = fmaxf(0.0f, views[last].deg - views[first].deg + STEP_DEG - FIELD_OF_VIEW_DEG);
    if (nearest * spanDeg * DEG_TO_RAD > THIN_MAX_CM) return Shape::OTHER;
    if (edgeDeg) {
      const float centre = 0.5f * (views[first].deg + views[last].deg);
      *edgeDeg = copysignf(fmaxf(0.0f, fabsf(centre) - 0.5f * spanDeg), centre);
    }
    return Shape::THIN;
  }

  bool blocking(uint32_t now, const Path& path, bool includeCentre) {
    if (mappedBlocking(path)) return true;
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      if (!includeCentre && i == CENTER_SECTOR) continue;
      Sector& sector = sectors_[i];
      const bool fresh = reading(i, now, CRUISE_FRESH_MS) >= 0;
      float stopCm = 0.0f;
      Shape shape = Shape::OTHER;
      const float ahead = stopAheadCm(i, now, path, &stopCm, &shape);
      if (fresh && ahead - path.travelSince(sector.position) <= path.reach(stopCm))
        latchHit(sector, ahead, shape);
      if (held(i, now, path)) return true;
    }
    return false;
  }

  // A held bearing that sees a leg or a foot, for the hold reason.
  bool thinHolding(uint32_t now, const Path& path) const {
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      if (held(i, now, path) && sectors_[i].hitShape == Shape::THIN) return true;
    }
    return false;
  }

  bool slow(uint32_t now, const Path& path, float thresholdCm) const {
    const float reach = path.reach(thresholdCm);
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      const Sector& sector = sectors_[i];
      if (reading(i, now, CRUISE_FRESH_MS) > 0 &&
          sector.aheadCm - path.travelSince(sector.position) <= reach) return true;
    }
    return false;
  }

  // Something beside the body's path on that side: a return in view, one seen since
  // that the rear has not passed yet (`kept`), or a mapped point not yet passed.
  bool nearEdge(bool left, uint32_t now, const Path& path, bool kept = true) const {
    if (kept && path.position < nudgeUntil_[left ? 1 : 0]) return true;
    const float reach = path.reach(NUDGE_AHEAD_CM);
    const Frame frame(path);
    for (unsigned i = 0; i < mapCount_; ++i) {
      float forward, lateral;
      frame.fromFloor(map_[i], &forward, &lateral);
      if (!left) lateral = -lateral;
      if (lateral > HALF_WIDTH_CM && lateral <= CORRIDOR_HALF_WIDTH_CM + NUDGE_ZONE_CM &&
          forward >= -(SENSOR_AHEAD_OF_CENTRE_CM + REAR_OF_CENTRE_CM) && forward <= reach) return true;
    }
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      const Sector& sector = sectors_[i];
      if (sector.explained || (left ? sector.angle <= 0.0f : sector.angle >= 0.0f)) continue;
      const int16_t mm = reading(i, now, CRUISE_FRESH_MS);
      if (mm <= 0) continue;
      const float cm = nearestRangeCm(mm);
      const float inner = nearAngle(sector.angle);
      const float ahead = cm * cosf(inner) - path.travelSince(sector.position);
      const float lateral = cm * sinf(inner);
      if (ahead >= 0.0f && ahead <= reach && lateral > HALF_WIDTH_CM &&
          lateral <= CORRIDOR_HALF_WIDTH_CM + NUDGE_ZONE_CM) return true;
    }
    return false;
  }

  // The Pi's edge bit says only "on that side, ahead or beside": kept for NUDGE_AHEAD_CM of travel.
  void keepNudge(bool left, const Path& path) {
    int32_t& kept = nudgeUntil_[left ? 1 : 0];
    const int32_t until = path.position + (int32_t)lroundf(NUDGE_AHEAD_CM * path.stepsPerCm);
    if (until > kept) kept = until;
  }

  bool sideClearForNudge(bool left, uint32_t now, const Path& path) const {
    const float reach = path.reach(FRONT_RANGE_SLOW_DISTANCE_CM);
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      if (left ? bearing(i) <= 0 : bearing(i) >= 0) continue;
      const Sector& sector = sectors_[i];
      if (reading(i, now, CRUISE_FRESH_MS) < 0 ||
          sector.wideAheadCm - path.travelSince(sector.position) <= reach) return false;
    }
    return true;
  }

  void profile(uint32_t now, const Path& path, bool movingStraight, int16_t (&mm)[SECTOR_COUNT]) const {
    for (int16_t& value : mm) value = -1;
    for (unsigned i = 0; i < SECTOR_COUNT; ++i) {
      const int16_t value = reading(i, now, CRUISE_FRESH_MS);
      if (value < 0) continue;
      const float travelMm = movingStraight ? path.travelSince(sectors_[i].position) * 10.0f : 0.0f;
      unsigned bin = i;
      int16_t range = value;
      if (value > 0 && travelMm > 0.0f) {
        const float angle = sectors_[i].angle * DEG_TO_RAD;
        const float ahead = value * cosf(angle) - travelMm;
        if (ahead <= 0.0f) continue;
        const float lateral = value * sinf(angle);
        const long index = lroundf(atan2f(lateral, ahead) * RAD_TO_DEG / STEP_DEG) + CENTER_SECTOR;
        if (index < 0 || index >= (long)SECTOR_COUNT) continue;
        bin = (unsigned)index;
        range = (int16_t)fmaxf(1.0f, roundf(hypotf(ahead, lateral)));
      }
      if (mm[bin] <= 0 || (range > 0 && range < mm[bin])) mm[bin] = range;
    }
  }

  Spin spinClearance(uint32_t since, uint32_t now) const {
    bool complete = true;
    for (unsigned i = 0; i < SECTOR_COUNT; ++i) {
      const int16_t mm = reading(i, now, SURVEY_FRESH_MS);
      if (mm > 0) {
        const float cm = nearestRangeCm(mm);
        const float s = SENSOR_AHEAD_OF_CENTRE_CM;
        if (s * s + cm * cm + 2.0f * s * cm * cosf(farAngle(sectors_[i].angle, SPIN_HALF_DEG)) <= 50.0f * 50.0f)
          return Spin::BLOCKED;
      }
      if (mm < 0 || (int32_t)(sectors_[i].atMs - since) < 0) complete = false;
    }
    return complete ? Spin::CLEAR : Spin::UNKNOWN;
  }

  // ---- the look ----
  void beginLook() {
    for (unsigned p = 0; p < 2; ++p)
      for (unsigned i = 0; i < LOOK_BINS; ++i) look_[p][i] = -1;
  }

  // The nearest usable return of a pass at each degree.
  void recordLook(unsigned pass, int bearingDeg, int16_t mm) {
    if (pass > 1 || mm < 0 || bearingDeg < -LOOK_HALF_DEG || bearingDeg > LOOK_HALF_DEG) return;
    int16_t& kept = look_[pass][bearingDeg + LOOK_HALF_DEG];
    if (kept < 0 || (mm > 0 && (kept == 0 || mm < kept))) kept = mm;
  }

  // What the two passes found, from where the robot stands. Blocked: a return in the
  // body's corridor (or the seat between posts on both sides of it) short of the clear
  // distance. Moving: something near the path in the second pass that the first did not
  // see there. Otherwise clear. Except when moving, the passes become the map.
  // `full`: the second look, with the full window, on top of the first one's points.
  Look finishLook(const Path& path, bool full = false) {
    const Frame frame(path);
    unsigned (&count)[2] = passCount_;
    for (unsigned p = 0; p < 2; ++p) count[p] = lookPoints(p, path, pass_[p], full ? count[p] : 0, full);
    seatCount_ = 0;
    for (unsigned p = 0; p < 2; ++p) {
      for (unsigned i = 0; i < count[p]; ++i) {
        const MapPoint& a = pass_[p][i];
        float fa, la;
        frame.fromFloor(a, &fa, &la);
        if (!a.post || la <= MAPPED_HALF_WIDTH_CM) continue;
        for (unsigned q = 0; q < 2; ++q) {
          for (unsigned j = 0; j < count[q] && seatCount_ < SEATS; ++j) {
            const MapPoint& b = pass_[q][j];
            float fb, lb;
            frame.fromFloor(b, &fb, &lb);
            if (!b.post || lb >= -MAPPED_HALF_WIDTH_CM ||
                hypotf(a.xCm - b.xCm, a.yCm - b.yCm) > FURNITURE_SPAN_CM) continue;
            const float t = la / (la - lb);  // where it crosses the middle of the path
            const MapPoint seat = {a.xCm + t * (b.xCm - a.xCm), a.yCm + t * (b.yCm - a.yCm), true};
            seats_[seatCount_++] = seat;
          }
        }
      }
    }
    const float reach = path.reach(FRONT_RANGE_CLEAR_DISTANCE_CM);
    bool blocked = false, thin = false;
    for (unsigned p = 0; p < 3; ++p) {
      const unsigned n = p < 2 ? count[p] : seatCount_;
      for (unsigned i = 0; i < n; ++i) {
        const MapPoint& point = p < 2 ? pass_[p][i] : seats_[i];
        float forward, lateral;
        frame.fromFloor(point, &forward, &lateral);
        if (fabsf(lateral) > MAPPED_HALF_WIDTH_CM || forward > reach) continue;
        blocked = true;
        thin |= point.post;
      }
    }
    Look verdict = blocked ? (thin ? Look::THIN : Look::BLOCKED) : Look::CLEAR;
    for (unsigned i = 0; verdict == Look::CLEAR && i < count[1]; ++i) {
      const MapPoint& b = pass_[1][i];
      float forward, lateral;
      frame.fromFloor(b, &forward, &lateral);
      if (fabsf(lateral) > CORRIDOR_HALF_WIDTH_CM + NUDGE_ZONE_CM || forward > path.reach(NUDGE_AHEAD_CM) ||
          fabsf(atan2f(lateral, forward)) * RAD_TO_DEG > LOOK_HALF_DEG - LOOK_EDGE_DEG) continue;
      // What is left of the servo's lag puts the passes apart by an angle: more centimetres farther out.
      const float apart = fmaxf(LOOK_MOVE_CM, SURFACE_STEP_FRACTION * hypotf(forward, lateral));
      bool seen = false;
      for (unsigned j = 0; !seen && j < count[0]; ++j)
        seen = hypotf(b.xCm - pass_[0][j].xCm, b.yCm - pass_[0][j].yCm) <= apart;
      if (!seen) verdict = Look::MOVING;
    }
    const bool onlyFullSawIt = heldByFull_;
    if (verdict != Look::MOVING) {
      keepMap(frame, count);
      mappedHeld_ = verdict != Look::CLEAR;
      heldByFull_ = full && mappedHeld_;
    }
    if (verdict == Look::CLEAR && !full) {
      if (onlyFullSawIt) return Look::UNSEEN;
      for (const Sector& hit : sectors_) {
        Path at = path;
        at.position = hit.hitPosition;
        float ahead, wideAhead;
        if (hit.blocked && !explained(at, hit.hitDeg, nearestRangeCm(hit.hitMm), &ahead, &wideAhead)) return Look::UNSEEN;
      }
    }
    lookedClearUntil_ = verdict == Look::CLEAR
        ? path.position + (int32_t)lroundf(LOOKED_CLEAR_CM * path.stepsPerCm) : INT32_MIN;
    // The route sweep's holds were its wider guesses. A return the map does not account
    // for holds again once the sweep is back, before the wheels may move.
    if (verdict == Look::CLEAR) {
      for (Sector& sector : sectors_) {
        sector.blocked = false;
        sector.clearCount = 0;
      }
    }
    return verdict;
  }

  unsigned mapCount() const { return mapCount_; }
  void forgetMap() {
    mapCount_ = 0;
    mappedHeld_ = heldByFull_ = false;
    lookedClearUntil_ = INT32_MIN;
  }

  // Mapped point i seen from the sensor now: forward and left of it, centimetres.
  void mapped(unsigned i, const Path& path, float* forward, float* left, bool* post) const {
    Frame(path).fromFloor(map_[i], forward, left);
    *post = map_[i].post;
  }

  // `halfDeg`: how far from the shot's bearing the return may lie.
  static float pathDistanceCm(float angle, int16_t mm, float halfWidth = CORRIDOR_HALF_WIDTH_CM,
                              float halfDeg = PATH_HALF_DEG) {
    if (mm <= 0) return INFINITY;
    const float cm = nearestRangeCm(mm);
    float edge = farAngle(angle, halfDeg);
    if (cm > halfWidth) edge = fminf(edge, asinf(halfWidth / cm));
    return edge >= nearAngle(angle, halfDeg) ? cm * cosf(edge) : INFINITY;
  }

 private:
  struct Sector {
    int16_t mm = -1;
    float angle = 0.0f;
    float headingDeg = 0.0f;  // the path's when the shot was taken
    uint32_t atMs = 0;
    int32_t position = 0;
    float aheadCm = INFINITY;
    float wideAheadCm = INFINITY;
    float thinAheadCm = INFINITY;
    float worldCm = NAN;
    uint32_t worldAtMs = 0;
    int32_t worldPosition = 0;
    float hitAheadCm = INFINITY;
    int32_t hitPosition = 0;
    Shape hitShape = Shape::OTHER;
    float hitDeg = 0.0f;
    int16_t hitMm = 0;
    uint32_t clearAtMs = 0;
    uint8_t clearCount = 0;
    bool blocked = false;
    bool still = false;
    bool explained = false;  // the look's map accounts for this return
  };

  // The sensor's place and heading on the floor, to place readings and mapped points.
  struct Frame {
    float x, y, c, s;
    explicit Frame(const Path& path) {
      const float heading = path.headingDeg * DEG_TO_RAD;
      c = cosf(heading);
      s = sinf(heading);
      x = (float)path.position / path.stepsPerCm + SENSOR_AHEAD_OF_CENTRE_CM * c;
      y = path.lateralCm + SENSOR_AHEAD_OF_CENTRE_CM * s;
    }
    MapPoint toFloor(float bearingDeg, float cm, bool post) const {
      const float ca = cosf(bearingDeg * DEG_TO_RAD), sa = sinf(bearingDeg * DEG_TO_RAD);
      const MapPoint point = {x + cm * (c * ca - s * sa), y + cm * (s * ca + c * sa), post};
      return point;
    }
    // Forward and left of the sensor.
    void fromFloor(const MapPoint& point, float* forward, float* left) const {
      const float dx = point.xCm - x, dy = point.yCm - y;
      *forward = dx * c + dy * s;
      *left = dy * c - dx * s;
    }
  };

  // Mapped points within a shot's view: if one lies at the reading's distance, the map
  // accounts for it. Then the forward distances to the mapped points in view that lie in
  // the body's corridor and in the nudge's.
  bool explained(const Path& at, float angleDeg, float cm, float* ahead, float* wideAhead) const {
    bool seen = false;
    *ahead = *wideAhead = INFINITY;
    const Frame frame(at);
    for (unsigned i = 0; i < mapCount_; ++i) {
      float forward, lateral;
      frame.fromFloor(map_[i], &forward, &lateral);
      if (forward <= 0.0f || fabsf(atan2f(lateral, forward) * RAD_TO_DEG - angleDeg) > VIEW_HALF_DEG) continue;
      seen |= fabsf(hypotf(forward, lateral) - cm) <= fmaxf(STILL_CM, STILL_FRACTION * cm);
      if (fabsf(lateral) <= MAPPED_HALF_WIDTH_CM) *ahead = fminf(*ahead, forward);
      if (fabsf(lateral) <= CORRIDOR_HALF_WIDTH_CM + NUDGE_OFFSET_CM) *wideAhead = fminf(*wideAhead, forward);
    }
    return seen;
  }

  // A return beside the body's path keeps that side's nudge until the rear has passed it.
  void latchNudge(const Sector& sector, const Path& path) {
    if (sector.mm <= 0) return;
    const float cm = nearestRangeCm(sector.mm), inner = nearAngle(sector.angle);
    const float ahead = cm * cosf(inner), lateral = cm * sinf(inner);
    if (ahead > path.reach(NUDGE_AHEAD_CM) || lateral <= HALF_WIDTH_CM ||
        lateral > CORRIDOR_HALF_WIDTH_CM + NUDGE_ZONE_CM) return;
    const int32_t until = sector.position +
        (int32_t)lroundf((ahead + SENSOR_AHEAD_OF_CENTRE_CM + REAR_OF_CENTRE_CM) * path.stepsPerCm);
    int32_t& kept = nudgeUntil_[sector.angle > 0.0f ? 1 : 0];
    if (until > kept) kept = until;
  }

  // A mapped point in the body's corridor within the stop distance holds until a new
  // look no longer finds it. Once holding, or after a look found the path blocked, it
  // holds to the clear distance, like the sweep's own hits.
  bool mappedBlocking(const Path& path) {
    const Frame frame(path);
    const float reach = path.reach(mappedHeld_ ? FRONT_RANGE_CLEAR_DISTANCE_CM : FRONT_RANGE_STOP_DISTANCE_CM);
    mappedHeld_ = false;
    for (unsigned i = 0; i < mapCount_ && !mappedHeld_; ++i) {
      float forward, lateral;
      frame.fromFloor(map_[i], &forward, &lateral);
      mappedHeld_ = fabsf(lateral) <= MAPPED_HALF_WIDTH_CM && forward >= 0.0f && forward <= reach;
    }
    return mappedHeld_;
  }

  static bool sameSurface(int16_t a, int16_t b) {
    return abs(a - b) * 0.1f <= fmaxf(SURFACE_STEP_CM, SURFACE_STEP_FRACTION * min(a, b) * 0.1f);
  }

  // One pass's returns on the floor, each at its bearing trimmed into its run: degrees
  // with a return of about the same distance, a degree without a usable shot skipped.
  // The full window's returns the map already accounts for are left out: it widens them.
  unsigned lookPoints(unsigned pass, const Path& path, MapPoint* out, unsigned n, bool full) {
    int16_t* bins = look_[pass];
    const float trim = full ? LOOK_FULL_TRIM_DEG : LOOK_TRIM_DEG;
    for (unsigned i = 0; full && i < LOOK_BINS; ++i) {
      float ahead, wideAhead;
      if (bins[i] > 0 && explained(path, (float)i - LOOK_HALF_DEG, nearestRangeCm(bins[i]), &ahead, &wideAhead)) bins[i] = 0;
    }
    const Frame frame(path);
    unsigned first = 0;
    while (first < LOOK_BINS) {
      if (bins[first] <= 0) {
        ++first;
        continue;
      }
      unsigned last = first, next = first + 1;
      int16_t nearest = bins[first];
      for (; next < LOOK_BINS; ++next) {
        if (bins[next] < 0) continue;
        if (bins[next] == 0 || !sameSurface(bins[next], bins[last])) break;
        last = next;
        nearest = min(nearest, bins[next]);
      }
      float lo = (float)first - LOOK_HALF_DEG + trim, hi = (float)last - LOOK_HALF_DEG - trim;
      if (lo > hi) lo = hi = 0.5f * (lo + hi);
      // It may be thin: its run less all the window can have added.
      const float width = (float)(last - first) - 2.0f * (full ? FULL_HALF_DEG : LOOK_TRIM_DEG);
      const bool post = nearestRangeCm(nearest) * width * DEG_TO_RAD <= THIN_MAX_CM;
      for (unsigned i = first; i <= last && n < LOOK_BINS; ++i) {
        if (bins[i] > 0) out[n++] = frame.toFloor(constrain((float)i - LOOK_HALF_DEG, lo, hi), nearestRangeCm(bins[i]), post);
      }
      first = next;
    }
    return n;
  }

  // The look's points near the path, and the seats between posts, become the map. Mapped
  // points out of the look's view, beside the body, stay until the rear has passed them.
  void keepMap(const Frame& frame, const unsigned (&count)[2]) {
    unsigned n = 0;
    for (unsigned i = 0; i < mapCount_; ++i) {
      float forward, lateral;
      frame.fromFloor(map_[i], &forward, &lateral);
      const bool unseen = forward < 0.0f || fabsf(atan2f(lateral, forward)) * RAD_TO_DEG > LOOK_HALF_DEG;
      if (unseen && forward >= -(SENSOR_AHEAD_OF_CENTRE_CM + REAR_OF_CENTRE_CM)) map_[n++] = map_[i];
    }
    for (unsigned i = 0; i < seatCount_; ++i) addMapPoint(frame, seats_[i], &n);
    for (unsigned p = 0; p < 2; ++p)
      for (unsigned i = 0; i < count[p]; ++i) addMapPoint(frame, pass_[p][i], &n);
    mapCount_ = n;
  }

  // Near the path only; one point per few centimetres; when full, those nearest the
  // path's middle are kept.
  void addMapPoint(const Frame& frame, const MapPoint& point, unsigned* n) {
    static constexpr float MERGE_CM = 4.0f;
    float forward, lateral;
    frame.fromFloor(point, &forward, &lateral);
    if (forward > 130.0f || fabsf(lateral) > MAP_HALF_WIDTH_CM) return;
    unsigned widest = 0;
    float widestCm = -1.0f;
    for (unsigned i = 0; i < *n; ++i) {
      if (hypotf(point.xCm - map_[i].xCm, point.yCm - map_[i].yCm) <= MERGE_CM) {
        map_[i].post |= point.post;
        return;
      }
      float f, l;
      frame.fromFloor(map_[i], &f, &l);
      if (fabsf(l) > widestCm) {
        widestCm = fabsf(l);
        widest = i;
      }
    }
    if (*n < MAP_POINTS) map_[(*n)++] = point;
    else if (fabsf(lateral) < widestCm) map_[widest] = point;
  }

  // Where sector i's return meets the corridor its shape is judged by, and the
  // stopping distance that applies to it.
  float stopAheadCm(unsigned i, uint32_t now, const Path& path, float* stopCm, Shape* kind) const {
    const Sector& sector = sectors_[i];
    *stopCm = FRONT_RANGE_STOP_DISTANCE_CM;
    float edgeDeg = sector.angle;
    *kind = shape(i, now, path, &edgeDeg);
    // A thin hold stays one while this bearing is held, even if the neighbouring
    // readings can no longer establish its width.
    if (*kind == Shape::OTHER && sector.blocked && sector.hitShape == Shape::THIN) *kind = Shape::THIN;
    switch (*kind) {
      case Shape::WALL:  // its depth: the field of view bows a flat wall nearer at the sides
        *stopCm = VERY_CLOSE_DISTANCE_CM;
        return nearestRangeCm(sector.mm) * cosf(sector.angle * DEG_TO_RAD);
      case Shape::THIN:
        if (sector.explained) return sector.thinAheadCm;
        // Judged at its run's edge: the full window takes a foot in up to its half-width either way,
        // so each shot alone puts it that much nearer the path (2026-12-05: feet 35 cm beside the
        // body held GARBY). Alone it holds in the body's corridor only: a person or a chair standing
        // beside the path is not in the way (owner, 2026-12-24). Thin returns on both sides could
        // carry a seat across the path and keep the overhang, after a clear look too.
        return pathDistanceCm(edgeDeg, sector.mm, CORRIDOR_HALF_WIDTH_CM +
                              (thinOnBothSides(now, path) ? THIN_OVERHANG_CM : 0.0f), 0.0f);
      default:
        return bodyAheadCm(i, path);
    }
  }

  // Where a sector's return meets the body's corridor. Within LOOKED_CLEAR_CM of a clear look, one
  // the look's map does not account for is taken at its shot's bearing, without the PATH_HALF_DEG
  // allowance: the look found the corridor clear, and the wide window that reached it sees beside
  // the path (owner, 2026-12-05 evening: a trash bin beside the hallway stopped GARBY "time to
  // time"; after each clear look the allowance put the bin in the corridor again, 17:37:19-17:37:24).
  float bodyAheadCm(unsigned i, const Path& path) const {
    const Sector& sector = sectors_[i];
    if (sector.explained || path.position >= lookedClearUntil_) return sector.aheadCm;
    return pathDistanceCm(sector.angle, sector.mm, CORRIDOR_HALF_WIDTH_CM, 0.0f);
  }

  // Thin-band returns on both sides could carry a seat across the path and keep the overhang.
  bool thinOnBothSides(uint32_t now, const Path& path) const {
    bool side[2] = {false, false};
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      const Sector& sector = sectors_[i];
      if (sector.explained || reading(i, now, CRUISE_FRESH_MS) <= 0) continue;
      if (sector.thinAheadCm - path.travelSince(sector.position) <= path.reach(FRONT_RANGE_CLEAR_DISTANCE_CM))
        side[sector.angle > 0.0f ? 1 : 0] = true;
    }
    return side[0] && side[1];
  }

  // Sector j's return seen from where GARBY stood, and how it pointed, for sector `from`'s: a
  // still point, moved by the wheel travel and the turn between the two shots. No target stays
  // INFINITY, its bearing taken at `noneCm`, the distance it is compared at.
  float seenFromCm(unsigned j, unsigned from, float stepsPerCm, float noneCm, float* deg) const {
    const Sector& shot = sectors_[j];
    const float turn = (shot.headingDeg - sectors_[from].headingDeg) * DEG_TO_RAD;
    const float travel = (float)(shot.position - sectors_[from].position) / stepsPerCm;
    const float cm = shot.mm > 0 ? nearestRangeCm(shot.mm) : noneCm, a = shot.angle * DEG_TO_RAD + turn;
    const float x = travel * cosf(0.5f * turn) + cm * cosf(a), y = travel * sinf(0.5f * turn) + cm * sinf(a);
    *deg = atan2f(y, x) * RAD_TO_DEG;
    return shot.mm > 0 ? hypotf(x, y) : INFINITY;
  }

  // One still surface across the whole cruise sweep, by forward distance.
  bool wallAhead(uint32_t now) const {
    for (unsigned i = CRUISE_FIRST; i <= CRUISE_LAST; ++i) {
      if (reading(i, now, CRUISE_FRESH_MS) <= 0 || !sectors_[i].still) return false;
      if (i > CRUISE_FIRST && !sameDepth(i - 1, i)) return false;
    }
    return true;
  }

  bool sameDepth(unsigned a, unsigned b) const {
    const int16_t nearer = min(sectors_[a].mm, sectors_[b].mm);
    return fabsf(sectors_[a].worldCm - sectors_[b].worldCm) <=
           fmaxf(STILL_CM, SURFACE_STEP_FRACTION * nearestRangeCm(nearer));
  }

  static void latchHit(Sector& sector, float aheadCm, Shape shape) {
    sector.blocked = true;
    sector.hitAheadCm = aheadCm;
    sector.hitPosition = sector.position;
    sector.hitDeg = sector.angle;
    sector.hitMm = sector.mm;
    sector.hitShape = shape;
    sector.clearCount = 0;
  }

  // Every pass has a shot this near any bearing: they are 5 degrees apart.
  static bool looksAt(float angle, const Sector& hit) { return hit.blocked && fabsf(angle - hit.hitDeg) <= 3.0f; }

  // A latched hit that holds motion now. A newer stopping point may place it beyond
  // the turn; it takes current evidence at that bearing to use the shorter envelope.
  bool held(unsigned i, uint32_t now, const Path& path) const {
    const Sector& sector = sectors_[i];
    return sector.blocked && (path.horizonCm < 0.0f || reading(i, now, CRUISE_FRESH_MS) < 0 ||
                              sector.hitAheadCm - path.travelSince(sector.hitPosition) <= path.horizonCm);
  }

  static float nearestRangeCm(int16_t mm) { return fmaxf(0.0f, mm * 0.1f - 2.0f); }
  static float nearAngle(float angle, float halfDeg = PATH_HALF_DEG) {
    return fmaxf(0.0f, fabsf(angle) - halfDeg) * DEG_TO_RAD;
  }
  static float farAngle(float angle, float halfAngle) { return (fabsf(angle) + halfAngle) * DEG_TO_RAD; }

  Sector sectors_[SECTOR_COUNT];
  static constexpr unsigned SEATS = 8;
  MapPoint map_[MAP_POINTS];
  unsigned mapCount_ = 0;
  bool mappedHeld_ = false;  // a mapped point is holding: release beyond the clear distance
  bool heldByFull_ = false;  // the last look blocked, by what only the full window saw
  int32_t lookedClearUntil_ = INT32_MIN;  // wheel position: a clear look lifts the overhang before it
  int32_t nudgeUntil_[2] = {INT32_MIN, INT32_MIN};  // wheel position, right and left
  int16_t look_[2][LOOK_BINS];
  MapPoint pass_[2][LOOK_BINS];
  unsigned passCount_[2] = {0, 0};
  MapPoint seats_[SEATS];
  unsigned seatCount_ = 0;
};

// How far the servo trails its sweep command, learned from the sweep itself (owner, 2026-12-24:
// "sweeping and reading ... were not accurate"). Nobody has measured it: SERVO_LAG_MS is an
// estimate, and each 10 ms it is off puts a thing 2.5 degrees to one side in one pass and to the
// other in the next. Standing still, two opposite passes see the same scene, so the shift that
// lines them up is twice the error.
// shortcut: kept in RAM, so a power-on starts from SERVO_LAG_MS again; put the logged [TOF LAG ..] there once it is known.
class SweepLag {
 public:
  static constexpr float MAX_MS = 80.0f;

  float ms() const { return ms_; }

  // A new sweep: its passes do not compare with the ones before.
  void restart() { direction_ = passes_ = 0; }

  // One shot of a moving sweep, at the bearing the present lag gives it, and where GARBY stands.
  // True when the turn just made corrected the lag.
  bool shot(int direction, int bearingDeg, int16_t mm, int32_t position, float headingDeg, float degPerMs) {
    bool learned = false;
    const unsigned pass = direction > 0 ? 1 : 0;
    if (direction != direction_) {  // turned at an end: a pass is over
      learned = passes_ >= 2 && stood(0, position, headingDeg) && stood(1, position, headingDeg) && learn(degPerMs);
      passes_ = learned || passes_ == 0 ? 1 : 2;  // passes read with the old lag do not count again
      direction_ = direction;
      position_[pass] = position;
      headingDeg_[pass] = headingDeg;
      for (uint8_t& cm : cm_[pass]) cm = NONE;
      skip_ = TURN_SHOTS;
      lastBin_ = -1;
    }
    if (skip_) {  // the servo is still turning round
      --skip_;
      return learned;
    }
    const int bin = bearingDeg + HALF_DEG;
    if (mm < 0 || bin < 0 || bin >= BINS) {
      lastBin_ = -1;
      return learned;
    }
    const uint8_t cm = mm == 0 || mm > FAR_CM * 10 ? FAR_CM : (uint8_t)(mm / 10);
    const int step = bin > lastBin_ ? 1 : -1, gap = abs(bin - lastBin_);
    if (lastBin_ >= 0 && gap <= MAX_GAP_DEG) {  // a straight line between neighbouring shots
      // Rounded: cut off, a gentle slope would lie later in either direction, which reads as lag.
      for (int i = 1; i < gap; ++i) cm_[pass][lastBin_ + step * i] = (uint8_t)lroundf(lastCm_ + (float)(cm - lastCm_) * i / gap);
    }
    cm_[pass][bin] = cm;
    lastBin_ = bin;
    lastCm_ = cm;
    return learned;
  }

 private:
  static constexpr int HALF_DEG = 75, BINS = 2 * HALF_DEG + 1;
  static constexpr uint8_t NONE = 255, FAR_CM = 140, TURN_SHOTS = 2;
  static constexpr int MAX_GAP_DEG = 12;
  static constexpr int MAX_SHIFT_DEG = 30, DISTINCT_DEG = 5, MIN_OVERLAP_DEG = 40;
  static constexpr float DIFFERENCE_CAP_CM = 40.0f;  // the edge of a thing against open space
  static constexpr float MATCH_CM = 4.0f, DISTINCT_CM_DEG = 50.0f;

  bool stood(unsigned pass, int32_t position, float headingDeg) const {
    return position == position_[pass] && fabsf(headingDeg - headingDeg_[pass]) < 0.5f;
  }

  // Sum of the passes' differences with the leftward one read `shift` degrees farther left, over
  // the bearings that pair up at `also` too: dropping a wall off the end must not look like a match.
  float mismatch(int shift, int also, int* bearings) const {
    float sum = 0.0f;
    *bearings = 0;
    for (int i = 0; i < BINS; ++i) {
      const int j = i + shift, k = i + also;
      if (min(j, k) < 0 || max(j, k) >= BINS || cm_[1][j] == NONE || cm_[1][k] == NONE || cm_[0][i] == NONE) continue;
      sum += fminf(DIFFERENCE_CAP_CM, fabsf((float)cm_[1][j] - (float)cm_[0][i]));
      ++*bearings;
    }
    return sum;
  }

  bool learn(float degPerMs) {
    int at = 0, n = 0;
    float best = INFINITY;
    for (int shift = -MAX_SHIFT_DEG; shift <= MAX_SHIFT_DEG; ++shift) {
      const float sum = mismatch(shift, shift, &n);
      if (n >= MIN_OVERLAP_DEG && sum / n < best) {
        best = sum / n;
        at = shift;
      }
    }
    if (best > MATCH_CM) return false;  // the scene changed between the passes
    for (int side = -DISTINCT_DEG; side <= DISTINCT_DEG; side += 2 * DISTINCT_DEG) {
      // Looking the same a few degrees over, the scene says nothing.
      const float here = mismatch(at, at + side, &n);
      if (mismatch(at + side, at, &n) < 1.5f * here + DISTINCT_CM_DEG) return false;
    }
    if (count_ < 3) ++count_;  // the first match counts in full, later ones smooth it
    ms_ = constrain(ms_ + (float)at / (2.0f * degPerMs) / (float)count_, 0.0f, MAX_MS);
    return true;
  }

  float ms_ = (float)SERVO_LAG_MS;
  uint8_t cm_[2][BINS];  // by direction: right, left
  int32_t position_[2];
  float headingDeg_[2];
  int direction_ = 0, lastBin_ = -1;
  uint8_t passes_ = 0, skip_ = 0, lastCm_ = 0, count_ = 0;
};
