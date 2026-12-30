// The real HeadingControl UART consumer. Wall geometry never supplies GO or
// steering permission; these checks concern only the requested centring angle.
#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.h"

static int failures = 0;
static void check(bool ok, const char* text) {
  std::printf("%s %s\n", ok ? "PASS" : "FAIL", text);
  if (!ok) ++failures;
}
struct Fusion {
  HeadingControl h;
  FastAccelStepper a, b;
  uint32_t sequence = 0, acquisition = 0;
  Fusion() {
    fakeNow = 5000;
    h.attach(&a, &b);
    tick(400);
    h.beginRoute(fakeNow);
    h.beginStraight(fakeNow, true);
    h.confirmTurnSides();
  }
  void line(const char* payload) {
    uint8_t sum = 0;
    for (const char* p = payload; *p; ++p) sum ^= (uint8_t)*p;
    char text[100];
    std::snprintf(text, sizeof(text), "%s*%02X", payload, (unsigned)sum);
    h.handleLine(text, fakeNow);
  }
  void tick(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 20) {
      fakeNow += 20;
      char payload[80];
      std::snprintf(payload, sizeof(payload), "M,%lu,0,0,1,3", (unsigned long)++sequence);
      line(payload);
      h.serviceCruise(fakeNow, 6160, 6160, 100000, 4800, 0.0f, HeadingControl::ALLOW_LEFT | HeadingControl::ALLOW_RIGHT);
    }
  }
  void wall(float left, float right, unsigned flags = 7, bool fresh = true) {
    char payload[80];
    std::snprintf(payload, sizeof(payload), "W,%lu,0,%u,%ld,%ld,0",
                  (unsigned long)(fresh ? ++acquisition : acquisition), flags,
                  std::lround(left * 10), std::lround(right * 10));
    line(payload);
  }
  void scans(float left, float right, int n, unsigned flags = 7) {
    for (int i = 0; i < n; ++i) { wall(left, right, flags); tick(180); }
  }
};

int main() {
  for (int side : {-1, 1}) {
    Fusion near;
    near.scans(95 - side * 35, 95 + side * 35, 12);
    check(std::fabs(near.h.centerTargetDeg()) > 10 &&
          near.h.centerTargetDeg() * side < 0 &&
          std::fabs(near.h.centerTargetDeg()) <= 15.01f,
          "confirmed near-wall evidence requests a stronger bounded nudge away from either wall");
    Fusion moderate;
    moderate.scans(95 - side * 15, 95 + side * 15, 12);
    check(std::fabs(moderate.h.centerTargetDeg()) > 5 &&
          std::fabs(moderate.h.centerTargetDeg()) < std::fabs(near.h.centerTargetDeg()),
          "nudge strength grows with the measured offset instead of always requesting the maximum");
  }
  Fusion quiet;
  quiet.scans(93.5f, 96.5f, 12);
  check(quiet.h.centerTargetDeg() == 0,
        "the original 2 cm centring deadband remains quiet");

  Fusion agreement;
  agreement.scans(60, 130, 5);
  check(agreement.h.centerBoundDeg() > 5,
        "three independent agreeing scans unlock stronger centring");
  agreement.wall(95, 95);  // same width, impossible instantaneous lateral jump
  check(agreement.h.centerBoundDeg() == 5,
        "a rejected lateral scan withdraws stronger centring until new consecutive agreement");
  agreement.scans(60, 130, 2);
  check(agreement.h.centerBoundDeg() == 5,
        "two scans after a rejected lateral do not restore stronger centring");
  agreement.wall(60, 130, 7, false);
  check(agreement.h.centerBoundDeg() == 5,
        "a repeated acquisition cannot stand in for the third agreeing scan");
  agreement.wall(60, 130);
  check(agreement.h.centerBoundDeg() > 5,
        "a third independent agreeing scan restores the graduated bound");
  agreement.wall(0, 0, 4);
  check(agreement.h.centerBoundDeg() == 5,
        "a heading-only scan cannot keep stronger lateral centring permission");

  Fusion reseed;
  reseed.scans(95, 95, 5);
  reseed.scans(60, 130, 4);
  check(std::fabs(reseed.h.lateralCm() - 35) < 0.1 && reseed.h.centerBoundDeg() == 5,
        "a lateral reseed alone never immediately requests a stronger nudge");

  for (int side : {-1, 1}) {
    Fusion doorway;
    doorway.scans(95, 95, 5);
    doorway.scans(side > 0 ? 175 : 95, side > 0 ? 95 : 175, 12);
    check(std::fabs(doorway.h.lateralCm()) < 0.1 && doorway.h.centerTargetDeg() == 0,
          "one recessed wall cannot drag the measured centreline into a doorway");
    Fusion post;
    post.scans(95, 95, 5);
    post.scans(side > 0 ? 55 : 95, side > 0 ? 95 : 55, 12);
    check(std::fabs(post.h.lateralCm()) < 0.1 && post.h.centerTargetDeg() == 0,
          "one projecting wall fixture uses the other wall rather than steering into it");
  }
  Fusion single;
  single.scans(95, 95, 5);
  single.scans(60, 0, 8, 5);
  check(single.h.lateralCm() > 30 && single.h.centerTargetDeg() < -5,
        "one real wall and the learned hallway width still recover a lateral offset");
  return failures ? 1 : 0;
}
