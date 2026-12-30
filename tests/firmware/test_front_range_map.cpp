#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"
#include "tof_fixture.h"

static void check(bool passed, const char* message) {
  if (!passed) { std::fprintf(stderr, "FAIL %s\n", message); std::exit(1); }
  std::printf("PASS %s\n", message);
}

int main() {
  fakeNow = 1000;
  bridgeLinkUp = true;
  garbyState = GarbyState::IDLE;
  initFrontRange();
  check(tof.roiWidth == 16 && tof.distanceMode == VL53L1X::Short && tof.budgetMs == 20 &&
        servo.angle == DEFAULT_VIEW, "ordinary idle uses 20 ms full-field short ranging and looks forward");

  const uint32_t evidence = frontRangeEvidenceSequence;
  const uint32_t bridgeRx = lastBridgeRxMs;
  const char* lease = "[TM:0123abcd]";
  tof.distanceMm = 727;
  tof.ranging_data.range_status = VL53L1X::RangeValid;
  // The sweep runs only while the emergency stop holds GARBY (owner, 2026-12-03:
  // "Release stop means garby were ready to run").
  processESPMessage(lease);
  serviceFrontRange();
  check(!tofMapId[0] && servo.angle == DEFAULT_VIEW && ESP_Serial.tx.empty(),
        "released, GARBY is ready to run and a keep cannot start the sweep");
  latchOperatorEmergency();
  serviceOperatorStop();
  ESP_Serial.tx.clear();
  processESPMessage(lease);
  serviceFrontRange();
  check(tof.roiWidth == FrontRangeSweep::LOOK_WINDOW && tof.roiHeight == FrontRangeSweep::LOOK_WINDOW &&
        tof.distanceMode == VL53L1X::Short && tof.budgetMs == 20 && ESP_Serial.tx == "[TOF MAP:START]\n",
        "sweep configures the look's narrow window and the 20 ms short-mode budget before sampling");

  // Each result reads 500 mm plus the servo angle it was physically taken at.
  tofScene([](int bearing) { return (500 + DEFAULT_VIEW + bearing) / 10.0f; });
  const uint32_t started = fakeNow;
  uint32_t leftAt = 0, rightAt = 0, lastWriteAt = fakeNow, longestPause = 0;
  int lastAngle = servo.angle, biggestStep = 0;
  while (fakeNow - started < 3000) {
    ++fakeNow;
    if ((fakeNow - started) % 500 == 0) processESPMessage(lease);
    serviceFrontRange();
    if (servo.angle != lastAngle) {
      biggestStep = std::max(biggestStep, abs(servo.angle - lastAngle));
      if (servo.angle > DEFAULT_VIEW - 60 && servo.angle < DEFAULT_VIEW + 60)
        longestPause = std::max(longestPause, fakeNow - lastWriteAt);
      lastAngle = servo.angle;
      lastWriteAt = fakeNow;
    }
    if (!leftAt && ESP_Serial.tx.find(":g:") != std::string::npos) leftAt = fakeNow;
    if (leftAt && !rightAt && ESP_Serial.tx.find(":0:", ESP_Serial.tx.find(":g:")) != std::string::npos) rightAt = fakeNow;
  }
  check(biggestStep == 1 && longestPause <= 5,
        "the servo moves one degree at a time without stopping, written as map(position, 0, 1023, 0, 180)");
  check(leftAt && rightAt > leftAt && rightAt - leftAt <= 600,
        "a 128-degree pass takes about half a second while the sensor ranges back to back");
  unsigned bins = 0, results = 0;
  bool binsMatch = true;
  constexpr char expectedBins[] = "0h1i2j3k4l5m6n7o8p9qarbsctduevfwg";
  for (int i = 0; i < 33; ++i) {
    const std::string tag = std::string("[TR:0123abcd:") + expectedBins[i] + ":";
    bins += ESP_Serial.tx.find(tag) != std::string::npos;
    for (size_t at = ESP_Serial.tx.find(tag); at != std::string::npos; at = ESP_Serial.tx.find(tag, at + 1)) {
      const int angle = std::atoi(ESP_Serial.tx.c_str() + at + tag.size()) - 500;
      // Half a bin, plus a degree: the read lands up to 2 ms after the shot ends.
      binsMatch = binsMatch && std::abs(angle - (DEFAULT_VIEW - 64 + i * 4)) <= 3;
      ++results;
    }
  }
  check(bins == 33 && results >= 140, "every 4-degree bin is reported within three seconds, about 50 results a second");
  check(binsMatch, "each result is reported in the bin of the bearing the servo had in the middle of its shot, on the sensor's clock");
  check(frontRangeEvidenceSequence == evidence && !latestFrontSampleValid &&
        lastBridgeRxMs == bridgeRx && shouldStop && !pathCommandSeen && operatorEmergencyLatched,
        "sweep traffic cannot refresh range gates, bridge readiness or GO, nor release the stop");

  ESP_Serial.tx.clear();
  const uint32_t lastRenewal = tofMapLeaseAtMs;
  processESPMessage("[TM:0123abcX]");
  check(tofMapLeaseAtMs == lastRenewal, "a malformed session cannot extend the lease");
  tof.beforeRead = nullptr;
  tof.ranging_data.range_status = VL53L1X::RangeValidMinRangeClipped;
  for (int i = 0; i < 25; ++i) { fakeNow += 5; serviceFrontRange(); }
  check(ESP_Serial.tx.find(":-1]\n") != std::string::npos, "a clipped range supplies no invented endpoint");
  tof.ranging_data.range_status = VL53L1X::SignalFail;
  for (int i = 0; i < 25; ++i) { fakeNow += 5; serviceFrontRange(); }
  check(ESP_Serial.tx.find(":0]\n") != std::string::npos, "a no-return shot is distinguishable from unknown");

  ESP_Serial.tx.clear();
  fakeNow = lastRenewal + TOF_MAP_LEASE_MS;
  serviceFrontRange();
  check(!tofMapId[0] && tof.roiWidth == 16 && tof.distanceMode == VL53L1X::Short &&
        tof.budgetMs == 20 && servo.angle == DEFAULT_VIEW && ESP_Serial.tx == "[TOF MAP:EXPIRED]\n",
        "lease expiry discards any in-flight diagnostic shot and parks the servo");

  processESPMessage(lease);
  serviceFrontRange();
  garbyState = GarbyState::TESTING;
  processESPMessage(lease);
  serviceFrontRange();
  check(!tofMapId[0] && tof.roiWidth == 16 && !latestFrontSampleValid,
        "starting a motion test restores the full receive window before normal evidence resumes");

  garbyState = GarbyState::IDLE;
  processESPMessage(lease);
  serviceFrontRange();
  processESPMessage("[BLE CONNECTION ESTABLISHED]");
  serviceFrontRange();
  check(!tofMapId[0] && tof.roiWidth == 16, "a new BLE session invalidates the sweep");
  processESPMessage(lease);
  serviceFrontRange();
  operatorEmergencyLatched = false;  // as a confirmed RELEASE leaves it
  serviceFrontRange();
  processESPMessage(lease);
  serviceFrontRange();
  check(!tofMapId[0] && tof.roiWidth == 16 && servo.angle == DEFAULT_VIEW,
        "release ends the sweep and subsequent keeps cannot move the servo");

  latchOperatorEmergency();
  serviceOperatorStop();
  processESPMessage(lease);
  for (int i = 0; i < 100 && (servo.angle == DEFAULT_VIEW || !tofRanging); ++i) {
    fakeNow += 5;
    serviceFrontRange();
  }
  check(servo.angle != DEFAULT_VIEW && tofRanging, "the sensor ranges while the servo is off to one side");
  tof.resultReady = false;
  ESP_Serial.tx.clear();
  fakeNow += TOF_RESULT_TIMEOUT_MS;
  serviceFrontRange();
  check(!tofInitialized && !tofMapId[0] && servo.angle == DEFAULT_VIEW &&
        ESP_Serial.tx == "[TOF MAP:STOP]\n[TOF LOST:TIMEOUT]\n",
        "a ranging timeout parks the servo immediately and publishes no bearing");
  processESPMessage(lease);
  serviceFrontRange();
  check(!tofMapId[0] && servo.angle == DEFAULT_VIEW && !latestFrontSampleValid,
        "a keep cannot put a timed-out sensor back into sweep mode during the retry interval");
}
