#pragma once

#include "Arduino.h"
#include <functional>

// Timed (back-to-back) ranging and regions for the executor's nonblocking loop.
class VL53L1X {
 public:
  enum DistanceMode { Short, Long };
  // The values and names of Pololu VL53L1X 1.3.1 (VL53L1X.h, enum RangeStatus).
  enum RangeStatus : uint8_t { RangeValid = 0, SigmaFail = 1, SignalFail = 2, RangeValidMinRangeClipped = 3,
                               OutOfBoundsFail = 4, HardwareFail = 5, RangeValidNoWrapCheckFail = 6,
                               WrapTargetFail = 7, XtalkSignalFail = 9, SynchronizationInt = 10,
                               MinRangeFail = 13, None = 255 };
  enum regAddr : uint16_t { RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS = 0x0066 };
  // A scene sets the light of its return; the driver calls less than the chip's limit SignalFail.
  struct RangingData {
    RangeStatus range_status = SignalFail;
    float peak_signal_count_rate_MCPS = 10.0f, ambient_count_rate_MCPS = 0.2f;
  } ranging_data;
  float minSignalMcps = 1.5f;
  void writeReg16Bit(uint16_t reg, uint16_t value) {
    if (reg == RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS) minSignalMcps = value / 128.0f;
  }
  uint8_t last_status = 0, roiWidth = 16, roiHeight = 16;
  uint16_t distanceMm = 0;
  uint32_t budgetMs = 50, periodMs = 0, startedAt = 0;
  DistanceMode distanceMode = Long;
  bool ranging = false;
  bool resultReady = true;
  unsigned starts = 0, results = 0;
  std::function<void()> beforeRead;  // a test's scene sets distanceMm and the status here

  bool init() { return true; }
  void setTimeout(uint16_t) {}
  bool setDistanceMode(DistanceMode mode) { distanceMode = mode; return true; }
  bool setMeasurementTimingBudget(uint32_t budgetUs) {
    budgetMs = budgetUs / 1000;
    return true;
  }
  void setROISize(uint8_t width, uint8_t height) { roiWidth = width; roiHeight = height; }
  void startContinuous(uint32_t period) { ranging = true; periodMs = period; startedAt = millis(); ++starts; }
  void stopContinuous() { ranging = false; }
  bool timeoutOccurred() const { return false; }
  // Shots run back to back on the sensor's own clock; each is ready one cycle after it began.
  bool dataReady() const { return ranging && resultReady && millis() - startedAt >= cycleMs(); }
  uint16_t read(bool) {
    const uint32_t now = millis();
    startedAt = now - (now - startedAt) % cycleMs();  // the shot now in progress
    ++results;
    if (beforeRead) beforeRead();
    if (ranging_data.range_status == RangeValid && ranging_data.peak_signal_count_rate_MCPS < minSignalMcps)
      ranging_data.range_status = SignalFail;
    return distanceMm;
  }

 private:
  uint32_t cycleMs() const { return budgetMs > periodMs ? budgetMs : periodMs; }
};
