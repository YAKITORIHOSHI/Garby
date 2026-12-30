#pragma once
// The executor's front sensor in host tests (2026-12-02). TOF-20261130 replaced the
// ultrasonic sonar these tests were written for with a VL53L1X on the same servo.
// Include after the executor sketch. stubs/VL53L1X.h ranges back to back, one
// result every `budgetMs` (TOFSWEEP-20261203).

// Every result the stub returns from now on reads `cm` (0 or less: no target), with this much light.
static void tofReads(float cm, float signalMcps = 10.0f) {
  tof.resultReady = true;
  tof.ranging_data.peak_signal_count_rate_MCPS = signalMcps;
  tof.ranging_data.range_status = cm > 0.0f ? VL53L1X::RangeValid : VL53L1X::SignalFail;
  tof.distanceMm = cm > 0.0f ? (uint16_t)lroundf(cm * 10.0f) : 0;
}

// How far the simulated servo really trails its command: SERVO_LAG_MS is only an estimate.
static uint32_t servoTrueLagMs = SERVO_LAG_MS;

// Where the servo physically pointed in the middle of the result being read, on the
// sensor's own clock (the stub's cycle; not the executor's poll): the command written
// servoTrueLagMs before that, from the servo's own write history.
static int tofBearing() {
  return servo.angleAt(tof.startedAt - TOF_BUDGET_MS / 2 - servoTrueLagMs) - DEFAULT_VIEW;
}

// Each result reads scene(bearing) centimetres (0 or less: no target).
template <class Scene> static void tofScene(Scene scene) {
  tof.beforeRead = [scene]() { tofReads(scene(tofBearing())); };
}

// One forward reading in centimetres, as the ultrasonic recordFrontSample(cm, echo) was.
static void frontCm(float cm, bool echo = true) {
  recordFrontSample(echo && cm < 999.0f ? (int16_t)lroundf(cm * 10.0f) : 0);
}

// No evidence and no scene, with the sensor ready: a fresh power-on.
static void resetTofFixture() {
  resetFrontRangeEvidence(false);
  sweepLag = SweepLag();
  tofSettling = false;  // fixtures rewind the clock; a power-on has no servo move pending
  tof.beforeRead = nullptr;
  if (!tofInitialized) initializeTof();
  tofReads(0.0f);
}
