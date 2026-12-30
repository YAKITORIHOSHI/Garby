// Bin thresholds (owner, 2026-11-25): "I don't hear a buzzer sound when a certain threshold of
// load cell, gas, or bin level has reached", and the automatic run that "should bypass release
// stop and all and run all by itself". The real buzzer task is run and its GPIO is watched, so
// these checks fail on a firmware that never drives the pin.
#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"

static FastAccelStepper leftWheel, rightWheel;
static unsigned failures = 0;
static void check(bool ok, const char* label) {
  if (!ok) { std::printf("FAIL %s\n", label); ++failures; } else std::printf("PASS %s\n", label);
}

static uint32_t mpuSequence = 0;
static bool mpuStreaming = true;
static void mpuLine(uint32_t at) {
  char payload[64];
  std::snprintf(payload, sizeof(payload), "M,%lu,0,0,1,3", (unsigned long)++mpuSequence);
  uint8_t x = 0;
  for (const char* c = payload; *c; ++c) x ^= (uint8_t)*c;
  char line[72];
  std::snprintf(line, sizeof(line), "%s*%02X", payload, (unsigned)x);
  heading.handleLine(line, at);
}
static void primeMpu() { for (int k = 12; k >= 0; --k) mpuLine(fakeNow - (uint32_t)k * 20U); }

// What the world does: the weight on the cell (NAN: none reported), the Pi's frame ("": no Pi).
struct World {
  float weight = NAN;
  std::string frame;
  bool link = true;
} world;

static void resetFixture() {
  tickHook = nullptr; backgroundHook = nullptr; pinWriteHook = nullptr; mpuStreaming = true;
  world = World();
  heading = HeadingControl();
  // Start well past every "since 0" timer, as a robot that has been on for a while.
  fakeNow = 1000000;
  loadSampleValid = false; loadReadSeen = false;
  loadDetailDue = true;
  weightAlert = binAlert = gasAlert = ThresholdAlert{false, false, 0, 0};
  piSensors = {};
  reportedThresholds = 0; reportedAutoWait = ""; autoWaitReportedMs = 0; lastBuzzerAlarmMs = 0; thresholdsOverMs = 0;
  autoStartPending = autoStartWarned = automaticHeldUntilClear = false;
  autoStartSinceMs = autoStartOkMs = autoStartWarnedMs = 0;
  buzzerPendingAlert = BuzzerAlert::NONE; buzzerPattern = BuzzerPattern::OFF;
  operatorStopMarker = 0;
  operatorEmergencyLatched = operatorManualStartRequired = false;
  operatorRebootScheduled = false; operatorSonarEnabled = true;
  operatorLastId = operatorLastAction = operatorLastFailure = ""; operatorLastAccepted = false;
  leftWheel = FastAccelStepper(); rightWheel = FastAccelStepper();
  leftWheel.lastUpdate = rightWheel.lastUpdate = fakeNow;
  stepper1 = &leftWheel; stepper2 = &rightWheel;
  fullReset();
  startRequestId = ""; lastStartRequestNumber = 0; startAccepted = false; startFailure = "";
  developerLastNumber = 0; developerId = developerPacket = "";
  manualStartLinkReady = false; lastConnected = false; lastBridgeRxMs = 0; lastStopReason = "";
  garbyState = GarbyState::IDLE;
  uartRxBuffer = ""; ESP_Serial.rx.clear(); ESP_Serial.tx.clear();
  uartDiscardUntilNewline = uartCarriageReturnSeen = false;
  pinLevel[BUZZER_PIN] = LOW;
}

static void connectPi() {
  processESPMessage("[BLE CONNECTION ESTABLISHED]");
  processESPMessage("GO"); fakeNow += 100; processESPMessage("GO");
  primeMpu();
  ESP_Serial.tx.clear();
}

static uint32_t lastMpu = 0, lastFrame = 0, lastWeight = 0;
static void worldTick() {
  if (mpuStreaming && fakeNow - lastMpu >= 20) { lastMpu = fakeNow; mpuLine(fakeNow); }
  if (!std::isnan(world.weight) && fakeNow - lastWeight >= 100) { lastWeight = fakeNow; recordLoadCellSample(world.weight); }
  if (world.link) {
    if (manualStartLinkReady) noteBridgeRx();
    if (!world.frame.empty() && fakeNow - lastFrame >= 1000) {
      lastFrame = fakeNow;
      ESP_Serial.rx += world.frame + "\n";
    }
  }
}

// One idle-loop pass of the controller, or only its UART service while a route state is set
// (the route itself is not driven here: these checks are about the alarm and its start).
static void controllerTick() {
  if (garbyState == GarbyState::IDLE) {
    pollESP();
    if (!serviceOperatorStop()) serviceAutomaticDisposal();
  } else {
    pollESP();
  }
}

// Run the real buzzer task for `ms` and return what the pin did.
struct Heard { int highMs = 0; int beeps = 0; uint32_t firstMs = 0; uint32_t runningAtMs = 0; };
struct Enough {};
static Heard listen(uint32_t ms, std::function<void(uint32_t)> each = nullptr) {
  Heard heard;
  bool inside = false, high = false;
  const uint32_t started = fakeNow;
  tickHook = [&]() {
    if (inside) return;
    inside = true;
    worldTick();
    if (each) each(fakeNow - started);
    controllerTick();
    if (garbyState == GarbyState::RUNNING && !heard.runningAtMs) heard.runningAtMs = fakeNow - started;
    const bool now = pinLevel[BUZZER_PIN] == HIGH;
    if (now) heard.highMs += 10;
    if (now && !high) { ++heard.beeps; if (heard.beeps == 1) heard.firstMs = fakeNow - started; }
    high = now;
    inside = false;
    if (fakeNow - started >= ms) throw Enough{};
  };
  try { buzzerTaskLoop(nullptr); } catch (const Enough&) {}
  tickHook = nullptr;
  return heard;
}
// The same without the buzzer task.
static void run(uint32_t ms) {
  const uint32_t started = fakeNow;
  while (fakeNow - started < ms) { fakeNow += 10; worldTick(); controllerTick(); }
}
static bool sent(const char* text) { return ESP_Serial.tx.find(text) != std::string::npos; }
static size_t count(const char* text) {
  size_t n = 0, at = 0;
  while ((at = ESP_Serial.tx.find(text, at)) != std::string::npos) { ++n; at += std::strlen(text); }
  return n;
}
static bool wholeAlarm(const Heard& h) { return h.beeps == 10 && h.highMs >= 2400 && h.highMs <= 2700; }

static void checkWeightHasToStayHigh() {
  resetFixture(); connectPi();
  world.frame = "SENSOR:US=999|AUTO=1";
  world.weight = 4.00f;
  run(9900);
  check(garbyState == GarbyState::IDLE && !sent("[AUTO ALARM:WEIGHT]") && !sent("[AUTO START]"),
        "less than ten seconds of measured weight cannot qualify");
  run(250);
  check(garbyState == GarbyState::IDLE && sent("[AUTO ALARM:WEIGHT]") && sent("[AUTO START]"),
        "ten seconds of conversions qualify weight and begin the warning before dispatch");
  // The worker can record more than one conversion between foreground polls.
  recordLoadCellSample(3.9f);
  fakeNow += 100;
  recordLoadCellSample(4.0f);
  run(AUTO_START_WARNING_MS + 1000UL);
  check(garbyState == GarbyState::IDLE && !sent("[AUTO DISPOSAL:LOAD_CELL]"),
        "one intervening low conversion restarts qualification even within alarm hysteresis");
}

static void checkPiQualification() {
  resetFixture(); connectPi(); run(200);
  world.frame = "SENSOR:US=30.00|AUTO=1|GAS=1";
  Heard h = listen(15000);
  check(h.beeps == 0 && !autoStartPending && garbyState == GarbyState::IDLE,
        "an older Pi cannot qualify either remote sensor");
  world.frame = "SENSOR:US=30.00|AUTO=1|GAS=1|Q=00";
  h = listen(15000);
  check(h.beeps == 0 && !autoStartPending && garbyState == GarbyState::IDLE,
        "held full-bin and gas alarm flags alone cannot qualify either remote sensor");
  world.frame = "SENSOR:US=30.00|AUTO=1|GAS=1|Q=01";
  listen(1500);
  check(autoStartPending && sent("[AUTO ALARM:GAS]") && !sent("[AUTO ALARM:BIN]"),
        "only the qualified gas cause sounds the alarm and begins the warning");
  world.frame = "SENSOR:US=30.00|AUTO=1|GAS=1|Q=00";
  listen(AUTO_START_WARNING_MS + 1000);
  check(garbyState == GarbyState::IDLE && !autoStartPending && !sent("[AUTO DISPOSAL:"),
        "losing remote qualification cancels the run even when both legacy flags stay high");
}

static void checkTheAlarmSoundsInEveryState() {
  resetFixture();
  startBuzzer();
  Heard h = listen(1000);
  check(h.beeps == 2 && h.highMs >= 200 && h.highMs <= 280,
        "two short beeps at power-on prove the buzzer and its wire");

  resetFixture(); world.weight = 4.0f; world.link = false;
  h = listen(THRESHOLD_HOLD_MS + 6000);
  check(wholeAlarm(h) && h.firstMs >= THRESHOLD_HOLD_MS && h.firstMs <= THRESHOLD_HOLD_MS + 400,
        "ten seconds at 4.00 kg sounds the whole alarm with no Pi or Bluetooth");

  resetFixture(); connectPi(); processESPMessage("[OP:9:ESTOP]"); listen(250);
  world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=0"; ESP_Serial.tx.clear();
  h = listen(THRESHOLD_HOLD_MS + 6000);
  check(wholeAlarm(h) && operatorEmergencyLatched && garbyState == GarbyState::IDLE && !motorsRunning(),
        "the weight alarm sounds with the emergency stop on, and opens no gate");
  check(sent("[AUTO ALARM:WEIGHT]") && sent("[AUTO WAIT:EMERGENCY_STOP]"),
        "the Pi is told which threshold it is and that the emergency stop holds the run");

  resetFixture(); connectPi(); processESPMessage("[OP:9:ESTOP]"); run(200);
  world.frame = "SENSOR:US=38.00|AUTO=0|Q=10"; ESP_Serial.tx.clear();
  h = listen(6000);
  check(wholeAlarm(h) && sent("[AUTO ALARM:BIN]") && garbyState == GarbyState::IDLE,
        "a 38 cm bin level sounds the alarm with the emergency stop on (the Pi sends AUTO=0 then)");

  resetFixture(); connectPi(); world.frame = "SENSOR:US=999|AUTO=0|GAS=1|Q=01"; ESP_Serial.tx.clear();
  h = listen(6000);
  check(wholeAlarm(h) && sent("[AUTO ALARM:GAS]") && sent("[AUTO WAIT:NOT_OFFERED]") &&
        garbyState == GarbyState::IDLE,
        "gas sounds the alarm away from the Base, where no run is offered");

  resetFixture(); connectPi(); garbyState = GarbyState::RUNNING; outboundComplete = true;
  world.frame = "SENSOR:US=999|AUTO=0|GAS=1|Q=01";
  h = listen(6000);
  check(wholeAlarm(h) && garbyState == GarbyState::RUNNING, "parked at the collection area it sounds too");

  resetFixture(); connectPi(); garbyState = GarbyState::RUNNING;
  h = listen(6000);
  const int runningBeeps = h.beeps;
  resetFixture(); connectPi(); garbyState = GarbyState::RUNNING; world.frame = "SENSOR:US=999|AUTO=0|GAS=1|Q=01";
  h = listen(6000);
  check(runningBeeps >= 4 && runningBeeps <= 6 && h.highMs > 2500,
        "on the way the alarm sounds over the driving beep, which then goes on");

  for (float kg : {0.0f, 3.99f, -2.0f, 25.0f}) {
    resetFixture(); connectPi(); world.weight = kg;
    h = listen(THRESHOLD_HOLD_MS + 3000);
    check(h.beeps == 0 && !sent("[AUTO ALARM:WEIGHT]"), "empty, below 4 kg, negative or impossible weight is silent");
  }
  for (const char* frame : {"SENSOR:US=40.01|AUTO=1", "SENSOR:US=999|AUTO=1", "SENSOR:US=999|AUTO=0",
                            "SENSOR:US=0|AUTO=0|GAS=1", "SENSOR:US=39|AUTO=0|GAS=1|GAS=1", "SENSOR:US=39"}) {
    resetFixture(); connectPi(); world.frame = frame;
    h = listen(3000);
    check(h.beeps == 0, "a clear, unavailable or malformed Pi frame is silent");
  }
}

static void checkTheAlarmEndsAndRepeats() {
  resetFixture(); connectPi(); world.weight = 4.1f;
  Heard h = listen(THRESHOLD_HOLD_MS + 5000);
  check(wholeAlarm(h), "the alarm sounds once when the weight is reached");
  h = listen(60000);
  check(h.beeps == 9 && h.highMs >= 1200 && h.highMs <= 1500,
        "while it stays full and idle, three short beeps remind every 20 s");
  ESP_Serial.tx.clear();
  // Resting on the threshold: noise around 4.0 kg neither ends nor restarts the alarm.
  h = listen(15000, [](uint32_t ms) { world.weight = (ms / 100) % 2 ? 3.92f : 4.05f; });
  check(h.beeps <= 3 && !sent("[AUTO ALARM:"), "a weight resting on 4 kg does not switch the alarm on and off");
  world.weight = 3.9f;
  h = listen(15000);
  check(!sent("[AUTO ALARM:NONE]"), "between the release weight and the trigger the alarm stays on");
  world.weight = 1.0f; ESP_Serial.tx.clear();
  h = listen(2500);
  check(!sent("[AUTO ALARM:NONE]"), "a moment below the release weight does not end it");
  h = listen(60000);
  check(h.beeps <= 3 && sent("[AUTO ALARM:NONE]") && count("[AUTO ALARM:") == 1, "emptied, it ends and stays silent");
  world.weight = 4.1f; ESP_Serial.tx.clear();
  h = listen(THRESHOLD_HOLD_MS + 5000);
  check(wholeAlarm(h) && sent("[AUTO ALARM:WEIGHT]"), "filling it again sounds it again");

  // No reminders while GARBY drives or stands parked at the collection area.
  garbyState = GarbyState::RUNNING; outboundComplete = true;
  h = listen(45000);
  check(h.beeps == 0, "parked at the collection area there are no reminders");
  outboundComplete = false; garbyState = GarbyState::TESTING;
  h = listen(45000);
  check(h.beeps == 0, "a Developer test is not interrupted by reminders");

  // The Pi's evidence stops (Bluetooth down): neither full nor empty; it ends after a while.
  resetFixture(); connectPi(); world.frame = "SENSOR:US=30.00|AUTO=0|Q=10";
  listen(5000);
  world.link = false; ESP_Serial.tx.clear();
  h = listen(PI_SENSOR_MAX_AGE_MS + THRESHOLD_UNKNOWN_CLEAR_MS - 3000);
  check(!sent("[AUTO ALARM:NONE]"), "a short Bluetooth outage does not end the bin alarm");
  h = listen(8000);
  check(sent("[AUTO ALARM:NONE]"), "a long one does: the level is no longer known");
  world.link = true; ESP_Serial.tx.clear();
  h = listen(6000);
  check(wholeAlarm(h) && sent("[AUTO ALARM:BIN]"), "with the link back and the bin still full it sounds again");
  // A level sensor that stops reporting (999) is not an emptied bin.
  resetFixture(); connectPi(); world.frame = "SENSOR:US=30.00|AUTO=0|Q=10";
  listen(5000); world.frame = "SENSOR:US=999|AUTO=0"; ESP_Serial.tx.clear();
  h = listen(10000);
  check(!sent("[AUTO ALARM:NONE]"), "no level reading does not end the bin alarm like an empty bin");
  world.frame = "SENSOR:US=98.00|AUTO=0";
  h = listen(6000);
  check(sent("[AUTO ALARM:NONE]"), "an empty bin does");
  resetFixture(); connectPi(); world.frame = "SENSOR:US=30.00|AUTO=0|Q=10";
  listen(5000);
  // Several thresholds in one line, and a replay for a Pi that has just started.
  world.weight = 5.0f; world.frame = "SENSOR:US=30.00|AUTO=0|GAS=1|Q=11"; ESP_Serial.tx.clear();
  listen(THRESHOLD_HOLD_MS + 6000);
  check(sent("[AUTO ALARM:WEIGHT+BIN+GAS]"), "all three thresholds are named together");
  ESP_Serial.tx.clear(); reportRobotStatus();
  check(sent("[AUTO ALARM:WEIGHT+BIN+GAS]\n[AUTO WAIT:NOT_OFFERED]\n"),
        "a status reply repeats the alarm and what it waits for");
  // Through the first millis() wrap nothing sounds or stops by itself.
  resetFixture(); connectPi(); world.weight = 1.0f; fakeNow = 0xFFFFFFFFUL - 3000UL; lastBuzzerAlarmMs = fakeNow;
  lastMpu = lastFrame = lastWeight = fakeNow;
  h = listen(8000);
  check(h.beeps == 0, "the millis() wrap raises no alarm");
}

static void checkTheRunStartsByItself() {
  for (int cause = 0; cause < 3; ++cause) {
    resetFixture(); connectPi();
    world.frame = cause == 1 ? "SENSOR:US=38.00|AUTO=1|Q=10" :
        cause == 2 ? "SENSOR:US=999|AUTO=1|GAS=1|Q=01" : "SENSOR:US=999|AUTO=1|Q=00";
    const uint32_t qualificationMs = cause == 0 ? THRESHOLD_HOLD_MS : 0;
    if (cause == 0) world.weight = 4.2f;
    Heard h = listen(qualificationMs + 8000);
    check(garbyState == GarbyState::RUNNING && h.runningAtMs >= qualificationMs + AUTO_START_WARNING_MS &&
          h.runningAtMs <= qualificationMs + AUTO_START_WARNING_MS + 1200UL && h.firstMs < h.runningAtMs - 3900UL &&
          sent("[AUTO START]") && sent(cause == 1 ? "[AUTO DISPOSAL:BIN_LEVEL]" : cause == 2 ? "[AUTO DISPOSAL:GAS]" : "[AUTO DISPOSAL:LOAD_CELL]"),
          cause == 1 ? "bin level: 4 s of alarm, then GARBY starts by itself" :
          cause == 2 ? "gas: 4 s of alarm, then GARBY starts by itself" :
                       "weight: ten seconds over threshold, 4 s of alarm, then GARBY starts by itself");
    check(shouldStop || !motorsRunning(), "the route still waits for its own motion gates");
  }

  // The owner's case (15:03 on 2026-11-25): stopped, full, released. No Start is needed.
  resetFixture(); connectPi(); processESPMessage("[OP:9:ESTOP]"); run(200);
  world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=0";
  Heard h = listen(60000);
  check(garbyState == GarbyState::IDLE && operatorEmergencyLatched && !sent("[AUTO START]"),
        "a minute over every gate but the emergency stop never starts it");
  processESPMessage("[OP:10:RELEASE]");
  check(!operatorEmergencyLatched && garbyState == GarbyState::IDLE, "release alone leaves it idle and stopped");
  processESPMessage("GO"); fakeNow += 100; processESPMessage("GO");
  world.frame = "SENSOR:US=999|AUTO=1"; ESP_Serial.tx.clear();
  h = listen(9000);
  check(garbyState == GarbyState::RUNNING && h.runningAtMs >= AUTO_START_WARNING_MS && h.beeps >= 10,
        "once released at the Base it sounds the alarm again and then goes by itself: no Start");

  // Three thresholds and every other gate open: a latched stop still holds (GO cannot clear it).
  resetFixture(); connectPi(); processESPMessage("[OP:9:ESTOP]"); run(200);
  world.weight = 6.0f; world.frame = "SENSOR:US=20.00|AUTO=1|GAS=1|ARM=1|Q=11";
  for (int i = 0; i < 300; ++i) { processESPMessage("GO"); run(100); }
  check(operatorEmergencyLatched && garbyState == GarbyState::IDLE && !motorsRunning() && !autoStartPending,
        "all three thresholds, GO and the Pi's offer cannot undo a latched emergency stop");

  // Pressed during the warning: no run, and the next one needs the whole warning again.
  resetFixture(); connectPi(); world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=1";
  listen(THRESHOLD_HOLD_MS + 2500);
  check(autoStartPending, "the warning is sounding");
  processESPMessage("[OP:9:ESTOP]");
  h = listen(20000);
  check(garbyState == GarbyState::IDLE && operatorEmergencyLatched && !autoStartPending, "an emergency stop during the warning cancels the run");
  processESPMessage("[OP:10:RELEASE]"); processESPMessage("GO"); fakeNow += 100; processESPMessage("GO");
  h = listen(9000);
  check(garbyState == GarbyState::RUNNING && h.runningAtMs >= AUTO_START_WARNING_MS,
        "after the release the whole warning sounds before the wheels may move");

  // Evidence that goes away during the warning.
  resetFixture(); connectPi(); world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=1";
  listen(THRESHOLD_HOLD_MS + 2500); world.weight = 0.5f;
  h = listen(15000);
  check(garbyState == GarbyState::IDLE && !autoStartPending, "the weight taken off during the warning cancels the run");
  resetFixture(); connectPi(); world.frame = "SENSOR:US=30.00|AUTO=1|Q=10";
  listen(1500); world.link = false;
  h = listen(20000);
  check(garbyState == GarbyState::IDLE, "a Pi that goes silent during the warning cancels the run");
  resetFixture(); connectPi(); world.frame = "SENSOR:US=30.00|AUTO=1|Q=10";
  listen(2500); world.frame = "SENSOR:US=30.00|AUTO=0|Q=10";
  h = listen(20000);
  check(garbyState == GarbyState::IDLE && sent("[AUTO WAIT:NOT_OFFERED]"),
        "an offer withdrawn during the warning (place, stop, another command) cancels the run");
  resetFixture(); connectPi(); world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=1";
  listen(THRESHOLD_HOLD_MS + 3200); processESPMessage("[BLE CONNECTION ESTABLISHED]"); world.frame = "";
  h = listen(5000);
  check(garbyState == GarbyState::IDLE, "a new Bluetooth session keeps no offer of the old one");

  // A gyro gap of a moment does not restart the warning, but the run never starts without it.
  resetFixture(); connectPi(); world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=1";
  h = listen(THRESHOLD_HOLD_MS + 9000, [](uint32_t ms) {
    mpuStreaming = ms < THRESHOLD_HOLD_MS + 2000 || ms > THRESHOLD_HOLD_MS + 2600;
  });
  check(garbyState == GarbyState::RUNNING && count("[AUTO START]") == 1 &&
        h.runningAtMs <= THRESHOLD_HOLD_MS + AUTO_START_WARNING_MS + 1500UL,
        "a short gyro gap rides through the warning");
  resetFixture(); connectPi(); world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=1";
  h = listen(60000, [](uint32_t ms) { mpuStreaming = ms % 4000 < 1500; });
  check(garbyState == GarbyState::IDLE && count("[AUTO START]") <= 6,
        "a gyro that keeps dropping out never starts the run, and warns at most every 10 s");
}

static void checkWhoMustAllowTheNextRun() {
  // A Developer test that drove the wheels: not sure to be at the Base any more.
  resetFixture(); connectPi();
  processESPMessage("[TEST:101:F:100:0]");
  check(operatorManualStartRequired, "a Developer test that drives the wheels holds automatic runs");
  garbyState = GarbyState::IDLE; developerQueued = false; resetQueued = false;
  world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=1"; ESP_Serial.tx.clear();
  Heard h = listen(30000);
  check(garbyState == GarbyState::IDLE && h.beeps >= 10 && sent("[AUTO WAIT:MOVED_BY_HAND]"),
        "the alarm sounds, the Pi hears why nothing starts");
  world.frame = "SENSOR:US=999|AUTO=1|ARM=1";
  h = listen(9000);
  check(garbyState == GarbyState::RUNNING, "setting the place to Base by hand arms it again");
  // With the emergency stop on as well, the Pi hears the other reason, so it releases the
  // stop only for a run that can start (owner, 2026-12-03).
  resetFixture(); connectPi();
  processESPMessage("[TEST:103:F:100:0]");
  garbyState = GarbyState::IDLE; developerQueued = false; resetQueued = false;
  processESPMessage("[OP:9:ESTOP]");
  world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=0"; ESP_Serial.tx.clear();
  h = listen(THRESHOLD_HOLD_MS + 6000);
  check(operatorEmergencyLatched && garbyState == GarbyState::IDLE && sent("[AUTO WAIT:MOVED_BY_HAND]") &&
        !sent("[AUTO WAIT:EMERGENCY_STOP]"),
        "with the emergency stop on, the Pi hears what else holds the run");
  resetFixture(); connectPi(); processESPMessage("[TEST:102:I:0:0]");
  check(!operatorManualStartRequired, "reading the sensors moves nothing and holds nothing");

  // Sent back with "Reverse to start": the same full bin does not set it off again.
  resetFixture(); connectPi(); garbyState = GarbyState::REVERSING;
  world.weight = 4.3f; world.frame = "SENSOR:US=999|AUTO=0"; run(2000);
  finishReverseRun(RouteResume::OUTBOUND);
  connectPi(); garbyState = GarbyState::IDLE;
  world.frame = "SENSOR:US=999|AUTO=1"; ESP_Serial.tx.clear();
  h = listen(40000);
  check(garbyState == GarbyState::IDLE && sent("[AUTO WAIT:SENT_BACK]"), "sent back on purpose, the full bin does not restart it");
  world.weight = 0.2f; listen(8000);
  check(!operatorManualStartRequired && !automaticHeldUntilClear, "emptying the bin arms it again");
  world.weight = 4.3f;
  h = listen(16000);
  check(garbyState == GarbyState::RUNNING, "and the next full bin starts it");

  // Back at the Base by Return to Base with the bin not emptied at the Collection area (owner,
  // 2026-12-05 evening: "when garby returns to the base after going to collection it automatically
  // runs itself going to the collection again"; the bin read 64 cm against the 90 of then, and the run set off
  // at 17:42:20, six seconds after the return parked). The same full bin waits to be emptied.
  resetFixture(); connectPi(); garbyState = GarbyState::RETURNING;
  world.frame = "SENSOR:US=34.00|AUTO=0|Q=10"; run(2000);
  fullReset(true);
  const bool arrived = returnComplete;
  connectPi();
  world.frame = "SENSOR:US=34.00|AUTO=1|Q=10"; ESP_Serial.tx.clear();
  h = listen(40000);
  check(arrived && garbyState == GarbyState::IDLE && sent("[AUTO WAIT:SENT_BACK]"),
        "back from the Collection area with the bin still full, it does not set off again");
  world.frame = "SENSOR:US=120.00|AUTO=1|Q=00"; listen(8000);
  check(!operatorManualStartRequired && !automaticHeldUntilClear, "emptying the bin arms it again");
  world.frame = "SENSOR:US=34.00|AUTO=1|Q=10";
  h = listen(16000);
  check(garbyState == GarbyState::RUNNING, "and the bin full again starts the next run");
  // Returned with the bin already emptied at the Collection area: nothing to wait for.
  resetFixture(); connectPi(); garbyState = GarbyState::RETURNING;
  world.frame = "SENSOR:US=120.00|AUTO=0|Q=00"; run(2000);
  fullReset(true);
  connectPi();
  world.frame = "SENSOR:US=120.00|AUTO=1|Q=00"; listen(8000);
  check(!operatorManualStartRequired && !automaticHeldUntilClear, "a return with the bin emptied leaves it armed");

  // The operator's own start arms it too.
  resetFixture(); connectPi(); operatorManualStartRequired = automaticHeldUntilClear = true;
  processESPMessage("[START:1234567890123]");
  check(garbyState == GarbyState::RUNNING && !operatorManualStartRequired && !automaticHeldUntilClear, "a manual Go arms the thresholds");
  resetFixture(); connectPi(); operatorManualStartRequired = true;
  processESPMessage("[RESET:1234567890100:B]");
  check(!operatorManualStartRequired, "so does Return to Base");

  // Not now: a route, a reboot, missing motors.
  resetFixture(); connectPi(); operatorRebootScheduled = true; operatorRebootAtMs = fakeNow + 600000;
  world.weight = 5; world.frame = "SENSOR:US=999|AUTO=1";
  h = listen(THRESHOLD_HOLD_MS + 9000);
  check(garbyState == GarbyState::IDLE && sent("[AUTO WAIT:RESTARTING]"), "a scheduled restart holds it");
  resetFixture(); connectPi(); stepper2 = nullptr; world.weight = 5; world.frame = "SENSOR:US=999|AUTO=1";
  h = listen(THRESHOLD_HOLD_MS + 9000);
  check(garbyState == GarbyState::IDLE && sent("[AUTO WAIT:MOTORS_UNAVAILABLE]"), "missing motor outputs hold it");
  stepper2 = &rightWheel;
  resetFixture(); world.weight = 5;
  h = listen(THRESHOLD_HOLD_MS + 9000);
  check(garbyState == GarbyState::IDLE && sent("[AUTO WAIT:NOT_CONNECTED]"), "without a controller link it only sounds");
  // ARM is not an offer.
  resetFixture(); connectPi(); world.weight = 5; world.frame = "SENSOR:US=999|AUTO=0|ARM=1";
  h = listen(THRESHOLD_HOLD_MS + 9000);
  check(garbyState == GarbyState::IDLE, "ARM alone never starts anything");
}

static void checkTheScale() {
  resetFixture();
  float kg = 0;
  recordLoadCellSample(-0.25f);
  check(getLoadCellSample(kg) && kg == 0.0f, "a little below the power-on zero reads 0 kg, not \"no data\"");
  recordLoadCellSample(-0.31f);
  check(!getLoadCellSample(kg), "the bin lifted off (well below zero) has no weight");
  recordLoadCellSample(0.04f);
  check(getLoadCellSample(kg) && kg == 0.0f, "noise just above zero reads 0 kg");

  // The real worker: zeroing, OK, stuck and recovery, as the Pi's log would show them.
  resetFixture(); connectPi();
  scale.ready = true;
  long counts = 200000, noise = 0;
  scale.rawCounts = counts;
  bool frozen = false, frozenBefore = false;
  uint32_t started = fakeNow;
  struct Done {};
  bool inside = false;
  std::string seen;
  tickHook = [&]() {
    if (inside) return;
    inside = true;
    const uint32_t ms = fakeNow - started;
    if (!frozen) noise = (noise + 7) % 23;
    frozen = ms > 20000 && ms < 30000;
    if (ms > 5000) counts = 460000;
    if (ms > 12000) counts = 610000;
    if (ms > 16000) counts = 150000;   // well below the zero: the bin is off
    if (ms > 18000) counts = 610000;
    scale.rawCounts = counts + noise;
    frozenBefore = frozenBefore || frozen;
    manualStartLinkReady = lastConnected = true; lastBridgeRxMs = fakeNow;
    serviceLoadCellDetail();
    seen += ESP_Serial.tx; ESP_Serial.tx.clear();
    inside = false;
    if (ms > 40000) throw Done{};
  };
  try { loadCellWorkerTask(nullptr); } catch (const Done&) {}
  tickHook = nullptr;
  const auto has = [&](const char* text) { return seen.find(text) != std::string::npos; };
  check(has("ZERO=2000") && has("KG=0.00 STATE=OK]"), "the zero and the empty weight are reported after power-on");
  check(has("KG=2.60 STATE=OK]") && has("KG=4.10 STATE=OK]"), "each settled weight is reported with its raw counts");
  check(has("STATE=NEGATIVE]"), "the bin taken off is named");
  check(has("STATE=STUCK]"), "a line that repeats one value is named, not weighed");
  check(getLoadCellSample(kg) && fabsf(kg - 4.1f) < 0.01f, "a line that lives again is weighed against the same zero");

  // Stuck from power-on: the zero was read from the dead line and is measured again.
  resetFixture(); connectPi(); scale.rawCounts = 0; started = fakeNow; seen.clear(); inside = false;
  bool weighedWhileStuck = false;
  tickHook = [&]() {
    if (inside) return;
    inside = true;
    const uint32_t ms = fakeNow - started;
    if (ms > 12000) { noise = (noise + 7) % 23; scale.rawCounts = 900000 + noise; }
    float k;
    if (ms > 6000 && ms < 12000 && getLoadCellSample(k)) weighedWhileStuck = true;
    serviceLoadCellDetail();
    seen += ESP_Serial.tx; ESP_Serial.tx.clear();
    inside = false;
    if (ms > 22000) throw Done{};
  };
  try { loadCellWorkerTask(nullptr); } catch (const Done&) {}
  tickHook = nullptr;
  check(!weighedWhileStuck && has("STATE=STUCK]"), "a dead line at power-on never reads as a working 0 kg scale");
  check(getLoadCellSample(kg) && kg == 0.0f && has("ZERO=9000"), "once it lives, its zero is measured again");
  scale.ready = false;

  // A new Pi session hears the zero again.
  resetFixture(); connectPi(); run(5000); ESP_Serial.tx.clear();
  run(5000);
  check(!sent("[LOAD RAW="), "an unchanged scale sends nothing more");
  processESPMessage("[BLE CONNECTION ESTABLISHED]"); run(4000);
  check(count("[LOAD RAW=") == 1, "a new Bluetooth session is told the scale's state once");
}

static void checkLevels() {
  check(buzzerAlertLength(BuzzerAlert::THRESHOLD) == AUTO_START_WARNING_MS &&
        AUTO_START_WARNING_MS >= 3000UL, "the warning before a run is the whole alarm");
  check(buzzerAlertLevel(BuzzerAlert::THRESHOLD, 0) && !buzzerAlertLevel(BuzzerAlert::THRESHOLD, 260) &&
        buzzerAlertLevel(BuzzerAlert::THRESHOLD, 410) && !buzzerAlertLevel(BuzzerAlert::THRESHOLD, BUZZER_ALARM_MS) &&
        !buzzerAlertLevel(BuzzerAlert::NONE, 0) && buzzerAlertLength(BuzzerAlert::NONE) == 0,
        "alarm beeps 250 ms on, 150 ms off, ten times");
  buzzerPendingAlert = BuzzerAlert::NONE;
  buzzerAlert(BuzzerAlert::THRESHOLD); buzzerAlert(BuzzerAlert::REMINDER); buzzerAlert(BuzzerAlert::READY);
  check(buzzerPendingAlert == BuzzerAlert::THRESHOLD, "a lesser request never replaces a waiting alarm");
  buzzerPendingAlert = BuzzerAlert::NONE;
  resetFixture(); world.weight = 4.5f; world.link = false;
  Heard h = listen(THRESHOLD_HOLD_MS + 6000, [](uint32_t ms) {
    if (ms == THRESHOLD_HOLD_MS + 1500 || ms == THRESHOLD_HOLD_MS + 2500) buzzerAlert(BuzzerAlert::READY);
  });
  check(h.beeps == 10, "a lesser request never cuts a sounding alarm short");
}

int main() {
  checkLevels();
  checkTheAlarmSoundsInEveryState();
  checkWeightHasToStayHigh();
  checkPiQualification();
  checkTheAlarmEndsAndRepeats();
  checkTheRunStartsByItself();
  checkWhoMustAllowTheNextRun();
  checkTheScale();
  if (failures) { std::printf("%u threshold checks FAILED\n", failures); return EXIT_FAILURE; }
  std::puts("Threshold alarm and automatic run checks PASS");
  return EXIT_SUCCESS;
}
