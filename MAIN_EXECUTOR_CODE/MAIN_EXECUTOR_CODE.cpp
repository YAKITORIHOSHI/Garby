#include "MAIN_EXECUTOR_CODE.h"
#include "FrontRangeSweep.h"
#include <Wire.h>
#include <VL53L1X.h>

// ============================================================
// GLOBAL OBJECT DEFINITIONS
// ============================================================
static HX711      scale;
HardwareSerial    ESP_Serial(1);
HardwareSerial    Air780(2);
Servo             servo;
FastAccelStepperEngine engine   = FastAccelStepperEngine();
FastAccelStepper*      stepper1 = nullptr;
FastAccelStepper*      stepper2 = nullptr;
HeadingControl         heading;
RouteResume            routeResume;

// ============================================================
// STATIC / MISC VARS
// ============================================================
uint32_t lastPrintMs  = 0;

// ============================================================
// GLOBAL STATE DEFINITIONS
// ============================================================
LidarZones zones;
bool          lidarBlockedActive   = false;
bool          lidarControlled      = false;
unsigned long lidarBlockedStart    = 0;
unsigned long lidarLastPeriodicSMS = 0;
unsigned long lidarLastLRScan      = 0;
int           blockedCount         = 0;
bool          idleMode             = false;
bool          lastConnected        = false;
bool          movingForward        = false;
bool          blockedSMSSent       = false;
float frontDistance = 0.0f;
float leftDistance  = 0.0f;
float rightDistance = 0.0f;
// Fail closed: motion is not allowed until fresh GO packets are confirmed.
bool shouldStop     = true;
bool pathCommandSeen = false;
bool linkFaultActive = true;
unsigned long lastPathCommandMs = 0;
uint8_t clearPathCommandCount = 0;

// The Pi's latest SENSOR frame: distinct inputs for alarm hysteresis, threshold
// qualification and the idle-at-Base offer. It ages out independently of path and readiness.
struct PiSensorEvidence {
  uint32_t atMs;
  bool seen, base, binKnown, binFull, gasHigh;
  bool binQualified, gasQualified;
};
static PiSensorEvidence piSensors = {};
static void forgetPiOffer() { piSensors.base = false; }

GarbyState garbyState  = GarbyState::IDLE;
bool       resetQueued = false;
bool       routeFaultLatched = false;
bool       outboundComplete = false;
// Completion telemetry survives status queries/reconnect, but never a new motion or reboot.
bool       returnComplete = false;
static String resetRequestId;
enum class ResetOutcome { NONE, ACTIVE, DONE, FAILED };
static ResetOutcome resetOutcome = ResetOutcome::NONE;

static void sendResetOutcome(const String& id, ResetOutcome outcome) {
  const char* label = outcome == ResetOutcome::DONE ? "DONE" :
                      outcome == ResetOutcome::FAILED ? "FAILED" : "ACK";
  ESP_Serial.println("[RESET " + String(label) + ":" + id + "]");
}

static void queueRouteFaultNotice();
void reportRouteFault() {
  ESP_Serial.println("[ROUTE FAULT]");
  // An operator stop uses the route latch only to unwind the current stack.
  // Its emergency notice must not invent a separate navigation failure.
  queueRouteFaultNotice();
  if (resetOutcome == ResetOutcome::ACTIVE) {
    resetOutcome = ResetOutcome::FAILED;
    sendResetOutcome(resetRequestId, resetOutcome);
  }
}

unsigned long lastIdlePrintMs = 0;
#define IDLE_PRINT_INTERVAL_MS   5000UL

static unsigned long lastBridgeRxMs = 0;
static bool manualStartLinkReady = false;
static String startRequestId;
static uint64_t lastStartRequestNumber = 0;
static bool startAccepted = false;
static String startFailure;
static unsigned long lastStatusRequestMs = 0;
static unsigned long lastReadyRecoveryMs = 0;
static uint32_t motionBaseSpeed = MAX_SPEED;

// Owner-requested bench controls (2026-11-15). No persistent/global bypass:
// each finite request carries its selected gates and needs a live Pi lease.
// Owner (2026-11-16): minimum developer speed setting 30 cm/s. Nominal geometry:
// ceil(30 * 1600 / (pi * 6.5)) = 2351 steps/s. Ramps and turn braking can be slower.
static constexpr uint32_t DEVELOPER_MIN_SPEED_HZ = 2351;
static constexpr uint32_t TEST_LEASE_MS = 800, TEST_LIMIT_MS = 8000, TEST_SPEED_HZ = DEVELOPER_MIN_SPEED_HZ;
static constexpr uint32_t TEST_TURN90_LIMIT_MS = 30000;
static constexpr uint8_t TEST_LIDAR = 1, TEST_MPU = 2, TEST_SONAR = 4;
// Remote control (owner, 2026-11-16): the Developer window's arrows drive only while
// held. W forward, S backward, A spin left, D spin right; the amount is the speed
// (2351 Slow or 4702 Fast steps/s, nominal 30/60 cm/s). No step value, no time limit, no sensor gates: the
// owner's hand is the stop ([TEST END:id]), backed by a short KEEP lease and the
// emergency stop. It never starts or resumes a route.
// The Pi renews a held drive every 120 ms; 500 ms rides out a few late BLE writes.
static constexpr uint32_t HOLD_LEASE_MS = 500, HOLD_MAX_SPEED_HZ = 2 * DEVELOPER_MIN_SPEED_HZ;
static bool developerHoldEnded = false;
static bool isHoldAction(char action) {
  return action == 'W' || action == 'S' || action == 'A' || action == 'D';
}
static String developerId, developerPacket, developerOutcome, developerFailure;
static uint64_t developerLastNumber = 0;
static bool developerQueued = false, developerExecuting = false;
static char developerAction = 'I';
static bool developerHold() { return isHoldAction(developerAction); }
static uint32_t developerLeaseMs() { return developerHold() ? HOLD_LEASE_MS : TEST_LEASE_MS; }
static uint16_t developerAmount = 0;
static uint32_t developerLimitMs() {
  return (developerAction == 'L' || developerAction == 'R') && developerAmount == 90
      ? TEST_TURN90_LIMIT_MS : TEST_LIMIT_MS;
}
static uint8_t developerSensors = 7;
static uint32_t developerLeaseAt = 0, developerStartedAt = 0;
static long developerStart1 = 0, developerStart2 = 0;
// RunStart (owner, 2026-11-16): the Developer window's own list of steps, e.g. forward
// 10000 then turn left 980. No LiDAR, sonar or gyro check and no time limit, by the
// owner's choice; the 800 ms KEEP lease and the emergency stop still end it. Action P
// starts a new list, C continues a stopped one to its end, U drives it back to where it
// started (the steps undone in reverse order, the same wheel steps the other way). The
// wheel targets of every step are fixed when the list starts, so wherever it stops
// there is an exact place to continue or undo from. Any other motion forgets it.
static constexpr uint8_t RUN_MAX_STEPS = 20;
static constexpr uint32_t RUN_MAX_STEP = 650000, RUN_BUMP_STEPS = 100;
// RunStart has its own speed cap. Routes still use MAX_SPEED.
static constexpr uint32_t RUN_MIN_SPEED_HZ = DEVELOPER_MIN_SPEED_HZ, RUN_MAX_SPEED_HZ = 10000;
static constexpr uint32_t RUN_MIN_ACCEL = 100, RUN_MAX_ACCEL = 8500;
static constexpr uint32_t RUN_STEP_PAUSE_MS = 250, RUN_BUMP_PAUSE_MS = 300, RUN_REPORT_MS = 250;
// op: F forward, B backward, L/R spin left/right in place, C calibration bumps (forward
// in moves of RUN_BUMP_STEPS). d1/d2: each motor's signed travel, fixed at the start.
struct RunStep { char op; int32_t steps, d1, d2; };
static RunStep runSteps[RUN_MAX_STEPS];
static uint8_t runCount = 0, runIndex = 0;
static uint32_t runSpeedHz = RUN_MIN_SPEED_HZ, runAccel = RUN_MIN_ACCEL;
static long runOrigin1 = 0, runOrigin2 = 0;
static String runProgram, runSavedId;
static bool runSaved = false;
static uint32_t runReportedAt = 0;
static bool isRunAction(char action) { return action == 'P' || action == 'C' || action == 'U'; }
static bool developerRun() { return isRunAction(developerAction); }
static void sendDeveloperOutcome();
static void serviceDeveloperWatchdog();
static const char* developerHoldCode(const char* fallback);
// True once this test's wheels have left their starting positions.
static bool developerTestMoved() {
  return developerExecuting && stepper1 && stepper2 &&
         (stepper1->getCurrentPosition() != developerStart1 ||
          stepper2->getCurrentPosition() != developerStart2);
}
// A bench test never restarts its wheels after a hold (owner, 2026-11-15: a lifted
// turn with every sensor selected stop-started loudly on flickering clearance). The
// test ends and names the hold instead. Routes keep their hold-and-resume rule.
static bool developerEndsOnHold(const char* fallback) {
  if (!developerExecuting) return false;
  if (!developerFailure.length()) developerFailure = developerHoldCode(fallback);
  return true;
}
static bool testBypassesPath() { return developerExecuting && !(developerSensors & TEST_LIDAR); }
static bool testBypassesSonar() { return developerExecuting && !(developerSensors & TEST_SONAR); }
static bool headingFeedbackRequired() { return !developerExecuting || (developerSensors & TEST_MPU); }
static uint32_t limitedTestSpeed(uint32_t speed) {
  if (!developerExecuting) return speed;
  if (developerRun()) return min(speed, runSpeedHz);
  return min(speed, developerHold() ? min((uint32_t)developerAmount, HOLD_MAX_SPEED_HZ) : TEST_SPEED_HZ);
}
static void abortDeveloperTest(const char* reason) {
  if (!developerExecuting && !developerQueued) return;
  if (!developerFailure.length()) developerFailure = reason;
  resetQueued = true;
  emergencyStopMotors();
}

static constexpr uint32_t TOF_BUDGET_MS = 20;  // VL53L1X Short-mode minimum
static constexpr uint8_t TOF_FULL_WINDOW = 16;  // receive window, SPADs across
// A thin armchair foot returns little light, and the driver calls everything under 1.5 MCPS no target
// (owner, 2026-12-24: "ToF sensor should be able to detect an Armchair foot ... real damn thin"). The
// chip now reports down to TOF_FAINT_MCPS (ST's own default is 1); a return under TOF_SOLID_MCPS
// counts only when FaintRun finds it narrow, so the floor's faint return at every bearing does not.
// Estimate until the bench check of the hallway's armchair ([TOF SEES ..] in the log).
static constexpr float TOF_SOLID_MCPS = 1.5f, TOF_FAINT_MCPS = 0.5f;
static constexpr uint16_t TOF_FAINT_FAR_MM = 800;  // as far as a hold reaches; the floor shows farther out
static constexpr uint32_t TOF_POLL_MS = 2;
static constexpr uint32_t TOF_RESULT_TIMEOUT_MS = 180;
static constexpr uint32_t TOF_TIMING_SLACK_MS = 12;  // a sweeping result read later has no reliable bearing
static constexpr uint32_t TOF_RETRY_MS = 2000;
static constexpr uint32_t TOF_PARKED_INTERVAL_MS = 250;
static constexpr int16_t TOF_MAX_MM = 4000;
static constexpr uint16_t TOF_WEAK_HOLD_MM = (uint16_t)(FRONT_RANGE_CLEAR_DISTANCE_CM * 10.0f);
static constexpr uint16_t TOF_WEAK_FAR_MM = 1300;  // about Short mode's reach
static VL53L1X tof;
static bool tofBusStarted = false;
static bool tofInitialized = false;
static bool tofRanging = false;        // back-to-back ranging started (owner, 2026-12-03)
static bool tofFailureReported = false;
static uint32_t tofReadyAtMs = 0;      // last result, or the start: the timeout reference
static uint32_t tofPolledAtMs = 0;
static uint32_t tofRetryAtMs = 0;
static uint32_t tofRecordedAtMs = 0;   // last parked result kept
static uint32_t tofDoneAfterMs = 0;    // the shot in progress ends after this
static bool tofSettling = false;       // results wait for tofValidFromMs
static uint32_t tofValidFromMs = 0;    // a result whose shot began earlier is discarded
static int32_t tofShotPosition = 0;    // wheels when the shot in progress began
static char tofNudge = '-';
static constexpr uint32_t TOF_MAP_LEASE_MS = 1500;
// Keep the original 8-degree codes at their bearings. The intervening letters
// report the extra 4-degree bearings over the same UART/BLE frame.
static constexpr char TOF_MAP_BINS[] = "0h1i2j3k4l5m6n7o8p9qarbsctduevfwg";
static constexpr int TOF_MAP_CENTRE_BIN = (sizeof(TOF_MAP_BINS) - 1) / 2;
static constexpr int TOF_MAP_STEP_DEG = 4;
static char tofMapId[9] = {};
static uint32_t tofMapLeaseAtMs = 0;
static uint8_t tofWindow = 0;  // the receive window set, SPADs across
// The look (owner, 2026-12-04; serviceLook).
enum class LookPhase : uint8_t { OFF, AIM, SWEEP };
static constexpr float LOOK_POSITIONS_PER_MS = FrontRangeSweep::LOOK_DEG_PER_S * 1023.0f / 180000.0f;
// The route sweep releases a passer-by within about a second; a hold that outlasts this
// gets the look.
static constexpr uint32_t LOOK_AFTER_MS = 1500;
static constexpr uint32_t LOOK_REPEAT_MS = 5000;
static constexpr uint32_t LOOK_TIMEOUT_MS = 6000;  // aim plus two passes take about 2.5 s
static LookPhase lookPhase = LookPhase::OFF;
static uint8_t lookPass = 0;
static bool lookFull = false;  // the second look, with the full window (FrontRangeSweep::Look::UNSEEN)
static int lookDirection = 1;  // the sweep's way in the pass under way
static uint32_t lookStartedMs = 0, lookNextAtMs = 0, lookHeldSinceMs = 0;
static bool lookHeld = false;
static FrontRangeSweep::Look lookVerdict = FrontRangeSweep::Look::NONE;
static bool frontRangeMapChanged = false;

static uint32_t lastFrontSampleMs = 0;
static bool latestFrontSampleValid = false;
static float frontFilterWindow[3] = {999.0f, 999.0f, 999.0f};
static uint8_t frontFilterIndex = 0;
static uint8_t frontFilterCount = 0;
static uint8_t frontBlockedCount = 0;
static uint8_t frontClearCount = 0;
static bool frontObstacleLatched = false;
static bool frontEmergencyActive = false;
// Every usable range at any bearing advances a hold's clearance evidence.
static uint32_t frontRangeEvidenceSequence = 0;

static FrontRangeSweep frontRangeSweep;
static bool spinInProgress = false;                 // spinning in place: forward-only ranges
static bool spinSonarCheck = false;                 // inside a turn: floor-level spin clearance applies
// The VL53L1X protects the leaving straight and the long hallway in either
// normal route, plus the long hallway on reverse traversal. Other steps use
// their existing LiDAR gates. Developer tests keep their selected sensors.
static bool sonarHallwayRun = false;
static int32_t meanWheelPosition() {
  if (!stepper1 || !stepper2) return 0;
  return (int32_t)(((int64_t)stepper1->getCurrentPosition() + stepper2->getCurrentPosition()) / 2);
}

struct LeavingStraight {
  LeavingStraight(int32_t startPosition, int32_t maxSteps, int32_t& target)
      : start(startPosition), limit(maxSteps), goal(target) {}

  const int32_t start;
  const int32_t limit;
  int32_t& goal;
  HeadingControl::CentreGuide guide;
  bool limited = false;

  bool centreTravel(uint32_t now, int32_t* out) {
    HeadingControl::CentreView view;
    int32_t atScan = 0;
    if (heading.centreViewSince(now - HeadingControl::WALL_MAX_AGE_MS, now, &view) &&
        heading.meanPositionAt(view.scanMs, now, &atScan)) {
      guide.addView(view.acquisition, atScan, view.offsetCm);
    }
    if (!guide.confirmed()) return false;
    const int64_t centre = (int64_t)guide.centrePosition() - start;
    limited = centre > limit;
    *out = centre < 0 ? 0 : limited ? limit : (int32_t)centre;
    return true;
  }
};

static LeavingStraight* leavingStraight = nullptr;

static bool routeFrontRangeActive() {
  return leavingStraight || sonarHallwayRun;
}

// The look's map rides on odometry: wheel travel along the heading from the hallway's (the
// walls', else the route's). The centring's wall-fused lateral estimate can jump, or stand
// still without walls.
static int32_t mapOdometryPosition = 0;
static float mapOdometryLateralCm = 0.0f;

static FrontRangeSweep::Path frontRangePath() {
  const int32_t position = meanWheelPosition();
  const float headingDeg = heading.heading() - heading.parallelHeading((uint32_t)millis());
  const float scale = leavingStraight ? leavingStraight->guide.stepsPerCm() : HeadingControl::PARK_FLOOR_STEPS_PER_CM;
  mapOdometryLateralCm += (float)(position - mapOdometryPosition) / scale * sinf((float)(headingDeg * DEG_TO_RAD));
  mapOdometryPosition = position;
  if (!leavingStraight) return {position, scale, -1.0f, mapOdometryLateralCm, headingDeg};
  const int64_t left = (int64_t)leavingStraight->start + leavingStraight->goal - position;
  return {position, scale, fmaxf(0.0f, (float)left / scale) + LEAVING_FRONT_RANGE_MARGIN_CM,
          mapOdometryLateralCm, headingDeg};
}

static bool sonarLeftOut() {
  if (developerExecuting) return false;  // the test's own selection (testBypassesSonar)
  const bool route = garbyState == GarbyState::RUNNING || garbyState == GarbyState::RETURNING ||
                     garbyState == GarbyState::REVERSING;
  return route && !routeFrontRangeActive();
}
// Reverse parking (2026-11-16): between [BACK:START] and [BACK:END] the robot drives
// backwards. The sonar faces away from that travel: it neither holds nor slows it.
static bool backingActive = false;
static unsigned long backingStartedMs = 0;
static const char* parkingHoldReason = nullptr;
// A plain GO can already be on its way when backing starts. Only one still arriving
// this long after [BACK:START] means a bridge without the backing rule.
#define BACKING_GO_GRACE_MS 1000UL
// Station steps and the [LEG:..] notice (2026-11-14, RouteResume.h STEP_*). Set
// by the route runner for the step in progress, cleared when the route ends.
static bool stationStep = false;                    // LiDAR walls are the station's: no wall alignment
static bool stationWallAhead = false;               // the sonar faces the station wall
static int32_t stationStepsBeyondLeg = 0;           // straight travel toward that wall after this leg
static char legNotice[40] = "";
static unsigned long legNoticeSentMs = 0;
static char tripNoticePrefix[16] = "";
static unsigned long tripNoticeSentMs = 0;
static void serviceLegReport();

// Low-power hold and buzzer state (2026-11-12).
static bool lowPowerActive = false;
static bool headingHoldActive = false;              // stopped, waiting for the MPU stream
static void enterLowPower(const char* why);
static void exitLowPower();
static void serviceBuzzerPattern();
static void serviceDriveReport();

// Retained over ESP.restart() so a coordinated reboot cannot release a stop.
// A power cycle starts in the normal fail-closed startup state.
RTC_NOINIT_ATTR static uint32_t operatorStopMarker;
static constexpr uint32_t OPERATOR_STOP_MARKER = 0x47425354UL;
static bool operatorEmergencyLatched = false;
static void restoreOperatorStop() {
  operatorEmergencyLatched = operatorStopMarker == OPERATOR_STOP_MARKER;
}
// A threshold may not start a run by itself until the operator starts one, sets the place to
// Base, or (after a reverse run or a return to Base) the thresholds clear. Set where the wheels
// were driven off the route: a Developer test or arrow, "Reverse to start", and a return to Base
// (2026-12-05 evening: the same full bin set off again). Until 2026-11-25 the emergency stop
// and its Release set it too, so after every power-on (the phone's shutdown needed the stop)
// nothing ran by itself: the owner, "it should bypass release stop and all and run all by itself".
static bool operatorManualStartRequired = false;
static bool automaticHeldUntilClear = false;  // ... a reverse run or a return: emptying the bin re-arms it
static bool operatorSonarEnabled = true;
void initOperatorControls() { restoreOperatorStop(); }
static String operatorLastId, operatorLastAction, operatorLastFailure;
static bool operatorLastAccepted = false;
static bool operatorRebootScheduled = false;
static unsigned long operatorRebootAtMs = 0;
static bool motorsRunning();
static bool frontRangeCoverageFresh();
static bool sonarClearForResume();
static void resetFrontRangeEvidence(bool requireClear = true);
static void serviceFrontRangeReport();
static void serviceFrontRangeMapReport();
static void stopTofMap(const char* event = "[TOF MAP:STOP]");
static void renewTofMap(const String& packet);
static void sendOperatorStatus();
static void serviceOperatorReboot();

static void serviceDeveloperWatchdog() {
  if (!developerQueued && !developerExecuting) return;
  const uint32_t now = millis();
  if (operatorEmergencyLatched) abortDeveloperTest("EMERGENCY_STOP");
  else if (now - developerLeaseAt > developerLeaseMs()) abortDeveloperTest("LEASE_EXPIRED");
  else if (!developerHold() && !developerRun() && now - developerStartedAt >= developerLimitMs())
    // Never moved: say what held it rather than only that time ran out.
    abortDeveloperTest(developerExecuting && !developerTestMoved()
                           ? developerHoldCode("TEST_TIMEOUT") : "TEST_TIMEOUT");
}

// The servo position is shared by the route loops and the ToF sweep.
static void commandServoTracked(int angle);
static bool frontRangeSweeping();

static volatile bool smsWorkerBusy = false;
static volatile bool modemServiceBusy = false;
static volatile bool modemReadyFlag = false;
static volatile bool modemWorkerStarted = false;
// For the phone's general status (2026-11-19), sent in [PARTS ...]: R registered, N answering
// without a network, X not answering, ? not tried yet. Telemetry only; SMS still uses
// modemReadyFlag.
static volatile char modemPartCode = '?';
static portMUX_TYPE smsMux = portMUX_INITIALIZER_UNLOCKED;
static constexpr uint32_t SMS_SPACING_MS = 20000UL;
static constexpr uint32_t SMS_WINDOW_MS = 600000UL;
static constexpr uint32_t SMS_RETRY_MS = 30000UL;
static constexpr uint8_t SMS_QUEUE_SIZE = 10;
// These messages use the GSM default alphabet only. 140 characters also leave
// room below one SMS if a future printable extension character needs escaping.
static constexpr uint16_t SMS_MESSAGE_MAX = 140;
struct SmsQueuedNotice {
  bool used = false;
  bool requireFaultSubmission = false;
  SmsNoticeKind kind = SmsNoticeKind::LEGACY;
  char state = 'E';
  char message[SMS_MESSAGE_MAX + 1] = {};
  uint32_t createdAt = 0, eligibleAt = 0, version = 0;
  uint8_t attempts = 0;
};
struct SmsQueueState {
  SmsQueuedNotice entries[SMS_QUEUE_SIZE];
  char submittedState[(uint8_t)SmsNoticeKind::COUNT] = {};
  char terminalState[(uint8_t)SmsNoticeKind::COUNT] = {};
  uint8_t transitionAttempts[(uint8_t)SmsNoticeKind::COUNT][2] = {};
  uint32_t transitionEligibleAt[(uint8_t)SmsNoticeKind::COUNT][2] = {};
  uint32_t attemptAt[6] = {};
  uint8_t attemptCount = 0;
  uint32_t lastAttemptAt = 0, nextVersion = 0;
  bool attempted = false;
  bool inFlight = false;
  SmsNoticeKind inFlightKind = SmsNoticeKind::LEGACY;
  char inFlightState = 'E';
};
static SmsQueueState smsQueueState;
struct NoticeMonitor { char value = 'X'; uint32_t since = 0; };
static NoticeMonitor healthMonitors[5], linkMonitor;
static bool healthPacketSeen = false;
static uint32_t healthPacketAtMs = 0;
static bool bridgeLinkObserved = false, bridgeLinkUp = false;
static bool routeFaultNoticeRaised = false;
static bool blockedNoticeActive = false;
static uint32_t blockedNoticeAtMs = 0;

static portMUX_TYPE loadCellMux = portMUX_INITIALIZER_UNLOCKED;
static float sampledLoadKg = -1.0f;
static float loadWindowKg[3] = {};
static uint8_t loadWindowNext = 0;
static uint32_t lastLoadSampleMs = 0;
static bool loadSampleValid = false;
static bool loadAboveThreshold = false;
static uint32_t loadAboveSinceMs = 0;
enum class ThresholdEvidence : uint8_t { UNKNOWN, BELOW, BETWEEN, OVER };
// What the worker last saw of the converter, for the [LOAD ..] line (telemetry only).
enum class LoadState : uint8_t { NO_CONVERTER, ZEROING, OK, SATURATED, STUCK, NEGATIVE, HEAVY };
static LoadState loadWorkerState = LoadState::NO_CONVERTER;
static long loadRawCounts = 0, loadZeroCounts = 0;
static uint32_t lastLoadReadMs = 0;
static bool loadReadSeen = false;
static bool loadDetailDue = true;

static float medianOfThree(float a, float b, float c) {
  if (a > b) { const float t = a; a = b; b = t; }
  if (b > c) { const float t = b; b = c; c = t; }
  if (a > b) { const float t = a; a = b; b = t; }
  return b;
}

// Call with loadCellMux held.
static bool loadCellSampleFresh(uint32_t now) {
  return loadSampleValid && now - lastLoadSampleMs <= LOAD_SAMPLE_MAX_AGE_MS;
}

static float recordLoadCellSample(float kilograms) {
  if (kilograms < 0.05f && kilograms >= -LOAD_ZERO_BAND_KG) kilograms = 0.0f;
  const bool valid = isfinite(kilograms) && kilograms >= 0.0f && kilograms <= LOAD_VALID_MAX_KG;
  portENTER_CRITICAL(&loadCellMux);
  const uint32_t now = (uint32_t)millis();
  const bool wasFresh = loadCellSampleFresh(now);
  const bool continuesAbove = wasFresh && loadAboveThreshold;
  if (!wasFresh || !valid) {
    for (float& entry : loadWindowKg) entry = kilograms;
    loadWindowNext = 0;
  }
  if (valid) {
    loadWindowKg[loadWindowNext] = kilograms;
    loadWindowNext = (loadWindowNext + 1) % 3;
    sampledLoadKg = medianOfThree(loadWindowKg[0], loadWindowKg[1], loadWindowKg[2]);
  } else {
    sampledLoadKg = -1.0f;
  }
  // Use every conversion, including one between polls that the filtered view can miss.
  loadAboveThreshold = valid && kilograms >= LOAD_TRIGGER_KG;
  if (loadAboveThreshold && !continuesAbove) loadAboveSinceMs = now;
  loadSampleValid = valid;
  lastLoadSampleMs = now;
  const float filteredKg = sampledLoadKg;
  portEXIT_CRITICAL(&loadCellMux);
  return filteredKg;
}

bool getLoadCellSample(float& kilograms) {
  portENTER_CRITICAL(&loadCellMux);
  const bool valid = loadCellSampleFresh((uint32_t)millis());
  kilograms = valid ? sampledLoadKg : -1.0f;
  portEXIT_CRITICAL(&loadCellMux);
  return valid;
}

static ThresholdEvidence weightEvidence() {
  portENTER_CRITICAL(&loadCellMux);
  const bool fresh = loadCellSampleFresh((uint32_t)millis());
  const bool qualified = fresh && loadAboveThreshold &&
      lastLoadSampleMs - loadAboveSinceMs >= THRESHOLD_HOLD_MS;
  const float kilograms = sampledLoadKg;
  portEXIT_CRITICAL(&loadCellMux);
  if (!fresh) return ThresholdEvidence::UNKNOWN;
  if (qualified) return ThresholdEvidence::OVER;
  return kilograms < LOAD_RELEASE_KG ? ThresholdEvidence::BELOW : ThresholdEvidence::BETWEEN;
}

static const char* loadStateName(LoadState state) {
  switch (state) {
    case LoadState::ZEROING:   return "ZEROING";
    case LoadState::OK:        return "OK";
    case LoadState::SATURATED: return "SATURATED";
    case LoadState::STUCK:     return "STUCK";
    case LoadState::NEGATIVE:  return "NEGATIVE";
    case LoadState::HEAVY:     return "HEAVY";
    default:                   return "NO_CONVERTER";
  }
}

static void noteLoadRead(LoadState state, long rawCounts, long zeroCounts) {
  portENTER_CRITICAL(&loadCellMux);
  loadWorkerState = state;
  loadRawCounts = rawCounts;
  loadZeroCounts = zeroCounts;
  lastLoadReadMs = (uint32_t)millis();
  loadReadSeen = true;
  portEXIT_CRITICAL(&loadCellMux);
}

// Raw counts, power-on zero and converter state for the Pi's log, so the scale can be checked
// and calibrated from the phone's Logs tab without a USB cable: when any of them changes, and
// once per new Pi session. The one-second LOAD_CELL line is the dashboard's weight.
static void serviceLoadCellDetail() {
  static uint32_t sentMs = 0;
  static LoadState sentState = LoadState::NO_CONVERTER;
  static long sentZero = 0;
  static float sentKg = -1.0f;
  const uint32_t now = (uint32_t)millis();
  if (now - sentMs < 3000UL) return;
  portENTER_CRITICAL(&loadCellMux);
  LoadState state = loadWorkerState;
  const long raw = loadRawCounts, zero = loadZeroCounts;
  const bool reading = loadReadSeen && now - lastLoadReadMs <= LOAD_SAMPLE_MAX_AGE_MS;
  const float kg = loadCellSampleFresh(now) ? sampledLoadKg : -1.0f;
  portEXIT_CRITICAL(&loadCellMux);
  if (!reading) state = LoadState::NO_CONVERTER;
  const bool changed = state != sentState || zero != sentZero ||
                       (state == LoadState::OK && fabsf(kg - sentKg) >= 0.25f);
  constexpr int maxLineBytes = sizeof("[LOAD RAW=-8388608 ZERO=-8388608 KG=-20.00 STATE=NO_CONVERTER]\n");
  if ((!changed && !loadDetailDue) || ESP_Serial.availableForWrite() < maxLineBytes) return;
  sentMs = now;
  sentState = state;
  sentZero = zero;
  sentKg = kg;
  loadDetailDue = false;
  ESP_Serial.printf("[LOAD RAW=%ld ZERO=%ld KG=%.2f STATE=%s]\n", raw, zero, kg, loadStateName(state));
}

static void serviceLoadCellReport() {
  static uint32_t lastReportMs = 0;
  const uint32_t now = (uint32_t)millis();
  // Send telemetry once per second when the UART can take a full line.
  constexpr int maxLineBytes = sizeof("LOAD_CELL:20.00\n") - 1;
  if (now - lastReportMs < 1000UL || ESP_Serial.availableForWrite() < maxLineBytes) return;

  float kilograms;
  getLoadCellSample(kilograms);
  lastReportMs = now;
  ESP_Serial.printf("LOAD_CELL:%.2f\n", kilograms);
}

static bool usableHx711Count(long counts) {
  // The HX711 holds either endpoint of signed 24-bit output while saturated.
  return counts > -8388608L && counts < 8388607L;
}

static void loadCellWorkerTask(void*) {
  // Stretch clock pulses for the ESP32. Reset to channel A, gain 128 without
  // the library's blocking read during begin(); the worker polls DOUT below.
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN, /*fastProcessor=*/true, /*doReset=*/false);
  scale.power_down();
  scale.power_up();
  const uint32_t poweredUpAt = (uint32_t)millis();
  int64_t zeroSum = 0;
  uint8_t zeroCount = 0;
  uint32_t tareStarted = (uint32_t)millis();
  uint32_t lastTareWarning = tareStarted;
  long tareCounts = LOAD_CELL_EMPTY_COUNTS;
  bool tared = usableHx711Count(tareCounts);
  const bool measuredZero = tared;   // LOAD_CELL_EMPTY_COUNTS: a commissioned, fixed zero
  long lastRaw = 0, tareFirst = 0;
  uint8_t sameReads = 0;
  bool readBefore = false, tareIdentical = false;
  if (tared) Serial.printf("[LoadCell] Using measured empty-bin counts: %ld\n", tareCounts);
#if GARBY_LOAD_CELL_DIAGNOSTICS
  uint32_t lastDiagnosticAt = 0;
#endif
  for (;;) {
    const uint32_t now = (uint32_t)millis();
    if (scale.is_ready() && (uint32_t)(now - poweredUpAt) < LOAD_POWER_UP_SETTLE_MS) {
      // Not settled since power-up (LOAD_POWER_UP_SETTLE_MS): clock the conversion out and
      // use it for nothing, neither the zero nor a weight (2026-11-27).
      noteLoadRead(LoadState::ZEROING, (long)scale.read(), tared ? tareCounts : 0);
    } else if (scale.is_ready()) {
      const long rawCounts = (long)scale.read();
      if (readBefore && rawCounts == lastRaw) { if (sameReads < LOAD_STUCK_READS) ++sameReads; }
      else sameReads = 0;
      lastRaw = rawCounts;
      readBefore = true;
      const bool stuck = sameReads >= LOAD_STUCK_READS;
      const bool rawValid = usableHx711Count(rawCounts) && !stuck;
      if (stuck && tared && tareIdentical && !measuredZero) {
        // The zero itself was read from the dead line: measure it again once the line lives.
        tared = false;
        zeroSum = 0;
        zeroCount = 0;
        tareStarted = now;
      }
      const float kilograms = tared && rawValid ? (float)(rawCounts - tareCounts) / LOAD_CELL_COUNTS_PER_KG : NAN;
      noteLoadRead(stuck ? LoadState::STUCK : !rawValid ? LoadState::SATURATED :
                   !tared ? LoadState::ZEROING : kilograms < -LOAD_ZERO_BAND_KG ? LoadState::NEGATIVE :
                   kilograms > LOAD_VALID_MAX_KG ? LoadState::HEAVY : LoadState::OK,
                   rawCounts, tared ? tareCounts : 0);
      if (tared) {
        const float filteredKg = recordLoadCellSample(kilograms);
#if GARBY_LOAD_CELL_DIAGNOSTICS
        if (now - lastDiagnosticAt >= 1000UL) {
          lastDiagnosticAt = now;
          Serial.printf("[LoadCell] raw=%ld tare=%ld kg=%.3f median=%.3f\n",
                        rawCounts, tareCounts, kilograms, filteredKg);
        }
#else
        (void)filteredKg;
#endif
      } else if (!rawValid) {
        zeroSum = 0;
        zeroCount = 0;
      } else {
        if (zeroCount == 0) { tareFirst = rawCounts; tareIdentical = true; }
        else if (rawCounts != tareFirst) tareIdentical = false;
        zeroSum += rawCounts;
        if (++zeroCount == 5) {
          tareCounts = (long)(zeroSum / zeroCount);
          tared = true;
          Serial.printf("[LoadCell] Ready and tared. Empty-bin counts: %ld\n", tareCounts);
        }
      }
    }
    if (!tared && (uint32_t)(now - tareStarted) >= 2000UL) {
      zeroSum = 0;
      zeroCount = 0;
      tareStarted = now;
      if ((uint32_t)(now - lastTareWarning) >= 5000UL) {
        lastTareWarning = now;
        Serial.println("[LoadCell] Tare unavailable; retrying in background, weight remains unavailable");
      }
    }
    vTaskDelay(pdMS_TO_TICKS(tared ? 100 : 10));
  }
}

void startLoadCellMonitor() {
  // The HX711 library can yield indefinitely if DOUT disappears during a read.
  // Keep that worker below the control loop and let idle/watchdog work run too.
  if (xTaskCreate(loadCellWorkerTask, "garby-load", 3072, nullptr, 0, nullptr) != pdPASS) {
    Serial.println("[LoadCell] Monitor could not start; weight remains unavailable");
  }
}

static uint8_t smsPriority(const SmsQueuedNotice& entry) {
  if (entry.kind == SmsNoticeKind::EMERGENCY) return 3;
  if (entry.kind == SmsNoticeKind::ROUTE_FAULT && entry.state == 'D') return 2;
  return entry.state == 'D' ? 1 : 0;
}

static bool enqueueSmsNotice(SmsNoticeKind kind, const char* message, char state,
                             bool requireFaultSubmission) {
  if ((uint8_t)kind >= (uint8_t)SmsNoticeKind::COUNT || !message || !message[0] ||
      (state != 'E' && state != 'D' && state != 'U')) return false;
  size_t length = 0;
  // Exclude non-GSM ASCII characters and all GSM extension characters. Every
  // accepted character therefore occupies exactly one default-alphabet septet.
  for (; message[length]; ++length) {
    const unsigned char c = (unsigned char)message[length];
    if (length >= SMS_MESSAGE_MAX || c < 32 || c > 126 ||
        c == '`' || c == '^' || c == '{' || c == '}' || c == '[' || c == ']' ||
        c == '\\' || c == '~' || c == '|') return false;
  }
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&smsMux);
  int slot = -1;
  for (uint8_t i = 0; i < SMS_QUEUE_SIZE; ++i) {
    auto& entry = smsQueueState.entries[i];
    if (entry.used && (uint32_t)(now - entry.createdAt) >= SMS_WINDOW_MS) entry.used = false;
    if (entry.used && entry.kind == kind) {
      if (entry.state == state && strcmp(entry.message, message) == 0) {
        portEXIT_CRITICAL(&smsMux);
        return true;
      }
      slot = i;
      break;
    }
    if (!entry.used && slot < 0) slot = i;
  }
  const bool oppositeInFlight = smsQueueState.inFlight &&
      smsQueueState.inFlightKind == kind && smsQueueState.inFlightState != state;
  if (state != 'E' && smsQueueState.terminalState[(uint8_t)kind] == state && !oppositeInFlight) {
    // A fault that returns before its queued recovery is sent invalidates that
    // recovery. If the recovery is already on the UART, retain a restoring D.
    for (auto& entry : smsQueueState.entries)
      if (entry.used && entry.kind == kind) entry.used = false;
    portEXIT_CRITICAL(&smsMux); return true;
  }
  if (slot < 0) {
    SmsQueuedNotice incoming;
    incoming.kind = kind; incoming.state = state;
    const uint8_t incomingPriority = smsPriority(incoming);
    uint8_t lowestPriority = incomingPriority;
    uint32_t oldestAge = 0;
    for (uint8_t i = 0; i < SMS_QUEUE_SIZE; ++i) {
      const auto& entry = smsQueueState.entries[i];
      const uint32_t age = (uint32_t)(now - entry.createdAt);
      const uint8_t priority = smsPriority(entry);
      if (priority < incomingPriority &&
          (slot < 0 || priority < lowestPriority || (priority == lowestPriority && age > oldestAge))) {
        slot = i; oldestAge = age; lowestPriority = priority;
      }
    }
  }
  if (slot < 0) { portEXIT_CRITICAL(&smsMux); return false; }
  auto& entry = smsQueueState.entries[slot];
  entry = SmsQueuedNotice{};
  entry.used = true; entry.kind = kind; entry.state = state;
  entry.requireFaultSubmission = requireFaultSubmission;
  memcpy(entry.message, message, length + 1);
  entry.createdAt = entry.eligibleAt = now;
  if (state != 'E') {
    const uint8_t stateIndex = state == 'D' ? 0 : 1;
    entry.attempts = smsQueueState.transitionAttempts[(uint8_t)kind][stateIndex];
    if (entry.attempts)
      entry.eligibleAt = smsQueueState.transitionEligibleAt[(uint8_t)kind][stateIndex];
  }
  entry.version = ++smsQueueState.nextVersion;
  portEXIT_CRITICAL(&smsMux);
  return true;
}

bool queueSMSNotice(SmsNoticeKind kind, const char* message, char state) {
  return enqueueSmsNotice(kind, message, state, false);
}

bool queueSMSAlert(const String& message) {
  return queueSMSNotice(SmsNoticeKind::LEGACY, message.c_str());
}

static void resetSmsTransition(SmsNoticeKind kind, char state);
static void queueRouteFaultNotice() {
  if (!operatorEmergencyLatched && !routeFaultNoticeRaised) {
    resetSmsTransition(SmsNoticeKind::ROUTE_FAULT, 'U');
    routeFaultNoticeRaised = queueSMSNotice(SmsNoticeKind::ROUTE_FAULT,
        "GARBY: Route fault. Motors stopped; supervised recovery is required.", 'D');
  }
}

static void cancelPendingSms(SmsNoticeKind kind, char state = 0) {
  portENTER_CRITICAL(&smsMux);
  for (auto& entry : smsQueueState.entries)
    if (entry.used && entry.kind == kind && (!state || entry.state == state)) entry.used = false;
  portEXIT_CRITICAL(&smsMux);
}

static char submittedSmsState(SmsNoticeKind kind) {
  portENTER_CRITICAL(&smsMux);
  const char result = smsQueueState.submittedState[(uint8_t)kind];
  portEXIT_CRITICAL(&smsMux);
  return result;
}

static void queuePairedRecovery(SmsNoticeKind kind, const char* message) {
  portENTER_CRITICAL(&smsMux);
  const bool knownFault = smsQueueState.submittedState[(uint8_t)kind] == 'D';
  const bool submittingFault = smsQueueState.inFlight && smsQueueState.inFlightKind == kind &&
      (smsQueueState.inFlightState == 'D' ||
       (kind == SmsNoticeKind::BLOCKED && smsQueueState.inFlightState == 'E'));
  portEXIT_CRITICAL(&smsMux);
  // This records the current local state while an older fault is on the UART.
  // The worker releases the recovery only after proving that D was submitted.
  if (knownFault || submittingFault) enqueueSmsNotice(kind, message, 'U', true);
}

static void resetSmsTransition(SmsNoticeKind kind, char state) {
  // Unknown/stale data never calls this. Only sustained evidence of the
  // opposite state can give a failed/uncertain transition a fresh budget.
  const uint8_t index = state == 'D' ? 0 : 1;
  portENTER_CRITICAL(&smsMux);
  if (smsQueueState.terminalState[(uint8_t)kind] == state)
    smsQueueState.terminalState[(uint8_t)kind] = 0;
  smsQueueState.transitionAttempts[(uint8_t)kind][index] = 0;
  smsQueueState.transitionEligibleAt[(uint8_t)kind][index] = 0;
  portEXIT_CRITICAL(&smsMux);
}

bool serviceSmsQueueOnce(uint32_t now) {
  // Only the persistent modem task calls this service in production. Enqueue
  // never waits for it, and no critical section includes a UART transaction.
  if (!modemReadyFlag) return false;
  SmsQueuedNotice selected;
  int slot = -1;
  portENTER_CRITICAL(&smsMux);
  uint8_t live = 0;
  for (uint8_t i = 0; i < smsQueueState.attemptCount; ++i)
    if ((uint32_t)(now - smsQueueState.attemptAt[i]) < SMS_WINDOW_MS)
      smsQueueState.attemptAt[live++] = smsQueueState.attemptAt[i];
  smsQueueState.attemptCount = live;
  for (auto& entry : smsQueueState.entries)
    if (entry.used && (uint32_t)(now - entry.createdAt) >= SMS_WINDOW_MS) entry.used = false;
  if (live >= 6 || (smsQueueState.attempted &&
                   (uint32_t)(now - smsQueueState.lastAttemptAt) < SMS_SPACING_MS)) {
    portEXIT_CRITICAL(&smsMux); return false;
  }
  for (uint8_t i = 0; i < SMS_QUEUE_SIZE; ++i) {
    auto& entry = smsQueueState.entries[i];
    if (entry.used && entry.requireFaultSubmission &&
        smsQueueState.submittedState[(uint8_t)entry.kind] != 'D') entry.used = false;
    if (!entry.used || (int32_t)(now - entry.eligibleAt) < 0) continue;
    if (slot < 0 || smsPriority(entry) > smsPriority(selected) ||
        (smsPriority(entry) == smsPriority(selected) &&
         (uint32_t)(now - entry.createdAt) > (uint32_t)(now - selected.createdAt))) {
      slot = i; selected = entry;
    }
  }
  if (slot < 0) { portEXIT_CRITICAL(&smsMux); return false; }
  smsQueueState.attemptAt[smsQueueState.attemptCount++] = now;
  smsQueueState.lastAttemptAt = now; smsQueueState.attempted = true;
  smsQueueState.inFlight = true;
  smsQueueState.inFlightKind = selected.kind;
  smsQueueState.inFlightState = selected.state;
  if (selected.state != 'E')
    ++smsQueueState.transitionAttempts[(uint8_t)selected.kind][selected.state == 'D' ? 0 : 1];
  portEXIT_CRITICAL(&smsMux);
  smsWorkerBusy = true;
  const SmsSubmitResult result = sendSMS(CONTACT_NUMBER, selected.message);
  smsWorkerBusy = false;
  portENTER_CRITICAL(&smsMux);
  smsQueueState.inFlight = false;
  const char submittedState = selected.state == 'E' && selected.kind == SmsNoticeKind::BLOCKED ? 'D' : selected.state;
  if (result == SmsSubmitResult::SUBMITTED && submittedState != 'E')
    smsQueueState.submittedState[(uint8_t)selected.kind] = submittedState;
  if (selected.state != 'E') {
    const uint8_t index = selected.state == 'D' ? 0 : 1;
    if (result == SmsSubmitResult::RETRYABLE_FAILURE && selected.attempts == 0)
      smsQueueState.transitionEligibleAt[(uint8_t)selected.kind][index] = (uint32_t)millis() + SMS_RETRY_MS;
    else smsQueueState.terminalState[(uint8_t)selected.kind] = selected.state;
  }
  auto& entry = smsQueueState.entries[slot];
  // A newer transition can replace an in-flight notice. Its state and retry
  // budget belong to that newer transition and must survive the old outcome.
  if (entry.used && entry.version == selected.version) {
    if (result == SmsSubmitResult::RETRYABLE_FAILURE && selected.attempts == 0) {
      entry.attempts = 1;
      entry.eligibleAt = (uint32_t)millis() + SMS_RETRY_MS;
    } else entry.used = false;
  }
  portEXIT_CRITICAL(&smsMux);
  return true;
}

static void observeNotice(NoticeMonitor& monitor, char value, uint32_t now) {
  if (monitor.value != value) { monitor.value = value; monitor.since = now; }
}

bool parseHealthStatus(const String& packet) {
  if (packet.length() != 16 || !packet.startsWith("[HEALTH:1:") || packet.charAt(15) != ']') return false;
  for (uint8_t i = 0; i < 5; ++i) {
    const char value = packet.charAt(10 + i);
    if (value != 'U' && value != 'D' && value != 'X') return false;
  }
  const uint32_t now = (uint32_t)millis();
  if (healthPacketSeen && (uint32_t)(now - healthPacketAtMs) > 15000UL)
    for (auto& monitor : healthMonitors) observeNotice(monitor, 'X', now);
  healthPacketSeen = true; healthPacketAtMs = now;
  for (uint8_t i = 0; i < 5; ++i) observeNotice(healthMonitors[i], packet.charAt(10 + i), now);
  return true;
}

static void monitorNotice(NoticeMonitor& monitor, SmsNoticeKind kind,
                          uint32_t now, uint32_t downMs, uint32_t upMs,
                          const char* downMessage, const char* upMessage) {
  if (monitor.value == 'X') { cancelPendingSms(kind); return; }
  if (monitor.value == 'D') {
    cancelPendingSms(kind, 'U');
    if ((uint32_t)(now - monitor.since) >= downMs) {
      resetSmsTransition(kind, 'U');
      queueSMSNotice(kind, downMessage, 'D');
    }
  } else {
    cancelPendingSms(kind, 'D');
    if ((uint32_t)(now - monitor.since) >= upMs) {
      resetSmsTransition(kind, 'D');
      if (submittedSmsState(kind) == 'D') queueSMSNotice(kind, upMessage, 'U');
    }
  }
}

void serviceNoticeMonitoring(uint32_t now) {
  if (healthPacketSeen && (uint32_t)(now - healthPacketAtMs) > 15000UL)
    for (auto& monitor : healthMonitors) observeNotice(monitor, 'X', now);
  static const SmsNoticeKind kinds[5] = {SmsNoticeKind::INTERNET, SmsNoticeKind::CLOUD,
      SmsNoticeKind::LIDAR, SmsNoticeKind::SENSORS, SmsNoticeKind::THERMAL};
  static const uint32_t faultMs[5] = {30000, 60000, 15000, 30000, 10000};
  static const char* const downMessages[5] = {
      "GARBY: Internet unavailable on the Pi. Local robot safety remains active.",
      "GARBY: Cloud connection unavailable on the Pi. Local robot safety remains active.",
      "GARBY: LiDAR data unavailable or unhealthy. Check the Pi and LiDAR.",
      "GARBY: Bin sensor UART data unavailable or invalid. Check the sensor controller.",
      "GARBY: Thermal warning on the Pi: high temperature or active throttling."};
  static const char* const upMessages[5] = {"GARBY: Internet connection recovered.",
      "GARBY: Cloud connection recovered.", "GARBY: LiDAR data recovered.",
      "GARBY: Bin sensor UART data recovered.", "GARBY: Thermal condition recovered on the Pi."};
  for (uint8_t i = 0; i < 5; ++i)
    monitorNotice(healthMonitors[i], kinds[i], now, faultMs[i], i == 4 ? 30000UL : 10000UL,
                  downMessages[i], upMessages[i]);
  const bool freshLink = bridgeLinkObserved && bridgeLinkUp &&
      (uint32_t)(now - lastBridgeRxMs) <= BRIDGE_RX_STALE_MS;
  observeNotice(linkMonitor, bridgeLinkObserved ? (freshLink ? 'U' : 'D') : 'X', now);
  monitorNotice(linkMonitor, SmsNoticeKind::LINK, now, 10000UL, 10000UL,
      "GARBY: Pi/controller link unavailable. Check BLE and the controller connection.",
      "GARBY: Pi/controller link recovered. Motion still requires fresh safety clearance.");
}

bool smsAlertBusy() {
  return smsWorkerBusy || modemServiceBusy;
}

bool modemReady() {
  return modemReadyFlag;
}

// ============================================================
// NEW: requestStatus() – sends request to RasPi via BLE bridge
// ============================================================
void requestStatus() {
  const unsigned long now = millis();
  if (lastStatusRequestMs != 0 &&
      now - lastStatusRequestMs < REQUEST_STATUS_MIN_INTERVAL_MS) {
    return;
  }
  lastStatusRequestMs = now;
  ESP_Serial.println("[REQUEST-STATUS]");
}

void serviceBridgeRecovery() {
  const unsigned long now = millis();
  const bool rxStale = lastBridgeRxMs == 0 ||
                       now - lastBridgeRxMs > BRIDGE_RX_STALE_MS;
  // A parser/protocol fault can revoke the startup handshake while ordinary
  // path traffic keeps UART fresh. Re-handshake at IDLE so manual start can
  // recover without resetting the controllers or a moving heading segment.
  const bool needsStartupHandshake = garbyState == GarbyState::IDLE &&
                                     !manualStartLinkReady;
  if (!rxStale && !needsStartupHandshake) return;

  lastConnected = false;
  manualStartLinkReady = false;
  if (lastReadyRecoveryMs != 0 &&
      now - lastReadyRecoveryMs < BRIDGE_RECOVERY_INTERVAL_MS) {
    return;
  }
  lastReadyRecoveryMs = now;
  // [MCU READY] tells the bridge this controller restarted, so it drops the
  // straight-run heading. That is fine at IDLE, where the startup handshake also
  // needs renewing. During a route, silence usually just means a BLE outage, so
  // only re-announce ourselves in case the bridge itself rebooted.
  ESP_Serial.println(garbyState == GarbyState::IDLE ? "[MCU READY]" : "[MCU ALIVE]");
}

void responsiveDelay(unsigned long durationMs) {
  const unsigned long started = millis();
  while (millis() - started < durationMs) {
    pollESP();
    serviceFrontRange();
    serviceBridgeRecovery();
    enforcePathWatchdog();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// SENSOR:US=<cm>|AUTO=<0|1>[|GAS=1][|ARM=1]|Q=<bin><gas>, about once a second.
// US and GAS include hysteresis. Each Q digit is 1 only with ten seconds of measured evidence.
// AUTO=1 offers a dispatch from Base. ARM=1 follows a manual place setting.
struct PiSensorFrame {
  bool base, binKnown, binFull, gasHigh, arm;
  bool binQualified, gasQualified;
};
static bool parsePiSensorFrame(const String& packet, PiSensorFrame& frame) {
  constexpr char prefix[] = "SENSOR:US=";
  if (!packet.startsWith(prefix)) return false;
  const char* start = packet.c_str() + sizeof(prefix) - 1;
  char* end = nullptr;
  const float distanceCm = strtof(start, &end);
  if (end == start || start + strspn(start, "0123456789.") != end || !isfinite(distanceCm)) return false;
  if (distanceCm != 999.0f && (distanceCm <= 0.0f || distanceCm > 600.0f)) return false;
  if (strncmp(end, "|AUTO=0", 7) != 0 && strncmp(end, "|AUTO=1", 7) != 0) return false;
  frame.base = end[6] == '1';
  const char* rest = end + 7;
  frame.gasHigh = strncmp(rest, "|GAS=1", 6) == 0;
  if (frame.gasHigh) rest += 6;
  frame.arm = strncmp(rest, "|ARM=1", 6) == 0;
  if (frame.arm) rest += 6;
  frame.binKnown = distanceCm != 999.0f;  // no level is neither full nor empty
  frame.binFull = distanceCm <= BIN_FULL_DISTANCE_CM;
  frame.binQualified = frame.gasQualified = false;
  if (*rest == '\0') return true;  // older Pi: retain its Base offer for the local load cell
  if (strncmp(rest, "|Q=", 3) != 0 ||
      (rest[3] != '0' && rest[3] != '1') ||
      (rest[4] != '0' && rest[4] != '1') || rest[5] != '\0') return false;
  frame.binQualified = rest[3] == '1';
  frame.gasQualified = rest[4] == '1';
  return (!frame.binQualified || frame.binFull) && (!frame.gasQualified || frame.gasHigh);
}

// ============================================================
// STATE MACHINE HELPERS
// ============================================================

// ── pollESP ──────────────────────────────────────────────────
// Reads all pending messages from ESP_Serial in non-blocking fashion,
// updates global path/sensor/reset state, and sends ACK_MSG back.
static String uartRxBuffer = "";
static String lastStopReason = "";
static String lastReportedMotion = "";
static bool haltWaitingForClearance = false;
static bool haltRequiresLocal = false;
static bool uartRxReserved = false;
static bool uartDiscardUntilNewline = false;
static bool uartCarriageReturnSeen = false;
static bool goEvidenceSeen = false;
static uint32_t lastGoEvidenceMs = 0;
static void reportMotionStatus(bool force = false);

static void resetGoEvidence() {
  clearPathCommandCount = 0;
  goEvidenceSeen = false;
}

// Name what actually holds the robot: a lost MPU reference needs supervised
// alignment, and reporting it as a LiDAR block sends the operator the wrong way.
static String motionHoldReason(const char* linkReason) {
  if (lastStopReason.indexOf("MPU") >= 0) return "MPU:HEADING_UNAVAILABLE (bridge MPU recovering)";
  if (lastStopReason.indexOf("TURN") >= 0) return "PATH:TURN_CLEARANCE from LiDAR";
  if (lastStopReason.indexOf("BACK_UNCONFIRMED") >= 0)
    return "LINK:BACKING_NOT_CONFIRMED (bridge firmware without reverse parking?)";
  if (lastStopReason.indexOf("BACK") >= 0) return "PATH:BACK_CLEARANCE from LiDAR (rear)";
  return linkFaultActive ? linkReason : "PATH:BLOCKED from LiDAR";
}

static void latchUartFault() {
  abortDeveloperTest("UART_FAULT");
  // Parser context only invalidates permission. The motion loop owns braking,
  // avoiding recursive pollESP() calls from controlledStopMotors().
  shouldStop = true;
  manualStartLinkReady = false;
  linkFaultActive = true;
  pathCommandSeen = false;
  resetGoEvidence();
}

static void noteBridgeRx() {
  const uint32_t now = (uint32_t)millis();
  if (bridgeLinkObserved && bridgeLinkUp &&
      (uint32_t)(now - lastBridgeRxMs) > BRIDGE_RX_STALE_MS)
    observeNotice(linkMonitor, 'D', now);
  lastBridgeRxMs = now;
  lastConnected = true;
}

bool pathCommandFresh() {
  if (testBypassesPath()) return !developerFailure.length() && millis() - developerLeaseAt <= developerLeaseMs();
  return pathCommandSeen &&
         (millis() - lastPathCommandMs <= PATH_COMMAND_TIMEOUT_MS);
}

void enforcePathWatchdog() {
  if (garbyState == GarbyState::IDLE) return;
  if (pathCommandFresh()) return;
  if (!shouldStop || !linkFaultActive) {
    Serial.println("[SAFETY] Path command stale/missing -- latching STOP");
  }
  shouldStop = true;
  linkFaultActive = true;
  resetGoEvidence();
  reportMotionStatus();
}

static void sendOperatorStatus() {
  // RESUME=1: an emergency stop interrupted a route that "Continue run" can finish.
  ESP_Serial.println("[OP STATUS:1:ESTOP=" + String(operatorEmergencyLatched ? 1 : 0) +
                     ":SONAR=" + String(operatorSonarEnabled ? 1 : 0) +
                     ":RESUME=" + String(operatorEmergencyLatched && routeResume.available() ? 1 : 0) +
                     // REV=1: "Reverse to start" can take the robot back along that route.
                     ":REV=" + String(operatorEmergencyLatched && routeResume.reverseAvailable() ? 1 : 0) + "]");
}

static void serviceOperatorReboot() {
  if (!operatorRebootScheduled ||
      (long)(millis() - operatorRebootAtMs) < 0) return;
  emergencyStopMotors();
  ESP.restart();
}

static bool manualStartConnectionReady() {
  return manualStartLinkReady && lastConnected &&
         millis() - lastBridgeRxMs <= BRIDGE_RX_STALE_MS;
}

// ============================================================
// BIN THRESHOLDS: BUZZER ALARM AND AUTOMATIC RUN (owner, 2026-11-25)
// ============================================================
// Weight from the local load cell; bin level and gas confirmed by the Pi. The alarm never
// depends on whether GARBY may drive: before this, a threshold made no sound at all, and bin
// and gas evidence did not even reach this controller unless a run was allowed.
enum ThresholdBit : uint8_t { THRESHOLD_WEIGHT = 1, THRESHOLD_BIN = 2, THRESHOLD_GAS = 4 };
struct ThresholdAlert {
  bool active, below;
  uint32_t belowSinceMs, knownMs;
};
static ThresholdAlert weightAlert = {false, false, 0, 0};
static ThresholdAlert binAlert = {false, false, 0, 0};
static ThresholdAlert gasAlert = {false, false, 0, 0};
static uint32_t lastBuzzerAlarmMs = 0;       // the last alarm or reminder
static uint32_t thresholdsOverMs = 0;        // the last time any threshold was over
static uint8_t reportedThresholds = 0;
static const char* reportedAutoWait = "";
static uint32_t autoWaitReportedMs = 0;
static bool autoStartPending = false;        // the warning before an automatic run is sounding
static uint32_t autoStartSinceMs = 0, autoStartOkMs = 0, autoStartWarnedMs = 0;
static bool autoStartWarned = false;

// True when the threshold has just been reached.
static bool updateThreshold(ThresholdAlert& alert, ThresholdEvidence evidence, uint32_t now) {
  if (evidence == ThresholdEvidence::OVER || evidence == ThresholdEvidence::BETWEEN) {
    const bool rising = evidence == ThresholdEvidence::OVER && !alert.active;
    if (rising) alert.active = true;
    alert.below = false;
    alert.knownMs = now;
    return rising;
  }
  if (evidence == ThresholdEvidence::BELOW) {
    if (!alert.below) { alert.below = true; alert.belowSinceMs = now; }
    alert.knownMs = now;
    if (now - alert.belowSinceMs >= THRESHOLD_CLEAR_MS) alert.active = false;
    return false;
  }
  alert.below = false;  // silence is neither over nor below
  if (now - alert.knownMs >= THRESHOLD_UNKNOWN_CLEAR_MS) alert.active = false;
  return false;
}

static bool piSensorsFresh(uint32_t now) {
  return piSensors.seen && now - piSensors.atMs <= PI_SENSOR_MAX_AGE_MS;
}

static ThresholdEvidence piEvidence(bool known, bool held, bool qualified, uint32_t now) {
  if (!known || !piSensorsFresh(now)) return ThresholdEvidence::UNKNOWN;
  if (qualified) return ThresholdEvidence::OVER;
  return held ? ThresholdEvidence::BETWEEN : ThresholdEvidence::BELOW;
}

static uint8_t thresholdBits() {
  return (weightAlert.active ? THRESHOLD_WEIGHT : 0) | (binAlert.active ? THRESHOLD_BIN : 0) |
         (gasAlert.active ? THRESHOLD_GAS : 0);
}

// Thresholds over right now, on evidence that is still arriving: what may start a run.
static uint8_t thresholdTriggers(uint32_t now) {
  const bool fresh = piSensorsFresh(now);
  return (weightAlert.active && weightEvidence() == ThresholdEvidence::OVER ? THRESHOLD_WEIGHT : 0) |
         (binAlert.active && fresh && piSensors.binQualified ? THRESHOLD_BIN : 0) |
         (gasAlert.active && fresh && piSensors.gasQualified ? THRESHOLD_GAS : 0);
}

// Why a threshold cannot start the route now, or nullptr. An emergency stop is always first,
// except in the reason told to the Pi (stopLast): there it is named only when nothing else of
// this controller's own holds the run, and the Pi may then release it (owner, 2026-12-03).
static const char* automaticRunBlock(uint32_t now, bool stopLast = false) {
  const bool stopped = operatorEmergencyLatched || lastStopReason == "STOP:OPERATOR";
  if (stopped && !stopLast) return "EMERGENCY_STOP";
  if (garbyState != GarbyState::IDLE || outboundComplete) return "NOT_IDLE";
  if (operatorRebootScheduled) return "RESTARTING";
  if (routeFaultLatched || resetQueued) return "ROUTE_FAULT";
  if (!stepper1 || !stepper2) return "MOTORS_UNAVAILABLE";
  if (motorsRunning()) return "MOVING";
  if (operatorManualStartRequired) return automaticHeldUntilClear ? "SENT_BACK" : "MOVED_BY_HAND";
  if (!manualStartConnectionReady()) return "NOT_CONNECTED";
  if (!heading.headingReady(now)) return "HEADING";
  if (stopped) return "EMERGENCY_STOP";
  if (!piSensorsFresh(now) || !piSensors.base) return "NOT_OFFERED";  // the Pi offers none while stopped
  return nullptr;
}

// A late BLE write or one missed gyro sample: the warning may ride over it, never the start.
static bool briefAutoBlock(const char* block) {
  return block == nullptr || strcmp(block, "NOT_OFFERED") == 0 || strcmp(block, "HEADING") == 0 ||
         strcmp(block, "NOT_CONNECTED") == 0;
}

static void cancelAutomaticStart() { autoStartPending = false; }

// A Developer test or arrow that drove the wheels may have left the Base: GARBY's place is
// no longer certain, so no threshold starts it until the operator says so.
static void holdAutomaticRuns(bool moved) {
  cancelAutomaticStart();
  if (!moved) return;
  operatorManualStartRequired = true;
  automaticHeldUntilClear = false;
}

static void noteAutomaticRunChosen() {
  // The operator chose a run (or where GARBY stands): thresholds may start the next one.
  operatorManualStartRequired = false;
  automaticHeldUntilClear = false;
}

static void notePiSensorFrame(const PiSensorFrame& frame, uint32_t now) {
  piSensors.seen = true;
  piSensors.atMs = now;
  piSensors.base = frame.base;
  piSensors.binKnown = frame.binKnown;
  piSensors.binFull = frame.binFull;
  piSensors.gasHigh = frame.gasHigh;
  piSensors.binQualified = frame.binQualified;
  piSensors.gasQualified = frame.gasQualified;
  if (frame.arm && garbyState == GarbyState::IDLE) noteAutomaticRunChosen();
}

static void printThresholdLine(uint8_t bits) {
  ESP_Serial.printf("[AUTO ALARM:%s]\n",
      bits == 0 ? "NONE" :
      bits == THRESHOLD_WEIGHT ? "WEIGHT" : bits == THRESHOLD_BIN ? "BIN" : bits == THRESHOLD_GAS ? "GAS" :
      bits == (THRESHOLD_WEIGHT | THRESHOLD_BIN) ? "WEIGHT+BIN" :
      bits == (THRESHOLD_WEIGHT | THRESHOLD_GAS) ? "WEIGHT+GAS" :
      bits == (THRESHOLD_BIN | THRESHOLD_GAS) ? "BIN+GAS" : "WEIGHT+BIN+GAS");
}

static void soundThresholdAlarm(uint32_t now) {
  buzzerAlert(BuzzerAlert::THRESHOLD);
  lastBuzzerAlarmMs = now;
}

// The current alarm and what it waits for, for a Pi that has just (re)connected.
static void reportThresholds() {
  if (reportedThresholds == 0) return;
  printThresholdLine(reportedThresholds);
  if (reportedAutoWait[0]) ESP_Serial.printf("[AUTO WAIT:%s]\n", reportedAutoWait);
}

// From pollESP(), so in every motion, hold, idle and emergency-stop loop.
static void serviceThresholds() {
  const uint32_t now = (uint32_t)millis();
  const auto weight = weightEvidence();
  const auto bin = piEvidence(piSensors.binKnown, piSensors.binFull, piSensors.binQualified, now);
  const auto gas = piEvidence(true, piSensors.gasHigh, piSensors.gasQualified, now);
  bool reached = updateThreshold(weightAlert, weight, now);
  reached = updateThreshold(binAlert, bin, now) || reached;
  reached = updateThreshold(gasAlert, gas, now) || reached;
  const uint8_t bits = thresholdBits();
  if (reached) {
    soundThresholdAlarm(now);
  } else if (bits && garbyState == GarbyState::IDLE && now - lastBuzzerAlarmMs >= BUZZER_REMIND_EVERY_MS) {
    buzzerAlert(BuzzerAlert::REMINDER);
    lastBuzzerAlarmMs = now;
  }
  if (bits != reportedThresholds) {
    reportedThresholds = bits;
    printThresholdLine(bits);
    Serial.printf("[THRESHOLD] weight=%d bin=%d gas=%d\n", weightAlert.active ? 1 : 0,
                  binAlert.active ? 1 : 0, gasAlert.active ? 1 : 0);
  }
  if (bits || weight == ThresholdEvidence::BETWEEN ||
      bin == ThresholdEvidence::BETWEEN || gas == ThresholdEvidence::BETWEEN) thresholdsOverMs = now;
  else if (automaticHeldUntilClear && now - thresholdsOverMs >= THRESHOLD_CLEAR_MS)
    noteAutomaticRunChosen();  // the bin was emptied after the reverse run
  // What keeps a reached threshold from starting the run, named once per change.
  const char* wait = "";
  if (bits && garbyState == GarbyState::IDLE) {
    const char* block = automaticRunBlock(now, true);
    if (block) wait = block;
  }
  if (strcmp(wait, reportedAutoWait) != 0 && now - autoWaitReportedMs >= 2000UL) {
    reportedAutoWait = wait;
    autoWaitReportedMs = now;
    ESP_Serial.printf("[AUTO WAIT:%s]\n", wait[0] ? wait : "NONE");
  }
}

// IDLE only (loop()). Any threshold starts the outbound route by itself: first the alarm for
// AUTO_START_WARNING_MS, with every gate still open at its end, then the normal route behind
// the normal motion gates. An emergency stop during the warning ends it.
void serviceAutomaticDisposal() {
  const uint32_t now = (uint32_t)millis();
  const uint8_t triggers = thresholdTriggers(now);
  const char* block = automaticRunBlock(now);
  if (autoStartPending && now - autoStartOkMs > AUTO_START_GAP_MS) cancelAutomaticStart();
  if (!triggers || block) {
    if (!briefAutoBlock(block)) cancelAutomaticStart();
    return;
  }
  autoStartOkMs = now;
  if (!autoStartPending) {
    if (autoStartWarned && now - autoStartWarnedMs < AUTO_START_RETRY_MS) return;
    autoStartPending = true;
    autoStartWarned = true;
    autoStartSinceMs = autoStartWarnedMs = now;
    soundThresholdAlarm(now);
    ESP_Serial.println("[AUTO START]");
    Serial.println("[THRESHOLD] Automatic run starts after the alarm");
    return;
  }
  if (now - autoStartSinceMs < AUTO_START_WARNING_MS) return;
  if (now - piSensors.atMs > AUTO_START_OFFER_MAX_AGE_MS) return;  // the next frame decides

  const char* cause = "[AUTO DISPOSAL:LOAD_CELL]";
  const char* notice = "GARBY: Load threshold reached. Outbound run requested; motion awaits safety clearance.";
  if (triggers & THRESHOLD_BIN) {
    cause = "[AUTO DISPOSAL:BIN_LEVEL]";
    notice = "GARBY: Bin fill threshold reached. Outbound run requested; motion awaits safety clearance.";
  } else if (triggers & THRESHOLD_GAS) {
    cause = "[AUTO DISPOSAL:GAS]";
    notice = "GARBY: Bin gas threshold reached. Outbound run requested; motion awaits safety clearance.";
  }

  cancelAutomaticStart();
  forgetPiOffer();
  returnComplete = false;
  routeResume.discard();
  garbyState = GarbyState::RUNNING;
  ESP_Serial.println("[RUNNING]");
  ESP_Serial.println(cause);
  Serial.println(cause);
  queueSMSNotice(SmsNoticeKind::TRIP, notice);
}

static void reportMotionStatus(bool force) {
  String reason;
  if (operatorEmergencyLatched) reason = "EMERGENCY_STOP";
  else if (routeFaultLatched) reason = "ROUTE_FAULT";
  else if (!stepper1 || !stepper2) reason = "MOTORS_UNAVAILABLE";
  else if (developerExecuting && headingFeedbackRequired() && !heading.headingReady(millis())) reason = "STOP:MPU";
  else if (!pathCommandFresh()) reason = "WAITING_FOR_PATH";
  else if (shouldStop) reason = lastStopReason.length() ? lastStopReason : String("WAITING_FOR_PATH");
  // A local hold stays named until its clearance is met; then it is only confirming
  // (2026-12-04: every straight's start showed "obstacle" while its first coverage was
  // confirmed).
  else if ((!frontRangeMapActive() && frontObstacleDetected()) ||
           (haltWaitingForClearance && haltRequiresLocal && !sonarClearForResume())) {
    reason = lookPhase != LookPhase::OFF ?
                 (lookVerdict == FrontRangeSweep::Look::MOVING ? "LOCAL_MOVING" : "LOCAL_LOOK") :
             !frontRangeCoverageFresh() ?
                 (tofInitialized && routeFrontRangeActive() ? "TOF_COVERAGE" : "TOF_UNAVAILABLE") :
             frontRangeSweep.thinHolding(millis(), frontRangePath()) ? "LOCAL_THIN" : "LOCAL_OBSTACLE";
  }
  else if (haltWaitingForClearance) reason = "CONFIRMING_CLEARANCE";
  else if (parkingHoldReason) reason = parkingHoldReason;
  else reason = "CLEAR";
  if (force || reason != lastReportedMotion) {
    lastReportedMotion = reason;
    ESP_Serial.println("[MOTION:" + reason + "]");
  }
}

// Which selected sensor is holding a developer test, as an [A-Z_] wire code for the
// Pi's plain-language message. Telemetry only: the gates themselves are unchanged.
static const char* developerHoldCode(const char* fallback) {
  if (testBypassesPath() && !pathCommandFresh()) return "LEASE_EXPIRED";
  if (headingFeedbackRequired() && !heading.headingReady((uint32_t)millis())) return "HELD_MPU";
  if (shouldStop && lastStopReason.indexOf("MPU") >= 0) return "HELD_MPU";
  if (frontObstacleDetected() || (haltWaitingForClearance && haltRequiresLocal)) return "HELD_SONAR";
  // The backward test's own rear check (the bridge's R=C, the Pi's rear box and bands).
  if (backingActive && (shouldStop || !pathCommandFresh()) && lastStopReason.startsWith("STOP:BACK"))
    return "HELD_REAR";
  if (shouldStop || !pathCommandFresh()) return "HELD_LIDAR";
  return fallback;
}

// RunStart: wheel positions at the start of step k (k == runCount: the end of the list).
static void runBoundary(uint8_t k, long* b1, long* b2) {
  long p1 = runOrigin1, p2 = runOrigin2;
  for (uint8_t i = 0; i < k && i < runCount; ++i) { p1 += runSteps[i].d1; p2 += runSteps[i].d2; }
  *b1 = p1; *b2 = p2;
}
// Steps of step runIndex already travelled (both wheels move equally far in every step).
static int32_t runDoneInStep() {
  if (!stepper1 || !stepper2 || runIndex >= runCount) return 0;
  long b1 = 0, b2 = 0;
  runBoundary(runIndex, &b1, &b2);
  const long done = (labs(stepper1->getCurrentPosition() - b1) + labs(stepper2->getCurrentPosition() - b2) + 1) / 2;
  return (int32_t)min(done, (long)runSteps[runIndex].steps);
}
// The saved list, wherever it ended or stopped, so a Pi that restarted can show it and
// offer Continue run / Reverse to start. [RUN SAVED:0]: nothing saved.
static void reportRunSaved() {
  if (!runSaved) { ESP_Serial.println("[RUN SAVED:0]"); return; }
  ESP_Serial.printf("[RUN SAVED:%s:%u:%ld:%lu:%lu:%s]\n", runSavedId.c_str(), (unsigned)runIndex,
                    (long)runDoneInStep(), (unsigned long)runSpeedHz, (unsigned long)runAccel,
                    runProgram.c_str());
}
// Any other motion (a route, a bench test, the remote) moves the wheels away from the
// saved place, so the list could no longer be continued or undone exactly.
void discardRunCheckpoint() {
  runSaved = false;
  runSavedId = "";
}

// Which firmware runs and why this board last started (2026-11-27). The Pi's log then names a
// brownout or a crash, and whether this board was flashed, without a USB cable. Telemetry only.
static const char* executorResetLabel() {
#if defined(ARDUINO_ARCH_ESP32)
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXTERNAL";
    case ESP_RST_SW:        return "SOFTWARE";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WATCHDOG";
    case ESP_RST_TASK_WDT:  return "TASK_WATCHDOG";
    case ESP_RST_WDT:       return "WATCHDOG";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "OTHER";
  }
#else
  return "UNKNOWN";
#endif
}

// Sent when a Bluetooth session starts and again with a status reply at least 5 s later, in
// case the first was lost in the connection burst. Older Pi software ignores the line.
static uint8_t executorBootReportsDue = 0;
static uint32_t executorBootReportAtMs = 0;
static void serviceExecutorBootReport() {
  const uint32_t now = (uint32_t)millis();
  if (executorBootReportsDue == 0 || (int32_t)(now - executorBootReportAtMs) < 0) return;
  --executorBootReportsDue;
  executorBootReportAtMs = now + 5000UL;
  ESP_Serial.printf("[EXECUTOR BOOT:FW=%s:RESET=%s:UP_S=%lu]\n", EXECUTOR_BUILD_ID,
                    executorResetLabel(), (unsigned long)(now / 1000UL));
}

static void reportRobotStatus() {
  serviceExecutorBootReport();
  // Replay the whole turn scope, including holds, before announcing readiness.
  // A restarted bridge has no RAM history of the original TURN:START notice.
  ESP_Serial.println(spinSonarCheck ? "[TURN:START]" : "[TURN:END]");
  // The backing scope too (2026-11-16): the bridge needs R=C inside it.
  ESP_Serial.println(backingActive ? "[BACK:START]" : "[BACK:END]");
  // This capability/heartbeat crosses both UART directions and BLE. It
  // never waits for a load-cell, bin sensor, modem, or cloud reading.
  if (manualStartConnectionReady()) {
    ESP_Serial.println("[SYSTEM READY]");
    // Capability + fresh idle eligibility only. This never grants GO and
    // deliberately does not depend on bin level, gas or load readings.
    if (garbyState == GarbyState::IDLE && !outboundComplete &&
        !routeFaultLatched && !resetQueued && !operatorEmergencyLatched &&
        stepper1 && stepper2) ESP_Serial.println("[DISPOSAL READY:1]");
  }
  if (manualStartConnectionReady() && garbyState == GarbyState::IDLE &&
      !operatorEmergencyLatched && !routeFaultLatched && !resetQueued &&
      !outboundComplete && stepper1 && stepper2) ESP_Serial.println("[TEST READY:1]");
  float rawWall = 0.0f;
  const bool walls = heading.wallMeasurement(millis(), &rawWall);
  ESP_Serial.printf("[TEST DATA:M=%d:Y=%ld:W=%d:H=%ld]\n",
                    heading.headingReady(millis()) ? 1 : 0, lroundf(heading.heading() * 100.0f),
                    walls ? 1 : 0, lroundf(rawWall * 100.0f));
  reportRunSaved();
  // The phone's general status (owner, 2026-11-19): SIM module, motor step outputs and
  // load cell. Telemetry only, like the rest of this reply; it never grants motion.
  float partLoadKg = 0.0f;
  const bool partLoadValid = getLoadCellSample(partLoadKg);
  ESP_Serial.printf("[PARTS SIM=%c MOT=%d LOAD=%d]\n", (char)modemPartCode,
                    (stepper1 && stepper2) ? 1 : 0, partLoadValid ? 1 : 0);
  reportThresholds();
  if (garbyState == GarbyState::TESTING) ESP_Serial.println("[TESTING]");
  else if (routeFaultLatched) ESP_Serial.println("[ROUTE FAULT]");
  else if (outboundComplete) ESP_Serial.println("[OUTBOUND COMPLETE]");
  else if (garbyState == GarbyState::RETURNING) ESP_Serial.println("[RETURNING]");
  else if (garbyState == GarbyState::REVERSING) ESP_Serial.println("[REVERSING]");
  else if (garbyState == GarbyState::RUNNING) ESP_Serial.println("[RUNNING]");
  else {
    ESP_Serial.println("[IDLE]");
    if (returnComplete) ESP_Serial.println("[RETURN COMPLETE]");
  }
  reportMotionStatus(true);
  sendOperatorStatus();
}

bool serviceOperatorStop() {
  if (!operatorEmergencyLatched) return false;
  emergencyStopMotors();
  if (developerQueued && !developerExecuting) {
    developerFailure = "EMERGENCY_STOP";
    developerOutcome = "FAILED";
    developerQueued = false;
    sendDeveloperOutcome();
  }
  const bool changed = garbyState != GarbyState::IDLE || outboundComplete;
  if (changed) returnComplete = false;
  garbyState = GarbyState::IDLE;
  outboundComplete = false;
  resetQueued = false;
  routeFaultLatched = false;
  shouldStop = true;
  if (changed) reportRobotStatus();
  return true;
}

static void sendStartOutcome() {
  if (startAccepted) ESP_Serial.println("[START ACK:" + startRequestId + "]");
  else ESP_Serial.println("[START FAILED:" + startRequestId + ":" + startFailure + "]");
}

static bool testNumber(const String& value, uint64_t* out, bool zero = false) {
  if (!value.length() || value.length() > 16 || (value.length() > 1 && value.charAt(0) == '0')) return false;
  uint64_t number = 0;
  for (unsigned i = 0; i < value.length(); ++i) {
    const char c = value.charAt(i);
    if (c < '0' || c > '9') return false;
    number = number * 10 + (unsigned)(c - '0');
  }
  if (!zero && !number) return false;
  *out = number;
  return true;
}
static void sendDeveloperOutcome() {
  ESP_Serial.println("[TEST " + developerOutcome + ":" + developerId +
                     (developerOutcome == "FAILED" ? ":" + developerFailure : String("")) + "]");
}
// RunStart requests: [TEST:<id>:P:<speed>:<accel>:<op><steps>,...] (op F, B, L, R or C,
// 1..RUN_MAX_STEP steps, 1..RUN_MAX_STEPS of them), or [TEST:<id>:C:<run>] / [TEST:<id>:U:<run>]
// to continue or undo the saved list <run>. Returns nullptr when well formed.
struct RunPlan {
  uint8_t count = 0;
  RunStep steps[RUN_MAX_STEPS];
  uint32_t speed = 0, accel = 0;
  String program, from;
};
static const char* parseRunCommand(const String& message, int fieldsAt, char action, RunPlan* plan) {
  const String fields = message.substring(fieldsAt + 1, message.length() - 1);
  uint64_t value = 0;
  if (action != 'P') {
    if (fields.indexOf(':') >= 0 || !testNumber(fields, &value)) return "INVALID_RUN";
    plan->from = fields;
    return nullptr;
  }
  const int s = fields.indexOf(':'), t = fields.indexOf(':', s + 1);
  if (s < 0 || t < 0 || fields.indexOf(':', t + 1) >= 0) return "INVALID_RUN";
  if (!testNumber(fields.substring(0, s), &value) || value < RUN_MIN_SPEED_HZ || value > RUN_MAX_SPEED_HZ)
    return "INVALID_RUN";
  plan->speed = (uint32_t)value;
  if (!testNumber(fields.substring(s + 1, t), &value) || value < RUN_MIN_ACCEL || value > RUN_MAX_ACCEL)
    return "INVALID_RUN";
  plan->accel = (uint32_t)value;
  plan->program = fields.substring(t + 1);
  int at = 0;
  while (true) {
    if (plan->count >= RUN_MAX_STEPS) return "INVALID_RUN";
    const int comma = plan->program.indexOf(',', at);
    const String item = plan->program.substring(at, comma < 0 ? plan->program.length() : comma);
    if (item.length() < 2 || String("FBLRC").indexOf(item.charAt(0)) < 0 ||
        !testNumber(item.substring(1), &value) || value > RUN_MAX_STEP) return "INVALID_RUN";
    const int32_t n = (int32_t)value;
    RunStep& step = plan->steps[plan->count++];
    step.op = item.charAt(0);
    step.steps = n;
    // Spins use the current guess of which motor is the left wheel, as the remote does.
    const int32_t left = step.op == 'L' ? -n : step.op == 'R' ? n : step.op == 'B' ? -n : n;
    const int32_t right = step.op == 'L' ? n : step.op == 'R' ? -n : left;
    step.d1 = heading.motor1IsLeft() ? left : right;
    step.d2 = heading.motor1IsLeft() ? right : left;
    if (comma < 0) break;
    at = comma + 1;
  }
  return nullptr;
}
static bool processDeveloperCommand(const String& message) {
  if (message.startsWith("[RUN CLEAR:") && message.endsWith("]")) {
    // RunStart's Discard: forget the saved list. Never while one is running.
    const String id = message.substring(11, message.length() - 1);
    if (runSaved && id == runSavedId && !developerQueued && !developerExecuting) discardRunCheckpoint();
    reportRunSaved();
    noteBridgeRx();
    ESP_Serial.println(ACK_MSG);
    return true;
  }
  if (message.startsWith("[TEST KEEP:") && message.endsWith("]")) {
    const String id = message.substring(11, message.length() - 1);
    if (id == developerId && (developerQueued || developerExecuting) &&
        !developerFailure.length() && millis() - developerLeaseAt <= developerLeaseMs()) {
      developerLeaseAt = millis();
      noteBridgeRx();
    }
    ESP_Serial.println(ACK_MSG);
    return true;
  }
  if (message.startsWith("[TEST END:") && message.endsWith("]")) {
    // The arrow was let go. Only the running held drive's own ID ends it.
    const String id = message.substring(10, message.length() - 1);
    if (id == developerId && (developerQueued || developerExecuting) && developerHold())
      developerHoldEnded = true;
    noteBridgeRx();
    ESP_Serial.println(ACK_MSG);
    return true;
  }
  if (!message.startsWith("[TEST:")) return false;
  if (!message.endsWith("]")) return true;
  const int a = message.indexOf(':', 6);
  if (a < 0) return true;
  const String id = message.substring(6, a);
  uint64_t number = 0, amount = 0, sensors = 0;
  if (!testNumber(id, &number)) return true;
  auto reject = [&](const char* reason) {
    ESP_Serial.println("[TEST FAILED:" + id + ":" + reason + "]");
    ESP_Serial.println(ACK_MSG);
  };
  if (id == developerId) {
    if (message == developerPacket) sendDeveloperOutcome();
    else reject("ID_REUSED");
    return true;
  }
  if (number <= developerLastNumber) { reject("STALE_REQUEST"); return true; }
  developerLastNumber = number;
  const int b = message.indexOf(':', a + 1), c = message.indexOf(':', b + 1);
  const char action = b == a + 2 ? message.charAt(a + 1) : '\0';
  RunPlan plan;
  if (isRunAction(action)) {
    // A RunStart list carries no sensor gates: nothing is checked but the lease.
    const char* invalid = parseRunCommand(message, b, action, &plan);
    if (invalid) { reject(invalid); return true; }
  } else {
    if (b != a + 2 || c < 0) { reject("INVALID_TEST"); return true; }
    if (!testNumber(message.substring(b + 1, c), &amount, true) ||
        !testNumber(message.substring(c + 1, message.length() - 1), &sensors, true) || sensors > 7 ||
        !(((action == 'F' || action == 'B') && amount >= 1 && amount <= 400) ||
          ((action == '1' || action == '2') && amount >= 1 && amount <= 100) ||
          ((action == 'L' || action == 'R') && ((amount >= 1 && amount <= 15) || amount == 90) &&
           (sensors & TEST_MPU)) ||
          (isHoldAction(action) && amount >= DEVELOPER_MIN_SPEED_HZ && amount <= HOLD_MAX_SPEED_HZ && sensors == 0) ||
          (action == 'I' && amount == 0))) { reject("INVALID_TEST"); return true; }
  }
  if (operatorEmergencyLatched) { reject("EMERGENCY_STOP"); return true; }
  if (!manualStartConnectionReady()) { reject("NOT_READY"); return true; }
  if (developerExecuting || developerQueued || garbyState != GarbyState::IDLE || outboundComplete || motorsRunning()) {
    reject("NOT_IDLE"); return true;
  }
  if (routeFaultLatched || resetQueued || operatorRebootScheduled) { reject("ROUTE_FAULT"); return true; }
  if (!stepper1 || !stepper2) { reject("MOTORS_UNAVAILABLE"); return true; }
  if ((action == 'C' || action == 'U') && (!runSaved || plan.from != runSavedId)) {
    reject("NO_RUN"); return true;  // nothing saved, or another list than the Pi's
  }
  if (action == 'P') {
    // A new list starts here; the wheel targets of every step are fixed now.
    runCount = plan.count;
    for (uint8_t i = 0; i < plan.count; ++i) runSteps[i] = plan.steps[i];
    runSpeedHz = plan.speed; runAccel = plan.accel; runProgram = plan.program;
    runOrigin1 = stepper1->getCurrentPosition(); runOrigin2 = stepper2->getCurrentPosition();
    runIndex = 0;
    runSaved = true;
    runSavedId = id;
  } else if (isRunAction(action)) {
    runSavedId = id;  // this request now owns the list: the next Continue/Reverse names it
  } else {
    discardRunCheckpoint();  // a bench test or the remote moves the wheels elsewhere
  }
  developerId = id; developerPacket = message; developerOutcome = "ACK"; developerFailure = "";
  developerAction = action; developerAmount = (uint16_t)amount; developerSensors = (uint8_t)sensors;
  developerHoldEnded = false;
  developerLeaseAt = developerStartedAt = millis(); developerQueued = true;
  holdAutomaticRuns(action != 'I');
  routeResume.endRoute(); routeResume.discard();
  garbyState = GarbyState::TESTING;
  returnComplete = false;
  sendDeveloperOutcome(); reportRobotStatus(); ESP_Serial.println(ACK_MSG);
  return true;
}

static bool validOperatorId(const String& id) {
  if (id.length() == 0 || id.length() > 20 || id.charAt(0) == '0') return false;
  for (unsigned int i = 0; i < id.length(); ++i) {
    if (id.charAt(i) < '0' || id.charAt(i) > '9') return false;
  }
  return true;
}

static void sendOperatorOutcome(const String& id, const String& action,
                                bool accepted, const String& failure) {
  ESP_Serial.println(accepted ? "[OP ACK:" + id + ":" + action + "]" :
                               "[OP FAILED:" + id + ":" + failure + "]");
  sendOperatorStatus();
  ESP_Serial.println(ACK_MSG);
}

static void latchOperatorEmergency() {
  const bool firstStop = !operatorEmergencyLatched;
  operatorStopMarker = OPERATOR_STOP_MARKER;
  operatorEmergencyLatched = true;
  stopTofMap();
  cancelAutomaticStart();  // pressed during the warning: no run
  forgetPiOffer();
  shouldStop = true;
  resetQueued = true;  // unwind any active route before allowing RELEASE
  routeFaultLatched = true;
  pathCommandSeen = false;
  linkFaultActive = true;
  resetGoEvidence();
  emergencyStopMotors();  // force-stop is nonblocking and does not poll UART
  // Save what is left of the route (wheel positions after the force-stop) for
  // "Continue run". Taken once, at the stop; the route then unwinds to IDLE.
  if (firstStop)
    routeResume.capture(stepper1 ? stepper1->getCurrentPosition() : 0,
                        stepper2 ? stepper2->getCurrentPosition() : 0, heading.reanchors());
  if (firstStop)
    queueSMSNotice(SmsNoticeKind::EMERGENCY,
        "GARBY: Emergency stop active. Motors stopped; operator release or continue is required.", 'D');
  commandServoTracked(DEFAULT_VIEW);
  if (resetOutcome == ResetOutcome::ACTIVE) {
    resetOutcome = ResetOutcome::FAILED;
    sendResetOutcome(resetRequestId, resetOutcome);
  }
}

static void processOperatorCommand(const String& espMsg) {
  if (espMsg == "[OP STATUS]") {
    sendOperatorStatus();
    ESP_Serial.println(ACK_MSG);
    return;
  }
  if (!espMsg.endsWith("]")) return;
  const int colon = espMsg.indexOf(':', 4);
  if (colon < 0) return;
  const String id = espMsg.substring(4, colon);
  const String action = espMsg.substring(colon + 1, espMsg.length() - 1);
  if (!validOperatorId(id)) return;
  if (action != "ESTOP" && action != "RELEASE" && action != "CONTINUE" && action != "REVERSE" &&
      action != "SONAR_OFF" && action != "SONAR_ON" && action != "REBOOT") {
    sendOperatorOutcome(id, action, false, "UNKNOWN_ACTION");
    return;
  }
  // Even a delayed/replayed emergency request must fail on the safe side.
  if (action == "ESTOP") latchOperatorEmergency();
  if (id == operatorLastId) {
    sendOperatorOutcome(id, action, operatorLastAccepted && action == operatorLastAction,
                        action == operatorLastAction ? operatorLastFailure : String("ID_REUSED"));
    return;
  }
  if (operatorLastId.length() &&
      (id.length() < operatorLastId.length() ||
       (id.length() == operatorLastId.length() &&
        strcmp(id.c_str(), operatorLastId.c_str()) < 0))) {
    sendOperatorOutcome(id, action, false, "STALE_REQUEST");
    return;
  }
  operatorLastId = id;
  operatorLastAction = action;
  operatorLastAccepted = false;
  operatorLastFailure = "";
  const bool stationaryIdle = garbyState == GarbyState::IDLE && !motorsRunning();
  uint8_t continuedRoute = RouteResume::NONE;
  uint8_t reversedRoute = RouteResume::NONE;
  if (action == "ESTOP") {
    operatorLastAccepted = true;
  } else if (operatorRebootScheduled) {
    operatorLastFailure = "REBOOT_PENDING";
  } else if (!manualStartConnectionReady()) {
    operatorLastFailure = "NOT_READY";
  } else if (!stationaryIdle) {
    operatorLastFailure = "NOT_IDLE";
  } else if (action == "RELEASE" || action == "CONTINUE" || action == "REVERSE") {
    // RELEASE ends the interrupted route at IDLE. CONTINUE (owner, 2026-11-14) is
    // the operator's deliberate choice to finish it from where it stopped.
    // REVERSE (owner, 2026-11-14) is the choice to drive back along it to its
    // start. A route stopped on its way back continues that way back either way.
    const bool reversing = action == "REVERSE" ||
        (action == "CONTINUE" && routeResume.available() && routeResume.saved().reversed);
    const bool continuing = action == "CONTINUE" && !reversing;
    if (!operatorEmergencyLatched) operatorLastFailure = "NOT_STOPPED";
    else if (action == "CONTINUE" && !routeResume.available()) operatorLastFailure = "NO_ROUTE";
    else if (reversing && !routeResume.reverseAvailable()) operatorLastFailure = "NO_ROUTE";
    else {
      operatorStopMarker = 0;
      operatorEmergencyLatched = false;
      // Release leaves GARBY stopped at IDLE. A threshold may then start it by itself (owner,
      // 2026-11-25), after its alarm and behind the Pi's idle-at-Base offer and fresh GO.
      if (continuing) noteAutomaticRunChosen();
      // None of them grants GO evidence: the route moves only after fresh clearance.
      shouldStop = true;
      pathCommandSeen = false;
      linkFaultActive = true;
      resetQueued = false;
      routeFaultLatched = false;
      resetGoEvidence();
      operatorLastAccepted = true;
      if (reversing) {
        reversedRoute = routeResume.saved().route;
        routeResume.armReverse();
        outboundComplete = false;
        garbyState = GarbyState::REVERSING;
        returnComplete = false;
        queueSMSNotice(SmsNoticeKind::EMERGENCY,
            "GARBY: Emergency stop released; the operator sent the robot back to the route start. Motion awaits safety clearance.", 'U');
      } else if (continuing) {
        continuedRoute = routeResume.saved().route;
        routeResume.arm();
        outboundComplete = false;
        garbyState = continuedRoute == RouteResume::RETURN ? GarbyState::RETURNING : GarbyState::RUNNING;
        returnComplete = false;
        queueSMSNotice(SmsNoticeKind::EMERGENCY,
            "GARBY: Emergency stop released; the operator continued the route. Motion awaits safety clearance.", 'U');
      } else {
        // The route is over: neither its saved point nor a parked route remains.
        routeResume.endRoute();
        routeResume.discard();
        queueSMSNotice(SmsNoticeKind::EMERGENCY,
            "GARBY: Emergency stop released. Robot is idle; Go or a reached bin threshold at Base starts it.", 'U');
      }
    }
  } else if (action == "REBOOT") {
    if (!operatorEmergencyLatched) operatorLastFailure = "ESTOP_REQUIRED";
    else {
      operatorRebootScheduled = true;
      operatorRebootAtMs = millis() + 750UL;
      operatorLastAccepted = true;
    }
  } else {
    // The legacy SONAR command controls the executor's front ranging checks.
    operatorSonarEnabled = action == "SONAR_ON";
    resetFrontRangeEvidence();
    commandServoTracked(DEFAULT_VIEW);
    operatorLastAccepted = true;
  }
  noteBridgeRx();
  sendOperatorOutcome(id, action, operatorLastAccepted, operatorLastFailure);
  if (continuedRoute != RouteResume::NONE) {
    Serial.println(continuedRoute == RouteResume::RETURN ? "[STATE] IDLE -> RETURNING (continue run)"
                                                         : "[STATE] IDLE -> RUNNING (continue run)");
    ESP_Serial.println(continuedRoute == RouteResume::RETURN ? "[RETURNING]" : "[RUNNING]");
  }
  if (reversedRoute != RouteResume::NONE) {
    Serial.println("[STATE] IDLE -> REVERSING (reverse to start)");
    ESP_Serial.println("[REVERSING]");
  }
}

// LiDAR caution zone (bridge "GO:SLOW"): something is in the swept corridor
// beyond the stop distance. Slowing is immediate; full speed returns only after
// several plain GO packets, so the zone edge cannot make the speed flap.
#define LIDAR_SLOW_RELEASE_PACKETS 3
static bool lidarSlowActive = false;
static uint8_t lidarNormalGoCount = 0;

static void processESPMessage(const String& espMsg) {
    // The 50 Hz MPU stream is heading evidence only: no ACK, no link or path
    // freshness, and it can never release a STOP.
    if (heading.handleLine(espMsg.c_str(), (uint32_t)millis())) return;
    if (processDeveloperCommand(espMsg)) return;
    if (espMsg.startsWith("[TM:")) {
      renewTofMap(espMsg);
      return;
    }
    if (espMsg.startsWith("[HEALTH:")) {
      // Operational telemetry is ACKed for bridge flow control, but never
      // counts as path evidence, a startup handshake, or bridge readiness.
      if (parseHealthStatus(espMsg)) ESP_Serial.println(ACK_MSG);
      return;
    }
    if (espMsg == "[OP STATUS]" || espMsg.startsWith("[OP:")) {
      processOperatorCommand(espMsg);
      return;
    }

    if (espMsg == "[ROBOT STATUS]") {
      reportRobotStatus();
      return;
    }
    if (espMsg == "[BLE CONNECTION ESTABLISHED]") {
      abortDeveloperTest("SESSION_CHANGED");
      stopTofMap();
      // A new Pi process restarts A at zero. Discard sensor evidence from the
      // previous session and keep the continuous gyro frame and route/checkpoint.
      heading.resetRearEvidence();
      heading.resetCentreEvidence();
      heading.resetEdgeEvidence();
      piSensors = {};
      loadDetailDue = true;     // the new session's log starts with the scale's zero
      executorBootReportsDue = 2;   // firmware and last reset, now and 5 s later
      executorBootReportAtMs = (uint32_t)millis();
      noteBridgeRx();
      bridgeLinkObserved = bridgeLinkUp = true;
      observeNotice(linkMonitor, 'U', (uint32_t)millis());
      shouldStop = true;
      linkFaultActive = true;
      pathCommandSeen = false;
      resetGoEvidence();
      manualStartLinkReady = true;
      reportRobotStatus();
      requestStatus();
      static bool readyBuzzerScheduled = false;
      if (!readyBuzzerScheduled) {
        readyBuzzerScheduled = true;
        buzzerAlert(BuzzerAlert::READY);
      }
      return;
    }

    const bool startQuery = espMsg.startsWith("[START STATUS:");
    if (espMsg.startsWith("[START:") || startQuery) {
      if (!espMsg.endsWith("]")) return;
      const String id = espMsg.substring(startQuery ? 14 : 7, espMsg.length() - 1);
      if (id.length() == 0 || id.length() > 16) return;
      uint64_t requestNumber = 0;
      for (unsigned int i = 0; i < id.length(); ++i) {
        if (id.charAt(i) < '0' || id.charAt(i) > '9') return;
        requestNumber = requestNumber * 10U + (uint64_t)(id.charAt(i) - '0');
      }
      if (requestNumber == 0 || id.charAt(0) == '0') return;
      if (startQuery) {
        // A read-only recovery path for a lost GATT write/notification. Never
        // refresh motion permission, consume a new ID, or repeat a route.
        if (id == startRequestId) sendStartOutcome();
        else ESP_Serial.println("[START FAILED:" + id + ":NOT_RECEIVED]");
        reportRobotStatus();
        ESP_Serial.println(ACK_MSG);
        return;
      }
      if (id == startRequestId) {
        // Remember across fullReset(): replaying a completed start cannot
        // launch another route after the robot has returned to base.
        sendStartOutcome();
        reportRobotStatus();
        ESP_Serial.println(ACK_MSG);
        return;
      }
      if (requestNumber <= lastStartRequestNumber) {
        ESP_Serial.println("[START FAILED:" + id + ":STALE_REQUEST]");
        ESP_Serial.println(ACK_MSG);
        return;
      }
      const bool connected = manualStartConnectionReady();
      noteBridgeRx();
      lastStartRequestNumber = requestNumber;
      startRequestId = id;
      startAccepted = false;
      if (operatorEmergencyLatched) startFailure = "EMERGENCY_STOP";
      else if (!connected) startFailure = "NOT_READY";
      else if (routeFaultLatched || resetQueued) startFailure = "ROUTE_FAULT";
      else if (garbyState != GarbyState::IDLE || outboundComplete) startFailure = "NOT_IDLE";
      else if (!stepper1 || !stepper2) startFailure = "MOTORS_UNAVAILABLE";
      else {
        // Same route and motion gates as an automatic start. Keep STOP,
        // path freshness, and local obstacle sensing in charge of the wheels.
        outboundComplete = false;
        garbyState = GarbyState::RUNNING;
        returnComplete = false;
        routeResume.discard();
        startAccepted = true;
        noteAutomaticRunChosen();
        startFailure = "";
        Serial.println("[STATE] IDLE -> RUNNING (manual disposal)");
        queueSMSNotice(SmsNoticeKind::TRIP, "GARBY: Manual disposal requested. Motion awaits safety clearance.");
      }
      sendStartOutcome();
      reportRobotStatus();
      ESP_Serial.println(ACK_MSG);
      return;
    }

    if (espMsg == "[RESET]" || espMsg.startsWith("[RESET:")) {
      noteBridgeRx();
      const bool correlated = espMsg != "[RESET]";
      // [RESET:<id>:B] (owner, 2026-11-19 evening: "if garby was on the disposal/collection
      // area, the return to base was not available yet the status says that garby was at
      // collection area"): the Pi's route-place record says the robot is parked at the
      // collection point (B) while this controller is IDLE, after an emergency stop, a
      // release or a power cycle there. The Pi sends it only then; the request is the
      // operator's deliberate Return to base. Over an OUTBOUND COMPLETE it is a plain return.
      const bool parkedAtB = correlated && espMsg.endsWith(":B]");
      String id;
      if (correlated) {
        if (!espMsg.endsWith("]")) return;
        id = espMsg.substring(7, espMsg.length() - (parkedAtB ? 3 : 1));
        // Millisecond epoch IDs fit in 16 decimal digits. Validate each digit
        // without truncating the value into the ESP32's 32-bit unsigned long.
        if (id.length() == 0 || id.length() > 16) return;
        for (unsigned int i = 0; i < id.length(); ++i) {
          if (id.charAt(i) < '0' || id.charAt(i) > '9') return;
        }
        if (id == resetRequestId && resetOutcome != ResetOutcome::NONE) {
          sendResetOutcome(id, resetOutcome);
          ESP_Serial.println(ACK_MSG);
          return;
        }
      }
      if (developerQueued || developerExecuting) {
        // A return/reset cannot tear down a live test's scope while its motor
        // stack is still running. Abort it, then unwind through its own cleanup.
        abortDeveloperTest("RESET_REQUESTED");
        if (correlated) sendResetOutcome(id, ResetOutcome::FAILED);
        ESP_Serial.println(ACK_MSG);
        return;
      }
      if (operatorEmergencyLatched) {
        if (correlated) sendResetOutcome(id, ResetOutcome::FAILED);
        ESP_Serial.println(ACK_MSG);
        return;
      }
      if ((garbyState == GarbyState::RETURNING || garbyState == GarbyState::REVERSING) &&
          !routeFaultLatched) {
        if (correlated) sendResetOutcome(id, ResetOutcome::FAILED);
        ESP_Serial.println(ACK_MSG);
        return;
      }
      if (parkedAtB && !(garbyState == GarbyState::RUNNING && outboundComplete && !routeFaultLatched)) {
        // Only a stationary IDLE controller with working motors and a ready link takes it.
        // Anything else is refused with no side effect: unlike a plain [RESET:<id>], it never
        // stops or faults a route in progress (a stale place on the Pi must not do that).
        const bool idle = garbyState == GarbyState::IDLE && !motorsRunning() && !routeFaultLatched &&
                          !resetQueued && stepper1 && stepper2 && manualStartConnectionReady();
        if (!idle) {
          // No "[RETURN REJECTED]": the Pi reads that as a route fault, and nothing faulted.
          resetRequestId = id;
          resetOutcome = ResetOutcome::FAILED;
          sendResetOutcome(id, resetOutcome);
          ESP_Serial.println(ACK_MSG);
          return;
        }
        shouldStop = true;
        linkFaultActive = true;
        resetGoEvidence();
        resetRequestId = id;
        resetOutcome = ResetOutcome::ACTIVE;
        // Parked at the collection point again, as at OUTBOUND COMPLETE (and after the
        // reverse of a return), with the return queued: the RUNNING branch turns it into
        // RETURNING behind every motion gate. No saved route point or RunStart place applies.
        routeResume.endRoute();
        routeResume.discard();
        discardRunCheckpoint();
        movingForward = false;
        returnComplete = false;
        outboundComplete = true;
        garbyState = GarbyState::RUNNING;
        resetQueued = true;
        // As a manual start: the operator chose this run, and the next cycle may start itself.
        noteAutomaticRunChosen();
        sendResetOutcome(id, ResetOutcome::ACTIVE);
        Serial.println("[RESET] Return to base from the collection point (idle there) queued");
        ESP_Serial.println(ACK_MSG);
        return;
      }
      shouldStop = true;
      linkFaultActive = true;
      resetGoEvidence();
      if (correlated) {
        resetRequestId = id;
        resetOutcome = ResetOutcome::ACTIVE;
      }
      if (garbyState == GarbyState::RUNNING && outboundComplete && !routeFaultLatched) {
        resetQueued = true;
        if (correlated) sendResetOutcome(id, ResetOutcome::ACTIVE);
        Serial.println("[RESET] Explicit return/reset queued");
      } else if (!correlated && routeFaultLatched) {
        // Local supervised recovery after physically returning the robot to
        // base. App retries cannot take this recovery branch.
        emergencyStopMotors();
        fullReset();
      } else if (correlated || garbyState == GarbyState::RUNNING) {
        if (garbyState == GarbyState::RUNNING) {
          routeFaultLatched = true;
          resetQueued = true;  // abort the incomplete segment, never run return
        }
        resetOutcome = ResetOutcome::FAILED;
        if (correlated) sendResetOutcome(id, resetOutcome);
        ESP_Serial.println("[RETURN REJECTED]");
      } else {
        emergencyStopMotors();
        fullReset();
      }
      ESP_Serial.println(ACK_MSG);
      return;
    }

    if (espMsg.startsWith("STOP")) {
      if (espMsg.indexOf("LINK") >= 0 || espMsg.indexOf("PROTOCOL") >= 0 ||
          espMsg.indexOf("OPERATOR") >= 0 || espMsg.indexOf("SEQUENCE") >= 0)
        // The bridge relays the operator's stop just before its [OP:..:ESTOP] line: name it.
        abortDeveloperTest(espMsg.indexOf("OPERATOR") >= 0 ? "EMERGENCY_STOP" : "LINK_OR_STOP");
      else if (developerExecuting && (testBypassesPath() ||
               (!headingFeedbackRequired() && espMsg == "STOP:MPU"))) {
        // Explicit per-test selection only. The lease and emergency stop remain.
        ESP_Serial.println(ACK_MSG);
        return;
      }
      noteBridgeRx();
      if (espMsg.indexOf("LINK") >= 0 && bridgeLinkObserved) {
        bridgeLinkUp = false;
        observeNotice(linkMonitor, 'D', (uint32_t)millis());
      }
      const bool changed = !shouldStop || espMsg != lastStopReason;
      shouldStop = true;
      pathCommandSeen = true;
      lastPathCommandMs = millis();
      resetGoEvidence();
      linkFaultActive = espMsg.indexOf("LINK") >= 0 ||
                        espMsg.indexOf("STALE") >= 0 ||
                        espMsg.indexOf("WAITING") >= 0 ||
                        espMsg.indexOf("PROTOCOL") >= 0;
      if (espMsg.indexOf("LINK") >= 0 || espMsg.indexOf("PROTOCOL") >= 0) {
        manualStartLinkReady = false;
      }
      lastStopReason = espMsg;
      if (changed) Serial.println("[STOP] " + espMsg);
      reportMotionStatus();
      ESP_Serial.println(ACK_MSG);
      return;
    }

    // Reverse parking (2026-11-16): inside the backing scope only GO:BACK, which the
    // bridge sends once the Pi's rear-travel clearance R=C is in, permits motion.
    // A plain GO there (a bridge without that rule) and a GO:BACK outside it (the
    // front was not checked) are fresh link evidence but never permission.
    const bool backGo = espMsg == "GO:BACK";
    if ((espMsg == "GO" || espMsg == "GO:SLOW" || backGo) && backGo != backingActive) {
      noteBridgeRx();
      if (testBypassesPath()) {
        // A test with LiDAR explicitly deselected: STOP is ignored above and only the
        // lease counts, so a GO of the wrong kind must not become a hold either.
        ESP_Serial.println(ACK_MSG);
        return;
      }
      pathCommandSeen = true;
      lastPathCommandMs = millis();
      resetGoEvidence();
      shouldStop = true;
      // One already in flight as the scope began or ended is ordinary; only a plain GO
      // that keeps coming a second into backing names the bridge as the cause.
      const bool unconfirmed = backingActive && millis() - backingStartedMs >= BACKING_GO_GRACE_MS;
      const char* reason = unconfirmed ? "STOP:BACK_UNCONFIRMED"
                                       : (backingActive ? "STOP:BACK_CLEARANCE" : "STOP:CLEARING");
      if (unconfirmed && lastStopReason != reason)
        Serial.println("[STOP] Backing needs GO:BACK: the bridge has not confirmed the rear clearance");
      lastStopReason = reason;
      reportMotionStatus();
      ESP_Serial.println(ACK_MSG);
      return;
    }
    if (espMsg == "GO" || espMsg == "GO:SLOW" || backGo) {
      noteBridgeRx();
      if (espMsg == "GO:SLOW") {
        lidarSlowActive = true;
        lidarNormalGoCount = 0;
      } else if (lidarSlowActive && ++lidarNormalGoCount >= LIDAR_SLOW_RELEASE_PACKETS) {
        lidarSlowActive = false;
      }
      if (!pathCommandFresh()) {
        resetGoEvidence();
      }
      pathCommandSeen = true;
      lastPathCommandMs = millis();
      const uint32_t now = (uint32_t)millis();
      if ((!goEvidenceSeen ||
           (uint32_t)(now - lastGoEvidenceMs) >= MCU_GO_CONFIRM_MIN_INTERVAL_MS) &&
          clearPathCommandCount < MCU_GO_CONFIRM_PACKETS) {
        clearPathCommandCount++;
        goEvidenceSeen = true;
        lastGoEvidenceMs = now;
      }
      if (clearPathCommandCount >= MCU_GO_CONFIRM_PACKETS && !routeFaultLatched &&
          !operatorEmergencyLatched) {
        if (shouldStop) Serial.println("[GO] Fresh path confirmed -- motion enabled");
        shouldStop = false;
        linkFaultActive = false;
        lastStopReason = "";
      }
      reportMotionStatus();
      ESP_Serial.println(ACK_MSG);
      return;
    }

    if (espMsg.startsWith("SENSOR:")) {
      // Bin and gas evidence for the alarm, and the Pi's idle-at-Base offer. It grants
      // neither path clearance nor bridge handshake evidence, and it ages out.
      PiSensorFrame frame;
      if (parsePiSensorFrame(espMsg, frame)) notePiSensorFrame(frame, (uint32_t)millis());
      ESP_Serial.println(ACK_MSG);
      return;
    }

    static unsigned long lastIgnoredLogMs = 0;
    if (millis() - lastIgnoredLogMs >= 2000UL) {
      lastIgnoredLogMs = millis();
      Serial.println("[ESP] Ignored: " + espMsg);
    }
}

void pollESP() {
  serviceDeveloperWatchdog();
  serviceOperatorReboot();
  // Wheel positions bridge the gaps between MPU samples.
  if (stepper1 && stepper2) heading.attach(stepper1, stepper2);
  if (!uartRxReserved) {
    uartRxBuffer.reserve(UART_RX_LINE_MAX + 1U);
    lastStopReason.reserve(96);
    uartRxReserved = true;
  }

  uint16_t byteBudget = UART_RX_BUDGET_BYTES;
  while (byteBudget-- > 0 && ESP_Serial.available()) {
    const char c = (char)ESP_Serial.read();

    if (uartDiscardUntilNewline) {
      if (c == '\n') {
        uartDiscardUntilNewline = false;
        uartCarriageReturnSeen = false;
        static unsigned long lastOverflowLogMs = 0;
        if (millis() - lastOverflowLogMs >= 2000UL) {
          lastOverflowLogMs = millis();
          Serial.println("[WARN] Damaged ESP UART line discarded");
        }
      }
      continue;
    }

    if (c == '\r' && !uartCarriageReturnSeen) {
      uartCarriageReturnSeen = true;
      continue;
    }
    if (c != '\n') {
      if (uartCarriageReturnSeen || (unsigned char)c < 32U || (unsigned char)c > 126U) {
        uartRxBuffer.remove(0);
        uartDiscardUntilNewline = true;
        uartCarriageReturnSeen = false;
        latchUartFault();
        break;
      }
      if (uartRxBuffer.length() < UART_RX_LINE_MAX) {
        uartRxBuffer += c;
      } else {
        uartRxBuffer.remove(0);
        uartDiscardUntilNewline = true;
        uartCarriageReturnSeen = false;
        latchUartFault();
        break;
      }
      continue;
    }

    uartCarriageReturnSeen = false;
    uartRxBuffer.trim();
    const bool stopBoundary = uartRxBuffer.startsWith("STOP") ||
                              uartRxBuffer.startsWith("[RESET") ||
                              uartRxBuffer.startsWith("[OP:") ||
                              uartRxBuffer == "[BLE CONNECTION ESTABLISHED]";
    if (uartRxBuffer.length() > 0) processESPMessage(uartRxBuffer);
    // remove(0) retains the reserved allocation and prevents long-run heap churn.
    uartRxBuffer.remove(0);
    // Let the moving loop brake before later queued GO lines can clear STOP.
    if (stopBoundary) break;
  }
  // pollESP runs in every motion and clearance loop as well as loop().
  // Health timing and heading-stream freshness therefore continue during long
  // routes and obstacle holds.
  heading.serviceLink((uint32_t)millis());
  if (leavingStraight && !motorsRunning()) {
    int32_t centre = 0;
    if (leavingStraight->centreTravel(millis(), &centre)) leavingStraight->goal = centre;
  }
  serviceNoticeMonitoring((uint32_t)millis());
  serviceBuzzerPattern();
  serviceThresholds();
  serviceDriveReport();
  serviceLegReport();
  serviceLoadCellReport();
  serviceLoadCellDetail();
  serviceFrontRangeReport();
  serviceFrontRangeMapReport();
}

class ClearanceWaitNotice {
 public:
  explicit ClearanceWaitNotice(bool needsLocal) {
    haltWaitingForClearance = true;
    haltRequiresLocal = needsLocal;
  }
  ~ClearanceWaitNotice() {
    haltWaitingForClearance = haltRequiresLocal = false;
    reportMotionStatus();
  }
};

// Sonar clearance for a hold to end. Driving: a fresh forward sample beyond the
// clear distance and no side bearing blocking. Inside a turn: nothing inside the
// circle the base sweeps (frontObstacleDetected() checks exactly that there).
static bool sonarClearForResume() {
  if (testBypassesSonar()) return true;
  if (backingActive) return true;  // it faces away from a backing move
  if (!operatorSonarEnabled) return true;
  if (sonarLeftOut()) return true;
  if (frontObstacleDetected()) return false;
  if (spinSonarCheck || routeFrontRangeActive() || stationWallAhead) return true;
  return frontDistanceFresh() &&
      frontRangeSweep.reading(FrontRangeSweep::CENTER_SECTOR, millis(), FRONT_RANGE_SAMPLE_MAX_AGE_MS) >= 0 &&
      latestFrontDistance() >= FRONT_RANGE_CLEAR_DISTANCE_CM;
}

// Every way out of a hold restores normal power first.
struct LowPowerScope {
  ~LowPowerScope() { exitLowPower(); }
};

static bool holdForHeading(bool verifyDirection = true);

void haltAndWait(const String& reason) {
  activeBrakeStopMotors();
  movingForward = false;

  blockedNoticeActive = true;
  blockedNoticeAtMs = (uint32_t)millis();
  if (!blockedSMSSent && !operatorEmergencyLatched && !resetQueued) {
    blockedSMSSent = queueSMSNotice(SmsNoticeKind::BLOCKED,
        "GARBY: Movement held by an obstacle or missing safety clearance.", 'D');
  }

  unsigned long lastSMS = millis();
  unsigned long lastRequestTime = 0;
  unsigned long lastLocalCheck = 0;
  unsigned long lastDiagnosticMs = 0;
  unsigned long lastClearEvidenceMs = millis();
  uint8_t clearanceCount = 0;
  unsigned long clearanceSinceMs = 0;
  unsigned long evaluatedPathCommandMs = 0;
  bool requiresLocal = frontObstacleDetected() ||
                             reason.indexOf("HUMAN") >= 0 ||
                             reason.indexOf("SONIC") >= 0;
  ClearanceWaitNotice clearanceNotice(requiresLocal);
  LowPowerScope power;

  Serial.println("[HALT] Waiting for confirmed clearance: " + reason);
  reportMotionStatus();
  while (true) {
    const unsigned long now = millis();
    // Fewer polls in low power: the Pi still streams path data at 4 Hz itself.
    const unsigned long pollMs = lowPowerActive ? LOW_POWER_STATUS_INTERVAL_MS : 100UL;
    if (now - lastRequestTime >= pollMs) {
      requestStatus();
      lastRequestTime = now;
    }

    pollESP();
    serviceFrontRange();
    serviceBridgeRecovery();
    enforcePathWatchdog();

    if (frontObstacleDetected()) {
      requiresLocal = haltRequiresLocal = true;
    }

    if (resetQueued || routeFaultLatched) {
      blockedSMSSent = false;
      blockedNoticeActive = false;
      cancelPendingSms(SmsNoticeKind::BLOCKED);
      return;
    }

    // Return to the common motion gate even while STOP/sonar still holds us.
    // It owns heading recovery and its deadline; this clearance-only wait must
    // never hide an MPU outage or resume the wheels by itself.
    if (headingFeedbackRequired() && !heading.headingReady((uint32_t)millis())) return;

    bool newClearanceEvidence = false;
    bool localClear = true;
    if (requiresLocal && frontRangeEvidenceSequence != lastLocalCheck) {
      lastLocalCheck = frontRangeEvidenceSequence;
      localClear = sonarClearForResume();
      newClearanceEvidence = true;
    } else if (requiresLocal) {
      localClear = sonarClearForResume();
    } else if (lastPathCommandMs != evaluatedPathCommandMs) {
      evaluatedPathCommandMs = lastPathCommandMs;
      newClearanceEvidence = true;
    }

    if (!pathCommandFresh() || shouldStop || (requiresLocal && !localClear)) {
      clearanceCount = 0;
    } else if (newClearanceEvidence && clearanceCount < FRONT_RANGE_CLEAR_CONFIRM_SAMPLES) {
      if (clearanceCount == 0) clearanceSinceMs = now;
      ++clearanceCount;
    }

    // Low power only while nothing suggests the path is clearing. The first
    // clear evidence restores normal power, so the confirmations and the
    // restart run at full rate with the drivers energised.
    if (clearanceCount > 0) {
      lastClearEvidenceMs = now;
      exitLowPower();
    } else if (now - lastClearEvidenceMs >= LOW_POWER_AFTER_MS) {
      enterLowPower(reason.c_str());
    }

    if (clearanceCount >= FRONT_RANGE_CLEAR_CONFIRM_SAMPLES &&
        (!requiresLocal || now - clearanceSinceMs >= FRONT_RANGE_RESUME_MIN_MS)) {
      Serial.println("[HALT] Clearance confirmed -- resuming");
      blockedSMSSent = false;
      blockedNoticeActive = false;
      cancelPendingSms(SmsNoticeKind::BLOCKED);
      queuePairedRecovery(SmsNoticeKind::BLOCKED,
          "GARBY: Obstacle hold cleared. Motion may resume with fresh safety clearance.");
      return;
    }

    if (now - lastDiagnosticMs >= 5000UL) {
      lastDiagnosticMs = now;
      Serial.printf("[HALT] path=%s sonar=%s distance=%.1fcm confirmations=%u/%u%s\n",
                    !pathCommandFresh() ? "STALE" : shouldStop ? "BLOCKED" : "CLEAR",
                    frontDistanceFresh() ? "VALID" : "UNKNOWN",
                    latestFrontDistance(), clearanceCount, FRONT_RANGE_CLEAR_CONFIRM_SAMPLES,
                    lowPowerActive ? " power=LOW" : "");
    }

    if (now - lastSMS >= 600000UL) {
      lastSMS = now;
      queueSMSNotice(SmsNoticeKind::BLOCKED,
          "GARBY: Still blocked after a further 10 minutes. Check obstacles and controller safety status.");
    }

    // Keep servicing a guarded straight's or any moving sweep, including at 80 MHz.
    // Results need prompt reads for their bearing, and a slower cadence would age
    // out the far bearings before release.
    vTaskDelay(pdMS_TO_TICKS((routeFrontRangeActive() && operatorSonarEnabled) || frontRangeSweeping() ? 5 :
                           lowPowerActive ? 40 : 20));
  }
}

// Motion is permitted: fresh GO evidence and no local sonar obstacle.
static bool motionPermitted() {
  return !shouldStop && pathCommandFresh() && !frontObstacleDetected();
}

static String holdReasonNow(const char* where) {
  if (!shouldStop && pathCommandFresh() && frontObstacleDetected())
    return String("SONIC:BLOCKED ") + where;
  return motionHoldReason("LINK:WAITING_FOR_FRESH_PATH") + " " + where;
}

// Hold until motion is permitted (2026-11-12). Only an explicit reset, a latched
// route fault or the operator's emergency stop ends this without permission: a
// blocked or stale path is waited out (low power after a while) and the route
// then continues. Callers used to treat a STOP that arrived at the wrong moment
// (just after a hold, or while the start gate waited for a sonar sample) as a
// failed segment, which latched a route fault and kept the robot stopped for good.
static bool waitUntilMotionPermitted(const char* where) {
  while (!resetQueued && !routeFaultLatched && !operatorEmergencyLatched) {
    if (headingFeedbackRequired() && !heading.headingReady((uint32_t)millis())) {
      activeBrakeStopMotors();
      movingForward = false;
      if (developerTestMoved() && developerEndsOnHold("HELD_MPU")) return false;
      if (!holdForHeading()) return false;
      continue;
    }
    if (motionPermitted()) return true;
    if (developerTestMoved() && developerEndsOnHold("TEST_TIMEOUT")) return false;
    haltAndWait(holdReasonNow(where));
  }
  return false;
}

// ── movementGate ───────────────────────────────────────────────
bool movementGate(bool isNudgeEnabled) {
  (void)isNudgeEnabled;
  const unsigned long start = millis();
  do {
    // Re-request while waiting. requestStatus() is internally rate-limited to
    // 80 ms, allowing the bridge/Pi to satisfy both clearance-confirmation
    // layers without relying on the slower periodic status cadence.
    requestStatus();
    pollESP();
    serviceFrontRange();
    serviceBridgeRecovery();
    enforcePathWatchdog();
    if (resetQueued || operatorEmergencyLatched || routeFaultLatched) return false;
    if (!shouldStop && pathCommandFresh()) break;
    vTaskDelay(pdMS_TO_TICKS(10));
  } while (millis() - start < MOTION_GATE_TIMEOUT_MS);

  // Give the centre sector time to get its first valid ranging result.
  const unsigned long sampleWaitStarted = millis();
  while (operatorSonarEnabled && !testBypassesSonar() && !sonarLeftOut() &&
         (!frontDistanceFresh() || (frontBlockedCount > 0 && frontBlockedCount < FRONT_RANGE_BLOCK_CONFIRM_SAMPLES)) &&
         millis() - sampleWaitStarted < FRONT_RANGE_SAMPLE_MAX_AGE_MS) {
    pollESP();
    serviceFrontRange();
    enforcePathWatchdog();
    if (resetQueued) return false;
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return waitUntilMotionPermitted("before motion");
}

// The long hallway run is the one straight that centres on the walls (pointsRun.ino
// LONG_HALLWAY and the reverse run's way back over it). Only it lets the sonar hold
// a route (owner, 2026-11-19; sonarHallwayRun).
struct SonarHallwayScope {
  explicit SonarHallwayScope(bool on) : previous(sonarHallwayRun) { sonarHallwayRun = on; }
  ~SonarHallwayScope() { sonarHallwayRun = previous; }
  bool previous;
};

bool safeMoveDistance(int32_t steps, bool isADJ, bool isNudgeEnabled) {
  const bool hallway = isNudgeEnabled && !isADJ;
  SonarHallwayScope sonar(hallway);
  if (hallway) resetFrontRangeEvidence(false);
  if (!movementGate(isNudgeEnabled)) return false;
  return moveDistance(steps, isADJ, isNudgeEnabled);
}

bool safeTurnLeft(float degrees, bool alignAfter, bool rearLed) {
  return turnLeft(degrees, alignAfter, rearLed);  // the turn waits for its own fresh clearance
}

bool safeTurnRight(float degrees, bool alignAfter, bool rearLed) {
  return turnRight(degrees, alignAfter, rearLed);
}

void fullReset(bool returnSucceeded) {
  const bool arrived = returnSucceeded && garbyState == GarbyState::RETURNING &&
      !operatorEmergencyLatched && !routeFaultLatched && !resetQueued;
  developerQueued = developerExecuting = false;
  const bool clearedRouteFault = routeFaultNoticeRaised && !operatorEmergencyLatched;
  shouldStop = true;
  lidarSlowActive = false;
  lidarNormalGoCount = 0;
  pathCommandSeen = false;
  linkFaultActive = true;
  lastPathCommandMs = 0;
  forgetPiOffer();
  cancelAutomaticStart();
  resetGoEvidence();
  movingForward = false;
  blockedSMSSent = false;
  resetQueued = false;
  routeFaultLatched = false;
  routeFaultNoticeRaised = false;
  outboundComplete = false;
  returnComplete = arrived;
  if (arrived) {
    // Back from the Collection area with the bin not emptied there: the same full bin must not
    // set off again at once (owner, 2026-12-05 evening: "when garby returns to the base after going
    // to collection it automatically runs itself going to the collection again"). Emptying it, a
    // start, or setting the place to Base re-arms the thresholds, as after a reverse run.
    operatorManualStartRequired = true;
    automaticHeldUntilClear = true;
  }
  garbyState = GarbyState::IDLE;
  routeResume.endRoute();
  routeResume.discard();
  Serial.println("[RESET] State cleared -- IDLE and fail-closed");
  ESP_Serial.println("[IDLE]");
  if (returnComplete) ESP_Serial.println("[RETURN COMPLETE]");
  if (resetOutcome == ResetOutcome::ACTIVE) {
    resetOutcome = ResetOutcome::DONE;
    sendResetOutcome(resetRequestId, resetOutcome);
  }
  if (clearedRouteFault) {
    cancelPendingSms(SmsNoticeKind::ROUTE_FAULT);
    resetSmsTransition(SmsNoticeKind::ROUTE_FAULT, 'D');
    queuePairedRecovery(SmsNoticeKind::ROUTE_FAULT,
        "GARBY: Route fault cleared by reset. Verify the robot position before starting.");
  }
}

// ── printIdleUptime ───────────────────────────────────────────
void printIdleUptime() {
  unsigned long now = millis();
  if (now - lastIdlePrintMs < IDLE_PRINT_INTERVAL_MS) return;
  lastIdlePrintMs = now;
  unsigned long uptimeSec = now / 1000UL;
  unsigned long h = uptimeSec / 3600;
  unsigned long m = (uptimeSec % 3600) / 60;
  unsigned long s = uptimeSec % 60;
  Serial.printf("[IDLE] Up %02lu:%02lu:%02lu — waiting for trigger...\n", h, m, s);
}

// ============================================================
// MOTOR MOVEMENT FUNCTIONS
// ============================================================
static bool motorsRunning() {
  return stepper1 && stepper2 && (stepper1->isRunning() || stepper2->isRunning());
}

static void controlledStopMotors(uint32_t deceleration,
                                 unsigned long timeoutMs) {
  if (!stepper1 || !stepper2) return;
  stepper1->setAcceleration(deceleration);
  stepper2->setAcceleration(deceleration);
  stepper1->applySpeedAcceleration();
  stepper2->applySpeedAcceleration();
  stepper1->stopMove();
  stepper2->stopMove();

  const unsigned long started = millis();
  while (motorsRunning() && millis() - started < timeoutMs) {
    pollESP();
    serviceFrontRange();
    delay(1);
  }
  if (motorsRunning()) {
    // Last-resort hard stop only if the controlled ramp did not complete.
    stepper1->forceStopAndNewPosition(stepper1->getCurrentPosition());
    stepper2->forceStopAndNewPosition(stepper2->getCurrentPosition());
  }
  movingForward = false;
}

// Detect a pulse executor that reports running but makes no software progress.
// This cannot detect wheel slip or a mechanically stalled motor without encoders.
static long progressPosition[2] = {0, 0};
static unsigned long progressAtMs[2] = {0, 0};
static void resetMotionProgress() {
  progressPosition[0] = stepper1->getCurrentPosition();
  progressPosition[1] = stepper2->getCurrentPosition();
  progressAtMs[0] = progressAtMs[1] = millis();
}
static bool serviceMotionProgress() {
  FastAccelStepper* wheels[2] = {stepper1, stepper2};
  for (unsigned i = 0; i < 2; ++i) {
    const long position = wheels[i]->getCurrentPosition();
    if (!wheels[i]->isRunning() || position != progressPosition[i]) {
      progressPosition[i] = position;
      progressAtMs[i] = millis();
    } else if (millis() - progressAtMs[i] >= MOTOR_PROGRESS_TIMEOUT_MS) {
      emergencyStopMotors();
      routeFaultLatched = true;
      shouldStop = true;
      Serial.println("[MOTOR] No step-counter progress; route fault latched");
      reportRouteFault();
      return false;
    }
  }
  return true;
}

static bool commandWheelTargets(long target1, long target2) {
  if (developerExecuting) {
    serviceDeveloperWatchdog();
    if (resetQueued || developerFailure.length() || operatorEmergencyLatched) return false;
  }
  // A live steering retarget must not refresh a stalled wheel's deadline.
  if (!motorsRunning()) resetMotionProgress();
  const auto result1 = stepper1->moveTo(target1);
  const auto result2 = stepper2->moveTo(target2);
  if (result1 != MOVE_OK || result2 != MOVE_OK) {
    // Never leave one wheel running when its partner rejected the command.
    emergencyStopMotors();
    Serial.println("[MOTOR] Wheel target rejected; both wheels stopped");
    return false;
  }
  return true;
}

// ── MPU-measured turns (merged from MPU_and_Motor-Latest/Calib) ─────────
// Turn targets are absolute along the route: each turn aims at the route's
// start heading +/- the sum of all turns so far, so heading drift picked up on
// a straight is removed by the next turn. Every halt, sonar and route-fault
// rule of the old step turns still applies between and inside spins.
enum class SpinResult : uint8_t { REACHED, WRONG_WAY, DATA_LOST, STEP_LIMIT, HALTED, FAILED };

// LiDAR-led route turns (owner, 2026-11-19 evening; HeadingControl TURN_LIDAR_*). Which walls
// say where a turn ends: the hallway's side walls (W lines) for an ordinary route turn, the
// parking wall behind (D lines) for the turn before a backing step, none for Developer tests.
enum class TurnLead : uint8_t { NONE, HALLWAY, REAR };
struct WallLead {
  TurnLead kind = TurnLead::NONE;
  float commandedDeg = 0.0f;  // the route's heading: the walls may move the stop this far
  float targetDeg = 0.0f;     // where the walls last said square is (valid once updates > 0)
  uint8_t updates = 0;        // scans that moved the stop, over the whole turn
  float limitDeg = HeadingControl::TURN_ALIGN_MAX_CORRECTION_DEG;  // turnAlignLimitDeg(turn)
};

// The bridge adds the LiDAR turn-sweep clearance (P frame T=) to its GO
// decision only between these notices. GO evidence received before
// [TURN:START] ignored that clearance, so the turn needs fresh confirmations.
class TurnSegmentNotice {
 public:
  TurnSegmentNotice() {
    ESP_Serial.println("[TURN:START]");
    if (!shouldStop) lastStopReason = "STOP:TURN_CLEARANCE";
    shouldStop = !testBypassesPath();
    resetGoEvidence();
    // A turn moves no part of the base forward: from here the sonar evidence is
    // the circle the base sweeps, at floor level (the LiDAR's sweep is above it).
    spinSonarCheck = true;
    reportMotionStatus();
  }
  ~TurnSegmentNotice() {
    spinSonarCheck = false;
    ESP_Serial.println("[TURN:END]");
  }
};

// Spinning in place: the sonar pings forward only (the rotation itself sweeps it).
struct SpinInProgress {
  SpinInProgress() { spinInProgress = true; }
  ~SpinInProgress() { spinInProgress = false; }
};

// Before a spin the robot stands still while the sonar surveys its whole span,
// so the spin-circle check has every bearing (bounded wait; the hold that may
// follow keeps surveying).
#define SPIN_SURVEY_WAIT_MS 2500UL
static void waitForSpinSurvey() {
  if (!operatorSonarEnabled || testBypassesSonar() || sonarLeftOut() || operatorEmergencyLatched ||
      stationWallAhead) return;
  const uint32_t since = (uint32_t)millis();
  while (frontRangeSweep.spinClearance(since, (uint32_t)millis()) == FrontRangeSweep::Spin::UNKNOWN &&
         (uint32_t)millis() - since < SPIN_SURVEY_WAIT_MS) {
    pollESP();
    serviceFrontRange();
    serviceBridgeRecovery();
    enforcePathWatchdog();
    if (resetQueued || routeFaultLatched) return;
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

static void serviceTurnSafety() {
  pollESP();
  serviceFrontRange();
  serviceBridgeRecovery();
  enforcePathWatchdog();
}

static bool turnMustHalt() {
  return resetQueued || routeFaultLatched || shouldStop || !pathCommandFresh() ||
         frontObstacleDetected();
}

static bool setSpinSpeed(uint32_t speedHz) {
  if (developerExecuting) {
    serviceDeveloperWatchdog();
    if (resetQueued || developerFailure.length() || operatorEmergencyLatched) return false;
  }
  speedHz = limitedTestSpeed(speedHz);
  if (stepper1->setSpeedInHz(speedHz) != 0 || stepper2->setSpeedInHz(speedHz) != 0)
    return false;
  stepper1->setAcceleration(ACCELERATION);
  stepper2->setAcceleration(ACCELERATION);
  stepper1->applySpeedAcceleration();
  stepper2->applySpeedAcceleration();
  return true;
}

static bool waitSpinStopped() {
  while (motorsRunning()) {
    if (!serviceMotionProgress()) return false;
    serviceTurnSafety();
    if (resetQueued || shouldStop) {
      activeBrakeStopMotors();
      return true;
    }
    delay(1);
  }
  return true;
}

// The newest scan of the walls that lead this turn, acquired at or after sinceMs: the
// heading (gyro frame) at which the robot is square to them. False without one.
static bool leadWallAxis(TurnLead kind, uint32_t sinceMs, uint32_t now, float* axisDeg,
                         uint32_t* acquisition) {
  if (kind == TurnLead::HALLWAY) return heading.wallAxisSince(sinceMs, now, axisDeg, acquisition);
  if (kind == TurnLead::REAR) {
    HeadingControl::RearView view;
    if (!heading.rearViewSince(sinceMs, now, &view)) return false;
    *axisDeg = view.axisDeg;
    *acquisition = view.acquisition;
    return true;
  }
  return false;
}

// One spin in place toward the target, stopping on the MPU heading. With a wall lead, the
// last TURN_LIDAR_WINDOW_DEG before the commanded heading turn slowly and each fresh scan of
// the leading walls moves the stop to where they say square is (at most
// lead->limitDeg from the command); lead->targetDeg returns it.
static SpinResult spinToward(float targetDeg, uint32_t maxSpeedHz, WallLead* lead = nullptr) {
  SpinInProgress spinning;
  const float startHeading = heading.heading();
  const float startError = targetDeg - startHeading;
  const int dir = startError > 0.0f ? 1 : -1;  // + = left
  const long start1 = stepper1->getCurrentPosition();
  const long start2 = stepper2->getCurrentPosition();
  const bool walls = lead != nullptr && lead->kind != TurnLead::NONE;
  // The walls may carry the stop up to lead->limitDeg past the command.
  const float stepLimit = (fabsf(startError) + (walls ? lead->limitDeg : 0.0f)) *
                          heading.stepsPerDeg() * HeadingControl::TURN_STEP_LIMIT_FACTOR + 300.0f;
  bool windowOpen = false, haveScan = false;
  uint32_t windowSinceMs = 0, lastScan = 0;
  FastAccelStepper* left = heading.leftMotor();
  FastAccelStepper* right = heading.rightMotor();
  uint32_t speed = heading.turnProfileSpeed(fabsf(startError),
      heading.turnSideConfirmed() ? maxSpeedHz : HeadingControl::TURN_CORRECTION_SPEED_HZ,
      ACCELERATION);
  if (!setSpinSpeed(speed)) {
    emergencyStopMotors();
    return SpinResult::FAILED;
  }
  resetMotionProgress();
  const MoveResultCode leftResult = dir > 0 ? left->runBackward() : left->runForward();
  const MoveResultCode rightResult = dir > 0 ? right->runForward() : right->runBackward();
  if (leftResult != MOVE_OK || rightResult != MOVE_OK) {
    emergencyStopMotors();
    Serial.println("[MOTOR] Spin command rejected; both wheels stopped");
    return SpinResult::FAILED;
  }

  SpinResult result = SpinResult::REACHED;
  uint32_t profileAt = (uint32_t)millis();
  while (true) {
    if (!serviceMotionProgress()) return SpinResult::FAILED;
    serviceTurnSafety();
    if (turnMustHalt()) {
      activeBrakeStopMotors();
      return SpinResult::HALTED;
    }
    const uint32_t now = (uint32_t)millis();
    if (!heading.sampleFresh(now, HeadingControl::TURN_DATA_TIMEOUT_MS)) {
      result = SpinResult::DATA_LOST;
      break;
    }
    const float turned = (heading.heading() - startHeading) * dir;
    if (turned < -HeadingControl::TURN_WRONG_WAY_DEG) {
      result = SpinResult::WRONG_WAY;
      break;
    }
    const float spunSteps = 0.5f * (
        fabsf((float)(stepper1->getCurrentPosition() - start1)) +
        fabsf((float)(stepper2->getCurrentPosition() - start2)));
    // A 90-degree floor test must rotate the chassis. End a lifted/stalled test
    // promptly instead of running it to the larger angle's full step limit.
    if (developerExecuting && (developerAction == 'L' || developerAction == 'R') &&
        developerAmount == 90 && fabsf(turned) < 0.5f &&
        spunSteps > HeadingControl::TURN_WRONG_WAY_DEG * heading.stepsPerDeg() + 300.0f) {
      developerFailure = "NO_ROTATION";
      emergencyStopMotors();
      return SpinResult::FAILED;
    }
    if (spunSteps > stepLimit) {
      result = SpinResult::STEP_LIMIT;
      break;
    }
    if (walls) {
      // The walls decide where the turn ends; the gyro carries the heading between scans.
      if (!windowOpen && (lead->commandedDeg - heading.turnHeadingNow()) * dir <=
                             HeadingControl::TURN_LIDAR_WINDOW_DEG) {
        windowOpen = true;
        windowSinceMs = now;  // a scan smeared by the fast part of the spin is not used
      }
      float axis = 0.0f;
      uint32_t acquisition = 0;
      if (windowOpen && leadWallAxis(lead->kind, windowSinceMs, now, &axis, &acquisition) &&
          (!haveScan || acquisition != lastScan)) {
        haveScan = true;
        lastScan = acquisition;
        const float square = lead->commandedDeg + HeadingControl::wrap180(axis - lead->commandedDeg);
        if (fabsf(square - lead->commandedDeg) <= lead->limitDeg) {
          targetDeg = square;
          lead->targetDeg = square;
          if (lead->updates < 255) ++lead->updates;
        }
      }
    }
    const float remainingDeg = (targetDeg - heading.turnHeadingNow()) * dir;
    if (remainingDeg <= HeadingControl::TURN_STOP_DEG) break;
    // Until a turn proves which motor is left, creep for the first degrees: a
    // wrong guess then backs off about 1 degree instead of an 8-degree jerk.
    const bool sideUnproven = !heading.turnSideConfirmed() &&
                              turned < HeadingControl::TURN_WRONG_WAY_DEG;
    uint32_t wanted = heading.turnProfileSpeed(remainingDeg,
        sideUnproven ? HeadingControl::TURN_CORRECTION_SPEED_HZ : maxSpeedHz, ACCELERATION);
    // Slow enough near the walls for each LiDAR scan to see them about 2 degrees apart.
    if (windowOpen && wanted > HeadingControl::TURN_LIDAR_SPEED_HZ)
      wanted = HeadingControl::TURN_LIDAR_SPEED_HZ;
    // The faster developer setting uses the approach profile too. Bound its
    // updates to 50 Hz instead of repeatedly rebuilding both stepper ramps.
    // Heading/stop/lease checks above still run on every loop iteration.
    if (wanted != speed && (!developerExecuting || now - profileAt >= 20U)) {
      // A bench test caps both values at its test speed: re-sending an unchanged
      // profile to both drivers several times a second only re-plans their ramps.
      if (limitedTestSpeed(wanted) != limitedTestSpeed(speed) && !setSpinSpeed(wanted)) {
        emergencyStopMotors();
        return SpinResult::FAILED;
      }
      speed = wanted;
      profileAt = now;
    }
    delay(1);
  }
  if (result == SpinResult::REACHED) {
    // The target heading has been reached: discard queued pulses now instead
    // of adding a deceleration tail beyond it. This helper only stops the
    // motors; a successful turn must not latch the operator emergency stop.
    emergencyStopMotors();
  } else {
    stepper1->stopMove();
    stepper2->stopMove();
    if (!waitSpinStopped()) return SpinResult::FAILED;
  }
  if (turnMustHalt()) return SpinResult::HALTED;
  return result;
}

// After aborting the wheel queues, keep observing fresh MPU samples. A fixed
// delay can declare DONE while the chassis is still rotating. Only developer
// measured turns use this extra check; it does not change the route hold rules.
static bool settleDeveloperTurn() {
  const uint32_t started = millis(), anchors = heading.reanchors();
  uint32_t accepted = heading.accepted(), quietAt = 0;
  float quietHeading = heading.heading();
  while ((uint32_t)millis() - started < 1500U) {
    serviceTurnSafety();
    if (turnMustHalt()) {
      developerEndsOnHold("TEST_TIMEOUT");
      return false;
    }
    const uint32_t now = millis();
    if (!heading.sampleFresh(now, HeadingControl::TURN_DATA_TIMEOUT_MS) ||
        heading.reanchors() != anchors) {
      if (!developerFailure.length()) developerFailure = "MPU_DATA_LOST";
      return false;
    }
    if (heading.accepted() != accepted) {
      accepted = heading.accepted();
      if (fabsf(heading.latestRate()) > 1.0f) quietAt = 0;
      else if (!quietAt || fabsf(heading.heading() - quietHeading) > 0.2f) {
        quietAt = now;
        quietHeading = heading.heading();
      } else if (now - quietAt >= 200U && now - started >= HeadingControl::TURN_SETTLE_MS) {
        return true;
      }
    }
    delay(1);
  }
  if (!developerFailure.length()) developerFailure = "TURN_UNSETTLED";
  return false;
}

static bool waitForTurnHeading(uint32_t timeoutMs) {
  const unsigned long started = millis();
  while (!heading.headingReady((uint32_t)millis())) {
    if (millis() - started >= timeoutMs) return false;
    serviceTurnSafety();
    if (resetQueued || routeFaultLatched || shouldStop) return false;
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return true;
}

static int measureWallAxis(float* axisOut, uint32_t timeoutMs = HeadingControl::ALIGN_WAIT_MS);

// Motion without heading feedback is not allowed (2026-11-11). The wheels are at
// rest here. Wait for the stream, in low power after LOW_POWER_AFTER_MS; only
// HEADING_RECOVERY_MS without it fails the route (10 s until 2026-11-12, which
// turned every S3 brownout restart into a permanent stop). When the stream comes
// back as a new S3 reference after a long hold, the walls must confirm the route
// direction before the robot moves on: someone may have turned it meanwhile.
static bool holdForHeading(bool verifyDirection) {
  const unsigned long started = millis();
  const uint32_t anchorsBefore = heading.reanchors();
  Serial.println("[HEADING] MPU stream missing; holding until it returns");
  ESP_Serial.println("[HEADING LOST holding]");
  struct HoldScope {
    HoldScope() { headingHoldActive = true; }
    ~HoldScope() { headingHoldActive = false; }
  } hold;
  LowPowerScope power;
  bool recovered = false, verificationPending = false, reportedMissingWalls = false;
  unsigned long lastRequestMs = 0;
  while (!resetQueued && !routeFaultLatched && !operatorEmergencyLatched) {
    const unsigned long held = millis() - started;
    if (held >= HeadingControl::HEADING_RECOVERY_MS) {
      Serial.println("[HEADING] Heading recovery/direction confirmation timed out; route fault");
      ESP_Serial.println("[HEADING LOST fault]");
      return false;
    }
    if (held >= LOW_POWER_AFTER_MS) enterLowPower("heading recovery");
    if (millis() - lastRequestMs >= (lowPowerActive ? LOW_POWER_STATUS_INTERVAL_MS : 100UL)) {
      requestStatus();
      lastRequestMs = millis();
    }
    serviceTurnSafety();
    if (resetQueued || routeFaultLatched || operatorEmergencyLatched) return false;
    if (!heading.headingReady((uint32_t)millis())) {
      vTaskDelay(pdMS_TO_TICKS(lowPowerActive ? 20 : 2));
      continue;
    }
    if (!recovered) ESP_Serial.println("[HEADING LOST recovered]");
    recovered = true;
    verificationPending = verificationPending ||
        (verifyDirection && millis() - started >= HeadingControl::HEADING_VERIFY_AFTER_MS &&
         heading.reanchors() != anchorsBefore);
    if (!verificationPending) return true;

    // W measurements flow even during STOP. Do not wait for GO here: ordinary
    // obstacle holds remain independent, while direction evidence shares the
    // original five-minute recovery budget. Missing/disagreeing walls keep us
    // stationary, and no measurement pair may span a new heading reference.
    const uint32_t anchorsAtCheck = heading.reanchors();
    const uint32_t elapsed = (uint32_t)(millis() - started);
    if (elapsed >= HeadingControl::HEADING_RECOVERY_MS) continue;
    const uint32_t remaining = HeadingControl::HEADING_RECOVERY_MS - elapsed;
    float axis = 0.0f;
    const int measured = measureWallAxis(&axis, min(remaining, HeadingControl::ALIGN_WAIT_MS));
    if (measured == -2) return false;
    if (millis() - started >= HeadingControl::HEADING_RECOVERY_MS) continue;
    if (!heading.headingReady((uint32_t)millis()) || heading.reanchors() != anchorsAtCheck) continue;
    if (measured != 1) {
      if (!reportedMissingWalls) ESP_Serial.println("[HEADING LOST verify=WAIT_WALLS]");
      reportedMissingWalls = true;
      continue;
    }
    // Hallways meet at right angles, and an outage in the middle of a turn may
    // leave the old hallway's walls in view: compare with the nearest 90 degrees
    // of the route and correct only that residual.
    const float offRoute = HeadingControl::wrap180(axis - heading.routeTarget());
    const float offGrid = offRoute - 90.0f * roundf(offRoute / 90.0f);
    if (fabsf(offGrid) > HeadingControl::ALIGN_MAX_CORRECTION_DEG) {
      Serial.printf("[HEADING] After the outage the walls are %+.1f deg off the route grid: "
                    "direction unknown; route fault\n", offGrid);
      ESP_Serial.printf("[HEADING LOST verify=FAIL walls=%+.1f]\n", offGrid);
      return false;
    }
    heading.setRouteTarget(heading.routeTarget() + offGrid);
    ESP_Serial.printf("[HEADING LOST verify=OK walls=%+.1f]\n", offGrid);
    return true;
  }
  return false;
}

// Hallway direction from two independent LiDAR scans acquired after the spin
// stopped. 1 = measured, 0 = no walls, -1 = scans disagree, -2 = stop requested.
static int measureWallAxis(float* axisOut, uint32_t timeoutMs) {
  const uint32_t since = (uint32_t)millis();
  float first = 0.0f;
  uint32_t firstAcquisition = 0;
  bool haveFirst = false;
  while ((uint32_t)millis() - since < timeoutMs) {
    serviceTurnSafety();
    if (resetQueued || routeFaultLatched || operatorEmergencyLatched) return -2;
    float axis = 0.0f;
    uint32_t acquisition = 0;
    if (heading.wallAxisSince(since, (uint32_t)millis(), &axis, &acquisition) &&
        (!haveFirst || acquisition != firstAcquisition)) {
      if (!haveFirst) {
        first = axis;
        firstAcquisition = acquisition;
        haveFirst = true;
      } else {
        if (fabsf(axis - first) > HeadingControl::ALIGN_AGREE_DEG) return -1;
        *axisOut = 0.5f * (axis + first);
        return 1;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return 0;
}

enum class AlignResult : uint8_t { NO_WALLS, INCONSISTENT, ALIGNED, CORRECTED, HALTED, FAILED };
static const char* alignText(AlignResult result) {
  switch (result) {
    case AlignResult::NO_WALLS:     return "NO_WALLS";
    case AlignResult::INCONSISTENT: return "INCONSISTENT";
    case AlignResult::ALIGNED:      return "OK";
    case AlignResult::CORRECTED:    return "CORRECTED";
    case AlignResult::HALTED:       return "HALTED";
    default:                        return "FAILED";
  }
}

// After the gyro says the turn is done, the walls say where the hallway really
// is. That removes the gyro's scale error and accumulated drift from the route:
// the next straight and the next turn start from the measured hallway axis.
// Without two agreeing scans nothing is changed.
static AlignResult alignToWalls(float gyroTargetDeg, float* beforeDeg, float* afterDeg,
                                float limitDeg = HeadingControl::TURN_ALIGN_MAX_CORRECTION_DEG) {
  *beforeDeg = *afterDeg = 0.0f;
  bool corrected = false;
  for (uint8_t pass = 0;; ++pass) {
    float axis = 0.0f;
    const int measured = measureWallAxis(&axis);
    if (measured == -2) return AlignResult::HALTED;
    if (measured <= 0) {
      if (corrected) return AlignResult::CORRECTED;
      return measured == 0 ? AlignResult::NO_WALLS : AlignResult::INCONSISTENT;
    }
    if (fabsf(axis - gyroTargetDeg) > limitDeg) {
      return corrected ? AlignResult::CORRECTED : AlignResult::INCONSISTENT;
    }
    const float residual = heading.heading() - axis;
    if (pass == 0) *beforeDeg = residual;
    *afterDeg = residual;
    heading.setRouteTarget(axis);
    if (fabsf(residual) <= HeadingControl::ALIGN_TOLERANCE_DEG) {
      return corrected ? AlignResult::CORRECTED : AlignResult::ALIGNED;
    }
    if (pass >= HeadingControl::ALIGN_MAX_PASSES) return AlignResult::CORRECTED;
    if (shouldStop || !pathCommandFresh() || frontObstacleDetected()) return AlignResult::HALTED;
    const SpinResult spin = spinToward(axis, HeadingControl::TURN_CORRECTION_SPEED_HZ);
    if (spin == SpinResult::HALTED) return AlignResult::HALTED;
    if (spin == SpinResult::DATA_LOST) return AlignResult::INCONSISTENT;
    if (spin != SpinResult::REACHED) return AlignResult::FAILED;
    corrected = true;
    responsiveDelay(HeadingControl::TURN_SETTLE_MS);
  }
}

// alignAfter: check the result against two wall scans and adopt the measured
// hallway direction (every ordinary route turn). Since 2026-11-19 evening the walls also
// lead the spin itself (TurnLead): the hallway walls when alignAfter, the parking wall when
// rearLed (the turn before a backing step), none for a Developer test. A station turn
// (reverse run) skips both.
static bool rotateToHeading(float targetDeg, float commandedDeg, bool alignAfter = true,
                            bool rearLed = false) {
  if (!stepper1 || !stepper2) return false;
  heading.attach(stepper1, stepper2);
  commandServoTracked(DEFAULT_VIEW);
  waitForSpinSurvey();
  const float startHeading = heading.heading();
  const long start1 = stepper1->getCurrentPosition();
  const long start2 = stepper2->getCurrentPosition();
  WallLead walls;
  walls.kind = developerExecuting ? TurnLead::NONE
             : rearLed ? TurnLead::REAR : alignAfter ? TurnLead::HALLWAY : TurnLead::NONE;
  walls.commandedDeg = walls.targetDeg = targetDeg;
  walls.limitDeg = HeadingControl::turnAlignLimitDeg(commandedDeg);
  bool flipped = false, clean = true;
  uint8_t passes = 0, spins = 0;
  while (passes < HeadingControl::TURN_MAX_PASSES) {
    if (resetQueued || routeFaultLatched) return false;
    const float frameBeforeGate = heading.routeTarget();
    if (!waitUntilMotionPermitted("during turn")) return false;
    targetDeg += heading.routeTarget() - frameBeforeGate;
    walls.commandedDeg += heading.routeTarget() - frameBeforeGate;
    walls.targetDeg += heading.routeTarget() - frameBeforeGate;
    if (!waitForTurnHeading(HeadingControl::MPU_WAIT_MS)) {
      if (resetQueued || routeFaultLatched) return false;
      if (shouldStop || !pathCommandFresh()) continue;
      // Never finish a turn by wheel steps: hold, then fault if it stays blind.
      const float frameBefore = heading.routeTarget();
      if (!holdForHeading()) return false;
      // A post-outage wall check may have corrected the route frame: the turn's
      // target moves with it.
      targetDeg += heading.routeTarget() - frameBefore;
      walls.commandedDeg += heading.routeTarget() - frameBefore;
      walls.targetDeg += heading.routeTarget() - frameBefore;
      clean = false;
      continue;
    }
    const float error = targetDeg - heading.heading();
    if (fabsf(error) <= HeadingControl::TURN_TOLERANCE_DEG) break;
    const uint32_t maxSpeed = developerExecuting ? TEST_SPEED_HZ : (passes == 0 || fabsf(error) > 10.0f)
        ? HeadingControl::TURN_MAX_SPEED_HZ : HeadingControl::TURN_CORRECTION_SPEED_HZ;
    ++spins;
    const uint8_t wallUpdatesBefore = walls.updates;
    const SpinResult result = spinToward(targetDeg, maxSpeed, &walls);
    // Where the walls said square is stays the target for the next pass too.
    if (walls.updates != wallUpdatesBefore) targetDeg = walls.targetDeg;
    if (result == SpinResult::HALTED) {
      if (developerEndsOnHold("TEST_TIMEOUT")) return false;  // a test never re-spins
      continue;  // the hold above owns the wait
    }
    if (result == SpinResult::FAILED) return false;
    ++passes;
    if (result == SpinResult::DATA_LOST && developerExecuting) {
      if (!developerFailure.length()) developerFailure = "MPU_DATA_LOST";
      return false;
    }
    if (result == SpinResult::WRONG_WAY) {
      // The motor-side guess was wrong; swap it once and retry.
      if (flipped || heading.turnSideConfirmed()) {
        Serial.println("[HEADING] TURN went the wrong way twice; route fault");
        if (developerExecuting && !developerFailure.length()) developerFailure = "WRONG_WAY";
        return false;
      }
      heading.swapTurnSides();
      flipped = true;
      clean = false;
      responsiveDelay(HeadingControl::TURN_SETTLE_MS);
      continue;
    }
    if (result == SpinResult::STEP_LIMIT) {
      // 1.5x the expected steps without reaching the heading: slipping or lifted
      // wheels. The robot's direction is unknown, so never continue the route.
      Serial.println("[HEADING] TURN step limit: wheels slipping or not rotating the chassis");
      // Lifted wheels: the gyro never sees the chassis rotate.
      if (developerExecuting && !developerFailure.length()) developerFailure = "NO_ROTATION";
      return false;
    }
    if (result == SpinResult::REACHED) heading.confirmTurnSides();
    else clean = false;  // DATA_LOST: the next pass re-reads the heading
    if (developerExecuting) {
      if (!settleDeveloperTurn()) return false;
    } else responsiveDelay(HeadingControl::TURN_SETTLE_MS);
  }
  movingForward = false;
  const float finalError = heading.heading() - targetDeg;
  const float gyroTurned = heading.heading() - startHeading;
  if (clean) {
    heading.learnStepsPerDeg(heading.heading() - startHeading,
                             (int32_t)(stepper1->getCurrentPosition() - start1),
                             (int32_t)(stepper2->getCurrentPosition() - start2));
  }
  if (flipped && heading.turnSideConfirmed()) {
    Serial.printf("[HEADING] first spin went the wrong way; set MOTOR1_IS_LEFT_GUESS = %s\n",
                  heading.motor1IsLeft() ? "true" : "false");
  }
  const float finalTolerance = developerExecuting ? HeadingControl::TURN_TOLERANCE_DEG : 5.0f;
  if (fabsf(finalError) > finalTolerance) {
    if (developerExecuting && !developerFailure.length()) developerFailure = "TURN_ACCURACY";
    Serial.println("[HEADING] TURN ended outside its final heading tolerance");
    ESP_Serial.printf("[HEADING TURN cmd=%+.1f gyro=%+.1f err=%+.2f align=NONE fault=1]\n",
                      commandedDeg, gyroTurned, finalError);
    return false;
  }
  float wallBefore = 0.0f, wallAfter = 0.0f;
  if (!alignAfter) {
    // lidar = scans of the leading walls (the parking wall before a backing step) that moved
    // the stop; the parking squares to two still scans of that wall next.
    ESP_Serial.printf("[HEADING TURN cmd=%+.1f gyro=%+.1f err=%+.2f lidar=%u align=SKIP spins=%u]\n",
                      commandedDeg, gyroTurned, finalError, (unsigned)walls.updates, (unsigned)spins);
    return !resetQueued && !routeFaultLatched;
  }
  responsiveDelay(HeadingControl::TURN_SETTLE_MS);
  const AlignResult align = alignToWalls(targetDeg, &wallBefore, &wallAfter, walls.limitDeg);
  // Commanded vs achieved. "gyro" is what the MPU measured; "lidar" how many wall scans led
  // the end of the spin; "wall_before" is how far two still scans say the robot was from the
  // hallway direction when the spin stopped, and "wall_after" what remained after any
  // correction.
  Serial.printf("[HEADING] TURN commanded %+.1f: gyro turned %+.1f (error %+.2f), %u wall scan(s) "
                "led it, walls %s %+.2f -> %+.2f deg, %u spin(s), %.1f steps/deg\n",
                commandedDeg, gyroTurned, finalError, (unsigned)walls.updates, alignText(align),
                wallBefore, wallAfter, (unsigned)spins, heading.stepsPerDeg());
  ESP_Serial.printf("[HEADING TURN cmd=%+.1f gyro=%+.1f err=%+.2f lidar=%u align=%s wall_before=%+.2f "
                    "wall_after=%+.2f spins=%u side=%s spd=%.1f]\n",
                    commandedDeg, gyroTurned, finalError, (unsigned)walls.updates, alignText(align),
                    wallBefore, wallAfter, (unsigned)spins, heading.motor1IsLeft() ? "M1L" : "M1R",
                    heading.stepsPerDeg());
  return align != AlignResult::FAILED && !resetQueued && !routeFaultLatched;
}

bool turnLeft(float degrees, bool alignAfter, bool rearLed) {
  if (!stepper1 || !stepper2 || !(degrees > 0.0f)) return false;
  TurnSegmentNotice notice;
  if (!movementGate(false)) return false;
  heading.addTurn(degrees);
  routeResume.commitTurn();
  return rotateToHeading(heading.routeTarget(), degrees, alignAfter && !stationStep,
                         rearLed && !stationStep);
}

bool turnRight(float degrees, bool alignAfter, bool rearLed) {
  if (!stepper1 || !stepper2 || !(degrees > 0.0f)) return false;
  TurnSegmentNotice notice;
  if (!movementGate(false)) return false;
  heading.addTurn(-degrees);
  routeResume.commitTurn();
  return rotateToHeading(heading.routeTarget(), -degrees, alignAfter && !stationStep,
                         rearLed && !stationStep);
}

// A spin to an absolute heading that is not a route turn (pre-run centring). The
// route frame is unchanged unless alignAfter adopts the measured hallway axis.
static bool spinToHeading(float targetDeg, bool alignAfter) {
  if (!stepper1 || !stepper2) return false;
  TurnSegmentNotice notice;
  const float frameBeforeGate = heading.routeTarget();
  if (!movementGate(false)) return false;
  targetDeg += heading.routeTarget() - frameBeforeGate;
  return rotateToHeading(targetDeg, targetDeg - heading.heading(), alignAfter);
}

// A route anchors its heading frame here. Without a confirmed MPU stream the
// route does not start: turns and straights both need heading feedback.
bool beginRouteHeading() {
  if (stepper1 && stepper2) heading.attach(stepper1, stepper2);
  const unsigned long started = millis();
  while (!heading.headingReady((uint32_t)millis()) &&
         millis() - started < HeadingControl::START_MPU_WAIT_MS) {
    pollESP();
    serviceFrontRange();
    serviceBridgeRecovery();
    enforcePathWatchdog();
    if (resetQueued) break;
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  bool ready = heading.headingReady((uint32_t)millis());
  // A bridge restarting just as the route starts is waited out like one during
  // the route (low power, bounded by HEADING_RECOVERY_MS), not refused at once.
  if (!ready && !resetQueued && !operatorEmergencyLatched) ready = holdForHeading(false);
  heading.beginRoute((uint32_t)millis());
  Serial.printf("[HEADING] Route frame %s (%lu packets OK, %lu rejected)\n",
                ready ? "anchored on MPU" : "NOT anchored: no MPU stream, route refused",
                (unsigned long)heading.accepted(), (unsigned long)heading.rejected());
  ESP_Serial.printf("[HEADING ROUTE:%s ok=%lu bad=%lu]\n", ready ? "MPU" : "NO_MPU",
                    (unsigned long)heading.accepted(), (unsigned long)heading.rejected());
  return ready;
}

// "Continue run" (2026-11-14): the route frame from before the emergency stop is
// kept. The executor heading continues across a new S3 reference, which is right
// only if nobody turned the robot meanwhile, so then two agreeing wall scans must
// put the route direction within ALIGN_MAX_CORRECTION_DEG of its right-angle grid
// (the same rule as a long heading outage). Missing walls keep it stopped.
bool resumeRouteHeading(uint32_t reanchorsAtStop) {
  if (stepper1 && stepper2) heading.attach(stepper1, stepper2);
  const unsigned long started = millis();
  while (!heading.headingReady((uint32_t)millis()) &&
         millis() - started < HeadingControl::START_MPU_WAIT_MS) {
    serviceTurnSafety();
    if (resetQueued || routeFaultLatched || operatorEmergencyLatched) return false;
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  bool ready = heading.headingReady((uint32_t)millis());
  if (!ready && !resetQueued && !operatorEmergencyLatched) ready = holdForHeading(false);
  if (!ready) {
    ESP_Serial.println("[HEADING ROUTE:NO_MPU continue]");
    return false;
  }
  if (heading.reanchors() == reanchorsAtStop) {
    ESP_Serial.println("[HEADING ROUTE:CONTINUE]");
    return true;
  }
  bool reportedMissingWalls = false;
  while (!resetQueued && !routeFaultLatched && !operatorEmergencyLatched) {
    const unsigned long elapsed = millis() - started;
    if (elapsed >= HeadingControl::HEADING_RECOVERY_MS) {
      ESP_Serial.println("[HEADING CONTINUE verify=TIMEOUT]");
      return false;
    }
    serviceTurnSafety();
    if (!heading.headingReady((uint32_t)millis())) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    const uint32_t anchorsAtCheck = heading.reanchors();
    float axis = 0.0f;
    const int measured = measureWallAxis(
        &axis, min((uint32_t)(HeadingControl::HEADING_RECOVERY_MS - elapsed), HeadingControl::ALIGN_WAIT_MS));
    if (measured == -2) return false;
    if (!heading.headingReady((uint32_t)millis()) || heading.reanchors() != anchorsAtCheck) continue;
    if (measured != 1) {
      if (!reportedMissingWalls) ESP_Serial.println("[HEADING CONTINUE verify=WAIT_WALLS]");
      reportedMissingWalls = true;
      continue;
    }
    const float offRoute = HeadingControl::wrap180(axis - heading.routeTarget());
    const float offGrid = offRoute - 90.0f * roundf(offRoute / 90.0f);
    if (fabsf(offGrid) > HeadingControl::ALIGN_MAX_CORRECTION_DEG) {
      ESP_Serial.printf("[HEADING CONTINUE verify=FAIL walls=%+.1f]\n", offGrid);
      return false;
    }
    heading.setRouteTarget(heading.routeTarget() + offGrid);
    ESP_Serial.printf("[HEADING CONTINUE verify=OK walls=%+.1f]\n", offGrid);
    return true;
  }
  return false;
}

// A route turn interrupted after its angle entered the route frame: spin to that
// target (the remaining angle), then align to the walls as every turn does.
bool resumeRouteTurn(bool alignAfter, bool rearLed) {
  if (!stepper1 || !stepper2) return false;
  TurnSegmentNotice notice;
  if (!movementGate(false)) return false;
  routeResume.commitTurn();
  const float target = heading.routeTarget();
  return rotateToHeading(target, HeadingControl::wrap180(target - heading.heading()),
                         alignAfter && !stationStep, rearLed && !stationStep);
}

// ============================================================
// ROUTE LEG NOTICE, STATION STEPS, REVERSE RUN (2026-11-14)
// ============================================================
// [LEG:<O|R><F|B>:<step>/<count>:<op>:<flags>] names the route step in progress
// (O outbound, R return; F forward, B the way back of a reverse run; op B bumps,
// S straight, H long hallway, L/R turn, K backing into the parking spot; flags =
// RouteStep STEP_* bits). It is
// sent when a step begins and every 2 s while it lasts; [LEG:0] ends it. The Pi
// uses the STATION bit, while fresh, to leave the station's walls out of its
// LiDAR holds. It is telemetry: it grants nothing, and when it stops arriving
// the Pi is back on its ordinary rules.
static void reportTripPosition(unsigned long now) {
  tripNoticeSentMs = now;
  if (!stepper1 || !stepper2) return;
  const int16_t position = routeResume.tripPosition(stepper1->getCurrentPosition(),
                                                    stepper2->getCurrentPosition());
  if (position >= 0) ESP_Serial.printf("%s%d]\n", tripNoticePrefix, (int)position);
}

void routeLegBegin(uint8_t route, bool reverse, uint8_t index, uint8_t count, RouteOp op,
                   uint8_t flags, int32_t wallAheadStepsBeyond) {
  static const char OPS[] = {'B', 'S', 'H', 'L', 'R', 'K'};  // K = backing (reverse parking)
  stationStep = (flags & STEP_STATION) != 0;
  stationWallAhead = (flags & (reverse ? STEP_WALL_AHEAD_REV : STEP_WALL_AHEAD_FWD)) != 0;
  stationStepsBeyondLeg = wallAheadStepsBeyond > 0 ? wallAheadStepsBeyond : 0;
  snprintf(legNotice, sizeof(legNotice), "[LEG:%c%c:%u/%u:%c:%u]",
           route == RouteResume::RETURN ? 'R' : 'O', reverse ? 'B' : 'F', (unsigned)index,
           (unsigned)count, OPS[(uint8_t)op < sizeof(OPS) ? (uint8_t)op : 1], (unsigned)flags);
  ESP_Serial.println(legNotice);
  legNoticeSentMs = millis();
  snprintf(tripNoticePrefix, sizeof(tripNoticePrefix), "[TRIP:%c%c:%u:",
           route == RouteResume::RETURN ? 'R' : 'O', reverse ? 'B' : 'F', (unsigned)index);
  reportTripPosition(legNoticeSentMs);
}

void routeLegEnd() {
  stationStep = stationWallAhead = false;
  stationStepsBeyondLeg = 0;
  if (legNotice[0] == '\0') return;
  legNotice[0] = '\0';
  ESP_Serial.println("[LEG:0]");
}

static void serviceLegReport() {
  if (legNotice[0] == '\0') return;
  const unsigned long now = millis();
  if (now - legNoticeSentMs >= 2000UL) {
    legNoticeSentMs = now;
    ESP_Serial.println(legNotice);
  }
  if (now - tripNoticeSentMs >= 1000UL) reportTripPosition(now);
}

// The nearest the station wall can read on the forward sonar right now, less a
// margin: an echo nearer than this is something between the robot and the wall.
// Negative when the wall cannot be told from an obstacle: the parked gap is not
// measured (STATION_PARK_GAP_CM < 0), or no straight is in progress.
static float stationWallFloorCm() {
  if (FrontRangeSweep::STATION_PARK_GAP_CM < 0.0f || spinSonarCheck || !stepper1 || !stepper2) return -1.0f;
  const int32_t left = routeResume.legLeft(stepper1->getCurrentPosition(),
                                           stepper2->getCurrentPosition());
  if (left < 0) return -1.0f;
  return (float)(left + stationStepsBeyondLeg) / HeadingControl::STEPS_PER_CM +
         FrontRangeSweep::STATION_PARK_GAP_CM - FrontRangeSweep::STATION_RANGE_MARGIN_CM;
}

// Reverse run: a spin to an absolute heading of the route frame, with the turn
// notices, gates and (unless the step is a station step) the wall alignment of
// every route turn.
bool spinToRouteHeading(float targetDeg, bool alignAfter) {
  return spinToHeading(targetDeg, alignAfter);
}

// The reverse run reached the start of its route.
void finishReverseRun(uint8_t route) {
  smoothDecelStopMotors();
  ESP_Serial.println("[REVERSE COMPLETE]");
  Serial.println("[REVERSE] Back at the start of the route");
  // Sent back on purpose: the same full bin must not set off again at once. Emptying it, a
  // start, or setting the place to Base re-arms the thresholds.
  operatorManualStartRequired = true;
  automaticHeldUntilClear = true;
  if (route == RouteResume::RETURN) {
    // Where the return route began: parked at the destination again.
    shouldStop = true;
    resetGoEvidence();
    movingForward = false;
    outboundComplete = true;
    garbyState = GarbyState::RUNNING;
    ESP_Serial.println("[OUTBOUND COMPLETE]");
  } else {
    fullReset();
  }
  queueSMSNotice(SmsNoticeKind::ROUTE,
      "GARBY: Reverse run completed. Robot is stopped at the start of the route.");
}

// ============================================================
// START OF A LONG HALLWAY RUN (owner, 2026-11-19 evening)
// ============================================================
// "The motors was keep adjusting if the moving forward to the center hallway was more than
// enough ... How about we run garby and while running, let's use the nudge to make it center
// of the hallway." The stand-still sidesteps that put the robot on the centre line before the
// run (centerBeforeLongRun, 2026-11-12) are gone: the straight's wall centring (HeadingControl
// serviceCentering, stronger the nearer a wall) brings it there while it drives. What stays is
// a still check that the robot is lined up with its hallway at all. On 2026-11-19 16:47-16:49
// a route started away from its spot saw its walls 109 degrees off the route and drove on the
// MPU into a wall, with front read-only on.
// Since 2026-11-21 (owner: "Adjust itself to make sure garby was straight on its pathway
// regardless if it was centered as long as it was straight. Nudge itself on the run to make it
// centered, make use of lidars map reading", both routes) it also straightens itself there:
// facing more than HALLWAY_STRAIGHT_DEG off the axis its walls give, it spins in place onto it
// (full turn gates; a hold waits), at most HALLWAY_STRAIGHT_MAX_SPINS times, re-measuring the
// walls after each spin. It never moves sideways.
bool checkHallwayBeforeLongRun() {
  if (!stepper1 || !stepper2) return false;
  const float facing = HeadingControl::wrap180(heading.heading() - heading.routeTarget());
  if (fabsf(facing) > HeadingControl::HALLWAY_START_MAX_ERROR_DEG) {
    ESP_Serial.printf("[HEADING HALLWAY fault=FACING_OFF_ROUTE err=%+.1f]\n", facing);
    Serial.println("[HEADING] Long hallway refused: the robot faces far off its route");
    return false;
  }
  uint8_t spins = 0;
  bool flipped = false;
  while (true) {
    responsiveDelay(HeadingControl::TURN_SETTLE_MS);  // both scans with the wheels at rest
    if (resetQueued || routeFaultLatched || operatorEmergencyLatched) return false;
    float axis = 0.0f;
    const int measured = measureWallAxis(&axis, HeadingControl::HALLWAY_CHECK_WAIT_MS);
    if (measured == -2) return false;
    if (measured != 1) {
      // No pair of agreeing walls (before or after a straightening spin): drive on the MPU, on
      // the last axis measured; the nudge engages when walls appear.
      ESP_Serial.println(measured == 0 ? "[HEADING HALLWAY walls=NONE]" : "[HEADING HALLWAY walls=UNSTABLE]");
      return true;
    }
    const float offRoute = HeadingControl::wrap180(axis - heading.routeTarget());
    if (fabsf(offRoute) > HeadingControl::TURN_ALIGN_MAX_CORRECTION_DEG) {
      ESP_Serial.printf("[HEADING HALLWAY fault=WALLS_OFF_ROUTE walls=%+.1f]\n", offRoute);
      Serial.println("[HEADING] Long hallway refused: the walls say the robot is not lined up with its hallway");
      return false;
    }
    // The hallway's own direction becomes the route's, as after a turn's wall alignment.
    heading.setRouteTarget(heading.routeTarget() + offRoute);
    const float error = HeadingControl::wrap180(heading.heading() - heading.routeTarget());
    if (fabsf(error) <= HeadingControl::HALLWAY_STRAIGHT_DEG ||
        spins >= HeadingControl::HALLWAY_STRAIGHT_MAX_SPINS) {
      exitLowPower();
      ESP_Serial.printf("[HEADING HALLWAY ok walls=%+.2f hdg=%+.2f spins=%u]\n", offRoute, error,
                        (unsigned)spins);
      return true;
    }
    ESP_Serial.printf("[HEADING HALLWAY straightening hdg=%+.2f]\n", error);
    // A spin in place: the bridge requires the spin sweep (T=) clear until [TURN:END]. The gate
    // may hold for minutes; the target is the route target after it, which follows any change
    // of the heading frame, and the walls are measured again after the spin.
    TurnSegmentNotice turn;
    waitForSpinSurvey();
    if (!movementGate(false)) return false;
    serviceTurnSafety();
    if (turnMustHalt() || !heading.sampleFresh((uint32_t)millis(), HeadingControl::TURN_DATA_TIMEOUT_MS)) continue;
    exitLowPower();
    const SpinResult result = spinToward(heading.routeTarget(), HeadingControl::TURN_CORRECTION_SPEED_HZ);
    if (result == SpinResult::HALTED || result == SpinResult::DATA_LOST) continue;
    if (result == SpinResult::WRONG_WAY) {
      if (flipped || heading.turnSideConfirmed()) return false;
      heading.swapTurnSides();
      flipped = true;
      continue;
    }
    if (result != SpinResult::REACHED) return false;
    heading.confirmTurnSides();
    ++spins;
  }
}

void emergencyStopMotors() {
  if (stepper1) stepper1->forceStopAndNewPosition(stepper1->getCurrentPosition());
  if (stepper2) stepper2->forceStopAndNewPosition(stepper2->getCurrentPosition());
  movingForward = false;
}

void smoothDecelStopMotors() {
  controlledStopMotors(GENTLE_STOP_DECEL, 1800UL);
}

void activeBrakeStopMotors() {
  // Fast enough for a 95 cm LiDAR stop margin, but without the previous
  // counter-torque reverse pulse that could jerk or spill the payload.
  controlledStopMotors(SAFETY_STOP_DECEL, 650UL);
}

static bool setMoveSpeeds(uint32_t speed1, uint32_t speed2) {
  // Enforce the bench cap after trims, and never reuse an earlier faster
  // profile when a speed setter rejects this request.
  const int8_t result1 = stepper1->setSpeedInHz(limitedTestSpeed(speed1));
  const int8_t result2 = stepper2->setSpeedInHz(limitedTestSpeed(speed2));
  if (result1 != 0 || result2 != 0) {
    emergencyStopMotors();
    if (developerExecuting && !developerFailure.length()) developerFailure = "SPEED_REJECTED";
    Serial.println("[MOTOR] Speed profile rejected; both wheels stopped");
    return false;
  }
  stepper1->setAcceleration(ACCELERATION);
  stepper2->setAcceleration(ACCELERATION);
  return true;
}

void startStraight() {
  enforcePathWatchdog();
  if (!stepper1 || !stepper2 || shouldStop || !pathCommandFresh()) return;
  motionBaseSpeed = MAX_SPEED;
  const uint32_t motor1Speed = (uint32_t)(motionBaseSpeed *
    (1.0f + constrain(MOTOR1_TRIM_PCT, -10.0f, 10.0f) / 100.0f));
  const uint32_t motor2Speed = (uint32_t)(motionBaseSpeed *
    (1.0f + constrain(MOTOR2_TRIM_PCT, -10.0f, 10.0f) / 100.0f));
  if (!setMoveSpeeds(motor1Speed, motor2Speed)) return;
  const auto result1 = stepper1->runForward();
  const auto result2 = stepper2->runForward();
  if (result1 != MOVE_OK || result2 != MOVE_OK) {
    emergencyStopMotors();
    Serial.println("[MOTOR] Continuous start rejected; both wheels stopped");
    return;
  }
  movingForward = true;
}

static bool startTargetMove(long target1, long target2, uint32_t speed = MAX_SPEED) {
  enforcePathWatchdog();
  if (!stepper1 || !stepper2 || shouldStop || !pathCommandFresh()) return false;
  motionBaseSpeed = limitedTestSpeed(speed);
  const uint32_t motor1Speed = (uint32_t)(motionBaseSpeed *
    (1.0f + constrain(MOTOR1_TRIM_PCT, -10.0f, 10.0f) / 100.0f));
  const uint32_t motor2Speed = (uint32_t)(motionBaseSpeed *
    (1.0f + constrain(MOTOR2_TRIM_PCT, -10.0f, 10.0f) / 100.0f));
  if (!setMoveSpeeds(motor1Speed, motor2Speed)) return false;
  if (!commandWheelTargets(target1, target2)) return false;
  movingForward = true;
  return true;
}

static uint32_t trimmedMotorSpeed(uint32_t baseSpeed, float trimPct) {
  trimPct = constrain(trimPct, -10.0f, 10.0f);
  return (uint32_t)((float)baseSpeed * (1.0f + trimPct / 100.0f));
}

// ── servo tracking ────────────────────────────────────────────
// Positions are 10-bit and written as map(position, 0, 1023, 0, 180) degrees
// (owner, 2026-12-03). A sweep never stops: the VL53L1X ranges back to back
// and each result takes the bearing the sweep had in the middle of its shot.
static constexpr float SWEEP_POSITIONS_PER_MS = FrontRangeSweep::SWEEP_DEG_PER_S * 1023.0f / 180000.0f;
static constexpr uint32_t SWEEP_STALL_MS = TOF_BUDGET_MS;  // a longer loop pause restarts the sweep
static constexpr uint32_t SWEEP_REBASE_MS = 60000;         // keeps the phase arithmetic small
static int servoPosition = -1;  // last written
static int servoDirection = 1;
static int sweepFirst = -1, sweepLast = -1, sweepFrom = 0, sweepDirection = 1;
static uint32_t sweepAtMs = 0, sweepServicedAtMs = 0;
static float sweepPositionsPerMs = SWEEP_POSITIONS_PER_MS;  // slower for the look
static SweepLag sweepLag;

// The lowest position map() writes as these degrees.
static int servoPositionFor(int degrees) {
  return constrain((degrees * 1023 + 179) / 180, 0, 1023);
}

static void writeServo(int position) {
  if (!operatorSonarEnabled || (operatorEmergencyLatched && !frontRangeMapActive()))
    position = servoPositionFor(DEFAULT_VIEW);
  position = constrain(position, servoPositionFor(SCAN_RIGHT), servoPositionFor(SCAN_LEFT));
  if (position == servoPosition) return;
  const long degrees = map(position, 0, 1023, 0, 180);
  if (servoPosition < 0 || degrees != map(servoPosition, 0, 1023, 0, 180)) servo.write(degrees);
  if (servoPosition >= 0) servoDirection = position > servoPosition ? 1 : -1;
  servoPosition = position;
}

static bool frontRangeSweeping() {
  return tofRanging && sweepLast > sweepFirst;
}

// One PWM frame plus travel between two written positions; zero for none.
static uint32_t servoTravelMs(int from, int to) {
  const long degrees = labs(map(to, 0, 1023, 0, 180) - map(from, 0, 1023, 0, 180));
  return degrees ? 1000UL / SERVO_PWM_HZ + (uint32_t)degrees * SERVO_MS_PER_DEG : 0;
}

// Results wait until the servo can be where the sweep says: the later of the waits,
// retired by the first shot that begins after it.
static void settleTof(uint32_t validFrom) {
  if (!tofSettling || (int32_t)(validFrom - tofValidFromMs) > 0) tofValidFromMs = validFrom;
  tofSettling = true;
}

static void commandServoTracked(int angle) {
  const int before = servoPosition;
  writeServo(servoPositionFor(angle));
  if (before >= 0 && servoPosition != before) settleTof(millis() + servoTravelMs(before, servoPosition));
  sweepFirst = sweepLast = -1;  // the next sweep starts from here
}

// Where the sweep commands the servo at time t, folded back and forth across its
// span, and which way it is moving then.
static int sweepPositionAt(uint32_t t, int* direction = nullptr) {
  const long length = sweepLast - sweepFirst;
  if (length <= 0) return sweepFirst;
  long u = sweepFrom - sweepFirst +
           sweepDirection * lroundf((float)(int32_t)(t - sweepAtMs) * sweepPositionsPerMs);
  u %= 2 * length;
  if (u < 0) u += 2 * length;
  if (direction) *direction = u < length ? sweepDirection : -sweepDirection;
  return (int)(sweepFirst + (u <= length ? u : 2 * length - u));
}

// Restart the sweep where the servo stands after a new span, a direct command or
// a stalled loop. Results count again once the servo follows the new sweep.
static void aimSweep(int firstBearing, int lastBearing, uint32_t now,
                     float positionsPerMs = SWEEP_POSITIONS_PER_MS) {
  const int first = servoPositionFor(DEFAULT_VIEW + firstBearing);
  const int last = servoPositionFor(DEFAULT_VIEW + lastBearing);
  const bool stalled = last > first && now - sweepServicedAtMs > SWEEP_STALL_MS;
  sweepServicedAtMs = now;
  if (first == sweepFirst && last == sweepLast && positionsPerMs == sweepPositionsPerMs && !stalled) {
    if (now - sweepAtMs >= SWEEP_REBASE_MS) {  // the same sweep, restated from now
      int direction = sweepDirection;
      sweepFrom = sweepPositionAt(now, &direction);
      sweepDirection = direction;
      sweepAtMs = now;
    }
    return;
  }
  const int from = servoPosition < 0 ? first : constrain(servoPosition, first, last);
  const uint32_t travel = servoPosition < 0 ? 0 : servoTravelMs(servoPosition, from);
  sweepFirst = first;
  sweepLast = last;
  sweepFrom = from;
  sweepDirection = servoDirection;
  sweepAtMs = now;
  sweepPositionsPerMs = positionsPerMs;
  sweepLag.restart();
  // A jump waits for the servo to arrive; a continued sweep for its lag.
  settleTof(now + (travel ? travel : (uint32_t)lroundf(sweepLag.ms())));
}

// Each forward reading is status-checked. A finished shot with no target
// uses the existing far sentinel. An invalid shot breaks the clear streak.
static void recordFrontSample(int16_t mm, uint32_t acquiredAt = millis()) {
  if (mm < 0) {
    frontClearCount = frontBlockedCount = 0;
    frontFilterCount = frontFilterIndex = 0;
    return;
  }
  const float distanceCm = mm == 0 ? 999.0f : mm * 0.1f;
  // Confirmation and filtering must never combine samples across an outage.
  if (!frontDistanceFresh()) {
    frontClearCount = frontBlockedCount = 0;
    frontFilterCount = frontFilterIndex = 0;
  }
  lastFrontSampleMs = acquiredAt;
  latestFrontSampleValid = true;

  frontFilterWindow[frontFilterIndex] = distanceCm;
  frontFilterIndex = (frontFilterIndex + 1U) % 3U;
  if (frontFilterCount < 3U) frontFilterCount++;

  if (frontFilterCount == 1U) {
    frontDistance = distanceCm;
  } else if (frontFilterCount == 2U) {
    frontDistance = min(frontFilterWindow[0], frontFilterWindow[1]);
  } else {
    frontDistance = medianOfThree(frontFilterWindow[0],
                                  frontFilterWindow[1],
                                  frontFilterWindow[2]);
  }

  if (distanceCm <= VERY_CLOSE_DISTANCE_CM) {
    frontEmergencyActive = true;
    frontObstacleLatched = true;
    frontBlockedCount = FRONT_RANGE_BLOCK_CONFIRM_SAMPLES;
    frontClearCount = 0;
    return;
  }

  if (distanceCm > VERY_CLOSE_DISTANCE_CM + 10.0f) {
    frontEmergencyActive = false;
  }

  if (distanceCm <= FRONT_RANGE_STOP_DISTANCE_CM) {
    if (frontBlockedCount < 255U) frontBlockedCount++;
    frontClearCount = 0;
    if (frontBlockedCount >= FRONT_RANGE_BLOCK_CONFIRM_SAMPLES) {
      frontObstacleLatched = true;
    }
  } else {
    frontBlockedCount = 0;
    if (distanceCm >= FRONT_RANGE_CLEAR_DISTANCE_CM) {
      if (frontClearCount < 255U) frontClearCount++;
      if (frontClearCount >= FRONT_RANGE_CLEAR_CONFIRM_SAMPLES) {
        frontObstacleLatched = false;
        frontEmergencyActive = false;
      }
    } else {
      frontClearCount = 0;
    }
  }
}

static void resetFrontRangeEvidence(bool requireClear) {
  stopTofMap();
  sweepFirst = sweepLast = -1;  // discard any shot already in flight
  frontRangeSweep.reset();
  latestFrontSampleValid = false;
  frontDistance = 999.0f;
  frontFilterCount = frontFilterIndex = 0;
  frontBlockedCount = frontClearCount = 0;
  frontObstacleLatched = requireClear && operatorSonarEnabled;
  frontEmergencyActive = false;
  tofNudge = '-';
  lookPhase = LookPhase::OFF;  // the map went with the evidence
  lookVerdict = FrontRangeSweep::Look::NONE;
  lookNextAtMs = millis();
  lookHeld = false;
  frontRangeMapChanged = true;
}

// The Developer sweep runs only while the emergency stop holds GARBY: released, it is
// ready to run (owner, 2026-12-03). Release ends the sweep.
static bool tofMapAllowed() {
  return bridgeLinkUp && garbyState == GarbyState::IDLE && !outboundComplete &&
         operatorEmergencyLatched && operatorSonarEnabled && !routeFaultLatched &&
         !resetQueued && !operatorRebootScheduled && !developerQueued && !developerExecuting && !motorsRunning();
}

static void stopTofMap(const char* event) {
  if (!tofMapId[0]) return;
  tofMapId[0] = '\0';
  // Park even when a failed sensor cannot reach the normal ranging loop.
  commandServoTracked(DEFAULT_VIEW);
  ESP_Serial.println(event);
}

static void renewTofMap(const String& packet) {
  if (packet.length() != 13 || packet.charAt(12) != ']' || !tofInitialized || !tofMapAllowed()) return;
  const char* id = packet.c_str() + 4;
  for (unsigned i = 0; i < 8; ++i) {
    if (!((id[i] >= '0' && id[i] <= '9') || (id[i] >= 'a' && id[i] <= 'f'))) return;
  }
  const uint32_t now = millis();
  if (!tofMapId[0] || strncmp(tofMapId, id, 8) != 0 || now - tofMapLeaseAtMs >= TOF_MAP_LEASE_MS) {
    resetFrontRangeEvidence();  // collect fresh motion evidence after restoring the full field
    memcpy(tofMapId, id, 8);
    ESP_Serial.println("[TOF MAP:START]");
  }
  tofMapLeaseAtMs = now;
}

bool frontRangeMapActive() {
  return tofMapId[0] != '\0';
}

// `window`: SPADs across and up, 4 to 16. The full 16 centres it; fewer see a narrower cone.
static bool configureTof(uint8_t window) {
  if (!tof.setDistanceMode(VL53L1X::Short) || tof.last_status != 0 ||
      !tof.setMeasurementTimingBudget(TOF_BUDGET_MS * 1000U) || tof.last_status != 0) return false;
  tof.setROISize(window, window);
  if (tof.last_status != 0) return false;
  tofWindow = window;
  return true;
}

static void reportTofLoss(const char* why) {
  if (tofFailureReported) return;
  tofFailureReported = true;
  ESP_Serial.printf("[TOF LOST:%s]\n", why);
  Serial.printf("[TOF LOST:%s]\n", why);
}

static void initializeTof() {
  tofRetryAtMs = millis() + TOF_RETRY_MS;
  if (!tofBusStarted) {
    tofBusStarted = Wire.begin(TOF_SDA_PIN, TOF_SCL_PIN, 400000);
    Wire.setTimeOut(5);
  }
  tof.setTimeout(75);
  tofInitialized = tofBusStarted && tof.init() && tof.last_status == 0;
  if (!tofInitialized) {
    reportTofLoss(tofBusStarted ? "INIT" : "BUS");
    return;
  }
  // Abort any acquisition the sensor kept running across an executor restart.
  tof.stopContinuous();
  tofRanging = false;
  tof.writeReg16Bit(VL53L1X::RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS, (uint16_t)(TOF_FAINT_MCPS * 128.0f));  // 9.7 fixed point
  tofInitialized = tof.last_status == 0 && configureTof(TOF_FULL_WINDOW);
  if (tofInitialized) {
    if (tofFailureReported) ESP_Serial.println("[TOF READY]");
    tofFailureReported = false;
    Serial.println("[TOF] VL53L1X ready");
  } else {
    reportTofLoss("CONFIG");
  }
}

void initFrontRange() {
  resetFrontRangeEvidence(false);
  commandServoTracked(DEFAULT_VIEW);
  initializeTof();
}

// While parked, take forward samples at the slower cadence.
static FrontRangeSweep::Pattern frontRangePatternNow(bool* parked) {
  *parked = false;
  // The emergency stop parks the servo forward (commandServoTracked forces it).
  if (operatorEmergencyLatched) {
    *parked = true;
    return FrontRangeSweep::Pattern::FORWARD;
  }
  if (!sonarLeftOut()) {
    if (spinSonarCheck && !spinInProgress) return FrontRangeSweep::Pattern::SURVEY;
    if (!backingActive && !spinInProgress &&
        (routeFrontRangeActive() || movingForward || developerExecuting))
      return FrontRangeSweep::Pattern::CRUISE;
  }
  *parked = !spinInProgress;
  return FrontRangeSweep::Pattern::FORWARD;
}

// ── the look (owner, 2026-12-04) ─────────────────────────────
// "when stopped then read the area if there was a moving object or something that
// ACTUALLY BLOCKING GARBY". Held by a low return on the long hallway with the wheels at
// rest, the servo goes to the nearer end and the sensor, on its narrower window, sweeps
// across and back at FrontRangeSweep::LOOK_DEG_PER_S. A clear verdict maps what it saw:
// the route sweep's returns the map accounts for no longer hold. Moving looks again at
// once; blocked keeps the hold and looks again after LOOK_REPEAT_MS.

static bool lookAllowed() {
  return sonarHallwayRun && !leavingStraight && tofInitialized && operatorSonarEnabled &&
         heading.headingReady((uint32_t)millis()) && !operatorEmergencyLatched && !developerExecuting && !spinSonarCheck && !spinInProgress &&
         !backingActive && !frontRangeMapActive() && !resetQueued && !routeFaultLatched && !motorsRunning();
}

static void endLook() {
  lookPhase = LookPhase::OFF;
  lookVerdict = FrontRangeSweep::Look::NONE;
}

// For the floor log (2026-12-05: five looks in 35 s left no trace of what they saw): the
// verdict, the mapped points and the one nearest the path, left (+) of and ahead of the sensor.
static void reportLook(const FrontRangeSweep::Path& path) {
  static const char* const VERDICTS[] = {"NONE", "CLEAR", "BLOCKED", "THIN", "MOVING", "UNSEEN"};
  float nearestLeft = 0.0f, nearestAhead = 0.0f;
  for (unsigned i = 0; i < frontRangeSweep.mapCount(); ++i) {
    float forward = 0.0f, left = 0.0f;
    bool post = false;
    frontRangeSweep.mapped(i, path, &forward, &left, &post);
    if (i == 0 || fabsf(left) < fabsf(nearestLeft)) {
      nearestLeft = left;
      nearestAhead = forward;
    }
  }
  ESP_Serial.printf("[TOF LOOK verdict=%s points=%u nearest_left=%+.0f ahead=%.0f]\n",
                    VERDICTS[(int)lookVerdict], frontRangeSweep.mapCount(), nearestLeft, nearestAhead);
}

static void startLook(uint32_t now, bool full) {
  frontRangeSweep.beginLook();
  lookFull = full;
  lookPhase = LookPhase::AIM;
  lookPass = 0;
  lookStartedMs = now;
  lookDirection = servoPosition <= servoPositionFor(DEFAULT_VIEW) ? 1 : -1;
}

static void serviceLook(uint32_t now) {
  // The map stands in the heading's frame; a heading lost may come back on a new one.
  if (!heading.headingReady(now) && frontRangeSweep.mapCount()) {
    frontRangeSweep.forgetMap();
    frontRangeMapChanged = true;
  }
  if (lookPhase != LookPhase::OFF) {
    if (!lookAllowed() || now - lookStartedMs > LOOK_TIMEOUT_MS) {
      endLook();
      lookNextAtMs = now + LOOK_REPEAT_MS;
    } else if (lookPhase == LookPhase::AIM && !tofSettling) {
      lookPhase = LookPhase::SWEEP;  // at the end: the sweep turns away from it
    } else if (lookPass >= 2) {
      const FrontRangeSweep::Path path = frontRangePath();
      lookVerdict = frontRangeSweep.finishLook(path, lookFull);
      lookPhase = LookPhase::OFF;
      lookNextAtMs = now + (lookVerdict == FrontRangeSweep::Look::MOVING ? 0 : LOOK_REPEAT_MS);
      frontRangeMapChanged = true;
      reportLook(path);
      if (lookVerdict == FrontRangeSweep::Look::UNSEEN) startLook(now, true);
    }
    return;
  }
  // Held at rest by the ToF gate for LOOK_AFTER_MS, the sweep still blocking. The hold
  // times it, not the latch: at the stop distance a bearing's latch drops each sweep.
  if (!lookAllowed() || !(haltWaitingForClearance && haltRequiresLocal)) {
    lookHeld = false;
    return;
  }
  if (!lookHeld) {
    lookHeld = true;
    lookHeldSinceMs = now;
  }
  if (now - lookHeldSinceMs < LOOK_AFTER_MS || (int32_t)(now - lookNextAtMs) < 0 ||
      !frontRangeSweep.blocking(now, frontRangePath(), true)) return;
  startLook(now, false);
}

// Short mode ranges about 1.3 m. Facing an open hallway the shots came back out of
// bounds or wrapped, all read as unknown, so no sweep was ever complete and every route
// held at "Checking low front clearance" (owner, 2026-12-03).
static int16_t readTofMillimetres(uint16_t mm, VL53L1X::RangeStatus status) {
  switch (status) {
    case VL53L1X::RangeValid:
    case VL53L1X::RangeValidNoWrapCheckFail:
      return mm == 0 ? -1 : mm <= TOF_MAX_MM ? (int16_t)mm : 0;
    case VL53L1X::RangeValidMinRangeClipped:
      return (int16_t)min(mm > 0 ? mm : (uint16_t)1, (uint16_t)40);
    case VL53L1X::SignalFail:       // a completed shot with no target
    case VL53L1X::OutOfBoundsFail:  // nothing within this distance mode's range
    case VL53L1X::WrapTargetFail:   // a target beyond the range; its distance is aliased
      return 0;
    case VL53L1X::SigmaFail:
      // A weak, noisy return. Near, perhaps a dark object: it holds and, being under the
      // clear distance, never clears. Beyond reach: nothing near. Between: unknown.
      return mm == 0 ? -1 : mm < TOF_WEAK_HOLD_MM ? (int16_t)mm : mm > TOF_WEAK_FAR_MM ? 0 : -1;
    default:  // a bus failure or a missing/invalid result
      return -1;
  }
}

// One reading for the Developer map, the look or the route's evidence.
static void recordShot(int degrees, int16_t mm, uint32_t shotAt, int32_t position) {
  if (frontRangeMapActive()) {
    const long bin = lroundf((float)(degrees - DEFAULT_VIEW) / TOF_MAP_STEP_DEG) + TOF_MAP_CENTRE_BIN;
    if (bin < 0 || bin >= (long)sizeof(TOF_MAP_BINS) - 1 || ESP_Serial.availableForWrite() < 22) return;
    char line[23];
    snprintf(line, sizeof(line), "[TR:%.8s:%c:%d]", tofMapId, TOF_MAP_BINS[bin], mm);
    ESP_Serial.println(line);
  } else if (lookPhase == LookPhase::SWEEP) {
    if (lookPass < 2) frontRangeSweep.recordLook(lookPass, degrees - DEFAULT_VIEW, mm);
  } else {
    frontRangeSweep.record(degrees, mm, shotAt, position, frontRangePath());
  }
}

// Neighbouring shots of one pass with a faint return at one distance. Two to five of them, with
// farther or nothing on both sides, are a thin thing such as an armchair's foot and are recorded as
// returns. The rest (the floor, a single odd shot) is no target, as before 2026-12-24, and while a
// floor gives such returns no faint run counts.
class FaintRun {
 public:
  // `faintMm`: the shot's faint range, or 0; `mm`: what the shot counts as otherwise.
  void shot(int degrees, int16_t faintMm, int16_t mm, uint32_t at, int32_t position, int direction) {
    if (count_ && at - shots_[count_ - 1].at > MAX_GAP_MS) count_ = 0;  // the sweep was interrupted
    if (direction != direction_) {  // the pass ended, nothing seen beyond the run
      for (uint8_t i = 0; i < count_; ++i) recordShot(shots_[i].degrees, 0, shots_[i].at, shots_[i].position);
      count_ = 0;
      direction_ = direction;
      straysBefore_ = strays_;
      strays_ = 0;
      lastCm_ = NAN;
    }
    const int16_t seenMm = faintMm > 0 ? faintMm : mm;
    const float cm = seenMm > 0 ? seenMm * 0.1f : seenMm == 0 ? INFINITY : NAN;  // NAN: not seen past
    const bool same = fabsf(cm - lastCm_) <= FrontRangeSweep::SURFACE_STEP_CM;
    if (faintMm <= 0) edge_ |= same;
    if (faintMm <= 0 || !same) {
      close(cm - lastCm_ > FrontRangeSweep::SURFACE_STEP_CM);
      open_ = lastCm_ - cm > FrontRangeSweep::SURFACE_STEP_CM;
      edge_ = faintMm <= 0;
    }
    lastCm_ = cm;
    if (faintMm <= 0) {
      recordShot(degrees, mm, at, position);
      return;
    }
    if (count_ == MAX_SHOTS) {  // too wide
      close(false);
      open_ = edge_ = false;
    }
    const Shot shot = {degrees, faintMm, at, position};
    shots_[count_++] = shot;
  }

 private:
  static constexpr uint8_t MIN_SHOTS = 2, MAX_SHOTS = 5;  // 5 degrees apart: a thin thing fills the window's 20
  static constexpr uint8_t MAX_STRAYS = 2;                // over this pass and the last (estimate)
  static constexpr uint32_t MAX_GAP_MS = 100;
  struct Shot {
    int degrees;
    int16_t mm;
    uint32_t at;
    int32_t position;
  };

  // The run is over; `past`: the shot after it sees farther.
  void close(bool past) {
    const bool thin = open_ && past && !edge_ && count_ >= MIN_SHOTS;
    if (!thin && !edge_) strays_ = (uint8_t)min(100, strays_ + count_);
    const bool counts = thin && strays_ + straysBefore_ <= MAX_STRAYS;
    for (uint8_t i = 0; i < count_; ++i)
      recordShot(shots_[i].degrees, counts ? shots_[i].mm : 0, shots_[i].at, shots_[i].position);
    count_ = 0;
  }

  Shot shots_[MAX_SHOTS];
  uint8_t count_ = 0, strays_ = 0, straysBefore_ = 0;
  int direction_ = 0;
  float lastCm_ = NAN;
  bool open_ = false;  // the shot before the run sees farther
  bool edge_ = false;  // the run joins a solid return: that thing's own edge
};
static FaintRun faintRun;

// For the bench check: the nearest return of the last two seconds of the Developer sweep and its light.
static void reportNearestReturn(int bearing, uint16_t mm, VL53L1X::RangeStatus status) {
  static uint32_t sinceMs = 0;
  static int nearestDeg = 0;
  static uint16_t nearestMm = 0;
  static float signal = 0.0f, ambient = 0.0f;
  if ((status == VL53L1X::RangeValid || status == VL53L1X::SigmaFail) && mm > 0 && (nearestMm == 0 || mm < nearestMm)) {
    nearestDeg = bearing;
    nearestMm = mm;
    signal = tof.ranging_data.peak_signal_count_rate_MCPS;
    ambient = tof.ranging_data.ambient_count_rate_MCPS;
  }
  if (millis() - sinceMs < 2000UL || ESP_Serial.availableForWrite() < 60) return;
  sinceMs = millis();
  if (nearestMm)
    ESP_Serial.printf("[TOF SEES b=%+d mm=%u signal=%.2f ambient=%.2f]\n", nearestDeg, (unsigned)nearestMm, signal, ambient);
  nearestMm = 0;
}

// A result whose shot ended at doneAt. The servo trails its command, and the shot
// integrates over the whole budget.
static void finishTofShot(uint16_t mm, VL53L1X::RangeStatus status, uint32_t doneAt,
                          bool mapping, bool parked) {
  int direction = 0;
  const int degrees = (int)map(sweepPositionAt(doneAt - TOF_BUDGET_MS / 2 - (uint32_t)lroundf(sweepLag.ms()), &direction),
                               0, 1023, 0, 180);
  const int bearing = degrees - DEFAULT_VIEW;
  if (mapping) reportNearestReturn(bearing, mm, status);
  int16_t faint = 0;
  if (tof.ranging_data.peak_signal_count_rate_MCPS < TOF_SOLID_MCPS &&
      (status == VL53L1X::RangeValid || status == VL53L1X::SigmaFail)) {
    if (status == VL53L1X::RangeValid && direction && mm > 0 && mm <= TOF_FAINT_FAR_MM) faint = (int16_t)mm;
    status = VL53L1X::SignalFail;  // what the driver's own limit called it
  }
  const int16_t distance = mapping && status == VL53L1X::RangeValidMinRangeClipped ? -1 : readTofMillimetres(mm, status);
  static float reportedLagMs = (float)SERVO_LAG_MS;
  if (direction && sweepLag.shot(direction, bearing, distance, tofShotPosition, heading.heading(),
                                 sweepPositionsPerMs * 180.0f / 1023.0f) &&
      fabsf(sweepLag.ms() - reportedLagMs) >= 2.0f) {
    reportedLagMs = sweepLag.ms();
    ESP_Serial.printf("[TOF LAG ms=%.0f]\n", reportedLagMs);
  }
  const uint32_t shotAt = doneAt - TOF_BUDGET_MS;
  if (lookPhase != LookPhase::OFF && !mapping) {
    if (lookPhase == LookPhase::AIM) return;
    if (direction != lookDirection) {  // turned at an end: the next pass
      ++lookPass;
      lookDirection = direction;
    }
  } else if (!mapping) {
    // Parked, the sample is the first usable result after each interval.
    if (parked && (distance < 0 || doneAt - tofRecordedAtMs < TOF_PARKED_INTERVAL_MS)) return;
    tofRecordedAtMs = doneAt;
    if (distance >= 0) ++frontRangeEvidenceSequence;
  }
  if (direction) faintRun.shot(degrees, faint, distance, shotAt, tofShotPosition, direction);
  else recordShot(degrees, distance, shotAt, tofShotPosition);
  if (!mapping && abs(bearing) <= FrontRangeSweep::STEP_DEG) recordFrontSample(distance, shotAt);
}

static void loseTof(const char* why) {
  if (tofRanging) tof.stopContinuous();  // best effort; a new init resets the chip anyway
  tofInitialized = false;
  tofRanging = false;
  tofRetryAtMs = millis() + TOF_RETRY_MS;
  resetFrontRangeEvidence();
  reportTofLoss(why);
}

void serviceFrontRange() {
  const uint32_t now = (uint32_t)millis();
  if (frontRangeMapActive()) {
    if (!tofMapAllowed()) stopTofMap();
    else if (now - tofMapLeaseAtMs >= TOF_MAP_LEASE_MS) stopTofMap("[TOF MAP:EXPIRED]");
  }
  const bool enabled = operatorSonarEnabled && !testBypassesSonar();
  // Left out (a test without the ToF + servo): parked forward, not sweeping.
  if (!enabled && servoPosition != servoPositionFor(DEFAULT_VIEW)) commandServoTracked(DEFAULT_VIEW);
  if (!tofInitialized) {
    // Sensor setup may wait for boot. Retry while the wheels are stopped.
    if (enabled && (int32_t)(now - tofRetryAtMs) >= 0 && !motorsRunning()) initializeTof();
    return;
  }

  const bool mapping = frontRangeMapActive();
  if (!mapping) serviceLook(now);
  const uint8_t window = mapping || (lookPhase != LookPhase::OFF && !lookFull) ? FrontRangeSweep::LOOK_WINDOW : TOF_FULL_WINDOW;
  if (tofRanging && (tofWindow != window || !enabled)) {
    tof.stopContinuous();
    tofRanging = false;
    if (tof.last_status != 0) {
      loseTof("I2C");
      return;
    }
  }
  if (!enabled) return;
  // Stopping reset the driver's ranging calibration for the new mode or window.
  if (tofWindow != window && !configureTof(window)) {
    loseTof("CONFIG");
    return;
  }

  bool parked = false;
  const FrontRangeSweep::Pattern pattern = mapping ? FrontRangeSweep::Pattern::FORWARD
                                                   : frontRangePatternNow(&parked);
  int first = -TOF_MAP_CENTRE_BIN * TOF_MAP_STEP_DEG, last = -first;
  float speed = SWEEP_POSITIONS_PER_MS;
  if (!mapping && lookPhase != LookPhase::OFF) {
    parked = false;
    first = -FrontRangeSweep::LOOK_HALF_DEG;
    last = FrontRangeSweep::LOOK_HALF_DEG;
    if (lookPhase == LookPhase::AIM) first = last = lookDirection > 0 ? first : last;
    else speed = LOOK_POSITIONS_PER_MS;
  } else if (!mapping) {
    FrontRangeSweep::span(pattern, &first, &last);
  }
  aimSweep(first, last, now, speed);

  if (!tofRanging) {
    tof.startContinuous(TOF_BUDGET_MS);
    if (tof.last_status != 0) {
      loseTof("I2C");
      return;
    }
    tofRanging = true;
    tofReadyAtMs = tofPolledAtMs = tofDoneAfterMs = now;
    tofShotPosition = meanWheelPosition();
  } else if (now - tofReadyAtMs >= TOF_BUDGET_MS / 2 && now - tofPolledAtMs >= TOF_POLL_MS) {
    // Poll only in the second half of a shot so the motor/UART loop can keep checking
    // STOP; at a 5 or 10 ms loop one poll still finds the shot running, which times it.
    tofPolledAtMs = now;
    const bool ready = tof.dataReady();
    if (tof.last_status != 0) {
      loseTof("I2C");
      return;
    }
    if (ready) {
      const uint16_t mm = tof.read(false);
      if (tof.last_status != 0 || tof.timeoutOccurred() ||
          tof.ranging_data.range_status == VL53L1X::HardwareFail) {
        loseTof(tof.last_status != 0 ? "I2C" : "RANGE");
        return;
      }
      // The shot ended after the last poll that found it running and began a budget
      // before that. A moving sweep needs that pinned for the bearing, and no shot
      // may begin before the servo can be where the sweep says.
      if ((int32_t)(now - tofDoneAfterMs) < 0) tofDoneAfterMs = now;  // a bound past the clock is no bound
      if (tofSettling && (int32_t)(tofDoneAfterMs - TOF_BUDGET_MS - tofValidFromMs) >= 0) tofSettling = false;
      if (!tofSettling && (sweepLast <= sweepFirst || now - tofDoneAfterMs <= TOF_TIMING_SLACK_MS))
        finishTofShot(mm, tof.ranging_data.range_status, tofDoneAfterMs + (now - tofDoneAfterMs) / 2,
                      mapping, parked);
      // The next shot ends a budget after this one and after this read (whether the
      // sensor ranges on its own clock or waits for the read).
      tofDoneAfterMs += TOF_BUDGET_MS;
      if ((int32_t)(now - tofDoneAfterMs) > 0) tofDoneAfterMs = now;
      if ((int32_t)(tofDoneAfterMs - now) > (int32_t)TOF_BUDGET_MS) tofDoneAfterMs = now + TOF_BUDGET_MS;
      tofReadyAtMs = now;
      tofShotPosition = meanWheelPosition();
    } else {
      tofDoneAfterMs = now;
      if (now - tofReadyAtMs >= TOF_RESULT_TIMEOUT_MS) {
        loseTof("TIMEOUT");
        return;
      }
    }
  }
  writeServo(sweepPositionAt(now));
}

static void serviceFrontRangeReport() {
  static uint32_t lastReportMs = 0;
  static char lastReportedNudge = '-';
  const uint32_t now = millis();
  const bool mapping = frontRangeMapActive();
  const char health = !operatorSonarEnabled ? 'O' : (frontRangeCoverageFresh() || mapping) ? 'R' : 'F';
  const char nudge = health == 'R' && movingForward && !shouldStop && !resetQueued &&
                     pathCommandFresh() ? tofNudge : '-';
  const uint32_t interval = nudge != lastReportedNudge ? 250U : 750U;
  if (now - lastReportMs < interval) return;
  char line[43];
  const bool sendToBridge = bridgeLinkUp && ESP_Serial.availableForWrite() >= (int)sizeof(line) + 1;
  const bool showOnUsb = GARBY_VERBOSE_DIAGNOSTICS && Serial.availableForWrite() >= (int)sizeof(line) + 1;
  if (!sendToBridge && !showOnUsb) return;

  snprintf(line, sizeof(line), "[TOF:2:%c:%c:", health, nudge);
  static constexpr char DIGITS[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
  int16_t ranges[FrontRangeSweep::SECTOR_COUNT];
  if (health == 'R' && !mapping) {
    frontRangeSweep.profile(now, frontRangePath(), routeFrontRangeActive() || movingForward, ranges);
  } else {
    for (int16_t& mm : ranges) mm = -1;
  }
  for (unsigned i = 0; i < FrontRangeSweep::SECTOR_COUNT; ++i) {
    const int16_t mm = ranges[i];
    const int cm = mm > 0 ? max(1, (mm + 5) / 10) : mm;
    line[11 + 2 * i] = cm < 0 ? '-' : DIGITS[cm / 36];
    line[12 + 2 * i] = cm < 0 ? '-' : DIGITS[cm % 36];
  }
  line[41] = ']';
  line[42] = '\0';
  if (sendToBridge) ESP_Serial.println(line);
  if (showOnUsb) Serial.println(line);
  lastReportMs = now;
  lastReportedNudge = nudge;
}

// The look's map for the phone (owner, 2026-12-04: "map the object using the ToF"): up to
// 8 mapped points nearest the path's middle, centimetres forward and left of the sensor,
// 'p' for a post. Display only.
static void serviceFrontRangeMapReport() {
  static uint32_t lastMs = 0;
  static bool sentPoints = false;
  const uint32_t now = millis();
  if (!bridgeLinkUp || (!frontRangeMapChanged && now - lastMs < 500UL)) return;
  const FrontRangeSweep::Path path = frontRangePath();
  const unsigned count = frontRangeSweep.mapCount();
  bool taken[FrontRangeSweep::MAP_POINTS] = {};
  char line[96] = "[TOFM:1:";
  size_t length = strlen(line);
  unsigned sent = 0;
  for (; sent < 8; ++sent) {
    int best = -1;
    float bestForward = 0.0f, bestLeft = 0.0f;
    bool bestPost = false;
    for (unsigned i = 0; i < count; ++i) {
      float forward, left;
      bool post;
      frontRangeSweep.mapped(i, path, &forward, &left, &post);
      if (taken[i] || forward < -60.0f || forward > 130.0f || (best >= 0 && fabsf(left) >= fabsf(bestLeft))) continue;
      best = (int)i;
      bestForward = forward;
      bestLeft = left;
      bestPost = post;
    }
    if (best < 0) break;
    taken[best] = true;
    length += snprintf(line + length, sizeof(line) - length, "%s%ld,%ld%s", sent ? ";" : "",
                       lroundf(bestForward), lroundf(bestLeft), bestPost ? "p" : "");
  }
  if (sent == 0 && !sentPoints) {
    frontRangeMapChanged = false;
    return;
  }
  line[length++] = ']';
  line[length] = '\0';
  if (ESP_Serial.availableForWrite() < (int)length + 1) return;
  ESP_Serial.println(line);
  lastMs = now;
  sentPoints = sent > 0;
  frontRangeMapChanged = false;
}

bool frontObstacleDetected() {
  if (testBypassesSonar()) return false;
  if (sonarLeftOut()) return false;
  // Backing (reverse parking): the sonar looks the other way from the travel, so
  // nothing it sees can be driven into. The Pi's rear clearance holds the move.
  if (backingActive) return false;
  if (!operatorSonarEnabled) return false;
  const uint32_t now = (uint32_t)millis();
  // A station step that faces the station wall (2026-11-14): the wall's own echo
  // is expected. With the parked gap measured, only an echo nearer than the wall
  // can be is an obstacle; unmeasured, the sonar cannot tell them apart and does
  // not hold these few steps (the LiDAR still sees what is not wall).
  if (stationWallAhead) {
    const float wallFloor = stationWallFloorCm();
    return wallFloor >= 0.0f && frontDistanceFresh() && frontDistance < wallFloor;
  }
  // Inside a turn nothing moves forward: only what lies inside the circle the
  // base sweeps can be hit (a wall 50 cm ahead of the sonar cannot).
  if (!frontRangeCoverageFresh()) return true;
  if (spinSonarCheck) {
    return frontRangeSweep.spinClearance(0, now) == FrontRangeSweep::Spin::BLOCKED;
  }
  const bool routeSweep = routeFrontRangeActive();
  return (!routeSweep && frontObstacleLatched) ||
         frontRangeSweep.blocking(now, frontRangePath(), routeSweep);
}

static bool frontRangeCoverageFresh() {
  return frontDistanceFresh() &&
         (!routeFrontRangeActive() || frontRangeSweep.cruiseKnown(millis()));
}

bool frontEmergencyObstacleDetected() {
  if (testBypassesSonar()) return false;
  if (sonarLeftOut()) return false;
  if (backingActive) return false;
  if (stationWallAhead) return frontEmergencyActive && frontObstacleDetected();
  return operatorSonarEnabled && frontEmergencyActive;
}

bool frontDistanceFresh() {
  return operatorSonarEnabled && latestFrontSampleValid &&
         (uint32_t)millis() - lastFrontSampleMs <= FRONT_RANGE_SAMPLE_MAX_AGE_MS;
}

float latestFrontDistance() {
  // Facing the station wall, its echo neither slows the robot nor holds it.
  if (stationWallAhead && !frontObstacleDetected()) return 999.0f;
  return frontDistanceFresh() ? frontDistance : 999.0f;
}

// Keep the bridge's LiDAR centering scoped to one forward segment. The
// destructor pairs END with START on every exit; obstacle waits inside the
// segment keep it. START carries this controller's error from the route heading
// (centidegrees), so the bridge judges centering against the same target.
class HeadingSegmentNotice {
 public:
  explicit HeadingSegmentNotice(bool enabled) : enabled_(enabled) {
    if (enabled_ && heading.headingReady((uint32_t)millis())) {
      const long errorCdeg = constrain(lroundf(heading.routeError() * 100.0f), -18000L, 18000L);
      ESP_Serial.printf("[HEADING:START:%ld]\n", errorCdeg);
    } else {
      ESP_Serial.println(enabled_ ? "[HEADING:START]" : "[HEADING:END]");
    }
  }
  ~HeadingSegmentNotice() {
    if (enabled_) ESP_Serial.println("[HEADING:END]");
  }
 private:
  bool enabled_;
};

// Short, backing and calibration moves: one plain ramp, both wheels the same
// step count, no steering. Every obstacle/stop hold still applies.
static bool movePlain(long target1, long target2, const char* label,
                      uint32_t speed = MAX_SPEED) {
  HeadingSegmentNotice headingNotice(false);
  commandServoTracked(DEFAULT_VIEW);
  const long start1 = stepper1->getCurrentPosition();
  const long start2 = stepper2->getCurrentPosition();
  if (!setMoveSpeeds(speed, speed)) return false;
  if (!commandWheelTargets(target1, target2)) return false;
  movingForward = true;
  // Resume after a hold: wait for permission, restart toward the same targets. A
  // STOP that lands between the two just holds again; only a rejected wheel
  // command, an explicit reset or a latched fault ends the move.
  auto resume = [&]() -> bool {
    while (true) {
      if (!waitUntilMotionPermitted(label)) return false;
      if (startTargetMove(target1, target2, speed)) return true;
      if (motionPermitted()) return false;  // permitted, yet the wheels refused
    }
  };
  // 2026-11-19: wheels at rest short of the targets with nothing holding them
  // continue toward the same targets (driveStraight has the same rule); a bench
  // test still ends, and wheels that make no progress three times are a fault.
  uint8_t stuckRestarts = 0;
  int64_t shortAtRestart = INT64_MAX;
  auto shortBy = [&]() -> int64_t {
    return llabs((int64_t)target1 - stepper1->getCurrentPosition()) +
           llabs((int64_t)target2 - stepper2->getCurrentPosition());
  };
  auto passedTarget = [](long start, long target, long current) {
    return (target > start && current > target) || (target < start && current < target);
  };
  while (true) {
  while (motorsRunning()) {
    if (!serviceMotionProgress()) return false;
    pollESP();
    serviceFrontRange();
    serviceBridgeRecovery();
    enforcePathWatchdog();
    if (resetQueued) {
      activeBrakeStopMotors();
      return false;
    }
    if (shouldStop || frontObstacleDetected() ||
        (headingFeedbackRequired() && !heading.sampleFresh((uint32_t)millis(), HeadingControl::HEADING_LOSS_HALT_MS))) {
      activeBrakeStopMotors();
      if (developerEndsOnHold("MPU_DATA_LOST")) return false;  // a test never restarts
      if (!resume()) return false;
      continue;
    }
    delay(1);
  }
    const int64_t left = shortBy();
    if (left == 0) break;
    // Recovery may finish missing travel, never undo an overshoot by reversing
    // a route wheel. The route runner reports this unexpected endpoint as a fault.
    if (passedTarget(start1, target1, stepper1->getCurrentPosition()) ||
        passedTarget(start2, target2, stepper2->getCurrentPosition())) {
      Serial.printf("[MOVE] %s passed a wheel target; refusing to reverse\n", label);
      break;
    }
    if (developerExecuting || resetQueued || routeFaultLatched || operatorEmergencyLatched) break;
    stuckRestarts = left < shortAtRestart ? 0 : (uint8_t)(stuckRestarts + 1U);
    if (stuckRestarts >= 3) break;
    shortAtRestart = left;
    Serial.printf("[MOVE] %s stopped %lld steps short; continuing\n", label, (long long)left);
    if (!resume()) return false;
  }
  movingForward = false;
  return stepper1->getCurrentPosition() == target1 &&
         stepper2->getCurrentPosition() == target2;
}

// A forward straight longer than FINISH_STEPS: cruise with the MPU route-heading
// hold, then hand the last FINISH_STEPS to the stepper ramp. Both wheels travel
// the same remaining distance, so the mean step count ends exactly and the
// steering difference already applied is kept. Halts resume from the remaining
// mean distance, so a stop never replays or loses commanded travel.
// A straight that starts, resumes or finds itself far off its route (owner, 2026-12-05: "tilt garby at
// 45-degrees right ... it does not actually nudging") spins back in place under the full turn
// gates, as before the long hallway: the cruise's MAX_SPEED_CUT would cross the hallway first.
// "Off its route" is off the walls' direction while they steer the straight: the route's own
// heading is the gyro's at the last turn, and a gyro 0.6 deg/s off spun GARBY 65.6 and 20
// degrees toward a wall after holds (2026-12-05 15:15:22, 15:16:43).
static bool straightenBeforeCruise() {
  bool announced = false, flipped = false;
  for (uint8_t spins = 0; spins < HeadingControl::HALLWAY_STRAIGHT_MAX_SPINS;) {
    if (developerExecuting || !heading.headingReady((uint32_t)millis())) return true;
    const float error = heading.tiltDeg((uint32_t)millis());
    if (fabsf(error) <= HeadingControl::STRAIGHT_RESPIN_DEG) return true;
    if (!announced) ESP_Serial.printf("[HEADING STRAIGHT respin hdg=%+.1f]\n", error);
    announced = true;
    TurnSegmentNotice turn;
    waitForSpinSurvey();
    if (!movementGate(false)) return false;
    serviceTurnSafety();
    SpinResult result = SpinResult::HALTED;
    if (!turnMustHalt() && heading.sampleFresh((uint32_t)millis(), HeadingControl::TURN_DATA_TIMEOUT_MS)) {
      exitLowPower();
      result = spinToward(heading.parallelHeading((uint32_t)millis()), HeadingControl::TURN_MAX_SPEED_HZ);
    }
    if (result == SpinResult::WRONG_WAY && !flipped && !heading.turnSideConfirmed()) {
      heading.swapTurnSides();  // as checkHallwayBeforeLongRun: the first spin checks the sides
      flipped = true;
    } else if (result == SpinResult::REACHED) {
      heading.confirmTurnSides();
      ++spins;
      announced = false;
    } else if (result != SpinResult::HALTED && result != SpinResult::DATA_LOST) {
      return false;
    }
    responsiveDelay(HeadingControl::TURN_SETTLE_MS);  // also paces a gate that holds
  }
  return true;
}

static bool driveStraight(int32_t steps, bool centering, bool centreLed = false) {
  heading.attach(stepper1, stepper2);
  HeadingSegmentNotice headingNotice(centering);
  const long start1 = stepper1->getCurrentPosition();
  const long start2 = stepper2->getCurrentPosition();
  heading.beginStraight((uint32_t)millis(), centering);
  heading.setProbeReserve(heading.probeReserveSteps(MAX_SPEED, FINISH_STEPS));
  motionBaseSpeed = MAX_SPEED;
  bool cruising = false;
  bool sonarSlowHold = false, tiltSlow = false;
  bool realigned = false;
  float nudgeOffsetCm = 0.0f;  // the ToF nudge's place, cm left of the centre line; kept through holds
  unsigned long lastFusionReportMs = millis();
  // The travel this straight ends at. A centre-led leaving straight (driveToHallwayCentre)
  // moves it to where the LiDAR puts the hallway centre, never beyond `steps`.
  const int32_t planned = steps;
  int32_t goal = steps;
  auto travelled = [&]() -> int32_t {
    return (int32_t)(((int64_t)(stepper1->getCurrentPosition() - start1) +
                      (int64_t)(stepper2->getCurrentPosition() - start2)) / 2);
  };
  auto remaining = [&]() -> int32_t { return goal - travelled(); };
  // ---- leaving straight to the hallway centre (owner, 2026-11-20) ----
  const int32_t startMean = (int32_t)(((int64_t)start1 + (int64_t)start2) / 2);
  LeavingStraight leaving(startMean, planned, goal);
  struct LeavingScope {
    explicit LeavingScope(LeavingStraight* straight) { leavingStraight = straight; }
    ~LeavingScope() { leavingStraight = nullptr; }
  } scope(centreLed ? &leaving : nullptr);
  auto& guide = leaving.guide;
  bool centreApproach = false;
  auto wheelSpeed = [&]() -> uint32_t {
    const int64_t s1 = stepper1->getCurrentSpeedInMilliHz(false), s2 = stepper2->getCurrentSpeedInMilliHz(false);
    return (uint32_t)(((s1 < 0 ? -s1 : s1) + (s2 < 0 ? -s2 : s2)) / 2000);
  };
  // Steps to slow from `from` to `to` (steps/s) at ACCELERATION.
  auto brakeSteps = [](uint32_t from, uint32_t to) -> int32_t {
    if (from <= to) return 0;
    return (int32_t)(((uint64_t)from * from - (uint64_t)to * to) / (2ULL * ACCELERATION));
  };
  // Where the cruise hands its last steps to the stepper ramp. A guided straight hands over
  // only once it is about to stop at the speed it has, so the scans can move the stop until
  // then; FINISH_STEPS is that distance from MAX_SPEED.
  auto handOverSteps = [&]() -> int32_t {
    if (!centreLed || !guide.confirmed()) return FINISH_STEPS;
    const uint32_t speed = wheelSpeed();
    const int32_t need = brakeSteps(speed, 0) + (int32_t)(speed / 20U);
    return need < FINISH_STEPS ? need : FINISH_STEPS;
  };
  // Fold in the latest fresh C line; the confirmed centre as this straight's travel, never
  // beyond `steps`.
  // The nearest travel the wheels can stop at from the speed they have: a target closer than
  // this would make the stepper ramp drive them back.
  auto earliestStop = [&]() -> int32_t { return travelled() + brakeSteps(wheelSpeed(), 0); };
  // Wheels at rest or cruising: the goal is the centre, or the earliest stop when the centre is
  // nearer than that (it then hands over at once). Never beyond `steps`.
  auto serviceCentre = [&]() {
    int32_t centre = 0;
    if (!centreLed || !leaving.centreTravel(millis(), &centre)) return;
    const int32_t earliest = earliestStop();
    goal = centre >= earliest ? centre : (earliest < planned ? earliest : planned);
  };
  auto base1 = [&]() { return trimmedMotorSpeed(motionBaseSpeed, MOTOR1_TRIM_PCT); };
  auto base2 = [&]() { return trimmedMotorSpeed(motionBaseSpeed, MOTOR2_TRIM_PCT); };
  auto finish = [&](bool ok) {
    realigned = heading.endStraight((uint32_t)millis());
    tofNudge = '-';
    movingForward = false;
    return ok;
  };
  auto startPhase = [&]() -> bool {
    enforcePathWatchdog();
    serviceCentre();
    if (!motionPermitted()) return false;
    const int32_t left = remaining();
    if (left <= 0) return true;
    stepper1->setSpeedInHz(base1());
    stepper1->setAcceleration(ACCELERATION);
    stepper2->setSpeedInHz(base2());
    stepper2->setAcceleration(ACCELERATION);
    if (left > handOverSteps()) {
      if (!motorsRunning()) resetMotionProgress();
      const auto result1 = stepper1->runForward();
      const auto result2 = stepper2->runForward();
      if (result1 != MOVE_OK || result2 != MOVE_OK) {
        emergencyStopMotors();
        Serial.println("[MOTOR] Continuous start rejected; both wheels stopped");
        return false;
      }
      cruising = true;
      heading.resumeCruise((uint32_t)millis());
    } else {
      if (!commandWheelTargets(stepper1->getCurrentPosition() + left,
                               stepper2->getCurrentPosition() + left)) return false;
      cruising = false;
    }
    movingForward = true;
    return true;
  };
  // Start or restart from the remaining mean distance once motion is permitted.
  // A STOP that lands in between just holds again (2026-11-12): only a rejected
  // wheel command, an explicit reset or a latched fault ends the straight.
  auto resume = [&]() -> bool {
    while (true) {
      if (!waitUntilMotionPermitted("during straight")) return false;
      if (!straightenBeforeCruise()) return false;
      if (startPhase()) return true;
      if (motionPermitted()) return false;  // permitted, yet the wheels refused
    }
  };
  // A centre-led straight first looks for the centre standing still (two agreeing scans, at
  // most LEAVING_CENTRE_WAIT_MS); without them it sets off on its full amount and keeps looking.
  if (centreLed) {
    resetFrontRangeEvidence(false);
    const unsigned long lookStarted = millis();
    while (!guide.confirmed() && millis() - lookStarted < HeadingControl::LEAVING_CENTRE_WAIT_MS) {
      responsiveDelay(10);
      if (resetQueued || routeFaultLatched || operatorEmergencyLatched) return finish(false);
      serviceCentre();
    }
    if (!movementGate(false)) return finish(false);
  }
  if (!resume()) return finish(false);
#if GARBY_VERBOSE_DIAGNOSTICS
  Serial.printf("[MOVE] Straight %ld steps, heading hold %s\n", (long)steps,
                heading.steeringOn() ? "ON" : "pending probe");
#endif

  unsigned long lastRequestTime = 0;
  // 2026-11-19: a straight whose wheels came to rest with travel left over, with no
  // reset, fault or operator stop, resumes that travel behind the same gates; it
  // used to return false and latch a route fault. The owner's checks-on floor run
  // (16:45:02) faulted that way at the very end of the long hallway, in the same
  // second a LiDAR caution zone (GO:SLOW) began. Holds never end a route.
  uint8_t restarts = 0, stuckRestarts = 0;
  int32_t leftAtRestart = steps;
  while (true) {
  while (motorsRunning()) {
    if (!serviceMotionProgress()) return finish(false);
    const unsigned long now = millis();
    if (now - lastRequestTime >= 100UL) {
      requestStatus();
      lastRequestTime = now;
    }
    pollESP();
    serviceFrontRange();
    serviceBridgeRecovery();
    enforcePathWatchdog();

    if (resetQueued) {
      heading.pauseCruise((uint32_t)millis());
      smoothDecelStopMotors();
      Serial.println("[MOVE] Explicit reset -- controlled stop");
      return finish(false);
    }

    // STOP and the sonar have priority over steering. The hold beeps its own
    // pattern and drops to low power if it lasts; the straight then resumes.
    if (shouldStop || frontObstacleDetected()) {
      heading.pauseCruise((uint32_t)millis());
      activeBrakeStopMotors();
      if (!resume()) return finish(false);
      lastRequestTime = millis();
      continue;
    }

    // Heading feedback lost while moving (the bridge also sends STOP:MPU for a
    // sensor fault): brake, wait for it, then require fresh path clearance.
    if (!heading.sampleFresh((uint32_t)millis(), HeadingControl::HEADING_LOSS_HALT_MS)) {
      heading.pauseCruise((uint32_t)millis());
      activeBrakeStopMotors();
      if (!holdForHeading()) return finish(false);
      // The same permission as the start of any move (and its own hold if the
      // path lapsed meanwhile), then the remaining distance.
      if (!resume()) return finish(false);
      lastRequestTime = millis();
      continue;
    }

    // Pushed or slipped more than STRAIGHT_RESPIN_DEG round while driving: steering back would cross
    // the hallway first, so stop and spin back in place (owner, 2026-12-24; resume() does it).
    const float tilt = fabsf(heading.tiltDeg((uint32_t)millis()));
    if (cruising && !developerExecuting && tilt > HeadingControl::STRAIGHT_RESPIN_DEG) {
      heading.pauseCruise((uint32_t)millis());
      activeBrakeStopMotors();
      if (!resume()) return finish(false);
      lastRequestTime = millis();
      continue;
    }

    const uint32_t rangeNow = millis();
    const auto rangePath = frontRangePath();
    uint8_t localSteering = HeadingControl::ALLOW_LEFT | HeadingControl::ALLOW_RIGHT;
    // The nudge, a place beside the centre line for the ordinary hallway centring (owner,
    // 2026-12-05: "Nudge away just a little - tilt to run straight forward - Nudge away just a
    // little again if needed. If the center or side was free then we can go make garby at center
    // of hallway again"). An edge return vetoes steering toward it past parallel. Each step away,
    // NUDGE_OFFSET_CM from where GARBY stands, needs agreement from the opposite low scan, wall fit
    // and existing LiDAR permission, and room left to the far wall; the next waits until GARBY
    // stands at the last one, running straight again, with the thing still seen beside the path. A
    // side stays near until it is passed (below); with neither side GARBY goes back to the centre
    // line, and with both it keeps its step while the vetoes hold it parallel. Until 2026-12-05
    // evening every flicker of the Pi's edge bit (a door leaf on 1-6 s, off 0-3 s at 17:37-17:39)
    // dropped the step and took a new one from where GARBY stood: it zigzagged up to 22 cm across.
    if (cruising && centering && sonarHallwayRun && operatorSonarEnabled && !developerExecuting &&
        remaining() > handOverSteps()) {
      const uint8_t edges = heading.nearEdges(rangeNow);
      // A Pi edge bit keeps its side near until GARBY has driven NUDGE_AHEAD_CM past its last one, as
      // a low return keeps it until the rear has passed it.
      if (edges & HeadingControl::ALLOW_LEFT) frontRangeSweep.keepNudge(true, rangePath);
      if (edges & HeadingControl::ALLOW_RIGHT) frontRangeSweep.keepNudge(false, rangePath);
      const bool nearLeft = frontRangeSweep.nearEdge(true, rangeNow, rangePath);
      const bool nearRight = frontRangeSweep.nearEdge(false, rangeNow, rangePath);
      if (nearLeft) localSteering &= ~HeadingControl::ALLOW_LEFT;
      if (nearRight) localSteering &= ~HeadingControl::ALLOW_RIGHT;
      if (!nearLeft && !nearRight) {
        nudgeOffsetCm = 0.0f;
      } else if (nearLeft != nearRight) {
        const float direction = nearRight ? 1.0f : -1.0f;
        const float lateral = heading.lateralCm();
        const bool first = direction * nudgeOffsetCm <= 0.0f;
        // A further step only for a low return beside the path now: the Pi's bit says no more than
        // "on that side, up to 250 cm ahead", and keeps a door leaf about one step away.
        const bool seen = frontRangeSweep.nearEdge(!nearRight, rangeNow, rangePath, false);
        // From where GARBY stands or the step it keeps, whichever is farther away, and never from the
        // near side of the centre line.
        const float from = fmaxf(first ? 0.0f : direction * nudgeOffsetCm, direction * lateral);
        float next = direction * (from + FrontRangeSweep::NUDGE_OFFSET_CM);
        if (direction * next > FrontRangeSweep::NUDGE_MAX_OFFSET_CM) next = direction * FrontRangeSweep::NUDGE_MAX_OFFSET_CM;
        HeadingControl::WallView walls;
        const bool straight = tilt <= FrontRangeSweep::NUDGE_STRAIGHT_DEG;
        if ((first || (seen && fabsf(lateral - nudgeOffsetCm) <= FrontRangeSweep::NUDGE_REACHED_CM && straight)) &&
            direction * (next - nudgeOffsetCm) > 1.0f &&
            (heading.allowMask() & localSteering) && heading.steeringOn() &&
            heading.axisKnown() && heading.lateralKnown(rangeNow) && heading.lateralAgreed() >= 2 &&
            frontRangeCoverageFresh() &&
            frontRangeSweep.sideClearForNudge(nearRight, rangeNow, rangePath) &&
            heading.wallViewSince(rangeNow - HeadingControl::EDGE_MAX_AGE_MS, rangeNow, &walls) &&
            walls.both() && walls.hasHeading() &&
            (nearRight ? walls.leftCm : walls.rightCm) - direction * (next - lateral) >=
                FrontRangeSweep::CORRIDOR_HALF_WIDTH_CM + FrontRangeSweep::NUDGE_OFFSET_CM) {
          nudgeOffsetCm = next;
        }
      }  // both sides near: the step stays and the vetoes hold GARBY parallel
    } else {
      nudgeOffsetCm = 0.0f;
    }
    const float clearanceOffsetCm = nudgeOffsetCm;
    tofNudge = clearanceOffsetCm > 0.0f ? 'L' : clearanceOffsetCm < 0.0f ? 'R' : '-';

    // A centre-led straight: move the goal with each scan, and slow for its last
    // LEAVING_CENTRE_SLOW_CM so the scans keep moving the stop (latched once near). In the final
    // ramp a later scan still moves the ramp's target (walls that came into view only at speed),
    // never closer than the wheels can brake (serviceCentre).
    if (centreLed) {
      int32_t centre = 0;
      if (cruising) {
        serviceCentre();
      } else if (leaving.centreTravel(millis(), &centre) && centre >= earliestStop()) {
        // In the ramp only the measured centre moves the target: never the earliest stop (it
        // moves with the wheels), never beyond `steps`, never closer than they can brake.
        const int32_t moved = centre - goal;
        if (moved >= HeadingControl::LEAVING_CENTRE_RETARGET_STEPS ||
            moved <= -HeadingControl::LEAVING_CENTRE_RETARGET_STEPS) {
          goal = centre;
          const int32_t rest = remaining();
          if (!commandWheelTargets(stepper1->getCurrentPosition() + rest,
                                   stepper2->getCurrentPosition() + rest)) return finish(false);
        }
      }
      if (!centreApproach && guide.confirmed() &&
          remaining() <= brakeSteps(wheelSpeed(), HeadingControl::LEAVING_CENTRE_SPEED_HZ) +
                         (int32_t)lroundf(HeadingControl::LEAVING_CENTRE_SLOW_CM * guide.stepsPerCm())) {
        centreApproach = true;
      }
    }

    {
      // Caution speed for the sonar's slow band or the LiDAR's caution zone.
      if (!operatorSonarEnabled || sonarLeftOut()) {
        sonarSlowHold = false;
      } else if (routeFrontRangeActive()) {
        sonarSlowHold = frontRangeSweep.slow(rangeNow, frontRangePath(),
            sonarSlowHold ? FRONT_RANGE_RESUME_SPEED_DISTANCE_CM : FRONT_RANGE_SLOW_DISTANCE_CM);
      } else {
        const bool sideSlow = frontRangeSweep.slow(rangeNow, rangePath, FRONT_RANGE_SLOW_DISTANCE_CM);
        if (frontDistanceFresh()) {
          const float filteredDistance = latestFrontDistance();
          if (filteredDistance <= FRONT_RANGE_SLOW_DISTANCE_CM || sideSlow) sonarSlowHold = true;
          else if (filteredDistance >= FRONT_RANGE_RESUME_SPEED_DISTANCE_CM) sonarSlowHold = false;
        } else if (sideSlow) {
          sonarSlowHold = true;
        }
      }
      const bool edgeNearby = localSteering != (HeadingControl::ALLOW_LEFT | HeadingControl::ALLOW_RIGHT);
      tiltSlow = fabsf(heading.steeringErrorDeg((uint32_t)now)) > (tiltSlow ? 0.5f : 1.0f) * HeadingControl::TILT_SLOW_DEG;
      uint32_t wanted = (sonarSlowHold || lidarSlowActive || edgeNearby || tiltSlow) ? CAUTION_SPEED : MAX_SPEED;
      if (centreApproach && wanted > HeadingControl::LEAVING_CENTRE_SPEED_HZ)
        wanted = HeadingControl::LEAVING_CENTRE_SPEED_HZ;
      if (wanted != motionBaseSpeed) {
        motionBaseSpeed = wanted;
        if (cruising && heading.steeringOn() && !centreLed) {
          // serviceCruise applies it within 20 ms with the steering in progress: until 2026-12-24
          // every speed change let go of it, in the middle of steering back too. A centre-led
          // straight slows at once: where it can stop follows from the speed the wheels have.
          heading.rebaseCruise((uint32_t)millis());
        } else {
          // A speed-zone change is safety-critical: drop any probe and apply the
          // same new base to both wheels before steering resumes from it.
          heading.pauseCruise((uint32_t)millis());
          stepper1->setSpeedInHz(base1());
          stepper1->setAcceleration(ACCELERATION);
          stepper1->applySpeedAcceleration();
          stepper2->setSpeedInHz(base2());
          stepper2->setAcceleration(ACCELERATION);
          stepper2->applySpeedAcceleration();
        }
      }
    }

    if (centering && now - lastFusionReportMs >= 3000UL) {
      lastFusionReportMs = now;
      char line[176];
      if (heading.fusionReport((uint32_t)now, line, sizeof(line))) ESP_Serial.println(line);
    }

    if (cruising) {
      const int32_t left = remaining();
      if (left <= handOverSteps()) {
        heading.pauseCruise((uint32_t)millis());
        const int32_t rest = left > 0 ? left : 0;
        stepper1->setSpeedInHz(base1());
        stepper1->setAcceleration(ACCELERATION);  // the steering gave each wheel its own
        stepper2->setSpeedInHz(base2());
        stepper2->setAcceleration(ACCELERATION);
        if (!commandWheelTargets(stepper1->getCurrentPosition() + rest,
                                 stepper2->getCurrentPosition() + rest)) return finish(false);
        cruising = false;
      } else if (!heading.serviceCruise((uint32_t)millis(), base1(), base2(), left, ACCELERATION,
                                        clearanceOffsetCm, localSteering)) {
        emergencyStopMotors();
        Serial.println("[MOTOR] Steering speed rejected; both wheels stopped");
        return finish(false);
      }
    }
    delay(1);
  }
    const int32_t shortBy = remaining();
    if (shortBy <= 0) break;
    if (resetQueued || routeFaultLatched || operatorEmergencyLatched) return finish(false);
    // Wheels that keep refusing to cover any of the rest are a fault, not a hold.
    stuckRestarts = shortBy < leftAtRestart ? 0 : (uint8_t)(stuckRestarts + 1U);
    if (stuckRestarts >= 3) {
      Serial.printf("[MOVE] Straight stopped %ld steps short three times without progress\n",
                    (long)shortBy);
      return finish(false);
    }
    leftAtRestart = shortBy;
    if (restarts < 255) ++restarts;
    Serial.printf("[MOVE] Straight stopped %ld steps short; continuing\n", (long)shortBy);
    heading.pauseCruise((uint32_t)millis());
    cruising = false;
    if (!resume()) return finish(false);
    lastRequestTime = millis();
  }

  if (motorsRunning()) smoothDecelStopMotors();
  commandServoTracked(DEFAULT_VIEW);
  const bool mpu = heading.headingReady((uint32_t)millis());
  const float error = heading.routeError();
  const bool hold = heading.steeringOn();
  const int32_t left = remaining();
  finish(true);
  if (centreLed) {
    // end: LIDAR at the centre, LIMIT at `steps` with the centre further on, NO_WALLS the whole
    // amount without a confirmed centre. left_cm: the centre's estimate less where the wheels
    // stopped (+ = still ahead); cx: the last scan's CX.
    const int32_t stoppedAt = travelled();
    const float leftCm = guide.confirmed()
        ? (float)((int64_t)guide.centrePosition() - startMean - stoppedAt) / guide.stepsPerCm()
        : 0.0f;
    // spc: the wheel steps per cm the scans measured (147 until they span 8 cm).
    ESP_Serial.printf("[HEADING CENTRE end=%s steps=%ld of=%ld left_cm=%+.1f cx=%+.1f spc=%.1f "
                      "views=%u rejected=%u reseeds=%u]\n",
                      !guide.confirmed() ? "NO_WALLS" : (leaving.limited ? "LIMIT" : "LIDAR"),
                      (long)stoppedAt, (long)planned, leftCm, guide.lastOffsetCm(), guide.stepsPerCm(),
                      (unsigned)guide.views(), (unsigned)guide.rejected(), (unsigned)guide.reseeds());
  }
  if (mpu) {
    Serial.printf("[HEADING] STRAIGHT %ld steps: heading error %+.1f deg, hold %s\n",
                  (long)steps, error, hold ? "ON" : "OFF");
  } else {
    Serial.printf("[HEADING] STRAIGHT %ld steps: no MPU data, hold OFF\n", (long)steps);
  }
  // left: mean steps short (+) or over (-) the commanded travel; restarts: times the
  // wheels came to rest early and the straight continued (2026-11-19).
  ESP_Serial.printf("[HEADING STRAIGHT steps=%ld err=%+.1f hold=%d mpu=%d lidar_scans=%u fused=%u "
                    "realign=%+.2f width=%.0f left=%ld restarts=%u]\n",
                    (long)steps, mpu ? error : 0.0f, hold ? 1 : 0, mpu ? 1 : 0,
                    (unsigned)heading.segmentWallScans(), (unsigned)heading.segmentAxisUpdates(),
                    realigned ? heading.lastRealignDeg() : 0.0f,
                    heading.widthKnown() ? heading.widthCm() : 0.0f, (long)left, (unsigned)restarts);
  // Forward only: travel past the commanded end cannot be driven back. It is the
  // end of this straight, and the number above shows by how much.
  return left <= 0;
}

bool driveToHallwayCentre(int32_t maxSteps) {
  if (!stepper1 || !stepper2 || maxSteps <= 0) return false;
  return driveStraight(maxSteps, false, true);
}

// ============================================================
// REVERSE PARKING (owner, 2026-11-16)
// ============================================================
// "Add backwards movement for parking purposes", for both routes: each route's
// last step backs the robot into its parking spot (pointsRun.ino, RouteOp::BACKING)
// instead of driving at it and spinning round beside it.
//
// Behind the robot only the LiDAR sees. Between [BACK:START] and [BACK:END] the
// bridge grants GO only on the Pi's rear-travel clearance (R=C: a box behind the
// rear edge, the bands beside the rear half, side clearance and any mover
// predicted to reach the body) with the back group clear. A Pi or a scan without
// R holds the robot. The forward evidence (front LiDAR group and the sonar) faces
// away from this travel and does not hold it, as nothing beside the rear half
// holds a forward move. Nothing below the LiDAR plane behind the robot is seen.
//
// Rear LiDAR determines the parking normal from two fresh agreeing D scans.
// Corrections use full turn clearance and MPU-measured rotation, then new rear
// scans confirm the result. Both wheels reverse at BACKING_SPEED for the
// calibrated mean travel. Lost rear evidence or >2 degree drift brakes and
// remeasures; obstacle/heading holds retain the remaining travel. No final
// MPU-only square-up is performed beside the parking wall.
class BackingSegmentNotice {
 public:
  BackingSegmentNotice() {
    backingActive = true;
    backingStartedMs = millis();
    ESP_Serial.println("[BACK:START]");
    // GO evidence from before this notice did not include the rear clearance.
    if (!shouldStop) lastStopReason = "STOP:BACK_CLEARANCE";
    shouldStop = true;
    resetGoEvidence();
    reportMotionStatus();
  }
  ~BackingSegmentNotice() {
    backingActive = false;
    ESP_Serial.println("[BACK:END]");
  }
};

static void parkingHold(const char* reason) {
  parkingHoldReason = reason;
  reportMotionStatus();
}

// Standing still: two independent acquisitions of the same rear surface, both
// acquired after since. Gyro history only transports the measured rear normal
// to the present instant; neither the route target nor a side wall chooses it.
// The distance is the mean of the two. timeoutMs > 0 (beside the wall only) gives
// up after that long without a pair and sets *timedOut; 0 waits for one.
static bool measureRearPair(uint32_t since, HeadingControl::RearView* result,
                            uint32_t timeoutMs = 0, bool* timedOut = nullptr) {
  HeadingControl::RearView first;
  bool haveFirst = false;
  uint32_t anchors = heading.reanchors();
  uint32_t rearGeneration = heading.rearGeneration();
  uint32_t lastEvidence = (uint32_t)millis();
  uint32_t began = lastEvidence;
  if (timedOut) *timedOut = false;
  parkingHold("PARK:WAIT_REAR_WALL");
  while (!resetQueued && !routeFaultLatched && !operatorEmergencyLatched) {
    if (timeoutMs && (uint32_t)millis() - began >= timeoutMs) {
      if (timedOut) *timedOut = true;
      return false;
    }
    requestStatus();
    serviceTurnSafety();
    if (!heading.headingReady((uint32_t)millis())) {
      if (!holdForHeading(false)) return false;
      since = (uint32_t)millis();
      haveFirst = false;
      began = since;  // a heading hold is not time without the wall
    }
    const uint32_t now = (uint32_t)millis();
    if (heading.rearGeneration() != rearGeneration) {
      rearGeneration = heading.rearGeneration();
      haveFirst = false;
    }
    if (heading.reanchors() != anchors) {
      anchors = heading.reanchors();
      since = now;
      haveFirst = false;
    }
    HeadingControl::RearView view;
    if (!heading.rearViewSince(since, now, &view)) {
      haveFirst = false;
      parkingHold("PARK:WAIT_REAR_WALL");
    } else if (!haveFirst || now - first.scanMs > HeadingControl::WALL_MAX_AGE_MS) {
      first = view;
      haveFirst = true;
      lastEvidence = now;
    } else if (view.acquisition != first.acquisition) {
      if (fabsf(HeadingControl::wrap180(view.axisDeg - first.axisDeg)) <= HeadingControl::PARK_SCAN_AGREE_DEG &&
          fabsf(view.distanceCm - first.distanceCm) <= HeadingControl::PARK_DISTANCE_AGREE_CM) {
        *result = view;
        result->axisDeg = first.axisDeg + 0.5f * HeadingControl::wrap180(view.axisDeg - first.axisDeg);
        result->distanceCm = 0.5f * (first.distanceCm + view.distanceCm);
        return true;
      }
      first = view;
      parkingHold("PARK:WALL_UNSTABLE");
    }
    if (now - lastEvidence >= LOW_POWER_AFTER_MS) enterLowPower("rear wall alignment");
    vTaskDelay(pdMS_TO_TICKS(lowPowerActive ? 20 : 2));
  }
  return false;
}

// Square the rear to its own wall from two still scans, at the turn spot before any backing:
// corrections up to PARK_MAX_CORRECTION_DEG with full turn gates, PARK_MAX_PASSES spins, then
// PARK_ACCEPT_DEG is taken. Since 2026-11-19 evening (owner: park "without hesitation") a wall
// not measured within PARK_SQUARE_WAIT_MS, or one further off than a correction may turn,
// leaves the heading the route turn gave: the robot never stands at its spot for good waiting
// for a wall. False only when the route must stop.
enum class SquareResult : uint8_t { SQUARED, NO_WALL, OFF_WALL };
// *wallCm and *skewDeg: the wall's distance from the LiDAR and the chassis' angle off square to it
// in the pair that confirmed the squaring, or for NO_WALL the last pair measured before the wall
// went out of view (backIntoPlace plans its travel on it).
static bool alignRearForParking(SquareResult* outcome, float* wallCm, float* skewDeg) {
  *outcome = SquareResult::NO_WALL;
  *wallCm = NAN;
  *skewDeg = 0.0f;
  uint8_t corrections = 0;
  bool flipped = false;
  // PARK_SQUARE_WAIT_MS counts time spent looking for the wall. Time the gate holds a correction
  // spin (a mover near the spot) is added back below: otherwise a person walking past would
  // leave the robot backing in up to PARK_MAX_CORRECTION_DEG off square.
  uint32_t started = (uint32_t)millis();
  auto budgetLeft = [&]() -> uint32_t {
    const uint32_t spent = (uint32_t)millis() - started;
    return spent >= HeadingControl::PARK_SQUARE_WAIT_MS ? 1U : HeadingControl::PARK_SQUARE_WAIT_MS - spent;
  };
  // A wall measured once still sets how far the backing goes when the check after a correction
  // does not come in time (2026-12-05 17:39: a person behind GARBY held that check, the wall 1.5
  // degrees off was dropped, and it backed the blind 8200 steps, about 17 cm short of the wall).
  float measuredCm = NAN, measuredAxisDeg = 0.0f;
  auto noWall = [&]() {
    *outcome = SquareResult::NO_WALL;
    if (isfinite(measuredCm)) {
      *wallCm = measuredCm;
      *skewDeg = HeadingControl::wrap180(heading.heading() - measuredAxisDeg);
    }
    parkingHold(nullptr);
    ESP_Serial.printf("[PARK rear=NO_WALL passes=%u wall=%.1f]\n", (unsigned)corrections,
                      isfinite(measuredCm) ? measuredCm : -1.0f);
    return true;
  };
  while (!resetQueued && !routeFaultLatched && !operatorEmergencyLatched) {
    HeadingControl::RearView rear;
    bool timedOut = false;
    if (!measureRearPair((uint32_t)millis(), &rear, budgetLeft(), &timedOut)) {
      return timedOut ? noWall() : false;
    }
    measuredCm = rear.distanceCm;
    measuredAxisDeg = rear.axisDeg;
    const float error = HeadingControl::wrap180(heading.heading() - rear.axisDeg);
    const bool passesUsed = corrections >= HeadingControl::PARK_MAX_PASSES;
    if (fabsf(error) <= HeadingControl::PARK_ALIGN_DEG ||
        (passesUsed && fabsf(error) <= HeadingControl::PARK_ACCEPT_DEG)) {
      exitLowPower();
      heading.setRouteTarget(rear.axisDeg);
      parkingHold(nullptr);
      *outcome = SquareResult::SQUARED;
      *wallCm = rear.distanceCm;
      *skewDeg = error;
      ESP_Serial.printf("[PARK rear=ALIGNED err=%+.2f distance=%.1f passes=%u]\n", error,
                        rear.distanceCm, (unsigned)corrections);
      return true;
    }
    if (fabsf(error) > HeadingControl::PARK_MAX_CORRECTION_DEG || passesUsed) {
      // Never invent an alignment, and never wait at the spot for one: back on the
      // heading the turn gave.
      *outcome = SquareResult::OFF_WALL;
      parkingHold(nullptr);
      ESP_Serial.printf("[PARK rear=UNCONFIRMED err=%+.2f passes=%u]\n", error, (unsigned)corrections);
      return true;
    }
    parkingHold("PARK:ALIGNING");
    ESP_Serial.printf("[PARK rear=CORRECTING err=%+.2f]\n", error);
    // The sweep/obstacle gate may hold for minutes. Acquire another pair AFTER
    // that gate; a pre-hold gyro-frame target must never drive a later spin.
    {
      TurnSegmentNotice turn;
      const uint32_t gateFrom = (uint32_t)millis();
      waitForSpinSurvey();
      if (!movementGate(false)) return false;
      started += (uint32_t)millis() - gateFrom;  // a hold is not time without the wall
      if (!measureRearPair((uint32_t)millis(), &rear, budgetLeft(), &timedOut)) {
        return timedOut ? noWall() : false;
      }
      measuredCm = rear.distanceCm;
      measuredAxisDeg = rear.axisDeg;
      const float freshError = HeadingControl::wrap180(heading.heading() - rear.axisDeg);
      if (fabsf(freshError) <= HeadingControl::PARK_ALIGN_DEG ||
          fabsf(freshError) > HeadingControl::PARK_MAX_CORRECTION_DEG) continue;
      serviceTurnSafety();
      if (turnMustHalt() || !heading.sampleFresh((uint32_t)millis(), HeadingControl::TURN_DATA_TIMEOUT_MS)) continue;
      exitLowPower();
      parkingHold("PARK:ALIGNING");
      const SpinResult result = spinToward(rear.axisDeg, HeadingControl::TURN_CORRECTION_SPEED_HZ);
      if (result == SpinResult::HALTED || result == SpinResult::DATA_LOST) continue;
      if (result == SpinResult::WRONG_WAY) {
        if (flipped || heading.turnSideConfirmed()) return false;
        heading.swapTurnSides();
        flipped = true;
      } else if (result != SpinResult::REACHED) {
        return false;
      } else {
        heading.confirmTurnSides();
        ++corrections;
      }
    }
    responsiveDelay(HeadingControl::TURN_SETTLE_MS);
  }
  return false;
}

// Gap between the nearer rear corner and the fitted parking wall, standing at the wall
// distance measured from the LiDAR (perpendicular to the wall) with the chassis skewDeg off
// square to it.
static float rearCornerGapCm(float wallDistanceCm, float skewDeg) {
  const float skew = (float)(fabsf(skewDeg) * DEG_TO_RAD);  // DEG_TO_RAD is a double
  return wallDistanceCm - HeadingControl::PARK_REAR_EDGE_CM * cosf(skew) -
         HeadingControl::PARK_HALF_WIDTH_CM * sinf(skew);
}

// One backing move of `steps`, both wheels the same steps, at BACKING_SPEED. *held when a
// STOP (GO:BACK withdrawn), lost path data or lost heading braked it part-way: the caller
// resumes the rest behind fresh GO:BACK. *drifted when the MPU saw the chassis turn more than
// PARK_BACK_MAX_DRIFT_DEG off squareDeg (a wheel caught or slipping): it stops there.
// *walled when the parking wall's contact guard (PARK_CONTACT_GUARD_CM) ended it at the wall.
static bool backingMove(int32_t steps, float squareDeg, bool* held, bool* drifted, bool* walled,
                        float* wallGapCm) {
  *held = *drifted = *walled = false;
  const long from1 = stepper1->getCurrentPosition(), from2 = stepper2->getCurrentPosition();
  if (!startTargetMove(from1 - steps, from2 - steps, BACKING_SPEED)) {
    if (motionPermitted()) return false;
    *held = true;
    return true;
  }
  movingForward = true;  // existing motion telemetry derives direction from wheel speeds
  while (motorsRunning()) {
    if (!serviceMotionProgress()) return false;
    serviceTurnSafety();
    if (resetQueued || routeFaultLatched || operatorEmergencyLatched) {
      activeBrakeStopMotors();
      return false;
    }
    const uint32_t now = (uint32_t)millis();
    if (shouldStop || !pathCommandFresh() ||
        !heading.sampleFresh(now, HeadingControl::HEADING_LOSS_HALT_MS)) {
      activeBrakeStopMotors();
      parkingHold("PARK:HELD");
      *held = true;
      break;
    }
    if (fabsf(HeadingControl::wrap180(heading.heading() - squareDeg)) >
        HeadingControl::PARK_BACK_MAX_DRIFT_DEG) {
      activeBrakeStopMotors();
      *drifted = true;
      break;
    }
    HeadingControl::RearView rear;
    if (HeadingControl::PARK_CONTACT_GUARD_CM >= 0.0f &&
        heading.rearViewSince(now - HeadingControl::WALL_MAX_AGE_MS, now, &rear)) {
      // Where the nearer rear corner will stand once braked: the scan's gap, less the travel
      // since that scan (the wheels' own; full speed when it is not known) and the braking
      // distance, at the floor's travel per step.
      const float skew = HeadingControl::wrap180(heading.heading() - rear.axisDeg);
      int32_t atScan = 0;
      const float sinceScanSteps = heading.meanPositionAt(rear.scanMs, now, &atScan)
          ? (float)atScan - 0.5f * ((float)stepper1->getCurrentPosition() + (float)stepper2->getCurrentPosition())
          : (float)BACKING_SPEED * (float)(now - rear.scanMs) * 0.001f;
      const float gapAtStop = rearCornerGapCm(rear.distanceCm, skew) -
          (sinceScanSteps + (float)HeadingControl::PARK_BRAKE_STEPS) /
          HeadingControl::PARK_FLOOR_STEPS_PER_CM;
      if (gapAtStop <= HeadingControl::PARK_CONTACT_GUARD_CM) {
        activeBrakeStopMotors();
        *walled = true;
        *wallGapCm = gapAtStop;
        break;
      }
    }
    delay(1);
  }
  movingForward = false;
  return true;
}

// Reverse parking (RouteOp::BACKING). Owner, 2026-11-19 evening: "instead of reading the range
// of wall towards garby let's just copy how run to center works - just reverse it 8200 steps
// too without hesitation if the condition were met such as no person nearby and don't mind the
// wall since you cannot read your own distance with that", "keeping the posture aligned
// straight to the wall". It replaces that day's approach, measured creep to 1.5 cm and the
// extra 300 steps.
//   1. Square the rear to its wall once, at the turn spot (alignRearForParking). A Continue
//      part-way in skips it: a spin beside the wall would swing the rear corners into it.
//   2. Back the whole step in one move, both wheels the same steps, behind GO:BACK. The Pi
//      withholds GO:BACK during a route's backing step only for a moving object near the robot,
//      missing or stale scans (and the operator stop); a hold brakes and resumes the rest.
// The wall is not measured for the approach any more. Its only use is the contact guard
// (HeadingControl PARK_CONTACT_GUARD_CM): the floor's turn spot stands about 6400 steps from
// the wall, so the full 8200 would push the rear into it; the guard ends the same single move
// there instead.
// Since 2026-11-21 (owner: "Park near the wall and not 1 foot away", both routes) the wall the
// squaring measured also sets how far the move may go (backingPlan): to the guard, with
// PARK_BACK_SLIP of the way and PARK_BACK_EXTRA_CM more for wheels covering less per step than
// the floor's figure (the contact guard on fresh scans ends it at the wall; this only bounds a
// wall lost from view), so a turn spot on the hallway centre line still reaches the wall. A wall
// further than the whole step reaches is not the spot's wall; for it, and for none measured, the
// owner's PARK_BACK_BLIND_STEPS, as before.
// steps: what is left of the route's backing step (its amount is PARK_BACK_MAX_STEPS).
static int32_t backingPlan(int32_t steps, bool continued, float wallCm, float skewDeg) {
  if (isfinite(wallCm)) {
    const float toGuardCm = rearCornerGapCm(wallCm, skewDeg) - HeadingControl::PARK_CONTACT_GUARD_CM;
    const float reach = (toGuardCm * (1.0f + HeadingControl::PARK_BACK_SLIP) +
                         HeadingControl::PARK_BACK_EXTRA_CM) * HeadingControl::PARK_FLOOR_STEPS_PER_CM;
    if (toGuardCm <= 0.0f) return 0;
    if (toGuardCm * HeadingControl::PARK_FLOOR_STEPS_PER_CM <= (float)HeadingControl::PARK_BACK_MAX_STEPS) {
      return reach >= (float)steps ? steps : (int32_t)lroundf(reach);
    }
  }
  // A continued step has already driven PARK_BACK_MAX_STEPS - steps of it: the blind total stays.
  const int32_t done = continued && steps < HeadingControl::PARK_BACK_MAX_STEPS
                       ? HeadingControl::PARK_BACK_MAX_STEPS - steps : 0;
  const int32_t blind = HeadingControl::PARK_BACK_BLIND_STEPS - done;
  return blind <= 0 ? 0 : blind < steps ? blind : steps;
}

bool backIntoPlace(int32_t steps, bool continued) {
  if (!stepper1 || !stepper2) return false;
  if (steps <= 0) return true;
  struct ParkingScope {
    LowPowerScope power;
    ~ParkingScope() { parkingHold(nullptr); }
  } parkingScope;
  SquareResult squared = SquareResult::NO_WALL;
  float wallCm = NAN, skewDeg = 0.0f;
  if (!continued && !alignRearForParking(&squared, &wallCm, &skewDeg)) return false;
  if (continued) {
    // No squaring spin beside the wall; a still pair, if the wall is in view, says how far it is.
    HeadingControl::RearView rear;
    bool timedOut = false;
    if (measureRearPair((uint32_t)millis(), &rear, HeadingControl::ALIGN_WAIT_MS, &timedOut)) {
      wallCm = rear.distanceCm;
      skewDeg = HeadingControl::wrap180(heading.heading() - rear.axisDeg);
    } else if (!timedOut) {
      return false;
    }
    parkingHold(nullptr);
  }
  int32_t planned = backingPlan(steps, continued, wallCm, skewDeg);
  // The leg's progress is measured from here (a squaring spin moves the wheels opposite ways).
  const long start1 = stepper1->getCurrentPosition(), start2 = stepper2->getCurrentPosition();
  auto travelled = [&]() -> int32_t {
    return (int32_t)(((int64_t)start1 - stepper1->getCurrentPosition() +
                      (int64_t)start2 - stepper2->getCurrentPosition()) / 2);
  };
  auto remaining = [&]() -> int32_t { return planned - travelled(); };
  // Square to the wall when it was measured; otherwise the heading the robot stands at, which
  // the wall-led turn (or the parking before a stop) gave it. The route target can be up to
  // TURN_ALIGN_MAX_CORRECTION_DEG away from that after a wall-led turn: the drift check must
  // not see that as the chassis turning.
  const float squareDeg = squared == SquareResult::SQUARED ? heading.routeTarget() : heading.heading();
  bool drifted = false;
  ESP_Serial.printf("[PARK back=START steps=%ld of=%ld wall=%.1f square=%s]\n", (long)planned,
                    (long)steps, isfinite(wallCm) ? wallCm : -1.0f,
                    continued ? "CONTINUED" : squared == SquareResult::SQUARED ? "WALL"
                    : squared == SquareResult::OFF_WALL ? "TURN_OFF_WALL" : "TURN_NO_WALL");
  uint8_t stalls = 0, looks = 0;
  bool walled = false;
  float wallGapCm = 0.0f;
  while (!drifted && !walled) {
    if (remaining() <= 0) {
      // Short of the wall: it was hidden while squaring up (a person behind) or lost on the way, or
      // the wheels covered less than planned. Standing here GARBY looks again and backs the rest,
      // within the route's step (owner, 2026-12-24: "The parking was far again from the wall").
      const int32_t left = steps - travelled();
      HeadingControl::RearView rear;
      bool timedOut = false;
      if (left <= 0 || looks++ >= HeadingControl::PARK_FINISH_LOOKS) break;
      if (!measureRearPair((uint32_t)millis(), &rear, HeadingControl::ALIGN_WAIT_MS, &timedOut)) {
        if (!timedOut) return false;
        break;
      }
      const float skew = HeadingControl::wrap180(heading.heading() - rear.axisDeg);
      const float toGuardCm = rearCornerGapCm(rear.distanceCm, skew) - HeadingControl::PARK_CONTACT_GUARD_CM;
      // A wall further than the rest of the step is not the spot's wall (as in backingPlan).
      if (toGuardCm < HeadingControl::PARK_FINISH_CM ||
          toGuardCm * HeadingControl::PARK_FLOOR_STEPS_PER_CM > (float)left) break;
      planned = travelled() + backingPlan(left, true, rear.distanceCm, skew);
      ESP_Serial.printf("[PARK back=FINISH steps=%ld wall=%.1f]\n", (long)remaining(), rear.distanceCm);
    }
    const int32_t before = remaining();
    BackingSegmentNotice notice;
    if (!movementGate(false)) return false;
    exitLowPower();
    parkingHold(nullptr);
    bool held = false;
    if (!backingMove(remaining(), squareDeg, &held, &drifted, &walled, &wallGapCm)) return false;
    // Wheels at rest short of their target with no hold resume behind the gates; ones that
    // will not move at all are a fault, as for a straight.
    if (!held && !drifted && !walled && remaining() >= before && ++stalls >= 3) return false;
  }
  if (drifted) {
    ESP_Serial.printf("[PARK back=DRIFTED err=%+.1f left=%ld]\n",
                      HeadingControl::wrap180(heading.heading() - squareDeg), (long)remaining());
  }
  if (walled) {
    ESP_Serial.printf("[PARK back=WALL_GUARD gap=%.1f left=%ld]\n", wallGapCm, (long)remaining());
  }
  ESP_Serial.printf("[HEADING BACK steps=%ld err=%+.1f mpu=%d left=%ld]\n", (long)planned,
                    heading.routeError(), heading.headingReady((uint32_t)millis()) ? 1 : 0,
                    (long)(remaining() > 0 ? remaining() : 0));
  return !resetQueued && !routeFaultLatched && !operatorEmergencyLatched;
}

bool moveToTarget(long target1, long target2, bool isADJ, bool isNudgeEnabled) {
  if (!stepper1 || !stepper2) return false;
  if (!waitUntilMotionPermitted("before motion")) return false;
  const int64_t delta1 = (int64_t)target1 - stepper1->getCurrentPosition();
  const int64_t delta2 = (int64_t)target2 - stepper2->getCurrentPosition();
  if (!isADJ && delta1 == delta2 && delta1 > FINISH_STEPS && delta1 <= INT32_MAX) {
    return driveStraight((int32_t)delta1, isNudgeEnabled);
  }
  return movePlain(target1, target2, isADJ ? "adjustment" : "short move");
}

bool moveDistance(int32_t steps, bool isADJ, bool isNudgeEnabled) {
  if (!stepper1 || !stepper2) return false;
  long t1 = stepper1->getCurrentPosition() + steps;
  long t2 = stepper2->getCurrentPosition() + steps;
  return moveToTarget(t1, t2, isADJ, isNudgeEnabled);
}

// Remote control: drive while held. Speed and direction are fixed for one press.
static bool runHeldDrive() {
  if (developerHoldEnded) return true;  // let go before the drive could start
  heading.attach(stepper1, stepper2);
  const uint32_t speed = limitedTestSpeed(HOLD_MAX_SPEED_HZ);
  if (stepper1->setSpeedInHz(speed) != 0 || stepper2->setSpeedInHz(speed) != 0) {
    developerFailure = "SPEED_REJECTED";
    return false;
  }
  stepper1->setAcceleration(ACCELERATION);
  stepper2->setAcceleration(ACCELERATION);
  resetMotionProgress();
  // Left/right use the current guess of which motor is the left wheel (the first
  // MPU-measured turn confirms or swaps it); a held spin measures nothing.
  FastAccelStepper* left = heading.leftMotor();
  FastAccelStepper* right = heading.rightMotor();
  MoveResultCode first = MOVE_OK, second = MOVE_OK;
  switch (developerAction) {
    case 'W': first = stepper1->runForward(); second = stepper2->runForward(); break;
    case 'S': first = stepper1->runBackward(); second = stepper2->runBackward(); break;
    case 'A': first = left->runBackward(); second = right->runForward(); break;
    default:  first = left->runForward(); second = right->runBackward(); break;
  }
  if (first != MOVE_OK || second != MOVE_OK) {
    emergencyStopMotors();
    Serial.println("[MOTOR] Held drive command rejected; both wheels stopped");
    return false;
  }
  while (!developerHoldEnded) {
    if (!serviceMotionProgress()) return false;
    pollESP();
    serviceDeveloperWatchdog();
    if (resetQueued || developerFailure.length() || operatorEmergencyLatched) {
      emergencyStopMotors();
      return false;
    }
    delay(1);
  }
  activeBrakeStopMotors();  // let go: the quick controlled stop, no jerk
  return true;
}

// ── RunStart (owner, 2026-11-16) ────────────────────────────────────────────
// Progress for the Developer window: [RUN AT:<id>:<step>:<steps done in it>].
static void reportRunAt(bool force) {
  const uint32_t now = (uint32_t)millis();
  if (!force && now - runReportedAt < RUN_REPORT_MS) return;
  runReportedAt = now;
  ESP_Serial.printf("[RUN AT:%s:%u:%ld]\n", developerId.c_str(), (unsigned)runIndex, (long)runDoneInStep());
}
// Only the lease, the emergency stop and a reset end a list: no sensor is consulted.
static bool runInterrupted() {
  serviceDeveloperWatchdog();
  return resetQueued || developerFailure.length() || operatorEmergencyLatched;
}
// Standing still between steps or bumps; the lease and the stop still apply.
static bool runPause(uint32_t durationMs) {
  const uint32_t started = (uint32_t)millis();
  while ((uint32_t)millis() - started < durationMs) {
    pollESP();
    if (runInterrupted()) return false;
    delay(1);
  }
  return true;
}
// One move of both wheels to absolute targets at the list's own speed and acceleration.
// An interruption stops both at once (force stop) and leaves their exact positions.
static bool runMoveTo(long target1, long target2) {
  if (stepper1->getCurrentPosition() == target1 && stepper2->getCurrentPosition() == target2) return true;
  if (stepper1->setSpeedInHz(runSpeedHz) != 0 || stepper2->setSpeedInHz(runSpeedHz) != 0) {
    emergencyStopMotors();
    if (!developerFailure.length()) developerFailure = "SPEED_REJECTED";
    return false;
  }
  stepper1->setAcceleration(runAccel);
  stepper2->setAcceleration(runAccel);
  if (!commandWheelTargets(target1, target2)) {
    if (!developerFailure.length()) developerFailure = "MOTION_REJECTED";
    return false;
  }
  while (motorsRunning()) {
    if (!serviceMotionProgress()) return false;
    pollESP();
    if (runInterrupted()) {
      emergencyStopMotors();
      return false;
    }
    reportRunAt(false);
    delay(1);
  }
  return stepper1->getCurrentPosition() == target1 && stepper2->getCurrentPosition() == target2;
}
static long runBumpPart(long left) {
  const long bump = (long)RUN_BUMP_STEPS;
  return left > bump ? bump : left < -bump ? -bump : left;
}
// Bump calibrate: forward in short moves with a pause between, as the routes' first step.
static bool runBumpsTo(long target1, long target2) {
  while (true) {
    const long p1 = stepper1->getCurrentPosition(), p2 = stepper2->getCurrentPosition();
    if (p1 == target1 && p2 == target2) return true;
    const long next1 = p1 + runBumpPart(target1 - p1), next2 = p2 + runBumpPart(target2 - p2);
    if (!runMoveTo(next1, next2)) return false;
    if ((next1 != target1 || next2 != target2) && !runPause(RUN_BUMP_PAUSE_MS)) return false;
  }
}
// P and C run the list from where the wheels are to its end; U drives back to its start
// (the current step undone first, then each earlier step, each the same wheel steps the
// other way; bumps are undone in one plain move). Returns true at the end or start.
static bool runProgramSteps() {
  if (developerAction == 'U') {
    while (true) {
      long t1 = 0, t2 = 0;
      runBoundary(runIndex, &t1, &t2);
      reportRunAt(true);
      if (!runMoveTo(t1, t2)) return false;
      if (runIndex == 0) { reportRunAt(true); return true; }
      --runIndex;
      if (!runPause(RUN_STEP_PAUSE_MS)) return false;
    }
  }
  while (runIndex < runCount) {
    long t1 = 0, t2 = 0;
    runBoundary(runIndex + 1, &t1, &t2);
    reportRunAt(true);
    if (!(runSteps[runIndex].op == 'C' ? runBumpsTo(t1, t2) : runMoveTo(t1, t2))) return false;
    if (runIndex + 1 >= runCount) { reportRunAt(true); return true; }
    ++runIndex;
    if (!runPause(RUN_STEP_PAUSE_MS)) return false;
  }
  return true;
}

void runDeveloperTest() {
  if (!developerQueued) { garbyState = GarbyState::IDLE; return; }
  developerQueued = false; developerExecuting = true;
  serviceDeveloperWatchdog();
  if (testBypassesPath()) shouldStop = false;
  commandServoTracked(DEFAULT_VIEW);
  const long p1 = stepper1->getCurrentPosition(), p2 = stepper2->getCurrentPosition();
  developerStart1 = p1; developerStart2 = p2;
  const float yaw = heading.heading();
  const bool measuredAtStart = heading.headingReady(millis());
  const uint32_t anchorsAtStart = heading.reanchors();
  const bool sonarBypassed = testBypassesSonar();
  reportMotionStatus(true);
  const bool ok = [&]() {
    if (resetQueued || developerFailure.length() || operatorEmergencyLatched) return false;
    if (developerAction == 'I') { responsiveDelay(400); return !resetQueued; }
    if (developerHold()) return runHeldDrive();
    if (developerRun()) return runProgramSteps();
    if (headingFeedbackRequired() && !beginRouteHeading()) return false;
    if (developerAction == 'F') return safeMoveDistance(developerAmount, true, false);
    if (developerAction == 'B') {
      // Backward (owner, 2026-11-16): the parking step's wheel direction and rear
      // gate on the bench, where a lifted route faults at its first turn. Same
      // scope as backIntoPlace: with LiDAR selected only GO:BACK (the Pi's R=C and
      // B=C) moves it, and the forward sonar, facing away, does not hold it. No
      // rear-wall alignment: that needs spins the gyro cannot see with the wheels up.
      BackingSegmentNotice notice;
      if (testBypassesPath()) shouldStop = false;  // the notice's hold is LiDAR evidence
      if (!movementGate(false)) return false;
      return movePlain(p1 - developerAmount, p2 - developerAmount, "backward test", TEST_SPEED_HZ);
    }
    if (developerAction == '1' || developerAction == '2') {
      if (!movementGate(false)) return false;
      return moveToTarget(p1 + (developerAction == '1' ? developerAmount : 0),
                          p2 + (developerAction == '2' ? developerAmount : 0), true, false);
    }
    TurnSegmentNotice notice;
    if (!movementGate(false)) return false;
    const float angle = (developerAction == 'L' ? 1.0f : -1.0f) * developerAmount;
    heading.addTurn(angle);
    // A measured gyro turn (10° or the explicit 90° test), without wall alignment.
    return rotateToHeading(heading.routeTarget(), angle, false);
  }();
  emergencyStopMotors();
  ESP_Serial.printf("[TEST RESULT:%s:D1=%ld:D2=%ld:M=%d:Y=%ld]\n", developerId.c_str(),
                    stepper1->getCurrentPosition() - p1, stepper2->getCurrentPosition() - p2,
                    measuredAtStart && heading.headingReady(millis()) && heading.reanchors() == anchorsAtStart ? 1 : 0,
                    lroundf((heading.heading() - yaw) * 100.0f));
  const bool fault = routeFaultLatched && !operatorEmergencyLatched;
  developerOutcome = ok && !developerFailure.length() && !operatorEmergencyLatched ? "DONE" : "FAILED";
  if (developerOutcome == "FAILED" && !developerFailure.length())
    developerFailure = operatorEmergencyLatched ? "EMERGENCY_STOP" : "MOTION_REJECTED";
  sendDeveloperOutcome();
  fullReset();
  holdAutomaticRuns(developerAction != 'I');
  if (sonarBypassed) resetFrontRangeEvidence();
  if (fault) { routeFaultLatched = true; reportRouteFault(); }
  reportRobotStatus();
}

// ============================================================
// SMS / AIR780E
// ============================================================
struct ModemReply {
  String text;
  bool ok = false, error = false, prompt = false, reference = false;
};

static ModemReply readModemReply(uint32_t timeout, bool needPrompt = false, bool needSubmission = false) {
  ModemReply reply;
  reply.text.reserve(768);
  String line;
  line.reserve(128);
  bool lineOverflow = false;
  const uint32_t started = (uint32_t)millis();
  while ((uint32_t)((uint32_t)millis() - started) < timeout) {
    uint16_t budget = 256;
    while (budget-- && Air780.available()) {
      const char c = (char)Air780.read();
      if ((c < 32 || c > 126) && c != '\r' && c != '\n' && c != '\t') continue;
      // Leave bounded room for a final response even after a long URC burst.
      if (reply.text.length() < 600U) reply.text += c;
      if (needPrompt && c == '>') {
        line.trim();
        if (!lineOverflow && line.length() == 0) { reply.prompt = true; return reply; }
      }
      if (c == '\r') continue;
      if (c != '\n') {
        if (line.length() < 128U) line += c;
        else lineOverflow = true;
        continue;
      }
      line.trim();
      if (!lineOverflow) {
        if (line.startsWith("+CMGS:")) {
          String reference = line.substring(6); reference.trim();
          bool digits = reference.length() > 0;
          for (unsigned int i = 0; i < reference.length(); ++i)
            if (reference.charAt(i) < '0' || reference.charAt(i) > '9') digits = false;
          if (digits) reply.reference = true;
        }
        reply.error = line == "ERROR" || line.startsWith("+CMS ERROR:") || line.startsWith("+CME ERROR:");
        reply.ok = line == "OK" && (!needSubmission || reply.reference);
        if (reply.ok || reply.error) {
          // Ensure sendAT callers see the actual terminal line after truncation.
          reply.text += "\n" + line + "\n";
          return reply;
        }
      }
      line.remove(0); lineOverflow = false;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return reply;
}

static bool atResponseLine(const String& response, const char* expected) {
  unsigned int start = 0;
  while (start < response.length()) {
    int end = response.indexOf("\n", start);
    if (end < 0) end = response.length();
    String line = response.substring(start, end); line.trim();
    if (line == expected) return true;
    start = (unsigned int)end + 1U;
  }
  return false;
}

static void discardModemInput() {
  // Bounded even if a failing device emits continuous noise.
  uint16_t budget = 1024;
  while (budget-- && Air780.available()) Air780.read();
}

String sendAT(const String& cmd, unsigned long timeout) {
  discardModemInput();
  Air780.println(cmd);
#if GARBY_VERBOSE_DIAGNOSTICS
  Serial.println(">> " + cmd);
#endif
  const ModemReply reply = readModemReply((uint32_t)timeout);
#if GARBY_VERBOSE_DIAGNOSTICS
  Serial.println("<< " + reply.text);
#endif
  return reply.text;
}

void powerOnAir780() {
  pinMode(PWRKEY_PIN, OUTPUT);
  digitalWrite(PWRKEY_PIN, HIGH);
  for (int i = 0; i < 3; ++i) {
    if (atResponseLine(sendAT("AT", 1000), "OK")) return;
    vTaskDelay(pdMS_TO_TICKS(500));
  }
  Serial.println("[Air780E] Checking power-on in background");
  digitalWrite(PWRKEY_PIN, LOW);
  vTaskDelay(pdMS_TO_TICKS(1500));
  digitalWrite(PWRKEY_PIN, HIGH);
  vTaskDelay(pdMS_TO_TICKS(8000));
}

bool waitForModule(int maxAttempts) {
  for (int i = 0; i < maxAttempts; ++i) {
    if (atResponseLine(sendAT("AT", 2000), "OK")) return true;
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  return false;
}

static bool registeredResponse(const String& response) {
  if (!atResponseLine(response, "OK")) return false;
  unsigned int start = 0;
  while (start < response.length()) {
    int end = response.indexOf("\n", start);
    if (end < 0) end = response.length();
    String line = response.substring(start, end); line.trim();
    if (line.startsWith("+CREG:")) {
      const int comma = line.indexOf(',');
      if (comma >= 0) {
        String registration = line.substring(comma + 1);
        const int extra = registration.indexOf(',');
        if (extra >= 0) registration = registration.substring(0, extra);
        registration.trim();
        if (registration == "1" || registration == "5") return true;
      }
    }
    start = (unsigned int)end + 1U;
  }
  return false;
}

bool waitForNetwork(int maxAttempts) {
  for (int i = 0; i < maxAttempts; ++i) {
    if (registeredResponse(sendAT("AT+CREG?", 3000))) return true;
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
  return false;
}

static void modemInitializationTask(void*) {
  bool firstInitialization = true, startupNoticeQueued = false;
  uint32_t retryAt = (uint32_t)millis(), retryDelay = 30000UL;
  uint32_t lastNetworkCheck = (uint32_t)millis();
  for (;;) {
    const uint32_t now = (uint32_t)millis();
    if (!modemReadyFlag && (int32_t)(now - retryAt) >= 0) {
      modemServiceBusy = true;
      // Only the first attempt may pulse PWRKEY. Later retries never power-cycle
      // a module that has merely lost service or produced an uncertain result.
      if (firstInitialization) { powerOnAir780(); firstInitialization = false; }
      const bool responding = waitForModule(3);
      if (responding) {
        sendAT("ATE0", 1000);
        sendAT("AT+CFUN=1", 3000);
      }
      modemReadyFlag = responding && waitForNetwork(3);
      modemPartCode = modemReadyFlag ? 'R' : (responding ? 'N' : 'X');
      modemServiceBusy = false;
      if (modemReadyFlag) {
        retryDelay = 30000UL;
        lastNetworkCheck = (uint32_t)millis();
        Serial.println("[Air780E] SMS network registered");
        if (!startupNoticeQueued)
          startupNoticeQueued = queueSMSNotice(SmsNoticeKind::STARTUP,
              "GARBY: Controller restarted. Cellular SMS registered; robot motion remains subject to safety checks.");
      } else {
        retryAt = (uint32_t)millis() + retryDelay;
        retryDelay = min(retryDelay * 2UL, 300000UL);
        Serial.println("[Air780E] SMS service unavailable; retrying in background");
      }
    }
    if (modemReadyFlag) {
      serviceSmsQueueOnce((uint32_t)millis());
      if ((uint32_t)((uint32_t)millis() - lastNetworkCheck) >= 60000UL) {
        modemServiceBusy = true;
        modemReadyFlag = waitForNetwork(1);
        modemPartCode = modemReadyFlag ? 'R' : 'N';
        modemServiceBusy = false;
        lastNetworkCheck = (uint32_t)millis();
        if (!modemReadyFlag) retryAt = lastNetworkCheck + 30000UL;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void startModemInitialization() {
  // The flag changes before task creation: no main-loop or console code can
  // acquire the UART during the scheduler handoff to its sole modem owner.
  static bool attempted = false;
  static uint32_t lastAttempt = 0;
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&smsMux);
  if (modemWorkerStarted || (attempted && (uint32_t)(now - lastAttempt) < 30000UL)) {
    portEXIT_CRITICAL(&smsMux); return;
  }
  attempted = true; lastAttempt = now;
  modemWorkerStarted = true;
  portEXIT_CRITICAL(&smsMux);
  if (xTaskCreate(modemInitializationTask, "garby-modem", 7168,
                  nullptr, 1, nullptr) != pdPASS) {
    modemWorkerStarted = false;
    Serial.println("[Air780E] Could not start modem owner; retrying later");
  }
}

SmsSubmitResult sendSMS(const String& phoneNumber, const String& message) {
  // Only the persistent modem owner calls this function in production.
  // Queue validation has already bounded and sanitized the message body.
  const String mode = sendAT("AT+CMGF=1", 3000);
  if (!atResponseLine(mode, "OK")) {
    Serial.println("[SMS] Text mode unavailable before submission");
    return SmsSubmitResult::RETRYABLE_FAILURE;
  }
  discardModemInput();
  Air780.println("AT+CMGS=\"" + phoneNumber + "\"");
  const ModemReply prompt = readModemReply(5000, true);
  if (!prompt.prompt) {
    Air780.write(0x1B);
    Serial.println("[SMS] No message prompt; body was not submitted");
    return SmsSubmitResult::RETRYABLE_FAILURE;
  }
  Air780.print(message);
  Air780.write(0x1A);
  const ModemReply result = readModemReply(15000, false, true);
  if (result.reference && result.ok) {
    Serial.println("[SMS] Submitted to cellular network; handset delivery is unconfirmed");
    return SmsSubmitResult::SUBMITTED;
  }
  if (result.error) {
    Serial.println("[SMS] Modem rejected submission; no automatic post-body resend");
    return SmsSubmitResult::FAILED;
  }
  Serial.println("[SMS] Submission result unknown; no automatic resend");
  return SmsSubmitResult::INDETERMINATE;
}


// ============================================================
// SENSOR DECISION HANDLERS (unchanged)
// ============================================================
bool handlePath() {
  if (shouldStop) { Serial.println("[STOP] Path blocked"); return true; }
  return false;
}

// ============================================================
// UTILITY (unchanged)
// ============================================================
void flushESPSerial() {
  while (ESP_Serial.available()) ESP_Serial.read();
}
// ============================================================
// BUZZER (2026-11-12)
// ============================================================
// One persistent low-priority task plays the pattern for the robot's state, so
// the beeping never depends on which motion loop is running. It used to start a
// new task for every beep, and only while held.
static volatile BuzzerPattern buzzerPattern = BuzzerPattern::OFF;
static volatile uint32_t buzzerPatternStartMs = 0;
static portMUX_TYPE buzzerMux = portMUX_INITIALIZER_UNLOCKED;
static BuzzerAlert buzzerPendingAlert = BuzzerAlert::NONE;  // under buzzerMux

bool buzzerPatternLevel(BuzzerPattern pattern, uint32_t msIntoPattern) {
  switch (pattern) {
    case BuzzerPattern::RUNNING:
      return msIntoPattern % BUZZER_RUN_PERIOD_MS < BUZZER_RUN_ON_MS;
    case BuzzerPattern::HOLDING: {
      const uint32_t t = msIntoPattern % BUZZER_HOLD_PERIOD_MS;
      return t < BUZZER_HOLD_ON_MS ||
             (t >= BUZZER_HOLD_ON_MS + BUZZER_HOLD_GAP_MS &&
              t < 2UL * BUZZER_HOLD_ON_MS + BUZZER_HOLD_GAP_MS);
    }
    case BuzzerPattern::LOW_POWER:
      return msIntoPattern % BUZZER_LOW_POWER_PERIOD_MS < BUZZER_LOW_POWER_ON_MS;
    default:
      return false;
  }
}

static bool buzzerBeeps(uint32_t ms, uint32_t onMs, uint32_t offMs, uint32_t beeps) {
  return ms < (onMs + offMs) * beeps && ms % (onMs + offMs) < onMs;
}

bool buzzerAlertLevel(BuzzerAlert alert, uint32_t msIntoAlert) {
  switch (alert) {
    case BuzzerAlert::BOOT:
      return buzzerBeeps(msIntoAlert, BUZZER_BOOT_ON_MS, BUZZER_BOOT_OFF_MS, BUZZER_BOOT_BEEPS);
    case BuzzerAlert::READY:
      return msIntoAlert < BUZZER_READY_ON_MS;
    case BuzzerAlert::REMINDER:
      return buzzerBeeps(msIntoAlert, BUZZER_REMIND_ON_MS, BUZZER_REMIND_OFF_MS, BUZZER_REMIND_BEEPS);
    case BuzzerAlert::THRESHOLD:
      return buzzerBeeps(msIntoAlert, BUZZER_ALARM_ON_MS, BUZZER_ALARM_OFF_MS, BUZZER_ALARM_BEEPS);
    default:
      return false;
  }
}

uint32_t buzzerAlertLength(BuzzerAlert alert) {
  switch (alert) {
    case BuzzerAlert::BOOT:      return (BUZZER_BOOT_ON_MS + BUZZER_BOOT_OFF_MS) * BUZZER_BOOT_BEEPS;
    case BuzzerAlert::READY:     return BUZZER_READY_ON_MS;
    case BuzzerAlert::REMINDER:  return (BUZZER_REMIND_ON_MS + BUZZER_REMIND_OFF_MS) * BUZZER_REMIND_BEEPS;
    case BuzzerAlert::THRESHOLD: return BUZZER_ALARM_MS;
    default:                     return 0;
  }
}

static void buzzerWrite(bool on) {
  digitalWrite(BUZZER_PIN, (on == (BUZZER_ACTIVE_HIGH != 0)) ? HIGH : LOW);
}

static void buzzerTaskLoop(void* parameters) {
  (void)parameters;
  bool level = false;
  BuzzerAlert alert = BuzzerAlert::NONE;
  uint32_t alertStartMs = 0;
  buzzerWrite(false);
  for (;;) {
    const uint32_t now = (uint32_t)millis();
    portENTER_CRITICAL(&buzzerMux);
    const BuzzerAlert requested = buzzerPendingAlert;
    buzzerPendingAlert = BuzzerAlert::NONE;
    portEXIT_CRITICAL(&buzzerMux);
    if (now - alertStartMs >= buzzerAlertLength(alert)) alert = BuzzerAlert::NONE;
    if (requested != BuzzerAlert::NONE && requested >= alert) {
      alert = requested;
      alertStartMs = now;
    }
    const bool want = alert != BuzzerAlert::NONE
        ? buzzerAlertLevel(alert, now - alertStartMs)
        : buzzerPatternLevel(buzzerPattern, now - buzzerPatternStartMs);
    if (want != level) {
      level = want;
      buzzerWrite(level);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void startBuzzer() {
  static bool started = false;
  if (started) return;
  buzzerWrite(false);
  started = xTaskCreate(buzzerTaskLoop, "garby-buzzer", 2048, nullptr, 1, nullptr) == pdPASS;
  if (!started) Serial.println("[BUZZER] Task could not start; buzzer silent");
  buzzerAlert(BuzzerAlert::BOOT);  // two short beeps: the buzzer and its wire work
}

void buzzerAlert(BuzzerAlert alert) {
  portENTER_CRITICAL(&buzzerMux);
  if (alert > buzzerPendingAlert) buzzerPendingAlert = alert;
  portEXIT_CRITICAL(&buzzerMux);
}

BuzzerPattern currentBuzzerPattern() { return buzzerPattern; }

// Called from pollESP(), which every motion and hold loop runs. Driving a route:
// RUNNING. Held by an obstacle or waiting for the heading: HOLDING. Low power:
// LOW_POWER. Idle, parked, faulted or emergency-stopped: silent, except for the alerts
// above (the threshold alarm and its reminders).
static void serviceBuzzerPattern() {
  BuzzerPattern want = BuzzerPattern::OFF;
  const bool routeActive = !operatorEmergencyLatched && !routeFaultLatched &&
      ((garbyState == GarbyState::RUNNING && !outboundComplete) ||
       garbyState == GarbyState::RETURNING || garbyState == GarbyState::REVERSING);
  if (routeActive) {
    if (lowPowerActive) want = BuzzerPattern::LOW_POWER;
    else if (haltWaitingForClearance || headingHoldActive) want = BuzzerPattern::HOLDING;
    else want = BuzzerPattern::RUNNING;
  }
  if (want != buzzerPattern) {
    // Restart the phase so a new pattern begins with its first beep.
    buzzerPatternStartMs = (uint32_t)millis();
    buzzerPattern = want;
  }
}

// ============================================================
// LOW-POWER HOLD (2026-11-12)
// ============================================================
static void motorDriversEnable(bool on) {
#if MOTOR_ENABLE_PIN >= 0
  const bool level = MOTOR_ENABLE_ACTIVE_LOW ? !on : on;
  digitalWrite(MOTOR_ENABLE_PIN, level ? HIGH : LOW);
  if (on) delay(MOTOR_ENABLE_SETTLE_MS);
#else
  (void)on;
#endif
}

void initPowerControl() {
#if MOTOR_ENABLE_PIN >= 0
  pinMode(MOTOR_ENABLE_PIN, OUTPUT);
#endif
  motorDriversEnable(true);
}

static void enterLowPower(const char* why) {
  if (lowPowerActive) return;
  lowPowerActive = true;
  motorDriversEnable(false);
  setCpuFrequencyMhz(LOW_POWER_CPU_MHZ);
  Serial.printf("[POWER] Low-power hold: %s\n", why ? why : "held");
  ESP_Serial.println("[POWER:LOW]");
}

static void exitLowPower() {
  if (!lowPowerActive) return;
  setCpuFrequencyMhz(EXECUTOR_CPU_MHZ);
  motorDriversEnable(true);
  lowPowerActive = false;
  Serial.println("[POWER] Normal power");
  ESP_Serial.println("[POWER:NORMAL]");
}

bool lowPowerHoldActive() { return lowPowerActive; }

// ============================================================
// DRIVE REPORT (2026-11-12)
// ============================================================
// What the wheels are doing, for the Pi's moving-object prediction (it must tell
// the robot's own motion from a person's): [DRIVE:S] stopped, [DRIVE:F:<cm/s>]
// straight (signed), [DRIVE:T:<deg/s>] spinning (+ = left). Sent on a change and
// every 2 s; it is telemetry only and grants nothing.
static void serviceDriveReport() {
  static unsigned long lastSampleMs = 0, lastSentMs = 0;
  static char lastMode = 0;
  static long lastValue = 0;
  const unsigned long now = millis();
  if (!stepper1 || !stepper2 || now - lastSampleMs < 100UL) return;
  lastSampleMs = now;
  const float s1 = (float)stepper1->getCurrentSpeedInMilliHz(false) * 0.001f;
  const float s2 = (float)stepper2->getCurrentSpeedInMilliHz(false) * 0.001f;
  char mode;
  long value = 0;
  if (fabsf(s1) < 40.0f && fabsf(s2) < 40.0f) {
    mode = 'S';
  } else if ((s1 >= 0.0f) == (s2 >= 0.0f)) {
    mode = 'F';
    value = lroundf(0.5f * (s1 + s2) / HeadingControl::STEPS_PER_CM);
  } else {
    mode = 'T';
    const float left = heading.motor1IsLeft() ? s1 : s2;
    const float right = heading.motor1IsLeft() ? s2 : s1;
    value = lroundf(0.5f * (right - left) / heading.stepsPerDeg());
  }
  const bool changed = mode != lastMode || labs(value - lastValue) >= (mode == 'T' ? 10L : 8L);
  if (!changed && now - lastSentMs < 2000UL) return;
  if (changed && mode == lastMode && now - lastSentMs < 150UL) return;
  lastMode = mode;
  lastValue = value;
  lastSentMs = now;
  if (mode == 'S') ESP_Serial.println("[DRIVE:S]");
  else ESP_Serial.printf("[DRIVE:%c:%ld]\n", mode, value);
}
bool checkLoad(float threshold) {
  float kilograms;
  return isfinite(threshold) && threshold >= 0.0f &&
      getLoadCellSample(kilograms) && kilograms >= threshold;
}
