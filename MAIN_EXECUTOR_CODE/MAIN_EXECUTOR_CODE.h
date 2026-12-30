#pragma once
// ============================================================
// LIBRARIES
// ============================================================
#include <ESP32Servo.h>
#include <FastAccelStepper.h>
#include <HardwareSerial.h>
#include <HX711.h>
#include <Arduino.h>

// Main executor clock used for UART parsing and hardware-timed step pulses.
#define EXECUTOR_CPU_MHZ 240

// Routine motion/modem dumps are opt-in. State transitions and faults stay on.
#ifndef GARBY_VERBOSE_DIAGNOSTICS
#define GARBY_VERBOSE_DIAGNOSTICS 0
#endif

// ============================================================
// LOAD CELL
// ============================================================
#define LOADCELL_DOUT_PIN  33
#define LOADCELL_SCK_PIN   32
constexpr float LOAD_TRIGGER_KG = 4.0f;
// The weight alarm clears below this. Qualification requires LOAD_TRIGGER_KG.
constexpr float LOAD_RELEASE_KG = 3.85f;
constexpr float LOAD_VALID_MAX_KG = 20.0f;
// A reading this far below the power-on zero still reads 0 kg: the frame does not settle back
// exactly after a load, and a small negative showed as "no data" on the phone (2026-11-25).
// Lower than this (the bin lifted off, or zeroed with trash in it) stays unavailable.
constexpr float LOAD_ZERO_BAND_KG = 0.30f;
// A working HX711 never repeats one 24-bit value (its noise is about 20 counts). This many
// identical conversions in a row (about 3 s) are a dead line, not a weight.
constexpr uint8_t LOAD_STUCK_READS = 30;
#define LOAD_SAMPLE_MAX_AGE_MS 1000UL
// After power-up the HX711's output needs 400 ms to settle at 10 samples/s (its datasheet:
// four conversion periods; 50 ms at 80/s). The worker powers it up and then took its zero
// from the first five conversions, so most of the zero was unsettled data (2026-11-27). No
// conversion counts as a weight or toward the zero until this long after power-up.
#define LOAD_POWER_UP_SETTLE_MS 500UL
constexpr float LOAD_CELL_COUNTS_PER_KG = 100000.0f;
constexpr long LOAD_CELL_TARE_ON_BOOT = 8388608L;
// Use measured empty-bin counts here after commissioning to keep the zero on loaded boots.
constexpr long LOAD_CELL_EMPTY_COUNTS = LOAD_CELL_TARE_ON_BOOT;
#ifndef GARBY_LOAD_CELL_DIAGNOSTICS
#define GARBY_LOAD_CELL_DIAGNOSTICS 0
#endif

constexpr float BIN_FULL_DISTANCE_CM = 40.0f;  // owner, 2026-12-31 (90 since 2026-12-03)

void startLoadCellMonitor();
bool getLoadCellSample(float& kilograms);

// ============================================================
// ESP32 WROOM (LiDAR BLE bridge)
// ============================================================
#define ESP_RX  18
#define ESP_TX  19

// ============================================================
// SIM MODULE — Air780E
// ============================================================
#define AIR_RX      16
#define AIR_TX      17
#define PWRKEY_PIN  26

// ============================================================
// SERVO
// ============================================================
#define SERVO_PIN    23
// Avoid commanding hobby-servo mechanical end stops; endpoint binding can
// draw enough current to throttle the controller and corrupt sonar readings.
#define SCAN_LEFT    140
#define SCAN_RIGHT    0
#define DEFAULT_VIEW  70
#define SERVO_PWM_HZ  50
#define SERVO_MS_PER_DEG      2UL
// How far the servo trails a continuous sweep command. Estimate until the bench
// check: a pole edge must read at the same bearing in both sweep directions.
#define SERVO_LAG_MS         30UL
#define SERVO_CENTER_CONE_DEG 18

// ============================================================
// BUZZER (2026-11-12: one persistent task plays a pattern per robot state)
// ============================================================
#define BUZZER_PIN   25
// Active buzzer (or its driver transistor) on while the pin is HIGH.
#define BUZZER_ACTIVE_HIGH 1
// Driving a route: a short beep every BUZZER_RUN_PERIOD_MS so people in the
// hallway hear GARBY coming. Held by an obstacle: two chirps ("waiting for you").
// Low-power hold: one short chirp, less often.
#define BUZZER_RUN_ON_MS            90UL
#define BUZZER_RUN_PERIOD_MS      1200UL
#define BUZZER_HOLD_ON_MS           60UL
#define BUZZER_HOLD_GAP_MS         110UL
#define BUZZER_HOLD_PERIOD_MS     2000UL
#define BUZZER_LOW_POWER_ON_MS      50UL
#define BUZZER_LOW_POWER_PERIOD_MS 5000UL

// Threshold alarm (owner, 2026-11-25: "I don't hear a buzzer sound when a certain threshold
// of load cell, gas, or bin level has reached"). It sounds over every pattern, in every state,
// the emergency stop included, and is the warning before an automatic run moves the wheels.
#define BUZZER_ALARM_ON_MS         250UL
#define BUZZER_ALARM_OFF_MS        150UL
#define BUZZER_ALARM_BEEPS          10UL
#define BUZZER_ALARM_MS ((BUZZER_ALARM_ON_MS + BUZZER_ALARM_OFF_MS) * BUZZER_ALARM_BEEPS)
// Still over the threshold and GARBY is not driving: a short reminder.
#define BUZZER_REMIND_ON_MS        150UL
#define BUZZER_REMIND_OFF_MS       150UL
#define BUZZER_REMIND_BEEPS          3UL
#define BUZZER_REMIND_EVERY_MS   20000UL
// Two short beeps at power-on: hearing them proves the buzzer and its wire (GPIO25).
#define BUZZER_BOOT_ON_MS          120UL
#define BUZZER_BOOT_OFF_MS         120UL
#define BUZZER_BOOT_BEEPS            2UL
#define BUZZER_READY_ON_MS         400UL

enum class BuzzerPattern : uint8_t { OFF, RUNNING, HOLDING, LOW_POWER };
// In rising priority: a request never replaces a more important one that waits or sounds.
enum class BuzzerAlert : uint8_t { NONE, BOOT, READY, REMINDER, THRESHOLD };
// True when the buzzer should sound `msIntoPattern` after the pattern began.
bool buzzerPatternLevel(BuzzerPattern pattern, uint32_t msIntoPattern);
// The same for an alert; after buzzerAlertLength() ms it is over.
bool buzzerAlertLevel(BuzzerAlert alert, uint32_t msIntoAlert);
uint32_t buzzerAlertLength(BuzzerAlert alert);
void startBuzzer();
void buzzerAlert(BuzzerAlert alert);
BuzzerPattern currentBuzzerPattern();

// ============================================================
// BIN THRESHOLDS AND THE AUTOMATIC RUN (owner, 2026-11-25)
// ============================================================
// Weight is measured here; bin level and gas arrive confirmed in the Pi's SENSOR frames.
// Any one of them sounds the alarm. Standing idle at the remembered Base, GARBY then starts
// the outbound route by itself once the alarm has sounded: no Release, no Start.
// The emergency stop is the one thing a threshold cannot undo.
#define THRESHOLD_HOLD_MS          10000UL  // span of fresh at-threshold load conversions
#define THRESHOLD_CLEAR_MS          3000UL  // evidence below the threshold this long ends the alarm
#define THRESHOLD_UNKNOWN_CLEAR_MS 15000UL  // no evidence at all this long ends it too
#define PI_SENSOR_MAX_AGE_MS        3500UL  // a frame every second; a late BLE write is normal
#define AUTO_START_OFFER_MAX_AGE_MS 2000UL  // at the start itself the Pi's offer is from just now
#define AUTO_START_WARNING_MS   BUZZER_ALARM_MS  // the alarm sounds before the wheels may move
#define AUTO_START_GAP_MS           1500UL  // a gate that closes this briefly does not restart the warning
#define AUTO_START_RETRY_MS        10000UL  // at most one warning this often
static_assert(AUTO_START_WARNING_MS >= 3000UL, "people need time to step clear before an automatic run");

// ============================================================
// LOW-POWER HOLD (2026-11-12)
// ============================================================
// A hold that has seen no clearance for LOW_POWER_AFTER_MS slows everything that
// does not decide when to resume: CPU clock, status polling and the buzzer.
// A guarded straight keeps sampling the cruise bearings at rest. The
// first clear evidence restores normal power before the confirmations finish.
#define LOW_POWER_AFTER_MS              10000UL
#define LOW_POWER_CPU_MHZ                  80   // APB stays 80 MHz: UART, steppers, servo unchanged
#define LOW_POWER_STATUS_INTERVAL_MS      400UL
// Stepper driver ENABLE is not wired (PINOUTS.txt). Wiring it to a free GPIO and
// setting this cuts the drivers' holding current during a long hold, by far the
// largest saving. -1 = not wired.
#define MOTOR_ENABLE_PIN                   -1
#define MOTOR_ENABLE_ACTIVE_LOW             1
#define MOTOR_ENABLE_SETTLE_MS             30UL

// ============================================================
// FRONT VL53L1X TIME-OF-FLIGHT SENSOR
// ============================================================
// Dedicated 3.3 V I2C on the executor. The default 21/22 pins drive motor 1.
#define TOF_SDA_PIN 27
#define TOF_SCL_PIN 14
#define FRONT_RANGE_BLOCK_CONFIRM_SAMPLES    2
#define FRONT_RANGE_CLEAR_CONFIRM_SAMPLES    3
#define FRONT_RANGE_RESUME_MIN_MS           160UL
#define FRONT_RANGE_SAMPLE_MAX_AGE_MS      650UL
#define FRONT_RANGE_SLOW_DISTANCE_CM       90.0f
#define FRONT_RANGE_STOP_DISTANCE_CM       60.0f
#define FRONT_RANGE_CLEAR_DISTANCE_CM      72.0f
#define FRONT_RANGE_RESUME_SPEED_DISTANCE_CM 105.0f
#define VERY_CLOSE_DISTANCE_CM            25.0f
// Keep this much front range beyond the travel left before the leaving turn.
#define LEAVING_FRONT_RANGE_MARGIN_CM     VERY_CLOSE_DISTANCE_CM

// ============================================================
// STEPPER MOTORS (FastAccelStepper)
// ============================================================
#define STEP_PIN1  21
#define DIR_PIN1   22
#define STEP_PIN2  13
#define DIR_PIN2   12

// Which DIR level makes each motor's step count rise. A rising count is the software
// forward contract in routes and steering. The owner's 2026-11-09 floor report says
// the November 7 true/false build still drove backward, so invert the pair here only.
// The 2026-11-11 Calib floor test used this same false/true pair. Which motor is the
// left wheel is no longer a fixed assumption: HeadingControl starts from a guess and
// the MPU confirms or swaps it on the first turn and the steering probe.
const bool MOTOR1_DIR_HIGH_COUNTS_UP = false;
const bool MOTOR2_DIR_HIGH_COUNTS_UP = true;
const char EXECUTOR_BUILD_ID[] = "BINLEVEL-20261231";

// Route cruising speed. The floor takes 147 steps/cm (GARBY_FLOOR_STEPS_PER_CM), not the
// calculated 78.4: 6160 (owner, 2026-11-18: +10%) drove 42 cm/s and caution 3900 27 cm/s
// (owner, 2026-12-05: "The speed of garby was so slow"). Now 8000 (54 cm/s), the owner's own
// RunStart speed on the floor (2026-11-21), and caution in proportion (34 cm/s). A hold's
// brake (SAFETY_STOP_DECEL) then takes about 16 cm of the ToF's 60 and the LiDAR's 95.
// Steering corrections are a fraction of this speed (HeadingControl.h), so they scale with it.
const uint32_t MAX_SPEED       = 8000;
const uint32_t CAUTION_SPEED   = 5000;
const uint32_t TURN_SPEED      = 3000;
// Reverse parking (2026-11-16): backing into the parking spot, ~25 cm/s with the
// calculated 78.4 steps/cm. Only the LiDAR sees behind the robot; the Pi's rear
// box (hallway_geometry.py, backing_stop_cm 35 cm behind the rear edge) is sized
// for this speed plus about 0.6 s of scan, link and braking delay.
const uint32_t BACKING_SPEED   = 2000;
const uint32_t ACCELERATION    = 4800;
const uint32_t GENTLE_STOP_DECEL = 6500;
const uint32_t SAFETY_STOP_DECEL = 14000;
#define MOTOR_PROGRESS_TIMEOUT_MS 2000UL
#define PATH_COMMAND_TIMEOUT_MS 800UL
#define MCU_GO_CONFIRM_PACKETS     2
#define MCU_GO_CONFIRM_MIN_INTERVAL_MS 80UL
#define MOTION_GATE_TIMEOUT_MS    900UL
const int32_t  FAR          = 10000000;

// Apply measured wheel calibration here only after a straight-line test.
// Positive values speed that motor up; negative values slow it down.
const float MOTOR1_TRIM_PCT = 0.0f;
const float MOTOR2_TRIM_PCT = 0.0f;

extern uint32_t lastPrintMs;

// ============================================================
// WHEEL GEOMETRY
// ============================================================
#define STEPS_PER_REV      1600
#define WHEEL_DIAMETER_MM  65.0f
#define WHEELBASE_MM       150.0f

// ============================================================
// CONTACT NUMBER
// ============================================================
#define CONTACT_NUMBER  "+639242473078"

// ============================================================
// MPU HEADING CONTROL (MPU_and_Motor-Latest/Calib, merged 2026-11-11)
// ============================================================
// The S3 bridge streams calibrated yaw (M lines) and the Pi's LiDAR wall fit
// (W lines). This controller turns by MPU-measured angle, checks each turn
// against the walls, and steers every long straight continuously: to the
// measured hallway direction and centre when walls are seen, to the gyro route
// heading otherwise. The old N:<ms>:<cut>|<dir> taps are no longer used.
// Tunables and the line formats are in HeadingControl.h.

// ============================================================
// COMMUNICATION / SENSOR FRESHNESS
// ============================================================
#define REQUEST_STATUS_MIN_INTERVAL_MS  80UL
#define PARKED_STATUS_INTERVAL_MS      500UL
#define BRIDGE_RECOVERY_INTERVAL_MS    2000UL
#define BRIDGE_RX_STALE_MS             3000UL
#define UART_RX_LINE_MAX                 255U
#define UART_RX_BUDGET_BYTES             512U
#define MODEM_PASSTHROUGH_BUDGET_BYTES    128U

// Straights longer than this cruise with heading hold, then hand the last
// FINISH_STEPS to the stepper ramp so the mean step count ends exactly.
// 3267 steps stop 5600 steps/s at 4800 steps/s^2; 280 steps are margin.
const int32_t FINISH_STEPS = (int32_t)((uint64_t)MAX_SPEED * MAX_SPEED /
                                       (2ULL * ACCELERATION)) + (int32_t)(MAX_SPEED / 20U);

// ============================================================
// ACK PROTOCOL
// ============================================================
#define ACK_MSG  "[ESP RECEIVED]"

// ============================================================
// LIDAR ZONE STRUCT
// ============================================================
struct LidarZones {
  float front      = 999.0f;
  float frontLeft  = 999.0f;
  float frontRight = 999.0f;
  float left       = 999.0f;
  float right      = 999.0f;
  float back       = 999.0f;
  float backLeft   = 999.0f;
  float backRight  = 999.0f;
};

// ============================================================
// ROBOT STATE MACHINE
// ============================================================
// REVERSING (2026-11-14): driving back along an interrupted route to its start.
enum class GarbyState { IDLE, RUNNING, RETURNING, REVERSING, TESTING };
extern GarbyState garbyState;
extern bool       resetQueued;
// Stationary route-fault latch: set when a route segment fails so the route is
// never replayed from the robot's now-unknown physical position. Cleared by an
// explicit [RESET] (supervised physical recovery) or on the next IDLE entry.
extern bool       routeFaultLatched;
extern bool       outboundComplete;
extern bool       returnComplete;
void reportRouteFault();

#include "HeadingControl.h"

// ============================================================
// GLOBAL OBJECT DECLARATIONS
// ============================================================
extern HardwareSerial    ESP_Serial;
extern HardwareSerial    Air780;
extern Servo             servo;
extern FastAccelStepperEngine engine;
extern FastAccelStepper* stepper1;
extern FastAccelStepper* stepper2;
extern HeadingControl    heading;

// Where the running route is, and what is left of it after an emergency stop.
#include "RouteResume.h"
extern RouteResume       routeResume;

// ============================================================
// GLOBAL STATE DECLARATIONS
// ============================================================
extern LidarZones    zones;
extern bool          lidarBlockedActive;
extern bool          lidarControlled;
extern unsigned long lidarBlockedStart;
extern unsigned long lidarLastPeriodicSMS;
extern unsigned long lidarLastLRScan;
extern int           blockedCount;
extern bool          idleMode;
extern bool          lastConnected;
extern bool          movingForward;
extern bool          blockedSMSSent;
extern float frontDistance;
extern float leftDistance;
extern float rightDistance;
extern bool shouldStop;
extern bool pathCommandSeen;
extern bool linkFaultActive;
extern unsigned long lastPathCommandMs;
extern uint8_t clearPathCommandCount;

extern unsigned long lastIdlePrintMs;

// ============================================================
// FUNCTION PROTOTYPES
// ============================================================
// Motor control
// Turns are angles in degrees, absolute along the route. The MPU measures the spin; since
// 2026-11-19 evening the LiDAR walls decide where a route turn ends (rearLed: the parking
// wall, for the turn before a backing step).
bool turnRight(float degrees, bool alignAfter = true, bool rearLed = false);
bool turnLeft (float degrees, bool alignAfter = true, bool rearLed = false);
void emergencyStopMotors();
void smoothDecelStopMotors();
void activeBrakeStopMotors();
void startStraight();


// ---- NEW: request status from RasPi ----
void requestStatus();

// Every forward straight longer than FINISH_STEPS holds the MPU route heading.
// isNudgeEnabled additionally fuses the LiDAR walls: hallway direction and centring.
bool moveToTarget(long target1, long target2, bool isADJ = false, bool isNudgeEnabled = true);
bool moveDistance(int32_t steps = FAR, bool isADJ = false, bool isNudgeEnabled = true);
bool runStart();
bool returnToPointB();

// Sensor
void initFrontRange();
void serviceFrontRange();
bool frontRangeMapActive();
void initOperatorControls();
bool serviceOperatorStop();
void serviceAutomaticDisposal();
// Deliberate, finite bench tests. Overrides exist only inside this test stack.
void runDeveloperTest();
// RunStart (2026-11-16): any route forgets the Developer window's saved step list.
void discardRunCheckpoint();
bool frontObstacleDetected();
bool frontEmergencyObstacleDetected();
bool frontDistanceFresh();
float latestFrontDistance();

// SMS / Air780E
enum class SmsNoticeKind : uint8_t {
  STARTUP, TRIP, ROUTE, EMERGENCY, ROUTE_FAULT, LINK,
  INTERNET, CLOUD, LIDAR, SENSORS, THERMAL, BLOCKED, LEGACY, COUNT
};
enum class SmsSubmitResult : uint8_t {
  SUBMITTED, RETRYABLE_FAILURE, FAILED, INDETERMINATE
};
String sendAT(const String& cmd, unsigned long timeout = 3000);
void   powerOnAir780();
bool   waitForModule (int maxAttempts = 20);
bool   waitForNetwork(int maxAttempts = 20);
SmsSubmitResult sendSMS(const String& phoneNumber, const String& message);
bool   queueSMSAlert(const String& message);
bool   queueSMSNotice(SmsNoticeKind kind, const char* message, char state = 'E');
bool   serviceSmsQueueOnce(uint32_t now);
bool   parseHealthStatus(const String& packet);
void   serviceNoticeMonitoring(uint32_t now);
bool   smsAlertBusy();
bool   modemReady();
void   startModemInitialization();

// Path / sensor handlers
bool handlePath();

// State machine helpers
void pollESP();
bool pathCommandFresh();
void enforcePathWatchdog();
void haltAndWait(const String& reason);
// False only for an explicit reset, a latched route fault or the operator stop.
// A blocked or stale path is waited out (2026-11-12), never a route failure.
bool movementGate(bool isNudgeEnabled = true);

bool safeMoveDistance(int32_t steps, bool isADJ = false, bool isNudgeEnabled = true);
bool safeTurnLeft (float degrees, bool alignAfter = true, bool rearLed = false);
bool safeTurnRight(float degrees, bool alignAfter = true, bool rearLed = false);
bool beginRouteHeading();
// "Continue run" (2026-11-14): keep the route frame; a new S3 heading reference
// since the stop needs two agreeing wall scans on the route's right-angle grid.
bool resumeRouteHeading(uint32_t reanchorsAtStop);
// Finish a route turn whose target is already in the route frame.
bool resumeRouteTurn(bool alignAfter = true, bool rearLed = false);
// Reverse parking (RouteOp::BACKING; owner 2026-11-16, fixed travel since the evening of
// 2026-11-19): square the rear to two still scans of its own wall at the turn spot, then
// back `steps` in one move behind GO:BACK and heading supervision. `continued` (a Continue
// part-way in) skips the squaring: no spin beside the wall. Tunables in HeadingControl.h.
bool backIntoPlace(int32_t steps, bool continued = false);
// Route leg notice and station flags for the step in progress (RouteResume.h STEP_*).
void routeLegBegin(uint8_t route, bool reverse, uint8_t index, uint8_t count, RouteOp op,
                   uint8_t flags, int32_t wallAheadStepsBeyond);
void routeLegEnd();
// "Reverse to start" (2026-11-14): pointsRun.ino drives the saved route backwards.
bool spinToRouteHeading(float targetDeg, bool alignAfter);
bool runReverse(uint8_t* routeOut);
void finishReverseRun(uint8_t route);
// Before a long hallway run (owner, 2026-11-19 evening: no stand-still sidesteps, the
// nudge centres the robot while it drives): false when the robot faces far off its route
// or its walls say it is not lined up with the hallway (a route fault). No walls: true.
bool checkHallwayBeforeLongRun();
// The leaving straight to the hallway centre (owner, 2026-11-20; RouteResume.h STEP_TO_CENTRE):
// a forward straight that ends where the LiDAR (the Pi's CX, C lines) puts the centre between
// the wall ahead and the wall behind, never further than maxSteps; with no walls confirmed it
// drives maxSteps, as the leaving straight did before. Tunables in HeadingControl.h.
bool driveToHallwayCentre(int32_t maxSteps);
// Low-power hold support (motor-driver enable pin, if wired) and its state.
void initPowerControl();
bool lowPowerHoldActive();
void fullReset(bool returnSucceeded = false);
void printIdleUptime();
void serviceBridgeRecovery();
void responsiveDelay(unsigned long durationMs);

// Utility
void flushESPSerial();
bool checkLoad(float threshold = LOAD_TRIGGER_KG);
