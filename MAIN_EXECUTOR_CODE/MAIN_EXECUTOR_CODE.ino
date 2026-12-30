#include "MAIN_EXECUTOR_CODE.h"

// ============================================================
// SETUP
// ============================================================
void setup() {
  // Hold both STEP inputs low first (2026-11-27). The drivers have no enable line, and until
  // FastAccelStepper takes these pins below (after the UARTs and a 250 ms settle) they float.
  // FastAccelStepper drives them low itself, so this only shortens that window.
  pinMode(STEP_PIN1, OUTPUT);
  digitalWrite(STEP_PIN1, LOW);
  pinMode(STEP_PIN2, OUTPUT);
  digitalWrite(STEP_PIN2, LOW);
  initOperatorControls();

  setCpuFrequencyMhz(EXECUTOR_CPU_MHZ);

  Serial.begin(115200);
  Serial.printf("[EXECUTOR BUILD:%s DIR1_UP=%s DIR2_UP=%s TURNS=MPU]\n", EXECUTOR_BUILD_ID,
                MOTOR1_DIR_HIGH_COUNTS_UP ? "HIGH" : "LOW",
                MOTOR2_DIR_HIGH_COUNTS_UP ? "HIGH" : "LOW");
  Air780.begin(115200, SERIAL_8N1, AIR_RX, AIR_TX);
  // The bridge streams 50 Hz MPU lines (~1.8 kB/s) beside its commands. The
  // buffer absorbs a bounded burst while a CPU-throttled loop delays pollESP().
  ESP_Serial.setRxBufferSize(1024);
  ESP_Serial.begin(115200, SERIAL_8N1, ESP_RX, ESP_TX);
  ESP_Serial.setTimeout(50);
  delay(250);
  flushESPSerial();

  // The cellular modem is operational telemetry, not a motion prerequisite.
  // Never block the safety/control handshake waiting for a network registration.

  // ── Stepper Motor Setup ────────────────────────────────────
  engine.init();
  stepper1 = engine.stepperConnectToPin(STEP_PIN1);
  stepper2 = engine.stepperConnectToPin(STEP_PIN2);
  if (stepper1) {
    stepper1->setDirectionPin(DIR_PIN1, MOTOR1_DIR_HIGH_COUNTS_UP);
    stepper1->setSpeedInHz(MAX_SPEED);
    stepper1->setAcceleration(ACCELERATION);
    Serial.println("[Motor 1] Initialized (Step: 21, Dir: 22)");
  } else {
    Serial.println("[Motor 1] FAILED to connect!");
  }
  if (stepper2) {
    stepper2->setDirectionPin(DIR_PIN2, MOTOR2_DIR_HIGH_COUNTS_UP);
    stepper2->setSpeedInHz(MAX_SPEED);
    stepper2->setAcceleration(ACCELERATION);
    Serial.println("[Motor 2] Initialized (Step: 13, Dir: 12)");
  } else {
    Serial.println("[Motor 2] FAILED to connect!");
  }
  heading.attach(stepper1, stepper2);
  initPowerControl();
  delay(100);

  // ── Servo Setup ───────────────────────────────────────────
  // The front ranging service owns the servo position after attachment.
  servo.setPeriodHertz(SERVO_PWM_HZ);
  servo.attach(SERVO_PIN, 500, 2500);
  Serial.printf("[SERVO] Ready: forward %d, sweep %d..%d (servo commands)\n",
                DEFAULT_VIEW, SCAN_RIGHT, SCAN_LEFT);

  // ── Sensor / Buzzer Pin Setup ─────────────────────────────
  pinMode(BUZZER_PIN, OUTPUT);
  startBuzzer();
  initFrontRange();
  delay(100);

  // ── Load Cell Setup ───────────────────────────────────────
  startLoadCellMonitor();

  // ── Handshake: Signal BLE bridge that MCU hardware setup is complete ───────────
  Serial.println("[BOOT] Setup finished. Sending [MCU READY] to BLE bridge...");
  flushESPSerial();
  ESP_Serial.println("[MCU READY]");
  startModemInitialization();

  // loop() already services UART, front ranging and the bounded handshake retry.
  // Enter it immediately; waiting here added up to eight seconds to startup.
  // The motors stay fail-closed until fresh path confirmations arrive.
  Serial.println("[BOOT] Hardware ready; BLE handshake continues in main loop.");

  // The modem background task sends the restart SMS only after it is ready.
}

// Parked at the destination or a route fault, possibly for hours. The Pi's own 4 Hz
// stream keeps path data fresh, so polling at the moving rate only costs BLE airtime
// and Pi CPU. Same rate as IDLE.
static void requestParkedStatus() {
  static unsigned long lastParkedRequestMs = 0;
  const unsigned long now = millis();
  if (lastParkedRequestMs != 0 && now - lastParkedRequestMs < PARKED_STATUS_INTERVAL_MS) return;
  lastParkedRequestMs = now;
  requestStatus();
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  static unsigned long lastIdleStatusRequestMs = 0;
  static GarbyState previousState = GarbyState::IDLE;
  const bool enteredIdle = garbyState == GarbyState::IDLE &&
                           previousState != GarbyState::IDLE;
  previousState = garbyState;
  if (enteredIdle) {
    routeFaultLatched = false;
  }
  // The persistent modem owner handles all cellular UART traffic. Its task
  // creation retry is bounded; this call never waits for a modem or network.
  startModemInitialization();
  pollESP();
  serviceFrontRange();
  serviceBridgeRecovery();
  // Only the top-level loop can retire an interrupted route stack. RELEASE
  // is rejected until this point is reached and the controller reports IDLE.
  if (serviceOperatorStop()) {
    vTaskDelay(frontRangeMapActive() ? 1 : pdMS_TO_TICKS(10));  // the sweep runs only here
    return;
  }

  if (garbyState == GarbyState::TESTING) {
    runDeveloperTest();
    return;
  }

  // ── IDLE ──────────────────────────────────────────────────
  if (garbyState == GarbyState::IDLE) {
    printIdleUptime();
    const unsigned long idleNow = millis();
    if (idleNow - lastIdleStatusRequestMs >= 500UL) {
      lastIdleStatusRequestMs = idleNow;
      requestStatus();
    }
    serviceAutomaticDisposal();
    if (garbyState == GarbyState::IDLE) {
      vTaskDelay(frontRangeMapActive() ? 1 : pdMS_TO_TICKS(10));
    }

  // ── RUNNING ────────────────────────────────────────────────
  } else if (garbyState == GarbyState::RUNNING) {
    if (!outboundComplete && !routeFaultLatched) {
      Serial.println("[RUN] Starting outbound run");
      const bool outboundSucceeded = runStart();
      if (outboundSucceeded && !resetQueued) {
        outboundComplete = true;
        smoothDecelStopMotors();
        ESP_Serial.println("[OUTBOUND COMPLETE]");
        queueSMSNotice(SmsNoticeKind::ROUTE,
            "GARBY: Destination reached. Robot is stopped and awaiting an explicit return request.");
        Serial.println("[RUN] Outbound run complete; remaining stationary");
      } else if (!resetQueued) {
        // A missing motor command or aborted segment is not a completed route
        // and must not be replayed from an unknown physical position. Hold
        // the controller fail-closed until an explicit reset/recovery cycle.
        routeFaultLatched = true;
        shouldStop = true;
        emergencyStopMotors();
        Serial.println("[RUN] Outbound segment incomplete; route fault latched");
        reportRouteFault();
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    }

    if (resetQueued) {
      resetQueued = false;
      if (outboundComplete && !routeFaultLatched) {
        outboundComplete = false;
        garbyState = GarbyState::RETURNING;
        ESP_Serial.println("[RETURNING]");
        queueSMSNotice(SmsNoticeKind::ROUTE, "GARBY: Return to base requested. Motion remains subject to safety checks.");
        Serial.println("[STATE] RUNNING -> RETURNING (explicit reset)");
      } else {
        routeFaultLatched = true;
        shouldStop = true;
        emergencyStopMotors();
        reportRouteFault();
      }
    } else {
      // A completed route stays stopped at the destination. A route fault
      // also stays stopped until an explicit reset/recovery cycle.
      requestParkedStatus();
      vTaskDelay(pdMS_TO_TICKS(20));
    }

  // ── RETURNING ─────────────────────────────────────────────
  } else if (garbyState == GarbyState::RETURNING) {
    if (!routeFaultLatched) {
      Serial.println("[RETURN] Starting returnToPointB()");
      if (returnToPointB()) {
        Serial.println("[RETURN] Done.");
        outboundComplete = false;
        fullReset(true);  // only the successful return route proves arrival at point A
        queueSMSNotice(SmsNoticeKind::ROUTE, "GARBY: Return route completed. Robot is stopped at base for the next cycle.");
      } else if (!resetQueued) {
        // A failed return segment must not be replayed from the robot's
        // now-unknown physical position. Latch a stationary route fault;
        // only supervised physical recovery plus an explicit [RESET] clears it.
        routeFaultLatched = true;
        shouldStop = true;
        emergencyStopMotors();
        Serial.println("[RETURN] Route incomplete; route fault latched");
        reportRouteFault();
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    } else {
      // Stationary route fault: hold fail-closed until a supervised [RESET]
      // clears it via fullReset(). The defensive resetQueued clear cannot
      // replay the route because the fault guard above blocks it, and
      // pollESP() never queues a reset while a route fault is latched.
      resetQueued = false;
      requestParkedStatus();
      vTaskDelay(pdMS_TO_TICKS(20));
    }

  // ── REVERSING (2026-11-14) ────────────────────────────────
  // "Reverse to start": back along the interrupted route to where it began.
  } else if (garbyState == GarbyState::REVERSING) {
    if (!routeFaultLatched) {
      Serial.println("[REVERSE] Starting the way back");
      uint8_t reversedRoute = RouteResume::NONE;
      if (runReverse(&reversedRoute)) {
        finishReverseRun(reversedRoute);
      } else if (!resetQueued) {
        // As for a failed route: never replayed from an unknown position.
        routeFaultLatched = true;
        shouldStop = true;
        emergencyStopMotors();
        Serial.println("[REVERSE] Way back incomplete; route fault latched");
        reportRouteFault();
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    } else {
      resetQueued = false;
      requestParkedStatus();
      vTaskDelay(pdMS_TO_TICKS(20));
    }

  }
}
