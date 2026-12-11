/*
 * arduino1_master.ino
 *
 * Arduino 1:
 * - UART bridge to Raspberry Pi
 * - I2C master to Arduino 2 (wheel control)
 * - PCA9685: servo channels 0-3
 * - DC motor: ENA, IN1, IN2
 * - Limit switch: D2, external pull-down (query only, see 'L')
 *
 * UART commands:
 *   V <lin_mm_s> <ang_mrad_s>                : wheel velocity
 *   E <0|1>                                  : motor enable / disable (wheels + arm)
 *   T <s0> <s1> <s2> <s3> <dir> <delay_ms>   : servo + DC motor action (see below)
 *   H                                        : HOME servos (servo-only action)
 *   X                                        : ABORT current action
 *   G <ch 0-3> <deg 0-180>                   : manual servo (only when idle)
 *   L                                        : query limit switch state
 *
 * T command (replaces the old hardcoded PICK / RELEASE sequences):
 *   s0..s3   : logical target angle (-90..+90) for servo 0-3,
 *              or SERVO_KEEP_SENTINEL (999) to leave that servo unchanged
 *   dir      : 0 = motor stop, 1 = motor "up" (forward), 2 = motor "down" (reverse)
 *   delay_ms : how long to run the motor in that direction before it is
 *              automatically stopped. 0 (or dir=0) means no motor movement
 *              at all for this action -- servo-only move.
 *
 * The Raspberry Pi is now responsible for the sequencing logic that used to
 * live in PICK_SEQ / RELEASE_SEQ. Arduino 1 executes ONE T command at a
 * time: it ramps the requested servos smoothly (non-blocking) and runs the
 * DC motor for delay_ms, then reports "A ACTION_DONE" once the servos have
 * settled on target AND the motor timer has finished. The Pi should wait
 * for "A ACTION_DONE" / "A ABORTED" / "A BUSY" before sending the next T.
 *
 * Servo logical angle: -90 to +90
 * Physical angle = logical angle + 90
 *
 * Limit switch:
 *   LOW  = not pressed
 *   HIGH = pressed
 *   It is no longer wired into the action flow (the Pi now owns timing).
 *   Use 'L' to query its current debounced state at any time.
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <stdio.h>
#include <stdlib.h>

// =====================================================================
// CONFIGURATION
// =====================================================================

// --------------------- UART / WHEELS ---------------------

static const uint8_t I2C_SLAVE_ADDR = 0x08;
static const long UART_BAUD = 115200;

static const unsigned long TELEMETRY_PERIOD_MS = 50;
static const unsigned long I2C_RESEND_PERIOD_MS = 100;
static const unsigned long UART_LINK_TIMEOUT_MS = 3000;

static const float HALF_TRACK_MM = 359.0f / 2.0f;

// --------------------- PCA9685 ---------------------

static const uint8_t PCA_ADDRESS = 0x40;
static const float SERVO_FREQ_HZ = 50.0f;

static const uint16_t SERVOMIN = 150;
static const uint16_t SERVOMAX = 600;

static const uint8_t NUM_SERVOS = 4;

static const uint8_t SERVO_CH[NUM_SERVOS] = {
  0, 1, 2, 3
};

static const bool SERVO_INVERT[NUM_SERVOS] = {
  false, false, false, false
};

// Logical HOME angles: -90 to +90
static const int SERVO_HOME[NUM_SERVOS] = {
  -90, 90, -90, 0
};

static const unsigned long POWER_SETTLE_MS = 500;
static const unsigned long SERVO_START_GAP_MS = 500;

static const unsigned long SERVO_TICK_MS = 20;
static const int SERVO_STEP_DEG = 1;
static const unsigned long SERVO_SETTLE_MS = 300;

// Sentinel value sent by the Pi to mean "do not change this servo"
static const int SERVO_KEEP_SENTINEL = 999;

// --------------------- DC MOTOR ---------------------

static const uint8_t PIN_DC_ENA = 9;
static const uint8_t PIN_DC_IN1 = 7;
static const uint8_t PIN_DC_IN2 = 6;

static const uint8_t DC_PWM_FORWARD = 255;
static const uint8_t DC_PWM_REVERSE = 80;

// Safety clamp: never let a single T command run the motor longer than this,
// in case a bad value arrives from the Pi.
static const unsigned long MAX_MOTOR_RUN_MS = 60000UL;

// --------------------- LIMIT SWITCH ---------------------

static const uint8_t LIMIT_PIN = 2;
static const unsigned long LIMIT_DEBOUNCE_MS = 30;

// =====================================================================
// TASK / RESULT
// =====================================================================

enum Task : uint8_t {
  TASK_NONE = 0,
  TASK_ACTION = 1
};

enum Result : uint8_t {
  RES_NONE = 0,
  RES_ACTION_DONE = 2,
  RES_ABORTED = 3
};

// Motor direction codes used in the T command
enum MotorDir : uint8_t {
  MDIR_STOP = 0,
  MDIR_UP = 1,     // forward
  MDIR_DOWN = 2    // reverse
};

// =====================================================================
// GLOBAL STATE
// =====================================================================

Adafruit_PWMServoDriver pca =
  Adafruit_PWMServoDriver(PCA_ADDRESS);

bool pcaOk = false;

int servoCur[NUM_SERVOS];
int servoTarget[NUM_SERVOS];

unsigned long lastServoTickMs = 0;

Task currentTask = TASK_NONE;
uint8_t lastResult = RES_NONE;

// --- current action state ---
uint8_t actionMotorDir = MDIR_STOP;
unsigned long actionMotorDelayMs = 0;
bool actionMotorRunning = false;
bool actionMotorDone = false;
unsigned long actionMotorStartMs = 0;

bool servoReached = false;
unsigned long servoReachedMs = 0;
bool actionServoDone = false;

bool motorsEnabled = true;

int16_t cachedLeftMMs = 0;
int16_t cachedRightMMs = 0;

unsigned long lastUartRxMs = 0;
unsigned long lastI2cResendMs = 0;
unsigned long lastTelemetryMs = 0;

// continuous limit switch debounce (query-only now)
bool limitRawLast = LOW;
unsigned long limitLastChangeMs = 0;
bool limitSwitchPressed = false;

char lineBuf[64];
uint8_t lineLen = 0;

// =====================================================================
// DC MOTOR FUNCTIONS
// =====================================================================

void dcStop() {
  digitalWrite(PIN_DC_IN1, LOW);
  digitalWrite(PIN_DC_IN2, LOW);
  analogWrite(PIN_DC_ENA, 0);
}

void dcForward(uint8_t pwm) {
  digitalWrite(PIN_DC_IN1, HIGH);
  digitalWrite(PIN_DC_IN2, LOW);
  analogWrite(PIN_DC_ENA, pwm);
}

void dcReverse(uint8_t pwm) {
  digitalWrite(PIN_DC_IN1, LOW);
  digitalWrite(PIN_DC_IN2, HIGH);
  analogWrite(PIN_DC_ENA, pwm);
}

// =====================================================================
// SERVO FUNCTIONS
// =====================================================================

// Input: logical angle -90 to +90
// Convert to physical angle 0 to 180.

void writeServo(uint8_t i, int logicalAngle) {
  if (!pcaOk || i >= NUM_SERVOS) {
    return;
  }

  logicalAngle = constrain(logicalAngle, -90, 90);
  int physicalAngle = logicalAngle + 90;

  if (SERVO_INVERT[i]) {
    physicalAngle = 180 - physicalAngle;
  }

  uint16_t pulse = map(
    physicalAngle,
    0,
    180,
    SERVOMIN,
    SERVOMAX
  );

  pca.setPWM(SERVO_CH[i], 0, pulse);
}

bool servosAtTarget() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (servoCur[i] != servoTarget[i]) {
      return false;
    }
  }
  return true;
}

void servoUpdate() {
  unsigned long now = millis();
  if (now - lastServoTickMs < SERVO_TICK_MS) {
    return;
  }

  lastServoTickMs = now;

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (servoCur[i] == servoTarget[i]) {
      continue;
    }

    int d = servoTarget[i] - servoCur[i];

    if (abs(d) <= SERVO_STEP_DEG) {
      servoCur[i] = servoTarget[i];
    }
    else {
      servoCur[i] += (d > 0)
        ? SERVO_STEP_DEG
        : -SERVO_STEP_DEG;
    }

    writeServo(i, servoCur[i]);
  }
}

// =====================================================================
// LIMIT SWITCH (query-only; no longer drives the action flow)
// LOW  = not pressed
// HIGH = pressed
// =====================================================================

void limitSwitchUpdate() {
  bool raw = digitalRead(LIMIT_PIN);

  if (raw != limitRawLast) {
    limitRawLast = raw;
    limitLastChangeMs = millis();
  }

  if (millis() - limitLastChangeMs >= LIMIT_DEBOUNCE_MS) {
    limitSwitchPressed = (raw == HIGH);
  }
}

// =====================================================================
// PCA9685 HELPERS
// =====================================================================

bool pcaFound() {
  Wire.beginTransmission(PCA_ADDRESS);
  return Wire.endTransmission() == 0;
}

void pcaSoftwareReset() {
  Wire.beginTransmission(0x00);
  Wire.write(0x06);
  Wire.endTransmission();

  delay(10);
}

void releaseAllChannels() {

  for (uint8_t ch = 0; ch < 16; ch++) {
    pca.setPWM(ch, 0, 4096);
  }
}

// =====================================================================
// ACTION ENGINE (replaces the old PICK / RELEASE / HOME step sequences)
// =====================================================================
//
// A single "action" = move any subset of the 4 servos to new logical
// angles AND optionally run the DC motor in one direction for a fixed
// time. Both parts run concurrently and non-blocking. The action is
// considered finished once the servos have reached & held their targets
// for SERVO_SETTLE_MS AND the motor timer (if any) has elapsed.
//
// This lets the Raspberry Pi reproduce the old PICK/RELEASE behavior (or
// anything else) by sending a sequence of T commands and waiting for
// "A ACTION_DONE" between each one.
// =====================================================================

void finishAction() {
  dcStop();
  currentTask = TASK_NONE;
  lastResult = RES_ACTION_DONE;
  Serial.println(F("A ACTION_DONE"));
}

void abortTask() {
  dcStop();
  if (currentTask == TASK_NONE) {
    return;
  }

  // Freeze servo movement at current position.
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servoTarget[i] = servoCur[i];
  }

  currentTask = TASK_NONE;
  actionMotorRunning = false;
  actionMotorDone = true;
  actionServoDone = true;

  lastResult = RES_ABORTED;

  Serial.println(F("A ABORTED"));
}

// angles[]: logical target per servo, or SERVO_KEEP_SENTINEL to leave as-is
// dir: MDIR_STOP / MDIR_UP / MDIR_DOWN
// delayMs: how long to run the motor before auto-stop (0 = no motor run)
void startActionTask(int angles[NUM_SERVOS], uint8_t dir, unsigned long delayMs) {

  if (!motorsEnabled) {
    Serial.println(F("A BLOCKED"));
    return;
  }

  if (currentTask != TASK_NONE) {
    Serial.println(F("A BUSY"));
    return;
  }

  if (!pcaOk) {
    Serial.println(F("!! PCA9685 missing: servo output unavailable"));
  }

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (angles[i] != SERVO_KEEP_SENTINEL) {
      servoTarget[i] = constrain(angles[i], -90, 90);
    }
  }

  if (dir != MDIR_UP && dir != MDIR_DOWN) {
    dir = MDIR_STOP;
  }

  if (delayMs > MAX_MOTOR_RUN_MS) {
    delayMs = MAX_MOTOR_RUN_MS;
  }

  actionMotorDir = dir;
  actionMotorDelayMs = delayMs;
  actionMotorRunning = false;
  actionMotorDone = (dir == MDIR_STOP || delayMs == 0);

  servoReached = false;
  servoReachedMs = 0;
  actionServoDone = false;

  currentTask = TASK_ACTION;
  lastResult = RES_NONE;

  if (actionMotorDone) {
    // Explicit stop requested (or no motor movement) -- make sure it is off.
    dcStop();
  }

  Serial.println(F("A ACTION_START"));
}

void updateAction() {
  if (currentTask != TASK_ACTION) {
    return;
  }

  unsigned long now = millis();

  // ---------------- Motor timing ----------------
  if (!actionMotorDone) {
    if (!actionMotorRunning) {
      actionMotorRunning = true;
      actionMotorStartMs = now;

      if (actionMotorDir == MDIR_UP) {
        dcForward(DC_PWM_FORWARD);
      }
      else if (actionMotorDir == MDIR_DOWN) {
        dcReverse(DC_PWM_REVERSE);
      }
    }

    if (now - actionMotorStartMs >= actionMotorDelayMs) {
      dcStop();
      actionMotorRunning = false;
      actionMotorDone = true;
    }
  }

  // ---------------- Servo settle ----------------
  if (servosAtTarget()) {
    if (!servoReached) {
      servoReached = true;
      servoReachedMs = now;
    }
    else if (now - servoReachedMs >= SERVO_SETTLE_MS) {
      actionServoDone = true;
    }
  }
  else {
    servoReached = false;
    servoReachedMs = 0;
    actionServoDone = false;
  }

  // ---------------- Completion ----------------
  if (actionMotorDone && actionServoDone) {
    finishAction();
  }
}

// =====================================================================
// I2C WHEEL CONTROL (Arduino 2) -- UNCHANGED
// =====================================================================

void i2cSendVelocity(
  int16_t leftMMs,
  int16_t rightMMs
) {
  Wire.beginTransmission(I2C_SLAVE_ADDR);
  Wire.write(0x10);

  Wire.write((uint8_t)(leftMMs >> 8));
  Wire.write((uint8_t)(leftMMs & 0xFF));

  Wire.write((uint8_t)(rightMMs >> 8));
  Wire.write((uint8_t)(rightMMs & 0xFF));

  uint8_t result = Wire.endTransmission();

  if (result != 0) {

    Serial.print(F("!! i2cSendVelocity failed: "));
    Serial.println(result);
  }
}

void i2cSendEnable(bool enabled) {
  Wire.beginTransmission(I2C_SLAVE_ADDR);
  Wire.write(0x30);
  Wire.write(enabled ? 1 : 0);
  Wire.endTransmission();
}

bool i2cReadEncoders(
  int32_t &leftTicks,
  int32_t &rightTicks
) {

  uint8_t n = Wire.requestFrom(
    (int)I2C_SLAVE_ADDR,
    8
  );

  if (n < 8) {
    return false;
  }

  uint8_t buf[8];

  for (uint8_t i = 0; i < 8; i++) {
    buf[i] = Wire.read();
  }

  leftTicks =
    ((int32_t)buf[0] << 24) |
    ((int32_t)buf[1] << 16) |
    ((int32_t)buf[2] << 8) |
    (int32_t)buf[3];

  rightTicks =
    ((int32_t)buf[4] << 24) |
    ((int32_t)buf[5] << 16) |
    ((int32_t)buf[6] << 8) |
    (int32_t)buf[7];

  return true;
}

void applyVelocityCommand(
  int16_t linMMs,
  int16_t angMradS
) {
  float delta =
    ((float)angMradS / 1000.0f) * HALF_TRACK_MM;
  int16_t leftMMs =
    (int16_t)(linMMs - delta);
  int16_t rightMMs =
    (int16_t)(linMMs + delta);

  if (!motorsEnabled) {
    leftMMs = 0;
    rightMMs = 0;
  }

  cachedLeftMMs = leftMMs;
  cachedRightMMs = rightMMs;

  i2cSendVelocity(
    cachedLeftMMs,
    cachedRightMMs
  );

  lastI2cResendMs = millis();
}

// =====================================================================
// UART COMMAND PARSER
// =====================================================================

void handleLine(char *line) {
  if (line[0] == '\0') {
    return;
  }
  switch (line[0]) {
    // -------------------------------------------------
    // WHEEL VELOCITY
    // -------------------------------------------------
    case 'V': {
      int lin = 0;
      int ang = 0;
      int matched = sscanf(
        line + 1,
        "%d %d",
        &lin,
        &ang
      );

      if (matched >= 1) {
        if (matched == 1) {
          ang = 0;
        }
        applyVelocityCommand(
          (int16_t)lin,
          (int16_t)ang
        );
      }
      break;
    }

    // -------------------------------------------------
    // MOTOR ENABLE
    // -------------------------------------------------

    case 'E': {
      int en = 1;
      if (sscanf(line + 1, "%d", &en) == 1) {
        motorsEnabled = (en != 0);
        i2cSendEnable(motorsEnabled);
        if (!motorsEnabled) {
          cachedLeftMMs = 0;
          cachedRightMMs = 0;
          abortTask();
          dcStop();
        }
      }
      break;
    }

    // -------------------------------------------------
    // ACTION: servo targets + DC motor direction/delay
    // T <s0> <s1> <s2> <s3> <dir> <delay_ms>
    // -------------------------------------------------

    case 'T': {
      int s0, s1, s2, s3;
      int dir = 0;
      long delayMs = 0;

      int matched = sscanf(
        line + 1,
        "%d %d %d %d %d %ld",
        &s0, &s1, &s2, &s3,
        &dir, &delayMs
      );

      if (matched == 6) {
        int angles[NUM_SERVOS] = { s0, s1, s2, s3 };
        if (delayMs < 0) {
          delayMs = 0;
        }
        startActionTask(angles, (uint8_t)dir, (unsigned long)delayMs);
      }
      break;
    }

    // -------------------------------------------------
    // HOME (servo-only action, motor stays stopped)
    // -------------------------------------------------

    case 'H': {
      int angles[NUM_SERVOS] = {
        SERVO_HOME[0], SERVO_HOME[1], SERVO_HOME[2], SERVO_HOME[3]
      };
      startActionTask(angles, MDIR_STOP, 0);
      break;
    }

    // -------------------------------------------------
    // ABORT
    // -------------------------------------------------

    case 'X':
      abortTask();
      dcStop();
      break;

    // -------------------------------------------------
    // MANUAL SERVO
    // G <channel> <physical_degree>
    // Physical degree: 0 to 180
    // -------------------------------------------------

    case 'G': {
      int ch = -1;
      int deg = 0;
      if (
        currentTask == TASK_NONE &&
        sscanf(line + 1, "%d %d", &ch, &deg) == 2
      ) {
        if (ch >= 0 && ch < NUM_SERVOS) {
          deg = constrain(deg, 0, 180);
          // Convert physical angle to logical angle.
          servoTarget[ch] = deg - 90;
        }
      }
      break;
    }

    // -------------------------------------------------
    // QUERY LIMIT SWITCH
    // -------------------------------------------------

    case 'L':
      Serial.print(F("A LIMIT "));
      Serial.println(limitSwitchPressed ? 1 : 0);
      break;

    default:
    break;
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    lastUartRxMs = millis();

    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    }

    else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }

    else {
      lineLen = 0;
    }
  }
}

// =====================================================================
// TELEMETRY
// =====================================================================

void sendTelemetry() {
  int32_t leftTicks = 0;
  int32_t rightTicks = 0;

  i2cReadEncoders(leftTicks, rightTicks);

  unsigned long now = millis();
  unsigned long dt = now - lastTelemetryMs;

  lastTelemetryMs = now;

  uint8_t state =
    (currentTask != TASK_NONE)
      ? (uint8_t)currentTask
      : lastResult;

  Serial.print('O');
  Serial.print(' ');

  Serial.print(dt);
  Serial.print(' ');

  Serial.print(leftTicks);
  Serial.print(' ');

  Serial.print(rightTicks);
  Serial.print(' ');

  Serial.print(0);
  Serial.print(' ');

  Serial.print(0);
  Serial.print(' ');

  Serial.println((int)state);
}

// =====================================================================
// SETUP
// =====================================================================

void setup() {
  // -------------------------------------------------
  // DC motor pins
  // -------------------------------------------------
  pinMode(PIN_DC_ENA, OUTPUT);
  pinMode(PIN_DC_IN1, OUTPUT);
  pinMode(PIN_DC_IN2, OUTPUT);

  dcStop();

  // -------------------------------------------------
  // Limit switch
  // External pull-down resistor
  // -------------------------------------------------
  pinMode(LIMIT_PIN, INPUT);

  // -------------------------------------------------
  // UART
  // -------------------------------------------------
  Serial.begin(UART_BAUD);
  delay(POWER_SETTLE_MS);

  // -------------------------------------------------
  // I2C
  // -------------------------------------------------
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);

  // -------------------------------------------------
  // PCA9685
  // -------------------------------------------------
  pcaSoftwareReset();
  pcaOk = pcaFound();

  if (pcaOk) {
    pca.begin();
    pca.setOscillatorFrequency(27000000);
    pca.setPWMFreq(SERVO_FREQ_HZ);
    delay(10);
    releaseAllChannels();
  }

  // -------------------------------------------------
  // Initialize servos at their correct HOME positions
  // -------------------------------------------------

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servoCur[i] = SERVO_HOME[i];
    servoTarget[i] = SERVO_HOME[i];
    writeServo(i, SERVO_HOME[i]);
    delay(SERVO_START_GAP_MS);
  }

  // -------------------------------------------------
  // Clear old UART data
  // -------------------------------------------------
  while (Serial.available() > 0) {
    Serial.read();
  }

  lineLen = 0;

  // -------------------------------------------------
  // Ready
  // -------------------------------------------------
  Serial.println(F("ARDUINO1_UART_BRIDGE_READY"));

  if (!pcaOk) {
    Serial.println(
      F("!! PCA9685 not found at 0x40")
    );
  }

  lastUartRxMs = millis();
  lastI2cResendMs = millis();
  lastTelemetryMs = millis();
  lastServoTickMs = millis();
  limitLastChangeMs = millis();
}

// =====================================================================
// MAIN LOOP
// =====================================================================

void loop() {
  pollSerial();
  servoUpdate();
  updateAction();
  limitSwitchUpdate();

  unsigned long now = millis();

  // -------------------------------------------------
  // UART timeout: stop wheels
  // -------------------------------------------------

  if (now - lastUartRxMs > UART_LINK_TIMEOUT_MS) {
    if (
      cachedLeftMMs != 0 ||
      cachedRightMMs != 0
    ) {
      Serial.println(
        F("!! UART link timeout -> forcing wheel stop")
      );
    }
    cachedLeftMMs = 0;
    cachedRightMMs = 0;
  }

  // -------------------------------------------------
  // Keep Arduino 2 watchdog alive
  // -------------------------------------------------

  if (now - lastI2cResendMs >= I2C_RESEND_PERIOD_MS) {
    i2cSendVelocity(
      cachedLeftMMs,
      cachedRightMMs
    );
    lastI2cResendMs = now;
  }

  // -------------------------------------------------
  // Telemetry
  // -------------------------------------------------
  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    sendTelemetry();
  }
}