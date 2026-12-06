/*
 * arduino1_master.ino
 *
 * Arduino 1:
 * - UART bridge to Raspberry Pi
 * - I2C master to Arduino 2 (wheel control)
 * - PCA9685: servo channels 0-3
 * - DC motor: ENA, IN1, IN2
 * - Limit switch: D2, external pull-down
 *
 * UART commands:
 *   V <lin_mm_s> <ang_mrad_s> : wheel velocity
 *   E <0|1>                   : motor enable / disable
 *   P                         : PICK
 *   R                         : RELEASE
 *   H                         : HOME servos
 *   X                         : ABORT
 *   G <ch 0-3> <deg 0-180>    : manual servo
 *
 * Servo logical angle: -90 to +90
 * Physical angle = logical angle + 90
 *
 * Limit switch:
 *   LOW  = not pressed
 *   HIGH = pressed
 *
 * PICK:
 *   Motor forward until limit switch
 *   Stop 100 ms
 *   Motor reverse 8 seconds
 *   Wait 1 second
 *   Servo 1 -> -10, Servo 2 -> 0
 *   Servo 0 -> -10, Servo 3 -> -80
 *   Motor forward 8 seconds
 *
 * RELEASE:
 *   Motor forward until limit switch
 *   Stop 100 ms
 *   Motor reverse 8 seconds
 *   Wait 1 second
 *   Servo 0 -> HOME (-90)
 *   Servo 3 -> HOME (0)
 *   Motor forward 8 seconds
 *
 * All task sequences are non-blocking.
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

// --------------------- DC MOTOR ---------------------

static const uint8_t PIN_DC_ENA = 9;
static const uint8_t PIN_DC_IN1 = 7;
static const uint8_t PIN_DC_IN2 = 6;

// Match the reference pick/place program.
static const uint8_t DC_PWM_FORWARD = 255;
static const uint8_t DC_PWM_REVERSE = 80;

// --------------------- LIMIT SWITCH ---------------------

static const uint8_t LIMIT_PIN = 2;

static const unsigned long LIMIT_DEBOUNCE_MS = 30;
static const unsigned long LIMIT_TIMEOUT_MS = 20000;

// --------------------- TIMING ---------------------

static const unsigned long REVERSE_TIME_MS = 9000;
static const unsigned long FIRST_FORWARD_TIME_MS = 9000;
static const unsigned long FINAL_FORWARD_TIME_MS = 6000;

static const unsigned long MOTOR_STOP_DELAY_MS = 100;
static const unsigned long SERVO_PREPARE_DELAY_MS = 1000;

// =====================================================================
// TASK SEQUENCES
// =====================================================================

enum StepType : uint8_t {
  STEP_SERVO,
  STEP_DC_FWD,
  STEP_DC_REV,
  STEP_WAIT_LIMIT_LOW,
  STEP_WAIT_LIMIT_HIGH,
  STEP_DELAY,
  STEP_END
};
static const int16_t KEEP = -1;

#define NO_SERVO_CHANGE {KEEP, KEEP, KEEP, KEEP}

struct Step {
  StepType type;
  int16_t angle[NUM_SERVOS];
  uint32_t ms;
};

// ---------------------------------------------------------------------
// PICK SEQUENCE
// ---------------------------------------------------------------------

static const Step PICK_SEQ[] = {
  // 1. Motor forward until LIMIT is LOW (tested behavior)
  { STEP_WAIT_LIMIT_LOW, NO_SERVO_CHANGE, LIMIT_TIMEOUT_MS },

  // 2. Stop before reverse
  { STEP_DELAY, NO_SERVO_CHANGE, MOTOR_STOP_DELAY_MS },

  // 3. Motor reverse for 8 seconds
  { STEP_DC_REV, NO_SERVO_CHANGE, REVERSE_TIME_MS },

  // 4. Wait 1 second
  { STEP_DELAY, NO_SERVO_CHANGE, SERVO_PREPARE_DELAY_MS },

  // 5. Servo 1 = -10, Servo 2 = 0
  { STEP_SERVO, {KEEP, -10, -10, KEEP}, 0 },

  // 6. Servo 0 = -10, Servo 3 = -80
  { STEP_SERVO, {-10, KEEP, KEEP, -80}, 0 },

  // 7. Motor forward for 9 seconds
  { STEP_DC_FWD, NO_SERVO_CHANGE, FIRST_FORWARD_TIME_MS },

  { STEP_END, NO_SERVO_CHANGE, 0 }
};

// ---------------------------------------------------------------------
// RELEASE SEQUENCE
// ---------------------------------------------------------------------

static const Step RELEASE_SEQ[] = {
  // 1. Motor forward until LIMIT is HIGH (tested behavior)
  { STEP_WAIT_LIMIT_HIGH, NO_SERVO_CHANGE, LIMIT_TIMEOUT_MS },

  // 2. Stop before reverse
  { STEP_DELAY, NO_SERVO_CHANGE, MOTOR_STOP_DELAY_MS },

  // 3. Motor reverse for 8 seconds
  { STEP_DC_REV, NO_SERVO_CHANGE, REVERSE_TIME_MS },

  // 4. Wait 1 second
  { STEP_DELAY, NO_SERVO_CHANGE, SERVO_PREPARE_DELAY_MS },

  // 5. Servo 0 and Servo 3 return to their intermediate positions
  { STEP_SERVO, {-90, KEEP, KEEP, 0}, 0 },

  // 6. Motor forward for 8 seconds
  { STEP_DC_FWD, NO_SERVO_CHANGE, FINAL_FORWARD_TIME_MS },

  // 7. All servos return to HOME
  { STEP_SERVO, {-90, 90, -80, 0}, 0 },

  { STEP_END, NO_SERVO_CHANGE, 0 }
};

// // ---------------------------------------------------------------------
// // PICK SEQUENCE
// // ---------------------------------------------------------------------

// static const Step PICK_SEQ[] = {
//   // 1. Motor forward until limit switch is pressed
//   { STEP_WAIT_LIMIT, NO_SERVO_CHANGE, LIMIT_TIMEOUT_MS },
//   // 2. Stop before reverse
//   { STEP_DELAY, NO_SERVO_CHANGE, MOTOR_STOP_DELAY_MS },
//   // 3. Motor reverse for 8 seconds
//   { STEP_DC_REV, NO_SERVO_CHANGE, REVERSE_TIME_MS },
//   // 4. Wait 1 second
//   { STEP_DELAY, NO_SERVO_CHANGE, SERVO_PREPARE_DELAY_MS },
//   // 5. Servo 1 = -10, Servo 2 = 0
//   { STEP_SERVO, {KEEP, -10, 0, KEEP}, 0 },
//   // 6. Servo 0 = -10, Servo 3 = -80
//   { STEP_SERVO, {-10, KEEP, KEEP, -80}, 0 },
//   // 7. Motor forward for 9 seconds
//   { STEP_DC_FWD, NO_SERVO_CHANGE, FIRST_FORWARD_TIME_MS },

//   { STEP_END, NO_SERVO_CHANGE, 0 }
// };

// // ---------------------------------------------------------------------
// // RELEASE SEQUENCE
// // ---------------------------------------------------------------------

// static const Step RELEASE_SEQ[] = {
//   // 1. Motor forward until limit switch is pressed
//   { STEP_WAIT_LIMIT, NO_SERVO_CHANGE, LIMIT_TIMEOUT_MS },
//   // 2. Stop before reverse
//   { STEP_DELAY, NO_SERVO_CHANGE, MOTOR_STOP_DELAY_MS },
//   // 3. Motor reverse for 8 seconds
//   { STEP_DC_REV, NO_SERVO_CHANGE, REVERSE_TIME_MS },
//   // 4. Wait 1 second
//   { STEP_DELAY, NO_SERVO_CHANGE, SERVO_PREPARE_DELAY_MS },
//   // 5. Servo 0 and Servo 3 return HOME
//   { STEP_SERVO, {-90, KEEP, KEEP, 0}, 0 },
//   // 6. Motor forward for 8 seconds
//   { STEP_DC_FWD, NO_SERVO_CHANGE, FINAL_FORWARD_TIME_MS },

//   { STEP_SERVO, {KEEP, 90, -90, KEEP}, 0 },

//   { STEP_END, NO_SERVO_CHANGE, 0 }
// };

// ---------------------------------------------------------------------
// HOME SEQUENCE
// ---------------------------------------------------------------------
static const Step HOME_SEQ[] = {
  { STEP_SERVO, {-90, 90, -80, 0}, 0 },
  { STEP_END, NO_SERVO_CHANGE, 0 }
};

// =====================================================================
// TASK / RESULT
// =====================================================================

enum Task : uint8_t {
  TASK_NONE = 0,
  TASK_PICK = 1,
  TASK_RELEASE = 2,
  TASK_HOME = 3
};

enum Result : uint8_t {
  RES_NONE = 0,
  RES_PICK_DONE = 4,
  RES_RELEASE_DONE = 5,
  RES_HOME_DONE = 6,
  RES_ABORTED = 7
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

const Step *seq = nullptr;

uint8_t stepIdx = 0;
bool stepStarted = false;

unsigned long stepStartMs = 0;

bool servoReached = false;
unsigned long servoReachedMs = 0;

bool limitDebouncing = false;
unsigned long limitHighSince = 0;

bool motorsEnabled = true;

int16_t cachedLeftMMs = 0;
int16_t cachedRightMMs = 0;

unsigned long lastUartRxMs = 0;
unsigned long lastI2cResendMs = 0;
unsigned long lastTelemetryMs = 0;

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
// LIMIT SWITCH
// LOW = pressed
// HIGH = not pressed
// =====================================================================
// =====================================================================
// LIMIT SWITCH
// =====================================================================

// Check whether the switch has remained at the expected level
// continuously for LIMIT_DEBOUNCE_MS.

bool limitSwitchLevelStable(uint8_t expectedLevel) {

  if (digitalRead(LIMIT_PIN) == expectedLevel) {

    if (!limitDebouncing) {
      limitDebouncing = true;
      limitHighSince = millis();
    }

    if (millis() - limitHighSince >= LIMIT_DEBOUNCE_MS) {
      return true;
    }
  }
  else {
    limitDebouncing = false;
    limitHighSince = 0;
  }

  return false;
}

void resetLimitDebounce() {
  limitDebouncing = false;
  limitHighSince = 0;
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
// TASK ENGINE
// =====================================================================

void finishTask() {
  dcStop();
  switch (currentTask) {
    case TASK_PICK:
      lastResult = RES_PICK_DONE;
      Serial.println(F("A PICK_DONE"));
      break;

    case TASK_RELEASE:
      lastResult = RES_RELEASE_DONE;
      Serial.println(F("A RELEASE_DONE"));
      break;

    case TASK_HOME:
      lastResult = RES_HOME_DONE;
      Serial.println(F("A HOME_DONE"));
      break;

    default:
      break;
  }
  currentTask = TASK_NONE;
  seq = nullptr;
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
  seq = nullptr;

  lastResult = RES_ABORTED;

  resetLimitDebounce();
  Serial.println(F("A ABORTED"));
}

void failTask() {
  dcStop();
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servoTarget[i] = servoCur[i];
  }

  currentTask = TASK_NONE;
  seq = nullptr;

  lastResult = RES_ABORTED;

  resetLimitDebounce();

  Serial.println(F("A LIMIT_TIMEOUT"));
  Serial.println(F("A ABORTED"));
}

void startTask(Task t, const Step *s) {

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

  seq = s;
  stepIdx = 0;
  stepStarted = false;

  servoReached = false;
  servoReachedMs = 0;

  resetLimitDebounce();

  currentTask = t;
  lastResult = RES_NONE;

  switch (t) {
    case TASK_PICK:
      Serial.println(F("A PICK_START"));
      break;
    case TASK_RELEASE:
      Serial.println(F("A RELEASE_START"));
      break;
    case TASK_HOME:
      Serial.println(F("A HOME_START"));
      break;
    default:
      break;
  }
}

// =====================================================================
// NON-BLOCKING TASK UPDATE
// =====================================================================

void updateTask() {
  if (currentTask == TASK_NONE || seq == nullptr) {
    return;
  }
  const Step &s = seq[stepIdx];
  unsigned long now = millis();

  // ---------------------------------------------------
  // END
  // ---------------------------------------------------

  if (s.type == STEP_END) {
    finishTask();
    return;
  }

  // ---------------------------------------------------
  // WAIT FOR LIMIT SWITCH
  // ---------------------------------------------------
  if (s.type == STEP_WAIT_LIMIT_LOW ||
      s.type == STEP_WAIT_LIMIT_HIGH) {
    if (!stepStarted) {
      stepStarted = true;
      stepStartMs = now;
      resetLimitDebounce();
      // Start motor forward
      dcForward(DC_PWM_FORWARD);
      return;
    }

    uint8_t expectedLevel = (s.type == STEP_WAIT_LIMIT_LOW) ? LOW : HIGH;
    if (limitSwitchLevelStable(expectedLevel)) {
      dcStop();
      resetLimitDebounce();
      stepIdx++;
      stepStarted = false;
      return;
    }

    if (now - stepStartMs >= s.ms) {
      failTask();
      return;
    }

    return;
  }

  // ---------------------------------------------------
  // START NORMAL STEP
  // ---------------------------------------------------

  if (!stepStarted) {
    stepStarted = true;
    stepStartMs = now;

    servoReached = false;
    servoReachedMs = 0;

    switch (s.type) {
      case STEP_SERVO:
        for (uint8_t i = 0; i < NUM_SERVOS; i++) {
          if (s.angle[i] != KEEP) {
            servoTarget[i] = constrain(
              s.angle[i],
              -90,
              90
            );
          }
        }

        break;

      case STEP_DC_FWD:
        dcForward(DC_PWM_FORWARD);
        break;

      case STEP_DC_REV:
        dcReverse(DC_PWM_REVERSE);
        break;

      case STEP_DELAY:
        // No action. Wait for the specified time.
        break;
      default:
        break;
    }
    return;
  }

  // ---------------------------------------------------
  // CHECK STEP COMPLETION
  // ---------------------------------------------------
  bool done = false;

  if (s.type == STEP_SERVO) {
    if (servosAtTarget()) {
      if (!servoReached) {
        servoReached = true;
        servoReachedMs = now;
      }
      else if (now - servoReachedMs >= SERVO_SETTLE_MS) {
        done = true;
      }
    }
    else {
      servoReached = false;
      servoReachedMs = 0;
    }
  }

  else if (s.type == STEP_DELAY) {
    done = (now - stepStartMs >= s.ms);
  }

  else if (s.type == STEP_DC_FWD ||
           s.type == STEP_DC_REV) {
    done = (now - stepStartMs >= s.ms);
  }

  // ---------------------------------------------------
  // MOVE TO NEXT STEP
  // ---------------------------------------------------

  if (done) {
    if (s.type == STEP_DC_FWD ||
        s.type == STEP_DC_REV) {
      dcStop();
    }

    stepIdx++;
    stepStarted = false;

    servoReached = false;
    servoReachedMs = 0;
  }
}

// =====================================================================
// I2C WHEEL CONTROL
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
    // PICK
    // -------------------------------------------------
    case 'P':
      startTask(TASK_PICK, PICK_SEQ);
      break;

    // -------------------------------------------------
    // RELEASE
    // -------------------------------------------------

    case 'R':
      startTask(TASK_RELEASE, RELEASE_SEQ);
      break;

    // -------------------------------------------------
    // HOME
    // -------------------------------------------------

    case 'H':
      startTask(TASK_HOME, HOME_SEQ);
      break;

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
}

// =====================================================================
// MAIN LOOP
// =====================================================================

void loop() {
  pollSerial();
  servoUpdate();
  updateTask();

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
