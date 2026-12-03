#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =====================================================
// PCA9685 CONFIGURATION
// =====================================================

#define PCA_ADDRESS 0x40
#define SERVO_FREQ  50

#define SERVOMIN 150
#define SERVOMAX 600

#define CENTER_ANGLE 90

#define POWER_SETTLE_MS 500
#define SERVO_START_GAP 500

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA_ADDRESS);

// =====================================================
// SERVO CONFIGURATION
// Logical angle: -90 to +90
// Physical angle = CENTER_ANGLE + logical angle
// =====================================================

#define SERVO_COUNT 4

// Default servo positions
const int SERVO_HOME[4] = {
  -90,  // Servo 0
  -10,  // Servo 1
   0,   // Servo 2
   0    // Servo 3
};

// Target positions
int servoCurrent[4] = {
  -90, -10, 0, 0
};

int servoTarget[4] = {
  -90, -10, 0, 0
};

// Servo movement speed
const unsigned long SERVO_UPDATE_INTERVAL = 20;

unsigned long lastServoUpdate = 0;
unsigned long servoSettledAt = 0;

// =====================================================
// DC MOTOR CONFIGURATION
// =====================================================

const int ENA = 9;
const int IN1 = 7;
const int IN2 = 6;

const int FORWARD_SPEED = 255;
const int REVERSE_SPEED = 80;

// =====================================================
// LIMIT SWITCH CONFIGURATION
// External pull-down resistor
//
// Not pressed = LOW
// Pressed     = HIGH
// =====================================================

const int LIMIT_PIN = 2;

const unsigned long LIMIT_DEBOUNCE_MS = 30;

// Safety timeout if limit switch is never activated
const unsigned long LIMIT_TIMEOUT_MS = 20000;

unsigned long limitHighSince = 0;

// =====================================================
// TIMING CONFIGURATION
// =====================================================

const unsigned long REVERSE_TIME_MS = 8000;
const unsigned long FINAL_FORWARD_TIME_MS = 8000;

// Short pause between motor directions
const unsigned long MOTOR_STOP_DELAY_MS = 100;

// =====================================================
// AUTOMATIC SEQUENCE STATES
// =====================================================

#define STATE_STARTUP          0
#define STATE_MOTOR_FORWARD    1
#define STATE_STOP_BEFORE_REV  2
#define STATE_MOTOR_REVERSE    3
#define STATE_SERVO_1_2        4
#define STATE_SERVO_0_3        5
#define STATE_FINAL_FORWARD    6
#define STATE_COMPLETE         7
#define STATE_ERROR            8
#define STATE_LOWER_FORWARD       9
#define STATE_LOWER_STOP           10
#define STATE_LOWER_REVERSE        11
#define STATE_LOWER_SERVO_HOME     12
#define STATE_LOWER_FINAL_FORWARD  13
#define STATE_ALL_COMPLETE         14

uint8_t currentState = STATE_STARTUP;

unsigned long stateStartedAt = 0;

// =====================================================
// SERVO FUNCTIONS
// =====================================================

// Convert logical angle to PCA9685 pulse
void setAngle(uint8_t channel, int logicalAngle) {

  logicalAngle = constrain(logicalAngle, -90, 90);
  int physicalAngle = CENTER_ANGLE + logicalAngle;
  uint16_t pulse = map(
    physicalAngle,
    0,
    180,
    SERVOMIN,
    SERVOMAX
  );

  pca.setPWM(channel, 0, pulse);
}

// Start each servo separately
void startServo(uint8_t channel, int logicalAngle) {
  setAngle(channel, logicalAngle);
  delay(SERVO_START_GAP);
}

// Set target angle for one servo
void setServoTarget(uint8_t channel, int angle) {

  if (channel >= SERVO_COUNT) {
    return;
  }
  servoTarget[channel] = constrain(angle, -90, 90);
  servoSettledAt = 0;
}

// Update all servos gradually
void updateServos() {

  unsigned long now = millis();

  if (now - lastServoUpdate < SERVO_UPDATE_INTERVAL) {
    return;
  }
  lastServoUpdate = now;

  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    if (servoCurrent[i] < servoTarget[i]) {
      servoCurrent[i]++;
      setAngle(i, servoCurrent[i]);
    }
    else if (servoCurrent[i] > servoTarget[i]) {
      servoCurrent[i]--;
      setAngle(i, servoCurrent[i]);
    }
  }
}

// Check whether all servo targets have been reached
bool servosSettled() {

  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    if (servoCurrent[i] != servoTarget[i]) {
      servoSettledAt = 0;
      return false;
    }
  }

  if (servoSettledAt == 0) {
    servoSettledAt = millis();
    return false;
  }

  return millis() - servoSettledAt >= 300;
}

// =====================================================
// MOTOR FUNCTIONS
// =====================================================

void stopMotor() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
}

void motorForward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, FORWARD_SPEED);
}

void motorReverse() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, REVERSE_SPEED);
}

// =====================================================
// LIMIT SWITCH FUNCTION
// =====================================================

bool limitSwitchPressed() {

  if (digitalRead(LIMIT_PIN) != HIGH) {
    if (limitHighSince == 0) {
      limitHighSince = millis();
    }

    if (millis() - limitHighSince >= LIMIT_DEBOUNCE_MS) {
      return true;
    }
  }
  else {
    limitHighSince = 0;
  }

  return false;
}

bool lowerLimitSwitchPressed() {

  if (digitalRead(LIMIT_PIN) == HIGH) {

    if (limitHighSince == 0) {
      limitHighSince = millis();
    }

    if (millis() - limitHighSince >= LIMIT_DEBOUNCE_MS) {
      return true;
    }
  }
  else {
    limitHighSince = 0;
  }

  return false;
}

// =====================================================
// STATE TRANSITION
// =====================================================

void enterState(uint8_t newState) {
  currentState = newState;
  stateStartedAt = millis();
  limitHighSince = 0;
  servoSettledAt = 0;
}

// =====================================================
// AUTOMATIC ROBOT SEQUENCE
// =====================================================

void runAutomaticSequence() {

  switch (currentState) {

    // =================================================
    // STATE 0: STARTUP
    // =================================================

    case STATE_STARTUP:

      if (millis() - stateStartedAt >= 500) {

        // Motor starts moving forward
        motorForward();

        enterState(STATE_MOTOR_FORWARD);
      }

      break;


    // =================================================
    // STATE 1: MOTOR FORWARD UNTIL LIMIT SWITCH
    // =================================================

    case STATE_MOTOR_FORWARD:

      if (limitSwitchPressed()) {

        stopMotor();

        enterState(STATE_STOP_BEFORE_REV);
      }
      else if (millis() - stateStartedAt >= LIMIT_TIMEOUT_MS) {

        stopMotor();

        enterState(STATE_ERROR);
      }

      break;


    // =================================================
    // STATE 2: STOP BEFORE REVERSE
    // =================================================

    case STATE_STOP_BEFORE_REV:

      if (millis() - stateStartedAt >= MOTOR_STOP_DELAY_MS) {

        motorReverse();

        enterState(STATE_MOTOR_REVERSE);
      }

      break;


    // =================================================
    // STATE 3: MOTOR REVERSE FOR 9 SECONDS
    // =================================================

    case STATE_MOTOR_REVERSE:

      if (millis() - stateStartedAt >= REVERSE_TIME_MS) {

        stopMotor();

        delay(1000);

        // Servo 1 = -10 degrees
        // Servo 2 = 0 degrees
        setServoTarget(1, -10);
        setServoTarget(2, 0);

        enterState(STATE_SERVO_1_2);
      }

      break;


    // =================================================
    // STATE 4: SERVO 1 AND SERVO 2
    // =================================================

    case STATE_SERVO_1_2:

      if (servosSettled()) {

        // Servo 0 = -10 degrees
        // Servo 3 = -80 degrees
        setServoTarget(0, -10);
        setServoTarget(3, -80);

        enterState(STATE_SERVO_0_3);
      }

      break;


    // =================================================
    // STATE 5: SERVO 0 AND SERVO 3
    // =================================================

    case STATE_SERVO_0_3:

      if (servosSettled()) {

        motorForward();

        enterState(STATE_FINAL_FORWARD);
      }

      break;


    // =================================================
    // STATE 6: MOTOR FORWARD FOR 9 SECONDS
    // =================================================

    case STATE_FINAL_FORWARD:

      if (millis() - stateStartedAt >= FINAL_FORWARD_TIME_MS) {

        stopMotor();

        enterState(STATE_COMPLETE);
      }

      break;


    // =================================================
    // STATE 7: LIFTING COMPLETE -> START LOWERING
    // =================================================

    case STATE_COMPLETE:

      stopMotor();

      // Start lowering sequence
      motorForward();

      enterState(STATE_LOWER_FORWARD);

      break;


    // =================================================
    // STATE 8: ERROR
    // =================================================

    case STATE_ERROR:

      stopMotor();

      break;


    // =================================================
    // STATE 9: MOTOR FORWARD UNTIL LIMIT SWITCH
    // =================================================

    case STATE_LOWER_FORWARD:

      if (lowerLimitSwitchPressed()) {

        stopMotor();

        enterState(STATE_LOWER_STOP);
      }
      else if (millis() - stateStartedAt >= LIMIT_TIMEOUT_MS) {

        stopMotor();

        enterState(STATE_ERROR);
      }

      break;


    // =================================================
    // STATE 10: STOP BEFORE REVERSE
    // =================================================

    case STATE_LOWER_STOP:

      if (millis() - stateStartedAt >= MOTOR_STOP_DELAY_MS) {

        motorReverse();

        enterState(STATE_LOWER_REVERSE);
      }

      break;


    // =================================================
    // STATE 11: MOTOR REVERSE FOR 9 SECONDS
    // =================================================

    case STATE_LOWER_REVERSE:

      if (millis() - stateStartedAt >= REVERSE_TIME_MS) {

        stopMotor();

        delay(1000);

        // Servo 0 and Servo 3 return to HOME
        setServoTarget(0, -90);
        setServoTarget(3, 0);

        enterState(STATE_LOWER_SERVO_HOME);
      }

      break;


    // =================================================
    // STATE 12: SERVO 0 AND SERVO 3 RETURN HOME
    // =================================================

    case STATE_LOWER_SERVO_HOME:

      if (servosSettled()) {

        motorForward();

        enterState(STATE_LOWER_FINAL_FORWARD);
      }

      break;


    // =================================================
    // STATE 13: MOTOR FORWARD FOR 9 SECONDS
    // =================================================

    case STATE_LOWER_FINAL_FORWARD:

      if (millis() - stateStartedAt >= FINAL_FORWARD_TIME_MS) {

        stopMotor();

        enterState(STATE_ALL_COMPLETE);
      }

      break;


    // =================================================
    // STATE 14: ALL TASKS COMPLETE
    // =================================================

    case STATE_ALL_COMPLETE:

      stopMotor();

      break;
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  // -----------------------------------------------
  // Wait for power supplies to stabilize
  // -----------------------------------------------

  delay(POWER_SETTLE_MS);
  // -----------------------------------------------
  // Initialize motor pins
  // -----------------------------------------------

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  stopMotor();

  // -----------------------------------------------
  // Initialize limit switch
  // -----------------------------------------------

  pinMode(LIMIT_PIN, INPUT);

  // -----------------------------------------------
  // Initialize I2C and PCA9685
  // -----------------------------------------------

  Wire.begin();
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(SERVO_FREQ);

  delay(10);

  // -----------------------------------------------
  // Release all PCA9685 channels
  // -----------------------------------------------

  for (uint8_t ch = 0; ch < 16; ch++) {
    pca.setPWM(ch, 0, 4096);
  }

  // -----------------------------------------------
  // Initialize servos one by one
  // -----------------------------------------------

  startServo(0, SERVO_HOME[0]);
  startServo(1, SERVO_HOME[1]);
  startServo(2, SERVO_HOME[2]);
  startServo(3, SERVO_HOME[3]);

  // -----------------------------------------------
  // Start automatic sequence
  // -----------------------------------------------

  enterState(STATE_STARTUP);
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  updateServos();
  runAutomaticSequence();
}



