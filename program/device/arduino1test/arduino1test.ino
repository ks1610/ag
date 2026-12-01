/*
 * arduino1_master.ino
 * ---------------------------------------------------------------------
 * ARDUINO 1 (Master): UART bridge to the Raspberry Pi, I2C master to
 * Arduino 2 (wheels), PCA9685 servos 0-3, and one DC motor (ENA/IN1/IN2).
 *
 * UART (Pi <-> Arduino 1), 115200 8N1, ASCII lines ending in '\n':
 *
 *   Pi -> Arduino 1
 *     "V <lin_mm_s> <ang_mrad_s>"  wheel command (unchanged)
 *     "E <0|1>"                    motor enable / e-stop (0 also aborts any task)
 *     "P"                          PICK request
 *     "R"                          RELEASE request
 *     "H"                          all servos to 0 degrees (home)
 *     "X"                          abort the running task, stop DC motor
 *     "G <ch 0-3> <deg 0-180>"     move one servo (manual testing only)
 *
 *   Arduino 1 -> Pi
 *     "O <dt_ms> <left_ticks> <right_ticks> 0 0 <state>"   every 50 ms
 *          state: 0 idle | 1 picking | 2 releasing | 3 homing
 *                 4 pick done | 5 release done | 6 home done | 7 aborted
 *          (4..7 stay latched until the next command starts)
 *     "A PICK_START" / "A PICK_DONE" / "A RELEASE_START" / "A RELEASE_DONE"
 *     "A HOME_START" / "A HOME_DONE" / "A ABORTED" / "A BUSY" / "A BLOCKED"
 *
 * PICK:    servo 0,3 -> 60 | DC reverse 5 s | servo 1,2 -> 20 |
 *          servo 0,3 -> 40 | DC forward 3 s
 * RELEASE: DC reverse 2 s | servo 0,3 -> 60 | DC forward 4 s |
 *          all servos -> 0
 *
 * All sequences are NON-BLOCKING (millis based), so the I2C re-send to
 * Arduino 2 and the UART parsing keep running while a task executes.
 *
 * Library: "Adafruit PWM Servo Driver Library"
 * ---------------------------------------------------------------------
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =======================================================================
// Configuration
// =======================================================================

// ---- Wheels / UART (unchanged behaviour) ----
static const uint8_t  I2C_SLAVE_ADDR     = 0x08;
static const long     UART_BAUD          = 115200;
static const unsigned long TELEMETRY_PERIOD_MS  = 50;
static const unsigned long I2C_RESEND_PERIOD_MS = 100;   // keeps Arduino 2 watchdog fed
static const unsigned long UART_LINK_TIMEOUT_MS = 3000;  // Pi gone -> stop wheels
static const float HALF_TRACK_MM = 359.0f / 2.0f;

// ---- PCA9685 servos ----
static const uint8_t  PCA_ADDRESS    = 0x40;
static const float    SERVO_FREQ_HZ  = 50.0f;
static const uint16_t SERVOMIN       = 150;   // pulse count for 0 deg
static const uint16_t SERVOMAX       = 600;   // pulse count for 180 deg

static const uint8_t  NUM_SERVOS = 4;
static const uint8_t  SERVO_CH[NUM_SERVOS]     = {0, 1, 2, 3};
// Set true for a servo mounted mirrored (physical = 180 - commanded).
static const bool     SERVO_INVERT[NUM_SERVOS] = {false, false, false, false};
static const int      SERVO_HOME_DEG = 0;

static const unsigned long POWER_SETTLE_MS    = 500;  // let supplies settle at boot
static const unsigned long SERVO_START_GAP_MS = 300;  // servos start one by one

static const unsigned long SERVO_TICK_MS   = 20;      // ramp update period
static const int           SERVO_STEP_DEG  = 1;       // 1 deg / 20 ms = 50 deg/s
static const unsigned long SERVO_SETTLE_MS = 300;     // wait after a move reaches target

// ---- DC motor (L298N style) ----
static const uint8_t PIN_DC_ENA = 9;    // PWM
static const uint8_t PIN_DC_IN1 = 7;
static const uint8_t PIN_DC_IN2 = 6;
static const uint8_t DC_PWM_FORWARD = 180;
static const uint8_t DC_PWM_REVERSE = 255;

// =======================================================================
// Task sequences
// =======================================================================
enum StepType : uint8_t { STEP_SERVO, STEP_DC_FWD, STEP_DC_REV, STEP_END };

static const int16_t KEEP = -1;   // "leave this servo where it is"
#define NO_SERVO_CHANGE {KEEP, KEEP, KEEP, KEEP}

struct Step {
  StepType type;
  int16_t  angle[NUM_SERVOS];   // STEP_SERVO: target degrees per servo
  uint32_t ms;                  // DC steps: run time in ms
};

static const Step PICK_SEQ[] = {
  { STEP_SERVO,  {60,   KEEP, KEEP, 60},   0    },   // servo 0,3 -> 60
  { STEP_DC_REV, NO_SERVO_CHANGE,          5000 },   // DC reverse 5 s
  { STEP_SERVO,  {KEEP, 20,   20,   KEEP}, 0    },   // servo 1,2 -> 20
  { STEP_SERVO,  {40,   KEEP, KEEP, 40},   0    },   // servo 0,3 -> 40
  { STEP_DC_FWD, NO_SERVO_CHANGE,          3000 },   // DC forward 3 s
  { STEP_END,    NO_SERVO_CHANGE,          0    }
};

static const Step RELEASE_SEQ[] = {
  { STEP_DC_REV, NO_SERVO_CHANGE,          2000 },   // DC reverse 2 s
  { STEP_SERVO,  {60,   KEEP, KEEP, 60},   0    },   // servo 0,3 -> 60
  { STEP_DC_FWD, NO_SERVO_CHANGE,          4000 },   // DC forward 4 s
  { STEP_SERVO,  {0, 0, 0, 0},             0    },   // all servos -> 0
  { STEP_END,    NO_SERVO_CHANGE,          0    }
};

static const Step HOME_SEQ[] = {
  { STEP_SERVO,  {0, 0, 0, 0},             0    },
  { STEP_END,    NO_SERVO_CHANGE,          0    }
};

enum Task : uint8_t { TASK_NONE = 0, TASK_PICK = 1, TASK_RELEASE = 2, TASK_HOME = 3 };
enum Result : uint8_t {
  RES_NONE = 0, RES_PICK_DONE = 4, RES_RELEASE_DONE = 5,
  RES_HOME_DONE = 6, RES_ABORTED = 7
};

// =======================================================================
// State
// =======================================================================
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA_ADDRESS);
bool pcaOk = false;

int servoCur[NUM_SERVOS];
int servoTarget[NUM_SERVOS];
unsigned long lastServoTickMs = 0;

Task          currentTask = TASK_NONE;
uint8_t       lastResult  = RES_NONE;
const Step   *seq         = nullptr;
uint8_t       stepIdx     = 0;
bool          stepStarted = false;
unsigned long stepStartMs = 0;
bool          servoReached = false;
unsigned long servoReachedMs = 0;

bool motorsEnabled = true;
int16_t cachedLeftMMs  = 0;
int16_t cachedRightMMs = 0;

unsigned long lastUartRxMs    = 0;
unsigned long lastI2cResendMs = 0;
unsigned long lastTelemetryMs = 0;

char lineBuf[64];
uint8_t lineLen = 0;

// =======================================================================
// DC motor
// =======================================================================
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

// =======================================================================
// Servos (PCA9685), smooth ramp toward target
// =======================================================================
void writeServo(uint8_t i, int deg) {
  if (!pcaOk) return;
  deg = constrain(deg, 0, 180);
  if (SERVO_INVERT[i]) deg = 180 - deg;
  uint16_t pulse = map(deg, 0, 180, SERVOMIN, SERVOMAX);
  pca.setPWM(SERVO_CH[i], 0, pulse);
}

bool servosAtTarget() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (servoCur[i] != servoTarget[i]) return false;
  }
  return true;
}

void servoUpdate() {
  unsigned long now = millis();
  if (now - lastServoTickMs < SERVO_TICK_MS) return;
  lastServoTickMs = now;

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (servoCur[i] == servoTarget[i]) continue;
    int d = servoTarget[i] - servoCur[i];
    if (abs(d) <= SERVO_STEP_DEG) servoCur[i] = servoTarget[i];
    else servoCur[i] += (d > 0) ? SERVO_STEP_DEG : -SERVO_STEP_DEG;
    writeServo(i, servoCur[i]);
  }
}

// PCA9685 helpers (soft start)
bool pcaFound() {
  Wire.beginTransmission(PCA_ADDRESS);
  return Wire.endTransmission() == 0;
}

void pcaSoftwareReset() {      // I2C general call reset: clears leftover PWM values
  Wire.beginTransmission(0x00);
  Wire.write(0x06);
  Wire.endTransmission();
  delay(10);
}

void releaseAllChannels() {    // every channel fully OFF, no pulses yet
  for (uint8_t ch = 0; ch < 16; ch++) pca.setPWM(ch, 0, 4096);
}

// =======================================================================
// Task engine (non-blocking)
// =======================================================================
void finishTask() {
  dcStop();
  switch (currentTask) {
    case TASK_PICK:    lastResult = RES_PICK_DONE;    Serial.println(F("A PICK_DONE"));    break;
    case TASK_RELEASE: lastResult = RES_RELEASE_DONE; Serial.println(F("A RELEASE_DONE")); break;
    case TASK_HOME:    lastResult = RES_HOME_DONE;    Serial.println(F("A HOME_DONE"));    break;
    default: break;
  }
  currentTask = TASK_NONE;
}

void abortTask() {
  dcStop();
  if (currentTask == TASK_NONE) return;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) servoTarget[i] = servoCur[i];  // freeze servos
  currentTask = TASK_NONE;
  lastResult = RES_ABORTED;
  Serial.println(F("A ABORTED"));
}

void startTask(Task t, const Step *s) {
  if (!motorsEnabled) { Serial.println(F("A BLOCKED")); return; }
  if (currentTask != TASK_NONE) { Serial.println(F("A BUSY")); return; }
  if (!pcaOk) Serial.println(F("!! PCA9685 missing: servo steps are skipped"));

  seq = s;
  stepIdx = 0;
  stepStarted = false;
  servoReached = false;
  currentTask = t;
  lastResult = RES_NONE;

  switch (t) {
    case TASK_PICK:    Serial.println(F("A PICK_START"));    break;
    case TASK_RELEASE: Serial.println(F("A RELEASE_START")); break;
    case TASK_HOME:    Serial.println(F("A HOME_START"));    break;
    default: break;
  }
}

void updateTask() {
  if (currentTask == TASK_NONE) return;

  const Step &s = seq[stepIdx];
  unsigned long now = millis();

  if (s.type == STEP_END) { finishTask(); return; }

  if (!stepStarted) {                       // begin this step
    stepStarted = true;
    stepStartMs = now;
    servoReached = false;
    switch (s.type) {
      case STEP_SERVO:
        for (uint8_t i = 0; i < NUM_SERVOS; i++) {
          if (s.angle[i] != KEEP) servoTarget[i] = s.angle[i];
        }
        break;
      case STEP_DC_FWD: dcForward(DC_PWM_FORWARD); break;
      case STEP_DC_REV: dcReverse(DC_PWM_REVERSE); break;
      default: break;
    }
    return;
  }

  bool done = false;                        // is this step finished?
  if (s.type == STEP_SERVO) {
    if (servosAtTarget()) {
      if (!servoReached) { servoReached = true; servoReachedMs = now; }
      else if (now - servoReachedMs >= SERVO_SETTLE_MS) done = true;
    }
  } else {
    done = (now - stepStartMs >= s.ms);
  }

  if (done) {
    if (s.type != STEP_SERVO) dcStop();
    stepIdx++;
    stepStarted = false;
  }
}

// =======================================================================
// I2C helpers (wheels) - unchanged
// =======================================================================
void i2cSendVelocity(int16_t leftMMs, int16_t rightMMs) {
  Wire.beginTransmission(I2C_SLAVE_ADDR);
  Wire.write(0x10);
  Wire.write((uint8_t)(leftMMs >> 8));
  Wire.write((uint8_t)(leftMMs & 0xFF));
  Wire.write((uint8_t)(rightMMs >> 8));
  Wire.write((uint8_t)(rightMMs & 0xFF));
  uint8_t result = Wire.endTransmission();
  if (result != 0) {
    Serial.print("!! i2cSendVelocity failed, error code: ");
    Serial.println(result);
  }
}

void i2cSendEnable(bool enabled) {
  Wire.beginTransmission(I2C_SLAVE_ADDR);
  Wire.write(0x30);
  Wire.write(enabled ? 1 : 0);
  Wire.endTransmission();
}

bool i2cReadEncoders(int32_t &leftTicks, int32_t &rightTicks) {
  uint8_t n = Wire.requestFrom((int)I2C_SLAVE_ADDR, 8);
  if (n < 8) return false;
  uint8_t buf[8];
  for (uint8_t i = 0; i < 8; i++) buf[i] = Wire.read();
  leftTicks  = ((int32_t)buf[0] << 24) | ((int32_t)buf[1] << 16) | ((int32_t)buf[2] << 8) | (int32_t)buf[3];
  rightTicks = ((int32_t)buf[4] << 24) | ((int32_t)buf[5] << 16) | ((int32_t)buf[6] << 8) | (int32_t)buf[7];
  return true;
}

void applyVelocityCommand(int16_t linMMs, int16_t angMradS) {
  float delta = ((float)angMradS / 1000.0f) * HALF_TRACK_MM;
  int16_t leftMMs  = (int16_t)(linMMs - delta);
  int16_t rightMMs = (int16_t)(linMMs + delta);
  if (!motorsEnabled) { leftMMs = 0; rightMMs = 0; }
  cachedLeftMMs = leftMMs;
  cachedRightMMs = rightMMs;
  i2cSendVelocity(cachedLeftMMs, cachedRightMMs);
  lastI2cResendMs = millis();
}

// =======================================================================
// UART line parsing
// =======================================================================
void handleLine(char *line) {
  if (line[0] == '\0') return;

  switch (line[0]) {
    case 'V': {
      int lin = 0, ang = 0;
      int matched = sscanf(line + 1, "%d %d", &lin, &ang);
      if (matched >= 1) {
        if (matched == 1) ang = 0;
        applyVelocityCommand((int16_t)lin, (int16_t)ang);
      }
      break;
    }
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
    case 'P': startTask(TASK_PICK, PICK_SEQ);       break;
    case 'R': startTask(TASK_RELEASE, RELEASE_SEQ); break;
    case 'H': startTask(TASK_HOME, HOME_SEQ);       break;
    case 'X': abortTask(); dcStop();                break;
    case 'G': {                                     // manual servo test, idle only
      int ch = -1, deg = 0;
      if (currentTask == TASK_NONE && sscanf(line + 1, "%d %d", &ch, &deg) == 2) {
        if (ch >= 0 && ch < NUM_SERVOS) servoTarget[ch] = constrain(deg, 0, 180);
      }
      break;
    }
    default:
      break;  // unknown command (including the old 'S' and 'L'): ignore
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
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;  // overflow: drop the line
    }
  }
}

void sendTelemetry() {
  int32_t leftTicks = 0, rightTicks = 0;
  i2cReadEncoders(leftTicks, rightTicks);

  unsigned long now = millis();
  unsigned long dt = now - lastTelemetryMs;
  lastTelemetryMs = now;

  uint8_t state = (currentTask != TASK_NONE) ? (uint8_t)currentTask : lastResult;

  Serial.print('O'); Serial.print(' ');
  Serial.print(dt); Serial.print(' ');
  Serial.print(leftTicks); Serial.print(' ');
  Serial.print(rightTicks); Serial.print(' ');
  Serial.print(0); Serial.print(' ');     // btn_upper (no limit switch)
  Serial.print(0); Serial.print(' ');     // btn_lower (no limit switch)
  Serial.println((int)state);
}

// =======================================================================
// Arduino entry points
// =======================================================================
void setup() {
  // DC motor driver OFF before anything else
  pinMode(PIN_DC_ENA, OUTPUT);
  pinMode(PIN_DC_IN1, OUTPUT);
  pinMode(PIN_DC_IN2, OUTPUT);
  dcStop();

  Serial.begin(UART_BAUD);
  delay(POWER_SETTLE_MS);

  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);

  // PCA9685: reset, keep all channels OFF, then start servos one by one
  pcaSoftwareReset();
  pcaOk = pcaFound();
  if (pcaOk) {
    pca.begin();
    pca.setOscillatorFrequency(27000000);
    pca.setPWMFreq(SERVO_FREQ_HZ);
    delay(10);
    releaseAllChannels();
  }

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servoCur[i] = SERVO_HOME_DEG;
    servoTarget[i] = SERVO_HOME_DEG;
    writeServo(i, SERVO_HOME_DEG);
    delay(SERVO_START_GAP_MS);
  }

  // Drop anything the Pi sent while we were busy starting up.
  while (Serial.available() > 0) Serial.read();
  lineLen = 0;

  Serial.println(F("ARDUINO1_UART_BRIDGE_READY"));
  if (!pcaOk) Serial.println(F("!! PCA9685 not found at 0x40 (check VCC, GND, SDA=A4, SCL=A5)"));

  lastUartRxMs = millis();
  lastI2cResendMs = millis();
  lastTelemetryMs = millis();
  lastServoTickMs = millis();
}

void loop() {
  pollSerial();
  servoUpdate();
  updateTask();

  unsigned long now = millis();

  // Pi gone completely silent: stop the wheels. (A running pick/release is
  // timed and ends by itself, so it is not aborted by this.)
  if (now - lastUartRxMs > UART_LINK_TIMEOUT_MS) {
    if (cachedLeftMMs != 0 || cachedRightMMs != 0) {
      Serial.println("!! UART link timeout -> forcing wheel stop.");
    }
    cachedLeftMMs = 0;
    cachedRightMMs = 0;
  }

  // Keep Arduino 2's command watchdog satisfied.
  if (now - lastI2cResendMs >= I2C_RESEND_PERIOD_MS) {
    i2cSendVelocity(cachedLeftMMs, cachedRightMMs);
    lastI2cResendMs = now;
  }

  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    sendTelemetry();
  }
}