/*
  Servo test - Arduino 1 (Master) + PCA9685
  Servo [0], [1], [2] and [3] each have SEPARATE angle settings.

  v3: soft start to stop servos jerking / moving randomly at power-up
      - waits for the power supplies to settle before talking to the PCA9685
      - resets the PCA9685 and keeps every channel OFF until the servos are started
      - starts the servos ONE BY ONE (no big current spike)
      - optional: OE pin control (see OE_PIN) to keep outputs disabled during boot

  Angles are relative to CENTER_ANGLE (logical 0 = physical 90 deg):
    physical angle = CENTER_ANGLE + logical angle
  So negative values are allowed (e.g. -60 = physical 30 deg).

  Sequence (repeats forever):
    HOME -> FIRST -> SECOND -> HOME   (all servos move at the same time)

  Wiring (Arduino UNO):
    PCA9685 VCC -> 5V
    PCA9685 GND -> GND
    PCA9685 SDA -> A4
    PCA9685 SCL -> A5
    PCA9685 OE  -> GND   (or to OE_PIN below, see note)
    PCA9685 V+  -> external 5-6V servo supply (+), supply (-) shares GND with Arduino

  Library needed: "Adafruit PWM Servo Driver Library"
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define PCA_ADDRESS 0x40
#define SERVO_FREQ  50

// Pulse counts (out of 4096) for 0 and 180 degrees.
// Tune these if the servo buzzes or doesn't reach the angle.
#define SERVOMIN 150
#define SERVOMAX 600

#define CENTER_ANGLE 90     // physical angle that counts as "0"

// ---- Start-up behaviour ----
#define POWER_SETTLE_MS 500 // wait for supplies to stabilise at boot
#define SERVO_START_GAP 500 // delay between starting each servo (ms)

// ---- Optional OE control ----
// -1  : OE is wired to GND (current wiring), feature disabled.
// 8   : (example) wire PCA9685 OE to Arduino D8. Outputs stay disabled
//       (OE = HIGH) until the PCA9685 is fully set up, then enabled (LOW).
//       Best results: also add a 10k resistor from OE to 5V so it is HIGH
//       even while the Arduino is still booting.
#define OE_PIN -1

// ---------- Servo 0 ----------
#define SERVO_0_CHANNEL 0
#define ANGLE_HOME_0    -90
#define ANGLE_FIRST_0   -40
#define ANGLE_SECOND_0  -90

// ---------- Servo 1 ----------
#define SERVO_1_CHANNEL 1
#define ANGLE_HOME_1    -50
#define ANGLE_FIRST_1   -50
#define ANGLE_SECOND_1  -50

// ---------- Servo 2 ----------
#define SERVO_2_CHANNEL 2
#define ANGLE_HOME_2    -10
#define ANGLE_FIRST_2   -10
#define ANGLE_SECOND_2  -10

// ---------- Servo 3 ----------
#define SERVO_3_CHANNEL 3
#define ANGLE_HOME_3    0
#define ANGLE_FIRST_3   -60
#define ANGLE_SECOND_3  0

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA_ADDRESS);

// Physical angle 0..180
void setAngle(uint8_t channel, int angle) {
  angle = constrain(angle, 0, 180);
  uint16_t pulse = map(angle, 0, 180, SERVOMIN, SERVOMAX);
  pca.setPWM(channel, 0, pulse);
}

void printServo(uint8_t id, int logical) {
  Serial.print(F("S"));
  Serial.print(id);
  Serial.print(F(": "));
  Serial.print(logical);
  Serial.print(F(" (phys "));
  Serial.print(CENTER_ANGLE + logical);
  Serial.print(F(")  "));
}

// Move all four servos; each one gets its own logical angle
void moveServos(int angle0, int angle1, int angle2, int angle3) {
  printServo(0, angle0);
  printServo(1, angle1);
  printServo(2, angle2);
  printServo(3, angle3);
  Serial.println();

  setAngle(SERVO_0_CHANNEL, CENTER_ANGLE + angle0);
  setAngle(SERVO_1_CHANNEL, CENTER_ANGLE + angle1);
  setAngle(SERVO_2_CHANNEL, CENTER_ANGLE + angle2);
  setAngle(SERVO_3_CHANNEL, CENTER_ANGLE + angle3);
}

// Start one servo at its home angle, then wait before starting the next
void startServo(uint8_t channel, int logical) {
  Serial.print(F("Start servo on channel "));
  Serial.println(channel);
  setAngle(channel, CENTER_ANGLE + logical);
  delay(SERVO_START_GAP);
}

bool pcaFound() {
  Wire.beginTransmission(PCA_ADDRESS);
  return Wire.endTransmission() == 0;
}

// I2C general-call software reset: clears leftover PWM values from old sketches
void pcaSoftwareReset() {
  Wire.beginTransmission(0x00);
  Wire.write(0x06);
  Wire.endTransmission();
  delay(10);
}

// Force all 16 channels to full OFF
void releaseAllChannels() {
  for (uint8_t ch = 0; ch < 16; ch++) {
    pca.setPWM(ch, 0, 4096);
  }
}

void setup() {
  // Keep PCA9685 outputs disabled as early as possible (if OE_PIN is used)
  if (OE_PIN >= 0) {
    pinMode(OE_PIN, OUTPUT);
    digitalWrite(OE_PIN, HIGH);   // HIGH = outputs disabled
  }

  Serial.begin(9600);
  delay(POWER_SETTLE_MS);         // let Arduino 5V and servo supply settle

  Wire.begin();
  pcaSoftwareReset();

  if (!pcaFound()) {
    Serial.println(F("ERROR: PCA9685 not found at 0x40. Check VCC, GND, SDA(A4), SCL(A5)."));
    while (true) { delay(1000); }
  }
  Serial.println(F("PCA9685 found."));

  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(SERVO_FREQ);
  delay(10);

  releaseAllChannels();           // every channel OFF, no pulses yet

  if (OE_PIN >= 0) {
    digitalWrite(OE_PIN, LOW);    // LOW = outputs enabled (all still OFF)
  }

  // Soft start: servos come alive one at a time
  startServo(SERVO_0_CHANNEL, ANGLE_HOME_0);
  startServo(SERVO_1_CHANNEL, ANGLE_HOME_1);
  startServo(SERVO_2_CHANNEL, ANGLE_HOME_2);
  startServo(SERVO_3_CHANNEL, ANGLE_HOME_3);

  delay(1000);
}

void loop() {
  moveServos(ANGLE_FIRST_0, ANGLE_FIRST_1, ANGLE_FIRST_2, ANGLE_FIRST_3);
  delay(2000);

  moveServos(ANGLE_SECOND_0, ANGLE_SECOND_1, ANGLE_SECOND_2, ANGLE_SECOND_3);
  delay(2000);

  moveServos(ANGLE_HOME_0, ANGLE_HOME_1, ANGLE_HOME_2, ANGLE_HOME_3);
  delay(2000);
}