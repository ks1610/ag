const int ENA = 9;        // PWM pin for speed control (0-255)
const int IN1 = 7;        // Direction pin 1
const int IN2 = 6;        // Direction pin 2
const int LIMIT_PIN = 2;  // Limit button input

const int FORWARD_SPEED = 255;  // ~70% speed
const int REVERSE_SPEED = 80;  // full speed

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(LIMIT_PIN, INPUT);  // Using an external pull-down resistor
}

void stopMotor() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
}

void loop() {
  // Rotate forward until the limit button goes HIGH
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, FORWARD_SPEED);

  while (digitalRead(LIMIT_PIN) == HIGH) {
    delay(5);  // Small delay for stability
  }

  // Limit reached: stop
  stopMotor();
  delay(50);  // Debounce

  // Reverse for 5 seconds
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, REVERSE_SPEED);
  delay(9000);

  // Stop before starting the next cycle
  stopMotor();
  delay(1000);
}