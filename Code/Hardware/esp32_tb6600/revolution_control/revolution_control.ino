// ESP32 with TB6600: control direction, speed, and number of revolutions.

constexpr uint8_t DIR_PIN = 25;
constexpr uint8_t STEP_PIN = 26;

// Change MICROSTEPS to match the DIP-switch setting on the TB6600.
constexpr uint16_t MOTOR_FULL_STEPS = 200;
constexpr uint8_t MICROSTEPS = 8;
constexpr uint32_t STEPS_PER_REVOLUTION = MOTOR_FULL_STEPS * MICROSTEPS;

void moveSteps(uint32_t steps, bool direction, uint32_t halfPulseUs) {
  digitalWrite(DIR_PIN, direction ? HIGH : LOW);
  delayMicroseconds(10);

  for (uint32_t step = 0; step < steps; ++step) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(halfPulseUs);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(halfPulseUs);
  }
}

void setup() {
  pinMode(DIR_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
}

void loop() {
  moveSteps(STEPS_PER_REVOLUTION, true, 2000);       // 1 revolution, slow
  delay(1000);

  moveSteps(STEPS_PER_REVOLUTION, false, 1000);     // 1 revolution, faster
  delay(1000);

  moveSteps(5 * STEPS_PER_REVOLUTION, true, 500);   // 5 revolutions
  delay(1000);

  moveSteps(5 * STEPS_PER_REVOLUTION, false, 500);  // 5 revolutions, reverse
  delay(1000);
}
