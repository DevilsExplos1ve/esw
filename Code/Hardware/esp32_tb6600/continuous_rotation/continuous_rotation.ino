// ESP32 with TB6600: continuous rotation without an external library.

constexpr uint8_t DIR_PIN = 25;
constexpr uint8_t STEP_PIN = 26;
constexpr uint32_t HALF_PULSE_US = 500;

void setup() {
  pinMode(DIR_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);

  digitalWrite(DIR_PIN, HIGH);
  digitalWrite(STEP_PIN, LOW);
}

void loop() {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(HALF_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(HALF_PULSE_US);
}
