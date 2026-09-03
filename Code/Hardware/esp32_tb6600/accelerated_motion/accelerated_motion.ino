#include <AccelStepper.h>

// ESP32 with TB6600: non-blocking acceleration and deceleration.
constexpr uint8_t DIR_PIN = 25;
constexpr uint8_t STEP_PIN = 26;

constexpr uint16_t MOTOR_FULL_STEPS = 200;
constexpr uint8_t MICROSTEPS = 8;
constexpr long STEPS_PER_REVOLUTION = MOTOR_FULL_STEPS * MICROSTEPS;
constexpr long TRAVEL_STEPS = 5 * STEPS_PER_REVOLUTION;

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
bool movingToEnd = true;

void setup() {
  stepper.setMaxSpeed(1000.0);
  stepper.setAcceleration(500.0);
  stepper.setMinPulseWidth(5);
  stepper.moveTo(TRAVEL_STEPS);
}

void loop() {
  if (stepper.distanceToGo() == 0) {
    delay(1000);
    movingToEnd = !movingToEnd;
    stepper.moveTo(movingToEnd ? TRAVEL_STEPS : 0);
  }

  stepper.run();
}
