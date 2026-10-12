#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <SPI.h>
#include <TMCStepper.h>
#include <WebServer.h>
#include <WiFi.h>
#include <math.h>

// Wi-Fi credentials. Change back to "CHANGE_ME" before committing to GitHub.
#ifndef WIFI_SSID
#define WIFI_SSID "Dan"
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "mewt6566"
#endif

// ---------------- TMC5160 wiring (matches the hardware test sketch) ----------------
constexpr uint8_t STEP_PIN = 2;
constexpr uint8_t DIR_PIN = 15;
constexpr uint8_t ENABLE_PIN = 4;     // TMC5160 DRV_ENN: LOW = driver on
constexpr uint8_t CS_PIN = 5;
constexpr uint8_t MOSI_PIN = 23;
constexpr uint8_t MISO_PIN = 19;
constexpr uint8_t SCK_PIN = 18;

constexpr float R_SENSE = 0.075f;     // Sense resistor on the TMC5160 board
constexpr uint16_t MOTOR_CURRENT_MA = 800;

constexpr bool ENABLE_ACTIVE_LOW = true;
constexpr int8_t CLOCKWISE_LEVEL = HIGH;
constexpr uint16_t MOTOR_FULL_STEPS_PER_REV = 200;
constexpr uint16_t MICROSTEPS = 16;   // Also sent to the TMC5160 in setupDriver()
constexpr uint32_t STEP_INTERVAL_US = 1200;
constexpr uint32_t STEP_PULSE_US = 3;
constexpr uint32_t MOVE_TIMEOUT_MS = 30000;
// Leaves margin under MOVE_TIMEOUT_MS for loop and HTTP scheduling overhead.
constexpr int64_t MAX_MOVE_STEPS = 20000;

constexpr int64_t STEPS_PER_REV =
    static_cast<int64_t>(MOTOR_FULL_STEPS_PER_REV) * MICROSTEPS;
constexpr double DEGREES_PER_STEP = 360.0 / STEPS_PER_REV;

TMC5160Stepper driver(CS_PIN, R_SENSE, MOSI_PIN, MISO_PIN, SCK_PIN);
WebServer server(80);

// This is an open-loop estimate only. Missed steps are not detected, and the
// estimate resets to zero at boot because there is no homing sensor/encoder.
int64_t currentStep = 0;
int64_t targetStep = 0;
bool enabled = false;
bool moving = false;
bool faulted = false;
uint32_t lastStepAtUs = 0;
uint32_t moveStartedAtMs = 0;

double normalizeDegrees(double angle) {
  angle = fmod(angle, 360.0);
  return angle < 0.0 ? angle + 360.0 : angle;
}

double shortestErrorDegrees(double target, double actual) {
  double error = normalizeDegrees(target) - normalizeDegrees(actual);
  if (error > 180.0) error -= 360.0;
  if (error < -180.0) error += 360.0;
  return error;
}

double angleForStep(int64_t step) {
  return normalizeDegrees(static_cast<double>(step) * DEGREES_PER_STEP);
}

double targetAngle() {
  return normalizeDegrees(static_cast<double>(targetStep) * DEGREES_PER_STEP);
}

void updateEnablePin() {
  const bool pinHigh = enabled ? !ENABLE_ACTIVE_LOW : ENABLE_ACTIVE_LOW;
  digitalWrite(ENABLE_PIN, pinHigh ? HIGH : LOW);
}

// The TMC5160 starts with its output stage off and no motor current.
// These SPI settings turn it on and set current/microstepping.
void setupDriver() {
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);

  driver.begin();
  driver.toff(4);
  driver.blank_time(24);
  driver.en_pwm_mode(0);
  driver.pwm_autoscale(1);
  driver.rms_current(MOTOR_CURRENT_MA);
  driver.microsteps(MICROSTEPS);
  driver.intpol(true);

  // 0 = SPI talking to the TMC5160 fine. 1 or 2 = check SPI wiring / driver power.
  const uint8_t result = driver.test_connection();
  Serial.print("TMC5160 SPI test: ");
  Serial.println(result == 0 ? "OK" : "FAILED (check SPI wires and motor power)");
}

String statusJson() {
  JsonDocument doc;
  const double actual = angleForStep(currentStep);
  const double target = targetAngle();
  doc["target"] = target;
  doc["expected"] = actual;
  doc["actual"] = actual;
  // In open-loop mode this is the remaining commanded angular distance,
  // not measured tracking error.
  doc["error"] = shortestErrorDegrees(target, actual);
  doc["enabled"] = enabled;
  doc["moving"] = moving;
  doc["fault"] = faulted;
  doc["mode"] = "open-loop";
  String json;
  serializeJson(doc, json);
  return json;
}

void sendStatus() {
  server.send(200, "application/json", statusJson());
}

void sendError(int status, const char *message) {
  JsonDocument doc;
  doc["error"] = message;
  String json;
  serializeJson(doc, json);
  server.send(status, "application/json", json);
}

void handleRoot() {
  File page = LittleFS.open("/index.html", "r");
  if (!page) {
    server.send(503, "text/plain", "Dashboard missing. Upload the LittleFS image.");
    return;
  }
  server.streamFile(page, "text/html; charset=utf-8");
  page.close();
}

void handleMove() {
  JsonDocument body;
  const DeserializationError parseError = deserializeJson(body, server.arg("plain"));
  if (parseError || !body["target"].is<double>()) {
    sendError(400, "A numeric target angle is required.");
    return;
  }

  const double requested = body["target"].as<double>();
  if (!isfinite(requested) || requested < 0.0 || requested > 360.0) {
    sendError(400, "Target angle must be between 0 and 360 degrees.");
    return;
  }
  if (faulted) {
    sendError(409, "Clear the motion timeout fault before moving.");
    return;
  }

  const int64_t currentRevStep = ((currentStep % STEPS_PER_REV) + STEPS_PER_REV) % STEPS_PER_REV;
  const int64_t requestedRevStep = static_cast<int64_t>(
      llround(normalizeDegrees(requested) / DEGREES_PER_STEP)) % STEPS_PER_REV;
  int64_t delta = requestedRevStep - currentRevStep;
  if (delta > STEPS_PER_REV / 2) delta -= STEPS_PER_REV;
  if (delta < -STEPS_PER_REV / 2) delta += STEPS_PER_REV;

  targetStep = currentStep + delta;
  moving = enabled && delta != 0;
  moveStartedAtMs = millis();
  sendStatus();
}

void handleMoveSteps() {
  JsonDocument body;
  const DeserializationError parseError = deserializeJson(body, server.arg("plain"));
  if (parseError || !body["steps"].is<int64_t>()) {
    sendError(400, "A signed integer step count is required.");
    return;
  }

  const int64_t steps = body["steps"].as<int64_t>();
  if (steps == 0) {
    sendError(400, "Step count must not be zero.");
    return;
  }
  if (steps < -MAX_MOVE_STEPS || steps > MAX_MOVE_STEPS) {
    sendError(400, "Step count exceeds the safe move limit.");
    return;
  }
  if (faulted) {
    sendError(409, "Clear the motion timeout fault before moving.");
    return;
  }
  if (!enabled) {
    sendError(409, "Enable the motor before moving.");
    return;
  }
  if ((steps > 0 && currentStep > INT64_MAX - steps) ||
      (steps < 0 && currentStep < INT64_MIN - steps)) {
    sendError(400, "Requested target position is out of range.");
    return;
  }

  targetStep = currentStep + steps;
  moving = enabled && targetStep != currentStep;
  moveStartedAtMs = millis();
  sendStatus();
}

void handleStop() {
  moving = false;
  targetStep = currentStep;
  sendStatus();
}

void handleToggleEnable() {
  enabled = !enabled;
  updateEnablePin();
  if (!enabled) {
    moving = false;
    targetStep = currentStep;
  }
  sendStatus();
}

void handleResetZero() {
  if (moving) {
    sendError(409, "Stop motion before resetting the estimated position.");
    return;
  }
  currentStep = 0;
  targetStep = 0;
  faulted = false;
  sendStatus();
}

void handleClearFault() {
  faulted = false;
  moving = false;
  targetStep = currentStep;
  sendStatus();
}

void controlLoop() {
  if (!moving || !enabled || faulted) return;

  if (millis() - moveStartedAtMs > MOVE_TIMEOUT_MS) {
    moving = false;
    faulted = true;
    targetStep = currentStep;
    return;
  }

  const int64_t remaining = targetStep - currentStep;
  if (remaining == 0) {
    moving = false;
    return;
  }

  const uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastStepAtUs) < STEP_INTERVAL_US) return;
  lastStepAtUs = nowUs;

  const bool clockwise = remaining > 0;
  const bool directionHigh = clockwise == (CLOCKWISE_LEVEL == HIGH);
  digitalWrite(DIR_PIN, directionHigh ? HIGH : LOW);
  delayMicroseconds(5);  // Direction setup time before the step edge.
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);

  currentStep += clockwise ? 1 : -1;
  if (currentStep == targetStep) moving = false;
}

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // Faster, steadier replies to the dashboard.
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print('.');
  }
  Serial.println();
  Serial.print("Dashboard: http://");
  Serial.println(WiFi.localIP());
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  updateEnablePin();  // Starts disabled; the dashboard Enable button turns it on.

  setupDriver();

  if (!LittleFS.begin(false)) {
    Serial.println("LittleFS mount failed; upload the filesystem image.");
  }

  connectWifi();
  server.on("/", HTTP_GET, handleRoot);
  server.on("/index.html", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, sendStatus);
  server.on("/api/move", HTTP_POST, handleMove);
  server.on("/api/move-steps", HTTP_POST, handleMoveSteps);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/toggle-enable", HTTP_POST, handleToggleEnable);
  server.on("/api/reset-zero", HTTP_POST, handleResetZero);
  server.on("/api/clear-fault", HTTP_POST, handleClearFault);
  server.onNotFound([]() { sendError(404, "Not found."); });
  server.begin();
  Serial.println("Open-loop HTTP controller ready.");
}

void loop() {
  server.handleClient();
  controlLoop();
}
