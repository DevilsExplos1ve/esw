#include "pid_math.h"
#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <SPI.h>
#include <TMCStepper.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_timer.h>
#include <math.h>

#ifndef WIFI_SSID
#define WIFI_SSID "Hellosir"
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "seca508!"
#endif

constexpr uint8_t STEP_PIN = 2, DIR_PIN = 15, ENABLE_PIN = 4, CS_PIN = 5;
constexpr uint8_t MOSI_PIN = 23, MISO_PIN = 19, SCK_PIN = 18,
                  ENCODER_CS_PIN = 32;
constexpr float R_SENSE = 0.075f;
constexpr uint16_t MOTOR_CURRENT_MA = 800, MICROSTEPS = 16;
constexpr bool ENABLE_ACTIVE_LOW = true;
constexpr int8_t CLOCKWISE_LEVEL = HIGH;
constexpr int8_t ENCODER_DIRECTION = 1; // Match the sensor orientation to CW.
constexpr double DEGREES_PER_STEP = 360.0 / (200 * MICROSTEPS);
constexpr double MAX_SPEED = 400.0, MAX_ACCEL = 800.0, TOLERANCE = 0.5;
constexpr uint32_t CONTROL_US = 10000, SETTLE_MS = 500;
constexpr uint32_t STEP_TIMER_US = 100, FEEDBACK_TIMEOUT_US = 50000;
constexpr uint32_t MOVE_TIMEOUT_MS = 120000;
constexpr int64_t MAX_MOVE_STEPS = 20000;
constexpr uint32_t ENCODER_COUNTS = 1UL << 21;

TMC5160Stepper driver(CS_PIN, R_SENSE, MOSI_PIN, MISO_PIN, SCK_PIN);
WebServer server(80);
SPISettings encoderSpi(1000000, MSBFIRST, SPI_MODE3);
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
bool driverReady = false, runtimeReady = false;
esp_timer_handle_t stepTimer = nullptr;
struct PulseState {
  bool high = false;
  int direction = 0;
  uint32_t lastRise = 0, directionAt = 0, highAt = 0, lowAt = 0;
} pulse;

struct Controller : PidTerms {
  double target = 0, measured = 0, previousRaw = 0, zero = 0;
  int64_t commandedSteps = 0;
  bool sensor = false, enabled = false, fault = false, settled = false,
       derivativeReset = false;
  uint32_t settledSince = 0, sampleAt = 0, sampleAtUs = 0;
  uint32_t moveStartedAt = 0, moveId = 0, outOfToleranceSince = 0;
  double moveStart = 0;
  const char *faultReason = "";
} control;

double wrap(double x) {
  x = fmod(x, 360.0);
  return x < 0 ? x + 360.0 : x;
}
double shortest(double x) {
  x = fmod(x + 180.0, 360.0);
  if (x < 0)
    x += 360.0;
  return x - 180.0;
}
void driveEnable(bool on) {
  digitalWrite(ENABLE_PIN, on ? (ENABLE_ACTIVE_LOW ? LOW : HIGH)
                              : (ENABLE_ACTIVE_LOW ? HIGH : LOW));
}

uint8_t crcUpdate(uint8_t crc, uint8_t value) {
  crc ^= value;
  for (uint8_t bit = 0; bit < 8; ++bit)
    crc = (crc & 0x80) ? uint8_t((crc << 1) ^ 0x07) : uint8_t(crc << 1);
  return crc;
}
// MT6835 reader recovered from the historical standalone sketch; see NOTICE.md.
bool readAngle(double &angle) {
  uint8_t frame[6] = {0xA0, 0x03, 0, 0, 0, 0};
  SPI.beginTransaction(encoderSpi);
  digitalWrite(ENCODER_CS_PIN, LOW);
  SPI.transfer(frame, sizeof(frame));
  digitalWrite(ENCODER_CS_PIN, HIGH);
  SPI.endTransaction();
  const uint32_t raw = (uint32_t(frame[2]) << 13) | (uint32_t(frame[3]) << 5) |
                       (uint32_t(frame[4]) >> 3);
  const uint8_t status = frame[4] & 7;
  uint8_t crc = crcUpdate(0, raw >> 13);
  crc = crcUpdate(crc, raw >> 5);
  crc = crcUpdate(crc, (raw << 3) | status);
  if (status || crc != frame[5])
    return false;
  angle = wrap(ENCODER_DIRECTION * 360.0 * raw / ENCODER_COUNTS);
  return true;
}
void resetPid() {
  control.integral = control.derivative = control.p = control.i = control.d =
      control.output = 0;
  control.settled = false;
  control.settledSince = 0;
}
void stopDrive() {
  control.enabled = false;
  resetPid();
  control.speed = 0;
  driveEnable(false);
  digitalWrite(STEP_PIN, LOW);
  pulse.high = false;
  pulse.direction = 0;
}
void trip(const char *reason) {
  control.fault = true;
  control.faultReason = reason;
  stopDrive();
}
// High-resolution ESP32 timer: no waits, SPI, HTTP or heap work here.
// Rising edges are spaced by the commanded frequency; late callbacks never
// replay missed pulses. DIR setup and STEP high/low times are at least 100 us.
void stepTick(void *) {
  portENTER_CRITICAL(&stateMux);
  const uint32_t now = micros();
  if (control.enabled &&
      uint32_t(now - control.sampleAtUs) > FEEDBACK_TIMEOUT_US)
    trip("feedback deadline missed");
  if (!control.enabled || control.fault) {
    digitalWrite(STEP_PIN, LOW);
    pulse.high = false;
    pulse.direction = 0;
    pulse.lastRise = now;
  } else if (pulse.high) {
    if (uint32_t(now - pulse.highAt) >= STEP_TIMER_US) {
      digitalWrite(STEP_PIN, LOW);
      pulse.high = false;
      pulse.lowAt = now;
    }
  } else if (fabs(control.speed) >= 0.01) {
    const int direction = control.speed > 0 ? 1 : -1;
    if (direction != pulse.direction) {
      digitalWrite(DIR_PIN,
                   (direction > 0) == (CLOCKWISE_LEVEL == HIGH) ? HIGH : LOW);
      pulse.direction = direction;
      pulse.directionAt = now;
      pulse.lastRise = now;
    } else {
      const uint32_t interval = uint32_t(1000000.0 / fabs(control.speed));
      if (uint32_t(now - pulse.lastRise) >= interval &&
          uint32_t(now - pulse.directionAt) >= STEP_TIMER_US &&
          uint32_t(now - pulse.lowAt) >= STEP_TIMER_US) {
        digitalWrite(STEP_PIN, HIGH);
        pulse.high = true;
        pulse.highAt = pulse.lastRise = now;
        control.commandedSteps += direction;
      }
    }
  } else {
    pulse.lastRise = now;
  }
  portEXIT_CRITICAL(&stateMux);
}
// Independent task samples feedback and computes PID with measured dt.
void motorTask(void *) {
  uint32_t lastControl = micros();
  double previousMeasured = 0;
  bool havePrevious = false;
  for (;;) {
    const uint32_t now = micros();
    if (uint32_t(now - lastControl) >= CONTROL_US) {
      const double dt = double(uint32_t(now - lastControl)) / 1000000.0;
      lastControl = now;
      double angle;
      const bool valid = readAngle(angle);
      portENTER_CRITICAL(&stateMux);
      if (!valid || dt > 0.05) {
        trip(valid ? "control timing" : "encoder CRC or status");
        control.sensor = false;
        havePrevious = false;
      } else {
        if (!control.sensor) {
          control.previousRaw = angle;
          control.measured = angle - control.zero;
          control.sensor = true;
          havePrevious = false;
        } else {
          const double change = shortest(angle - control.previousRaw);
          if (fabs(change) > 30.0)
            trip("encoder jump");
          else
            control.measured += change;
          control.previousRaw = angle;
        }
        control.sampleAt = millis();
        control.sampleAtUs = micros();
        if (control.derivativeReset) {
          havePrevious = false;
          control.derivativeReset = false;
        }
        const double error = control.target - control.measured;
        if (fabs(error) <= TOLERANCE)
          control.outOfToleranceSince = 0;
        else if (!control.outOfToleranceSince)
          control.outOfToleranceSince = millis();
        if (control.enabled && control.outOfToleranceSince &&
            millis() - control.outOfToleranceSince > MOVE_TIMEOUT_MS)
          trip("position timeout");
        if (control.enabled && !control.fault) {
          const double rate =
              havePrevious ? (control.measured - previousMeasured) / dt : 0;
          computePid(control, error, rate, dt, MAX_SPEED, MAX_ACCEL, TOLERANCE);
          if (fabs(error) <= TOLERANCE && fabs(control.speed) < 1) {
            if (!control.settledSince)
              control.settledSince = millis();
            control.settled = millis() - control.settledSince >= SETTLE_MS;
          } else {
            control.settledSince = 0;
            control.settled = false;
          }
        }
        previousMeasured = control.measured;
        havePrevious = true;
      }
      portEXIT_CRITICAL(&stateMux);
    }
    vTaskDelay(1);
  }
}
String statusJson() {
  JsonDocument doc;
  portENTER_CRITICAL(&stateMux);
  const Controller snapshot = control;
  portEXIT_CRITICAL(&stateMux);
  doc["target"] = wrap(snapshot.target);
  doc["targetContinuous"] = snapshot.target;
  if (snapshot.sensor)
    doc["actualContinuous"] = snapshot.measured;
  else
    doc["actualContinuous"] = nullptr;
  if (snapshot.sensor) {
    doc["actual"] = wrap(snapshot.measured);
    doc["error"] = snapshot.target - snapshot.measured;
  } else {
    doc["actual"] = nullptr;
    doc["error"] = nullptr;
  }
  doc["expected"] = wrap(snapshot.commandedSteps * DEGREES_PER_STEP);
  doc["enabled"] = snapshot.enabled;
  doc["moving"] = fabs(snapshot.speed) >= 0.01;
  doc["fault"] = snapshot.fault;
  doc["faultReason"] = snapshot.faultReason;
  doc["sensorValid"] = snapshot.sensor;
  doc["mode"] = "closed-loop-pid";
  doc["state"] = snapshot.fault      ? "fault"
                 : !snapshot.enabled ? "disabled"
                 : snapshot.settled  ? "settled"
                                     : "settling";
  doc["kp"] = snapshot.kp;
  doc["ki"] = snapshot.ki;
  doc["kd"] = snapshot.kd;
  doc["p"] = snapshot.p;
  doc["i"] = snapshot.i;
  doc["d"] = snapshot.d;
  doc["output"] = snapshot.output;
  doc["speed"] = snapshot.speed;
  doc["sampleAtMs"] = snapshot.sampleAt;
  doc["moveId"] = snapshot.moveId;
  doc["moveStart"] = snapshot.moveStart;
  doc["moveStartedAtMs"] = snapshot.moveStartedAt;
  doc["maxSpeed"] = MAX_SPEED;
  doc["maxAcceleration"] = MAX_ACCEL;
  doc["positionTolerance"] = TOLERANCE;
  doc["controlPeriodMs"] = CONTROL_US / 1000;
  String json;
  serializeJson(doc, json);
  return json;
}
void sendStatus() { server.send(200, "application/json", statusJson()); }
void sendError(int code, const char *message) {
  JsonDocument doc;
  doc["error"] = message;
  String json;
  serializeJson(doc, json);
  server.send(code, "application/json", json);
}
void handleRoot() {
  File page = LittleFS.open("/index.html", "r");
  if (!page) {
    server.send(503, "text/plain",
                "Dashboard missing. Upload the LittleFS image.");
    return;
  }
  server.streamFile(page, "text/html; charset=utf-8");
  page.close();
}
bool parseBody(JsonDocument &body) {
  return !deserializeJson(body, server.arg("plain"));
}
bool numeric(JsonVariantConst value) {
  return value.is<double>() || value.is<int64_t>() || value.is<uint64_t>();
}
void beginMove() {
  resetPid();
  control.moveStart = control.measured;
  control.moveStartedAt = millis();
  control.outOfToleranceSince = millis();
  ++control.moveId;
}
void handleMove() {
  JsonDocument body;
  if (!parseBody(body) || !numeric(body["target"])) {
    sendError(400, "A numeric target angle is required.");
    return;
  }
  const double target = body["target"].as<double>();
  if (!isfinite(target) || target < 0 || target > 360) {
    sendError(400, "Target angle must be between 0 and 360 degrees.");
    return;
  }
  portENTER_CRITICAL(&stateMux);
  const bool ready = control.sensor && !control.fault && control.enabled;
  if (ready) {
    control.target =
        control.measured + shortest(target - wrap(control.measured));
    beginMove();
  }
  portEXIT_CRITICAL(&stateMux);
  if (!ready)
    sendError(409, "Enable the drive and check encoder/fault state first.");
  else
    sendStatus();
}
void handleMoveSteps() {
  JsonDocument body;
  if (!parseBody(body) || !body["steps"].is<int64_t>()) {
    sendError(400, "A signed integer step count is required.");
    return;
  }
  const int64_t steps = body["steps"].as<int64_t>();
  if (!steps || steps < -MAX_MOVE_STEPS || steps > MAX_MOVE_STEPS) {
    sendError(400, "Step count exceeds the safe move limit or is zero.");
    return;
  }
  portENTER_CRITICAL(&stateMux);
  const bool ready = control.sensor && !control.fault && control.enabled;
  if (ready) {
    control.target = control.measured + steps * DEGREES_PER_STEP;
    beginMove();
  }
  portEXIT_CRITICAL(&stateMux);
  if (!ready)
    sendError(409, "Enable the drive and check encoder/fault state first.");
  else
    sendStatus();
}
void handleStop() {
  portENTER_CRITICAL(&stateMux);
  stopDrive();
  control.target = control.measured;
  portEXIT_CRITICAL(&stateMux);
  sendStatus();
}
void handleToggleEnable() {
  portENTER_CRITICAL(&stateMux);
  const bool ready =
      control.sensor && !control.fault && runtimeReady &&
      uint32_t(micros() - control.sampleAtUs) <= FEEDBACK_TIMEOUT_US;
  if (control.enabled) {
    stopDrive();
    control.target = control.measured;
  } else if (ready) {
    resetPid();
    control.target = control.measured;
    control.moveStartedAt = millis();
    control.enabled = true;
    driveEnable(true);
  }
  portEXIT_CRITICAL(&stateMux);
  if (!ready)
    sendError(409, "Encoder unavailable or fault active.");
  else
    sendStatus();
}
// Idempotent enable for the new dashboard; legacy toggle remains available.
void handleEnable() {
  JsonDocument body;
  if (!parseBody(body) || !body["enabled"].is<bool>()) {
    sendError(400, "A boolean enabled field is required.");
    return;
  }
  const bool requested = body["enabled"].as<bool>();
  portENTER_CRITICAL(&stateMux);
  const bool ready =
      !requested ||
      (runtimeReady && control.sensor && !control.fault &&
       uint32_t(micros() - control.sampleAtUs) <= FEEDBACK_TIMEOUT_US);
  if (ready && !requested)
    stopDrive();
  else if (ready && !control.enabled) {
    resetPid();
    control.target = control.measured;
    control.moveStartedAt = millis();
    control.enabled = true;
    driveEnable(true);
  }
  portEXIT_CRITICAL(&stateMux);
  if (!ready)
    sendError(409, "Controller needs valid feedback and no active fault.");
  else
    sendStatus();
}
void handleResetZero() {
  portENTER_CRITICAL(&stateMux);
  const bool ready = control.sensor && !control.enabled;
  if (ready) {
    control.zero += control.measured;
    control.measured = 0;
    control.target = 0;
    control.commandedSteps = 0;
    resetPid();
    control.derivativeReset = true;
  }
  portEXIT_CRITICAL(&stateMux);
  if (!ready)
    sendError(409, "Disable the drive and check encoder before zeroing.");
  else
    sendStatus();
}
void handleClearFault() {
  portENTER_CRITICAL(&stateMux);
  const bool ready = control.sensor && driverReady && runtimeReady;
  if (ready) {
    control.fault = false;
    control.faultReason = "";
    control.target = control.measured;
    resetPid();
  }
  portEXIT_CRITICAL(&stateMux);
  if (!ready)
    sendError(409, "Encoder signal must recover before clearing fault.");
  else
    sendStatus();
}
void handlePid() {
  JsonDocument body;
  if (!parseBody(body) || !numeric(body["kp"]) || !numeric(body["ki"]) ||
      !numeric(body["kd"])) {
    sendError(400, "Numeric kp, ki, kd are required.");
    return;
  }
  const double kp = body["kp"].as<double>();
  const double ki = body["ki"].as<double>();
  const double kd = body["kd"].as<double>();
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || kp < 0 || ki < 0 ||
      kd < 0 || kp > 1000 || ki > 1000 || kd > 1000) {
    sendError(400, "Gains must be finite values from 0 to 1000.");
    return;
  }
  portENTER_CRITICAL(&stateMux);
  control.kp = kp;
  control.ki = ki;
  control.kd = kd;
  resetPid();
  portEXIT_CRITICAL(&stateMux);
  sendStatus();
}
void handleResetIntegral() {
  portENTER_CRITICAL(&stateMux);
  control.integral = control.i = 0;
  portEXIT_CRITICAL(&stateMux);
  sendStatus();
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
  driveEnable(false);
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  pinMode(ENCODER_CS_PIN, OUTPUT);
  digitalWrite(ENCODER_CS_PIN, HIGH);
  driver.begin();
  driver.toff(4);
  driver.blank_time(24);
  driver.en_pwm_mode(0);
  driver.pwm_autoscale(1);
  driver.rms_current(MOTOR_CURRENT_MA);
  driver.microsteps(MICROSTEPS);
  driver.intpol(true);
  const uint8_t result = driver.test_connection();
  driverReady = result == 0;
  Serial.print("TMC5160 SPI test: ");
  Serial.println(result == 0 ? "OK"
                             : "FAILED (check SPI wires and motor power)");
  if (result != 0) {
    control.fault = true;
    control.faultReason = "driver SPI";
  }
  double firstAngle;
  if (readAngle(firstAngle)) {
    control.sensor = true;
    control.measured = control.previousRaw = firstAngle;
    control.sampleAt = millis();
  } else {
    control.fault = true;
    control.faultReason = "encoder CRC or status";
  }
  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = stepTick;
  timerArgs.name = "step-pulse";
  if (esp_timer_create(&timerArgs, &stepTimer) != ESP_OK ||
      esp_timer_start_periodic(stepTimer, STEP_TIMER_US) != ESP_OK) {
    trip("step timer startup");
  } else if (xTaskCreatePinnedToCore(motorTask, "motor", 4096, nullptr, 3,
                                     nullptr, 1) != pdPASS) {
    trip("motor task startup");
  } else {
    runtimeReady = true;
  }
  if (!LittleFS.begin(false))
    Serial.println("LittleFS mount failed; upload the filesystem image.");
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
  server.on("/api/enable", HTTP_POST, handleEnable);
  server.on("/api/pid", HTTP_POST, handlePid);
  server.on("/api/reset-integral", HTTP_POST, handleResetIntegral);
  server.onNotFound([]() { sendError(404, "Not found."); });
  server.begin();
  Serial.println("Closed-loop PID HTTP controller ready.");
}
void loop() { server.handleClient(); }