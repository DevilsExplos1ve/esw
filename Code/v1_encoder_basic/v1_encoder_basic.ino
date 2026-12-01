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

// ---------------- MT6835 magnetic encoder ----------------
// Shares the VSPI bus with the TMC5160 (SCK 18 / MISO 19 / MOSI 23) but has its
// own chip-select. The TMC driver uses the TMCStepper software-SPI path, so the
// hardware SPI peripheral is free for the encoder. CSN is deasserted on the TMC
// while we read the encoder and vice-versa, so there is never bus contention.
constexpr uint8_t ENC_CS_PIN = 22;
constexpr uint32_t ENC_SPI_HZ = 1000000;          // SPI mode 3, 1 MHz (per MT6835 test)
constexpr uint32_t ENC_COUNTS_PER_REV = 1UL << 21;  // 21-bit absolute, 2097152 counts
constexpr uint8_t MT6835_OP_ANGLE = 0x0A;
constexpr uint8_t MT6835_REG_ANGLE1 = 0x03;

SPISettings encSpiSettings(ENC_SPI_HZ, MSBFIRST, SPI_MODE3);

// Flag bits sent to the dashboard: F={OVER:1, WEAK:2, UV:4, CRC:8, NOSIG:16}.
enum : uint8_t {
  FLG_OVER = 1,
  FLG_WEAK = 2,
  FLG_UV = 4,
  FLG_CRC = 8,
  FLG_NOSIG = 16,
};

// Live stream ring buffer. At the default 1 kHz sample rate this holds ~0.6 s;
// the dashboard polls ~4 Hz (~250 samples/poll), well inside the buffer.
constexpr size_t STREAM_CAP = 600;
constexpr uint32_t MAX_STREAM_RETURN = 300;  // cap samples returned per poll
constexpr uint32_t ENC_INTERVAL_US = 1000;   // 1 kHz stream sampling

struct EncSample {
  uint32_t tUs;
  uint32_t raw;
  int32_t step;
  uint8_t flags;
};

struct EncStats {
  uint32_t reads;
  uint32_t crcErrors;
  uint32_t weakField;
  uint32_t noSignal;
  uint32_t overspeed;
  uint32_t underVoltage;
};

// One decoded MT6835 reading. Declared here (before any function) so the Arduino
// IDE's auto-generated prototypes for functions that use it compile.
struct EncRead {
  uint32_t raw;
  uint8_t status;
  bool crcOk;
  bool noSignal;
};

EncSample encRing[STREAM_CAP];
uint32_t encSeqNext = 0;       // monotonic sequence counter; also the stream cursor
uint32_t encLastSampleUs = 0;
EncStats encStats = {0, 0, 0, 0, 0, 0};
uint32_t encZeroRaw = 0;       // reference raw count for the dashboard's angle origin
bool encReversed = false;      // flip sign of measured rotation if wiring is reversed
bool encResetFlag = true;      // tells the dashboard to clear its history (boot / re-zero)

// High-speed capture buffers (kept static to avoid heap fragmentation).
constexpr uint16_t MAX_CAPTURE = 2000;
uint32_t capRaw[MAX_CAPTURE];
uint32_t capT[MAX_CAPTURE];
uint8_t capFlags[MAX_CAPTURE];

TMC5160Stepper driver(CS_PIN, R_SENSE, MOSI_PIN, MISO_PIN, SCK_PIN);
WebServer server(80);

// This is an open-loop estimate only. Missed steps are not detected, and the
// estimate resets to zero at boot because there is no homing sensor.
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

// ---------------- MT6835 encoder reads ----------------
// SPI transaction and CRC routines adapted from the standalone MT6835 test
// (SimpleFOC Arduino-FOC-drivers, MIT license). The EncRead struct is declared
// near the top of the file with the other encoder structs.
uint8_t crc8Update(uint8_t crc, uint8_t value) {
  crc ^= value;
  for (uint8_t bit = 0; bit < 8; ++bit) {
    crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                       : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

uint8_t calculateAngleCrc(uint32_t rawAngle, uint8_t status) {
  uint8_t crc = 0;
  crc = crc8Update(crc, static_cast<uint8_t>(rawAngle >> 13));
  crc = crc8Update(crc, static_cast<uint8_t>(rawAngle >> 5));
  crc = crc8Update(crc, static_cast<uint8_t>((rawAngle << 3) | (status & 0x07)));
  return crc;
}

EncRead readEncoder() {
  // MT6835 angle operation is a 48-bit transaction: command, address,
  // dummy byte, then 21 angle bits + 3 status bits + CRC.
  uint8_t frame[6] = {
      static_cast<uint8_t>(MT6835_OP_ANGLE << 4), MT6835_REG_ANGLE1,
      0, 0, 0, 0};

  SPI.beginTransaction(encSpiSettings);
  digitalWrite(ENC_CS_PIN, LOW);
  SPI.transfer(frame, sizeof(frame));
  digitalWrite(ENC_CS_PIN, HIGH);
  SPI.endTransaction();

  EncRead sample;
  sample.raw = (static_cast<uint32_t>(frame[2]) << 13) |
               (static_cast<uint32_t>(frame[3]) << 5) |
               (static_cast<uint32_t>(frame[4]) >> 3);
  sample.status = frame[4] & 0x07;
  const uint8_t calc = calculateAngleCrc(sample.raw, sample.status);
  sample.crcOk = frame[5] == calc;

  // A stuck MISO line (all bytes 0x00 or all 0xFF) means the encoder is not
  // responding: bad CSN/MISO wiring or no power. The dashboard shows this as
  // "NO DATA / check CSN, MISO and power wires".
  const uint8_t orAll = frame[2] | frame[3] | frame[4] | frame[5];
  const uint8_t andAll = frame[2] & frame[3] & frame[4] & frame[5];
  sample.noSignal = (orAll == 0x00) || (andAll == 0xFF);
  return sample;
}

uint8_t encFlagsFor(const EncRead &r) {
  uint8_t fl = 0;
  if (r.noSignal) {
    fl |= FLG_NOSIG;
    return fl;  // other status bits are meaningless with no signal
  }
  if (r.status & 0x01) fl |= FLG_OVER;
  if (r.status & 0x02) fl |= FLG_WEAK;
  if (r.status & 0x04) fl |= FLG_UV;
  if (!r.crcOk) fl |= FLG_CRC;
  return fl;
}

void encCountStats(uint8_t fl) {
  encStats.reads++;
  if (fl & FLG_NOSIG) encStats.noSignal++;
  if (fl & FLG_CRC) encStats.crcErrors++;
  if (fl & FLG_WEAK) encStats.weakField++;
  if (fl & FLG_OVER) encStats.overspeed++;
  if (fl & FLG_UV) encStats.underVoltage++;
}

// Samples the encoder into the ring buffer at ENC_INTERVAL_US. Called every loop.
void encoderTick() {
  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - encLastSampleUs) < ENC_INTERVAL_US) return;
  encLastSampleUs = now;

  const EncRead r = readEncoder();
  const uint8_t fl = encFlagsFor(r);
  encCountStats(fl);

  EncSample &s = encRing[encSeqNext % STREAM_CAP];
  s.tUs = now;
  s.raw = r.raw;
  s.step = static_cast<int32_t>(currentStep);
  s.flags = fl;
  encSeqNext++;
}

void writeStats(JsonObject stats) {
  stats["reads"] = encStats.reads;
  stats["crcErrors"] = encStats.crcErrors;
  stats["weakField"] = encStats.weakField;
  stats["noSignal"] = encStats.noSignal;
  stats["overspeed"] = encStats.overspeed;
  stats["underVoltage"] = encStats.underVoltage;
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

  // Encoder sub-object drives the live needle and encoder tiles on the main tab.
  // Without this the dashboard's renderEncoder() sees no data and shows "--";
  // the Encoder Lab tab works regardless because it polls /api/encoder/stream.
  // Shaft angle is measured the same way the Lab does (raw relative to the zero
  // reference, with the reversal flag), so the two tabs agree.
  JsonObject enc = doc["encoder"].to<JsonObject>();
  const EncRead r = readEncoder();
  int32_t rel = static_cast<int32_t>(r.raw) - static_cast<int32_t>(encZeroRaw);
  if (encReversed) rel = -rel;
  const int32_t counts = static_cast<int32_t>(ENC_COUNTS_PER_REV);
  rel = ((rel % counts) + counts) % counts;
  const double encAngle = rel * 360.0 / ENC_COUNTS_PER_REV;
  enc["connected"] = !r.noSignal;
  enc["angle"] = encAngle;
  enc["diff"] = shortestErrorDegrees(actual, encAngle);  // estimate - encoder, deg
  enc["crcOk"] = r.crcOk;
  enc["weakField"] = (r.status & 0x02) != 0;
  enc["underVoltage"] = (r.status & 0x04) != 0;
  enc["overspeed"] = (r.status & 0x01) != 0;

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
  // Re-anchor the encoder angle origin and tell the dashboard to restart history.
  encZeroRaw = readEncoder().raw;
  encResetFlag = true;
  sendStatus();
}

void handleClearFault() {
  faulted = false;
  moving = false;
  targetStep = currentStep;
  sendStatus();
}

// GET /api/encoder/stream?since=<cursor>
// Returns the samples captured since the cursor plus the current metadata/stats.
void handleEncoderStream() {
  const bool hasSince = server.hasArg("since");
  const uint32_t since =
      hasSince ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
  const uint32_t oldest = encSeqNext > STREAM_CAP ? encSeqNext - STREAM_CAP : 0;

  // No cursor (first poll / tab switch) => tell the dashboard to clear history.
  bool reset = !hasSince || encResetFlag;
  bool dropped = false;
  uint32_t start = reset ? oldest : since;
  if (start < oldest) {  // cursor fell behind the buffer: some samples were lost
    start = oldest;
    dropped = true;
  }
  if (start > encSeqNext) start = encSeqNext;  // cursor from a previous boot
  if (encSeqNext - start > MAX_STREAM_RETURN) {
    start = encSeqNext - MAX_STREAM_RETURN;
    dropped = true;
  }

  JsonDocument doc;
  doc["next"] = encSeqNext;
  doc["zeroRaw"] = encZeroRaw;
  doc["reversed"] = encReversed;
  doc["stepsPerRev"] = static_cast<long>(STEPS_PER_REV);
  doc["spiHz"] = ENC_SPI_HZ;
  doc["intervalUs"] = ENC_INTERVAL_US;
  if (reset) doc["reset"] = true;
  if (dropped) doc["dropped"] = true;
  writeStats(doc["stats"].to<JsonObject>());

  JsonArray raw = doc["raw"].to<JsonArray>();
  JsonArray t = doc["t"].to<JsonArray>();
  JsonArray step = doc["step"].to<JsonArray>();
  JsonArray flags = doc["flags"].to<JsonArray>();
  for (uint32_t seq = start; seq < encSeqNext; seq++) {
    const EncSample &s = encRing[seq % STREAM_CAP];
    raw.add(s.raw);
    t.add(s.tUs);
    step.add(s.step);
    flags.add(s.flags);
  }

  encResetFlag = false;
  String json;
  serializeJson(doc, json);
  server.send(200, "application/json", json);
}

// POST /api/encoder/capture {count, intervalUs}
// Blocking high-speed burst: samples the encoder as fast/evenly as requested.
void handleEncoderCapture() {
  JsonDocument body;
  const DeserializationError parseError = deserializeJson(body, server.arg("plain"));
  if (parseError || !body["count"].is<int>() || !body["intervalUs"].is<int>()) {
    sendError(400, "count and intervalUs are required.");
    return;
  }
  const long count = body["count"].as<long>();
  const long intervalUs = body["intervalUs"].as<long>();
  if (count < 1 || count > MAX_CAPTURE) {
    sendError(400, "count must be between 1 and 2000.");
    return;
  }
  if (intervalUs < 20 || intervalUs > 1000000) {
    sendError(400, "intervalUs must be between 20 and 1000000.");
    return;
  }
  if (static_cast<int64_t>(count) * intervalUs > 3000000) {
    sendError(400, "Capture would exceed 3 seconds.");
    return;
  }

  const int64_t stepStart = currentStep;
  const uint32_t t0 = micros();
  for (long i = 0; i < count; i++) {
    const uint32_t due = t0 + static_cast<uint32_t>(i * intervalUs);
    while (static_cast<int32_t>(micros() - due) < 0) {
      // busy-wait to the next evenly spaced sample instant
    }
    const EncRead r = readEncoder();
    const uint8_t fl = encFlagsFor(r);
    encCountStats(fl);
    capRaw[i] = r.raw;
    capFlags[i] = fl;
    capT[i] = micros() - t0;  // microseconds since capture start
  }
  const int64_t stepEnd = currentStep;

  JsonDocument doc;
  doc["stepStart"] = static_cast<long>(stepStart);
  doc["stepEnd"] = static_cast<long>(stepEnd);
  JsonArray raw = doc["raw"].to<JsonArray>();
  JsonArray t = doc["t"].to<JsonArray>();
  JsonArray flags = doc["flags"].to<JsonArray>();
  for (long i = 0; i < count; i++) {
    raw.add(capRaw[i]);
    t.add(capT[i]);
    flags.add(capFlags[i]);
  }
  String json;
  serializeJson(doc, json);
  server.send(200, "application/json", json);
}

// POST /api/encoder/reset-stats
void handleEncoderResetStats() {
  encStats = {0, 0, 0, 0, 0, 0};
  JsonDocument doc;
  writeStats(doc["stats"].to<JsonObject>());
  String json;
  serializeJson(doc, json);
  server.send(200, "application/json", json);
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

// Boot-time MT6835 SPI self-test, mirroring the TMC5160 test_connection() check.
// Does several reads and reports whether the encoder is talking over SPI, whether
// the CRC validates, and whether the magnetic field is usable.
void testEncoder() {
  // --- TEMPORARY DIAGNOSTIC: dump the raw 6-byte SPI frame once. ---
  // 0xFF bytes => MISO idle-high (pull-up, chip not responding): suspect power,
  // CSN/GPIO22, or a broken encoder branch. 0x00 bytes => MISO held low:
  // suspect unpowered encoder or MISO shorted to GND. Remove once diagnosed.
  {
    uint8_t dbg[6] = {static_cast<uint8_t>(MT6835_OP_ANGLE << 4),
                      MT6835_REG_ANGLE1, 0, 0, 0, 0};
    SPI.beginTransaction(encSpiSettings);
    digitalWrite(ENC_CS_PIN, LOW);
    SPI.transfer(dbg, sizeof(dbg));
    digitalWrite(ENC_CS_PIN, HIGH);
    SPI.endTransaction();
    Serial.print("MT6835 raw frame:");
    for (uint8_t b : dbg) {
      Serial.print(' ');
      if (b < 0x10) Serial.print('0');
      Serial.print(b, HEX);
    }
    Serial.println();
  }

  constexpr int kReads = 8;
  int good = 0, noSignal = 0, crcBad = 0;
  EncRead last = {0, 0, false, true};
  for (int i = 0; i < kReads; i++) {
    last = readEncoder();
    if (last.noSignal) noSignal++;
    else if (!last.crcOk) crcBad++;
    else good++;
    delay(2);
  }

  Serial.print("MT6835 SPI test: ");
  if (noSignal == kReads) {
    // MISO stuck high or low every read: the encoder never drove the bus.
    Serial.println("FAILED (no signal - check CSN/GPIO22, MISO/GPIO19, 3V3 and GND)");
  } else if (good == 0) {
    // It responds, but no CRC ever matched: clocking/data-line/mode problem.
    Serial.println("FAILED (responding but all CRC bad - check SCK/MOSI wiring and SPI mode 3)");
  } else {
    Serial.print("OK (");
    Serial.print(good);
    Serial.print('/');
    Serial.print(kReads);
    Serial.print(" good, raw=");
    Serial.print(last.raw);
    Serial.print(", angle=");
    Serial.print(360.0 * last.raw / ENC_COUNTS_PER_REV, 2);
    Serial.print(" deg");
    if (last.status & 0x02) Serial.print(", WEAK FIELD - check magnet");
    if (last.status & 0x04) Serial.print(", UNDERVOLTAGE");
    if (last.status & 0x01) Serial.print(", OVERSPEED");
    Serial.println(")");
  }
}

void setupEncoder() {
  // Re-assert the hardware SPI peripheral on the shared bus. The TMC driver uses
  // the TMCStepper software-SPI path and reconfigures these pins as GPIO during
  // driver.begin(); the TMC is never accessed over SPI again, so hardware SPI can
  // safely own SCK/MISO/MOSI for the encoder for the rest of runtime.
  // SPI.end() first: ESP32's SPI.begin() is a no-op if the bus was already begun
  // (it was, in setupDriver()), so without this the pins are never re-attached to
  // the SPI peripheral and the encoder reads nothing ("no signal").
  SPI.end();
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, ENC_CS_PIN);
  pinMode(ENC_CS_PIN, OUTPUT);
  digitalWrite(ENC_CS_PIN, HIGH);  // deselect
  delay(10);
  testEncoder();                   // print an OK/FAILED verdict like the TMC5160 test
  encZeroRaw = readEncoder().raw;  // anchor the dashboard's angle origin at boot
  encResetFlag = true;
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
  setupEncoder();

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
  server.on("/api/encoder/stream", HTTP_GET, handleEncoderStream);
  server.on("/api/encoder/capture", HTTP_POST, handleEncoderCapture);
  server.on("/api/encoder/reset-stats", HTTP_POST, handleEncoderResetStats);
  server.onNotFound([]() { sendError(404, "Not found."); });
  server.begin();
  Serial.println("Closed-loop-capable HTTP controller ready (open-loop motion + MT6835 encoder).");
}

void loop() {
  server.handleClient();
  controlLoop();
  encoderTick();
}
