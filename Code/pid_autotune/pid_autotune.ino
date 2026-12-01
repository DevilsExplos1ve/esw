#include "pid_math.h"
#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <SPI.h>
#include <TMCStepper.h>
#include <WebServer.h>
#include <WiFi.h>
#include <math.h>

// Closed-loop PID stepper controller.
// Built on the v1_encoder_basic base: the TMC5160 STEP/DIR drive and the whole
// MT6835 encoder stack (reads, CRC, flag decoding, live stream, high-speed
// capture, health stats, the Encoder Lab dashboard) are kept as-is. On top of
// that the encoder angle now closes a position loop: a PID computes a commanded
// step rate that drives the measured shaft angle to the target.
//
// pid_autotune: copy of ../closedloop plus automated PID fine-tuning. The tuner
// lives in tuner.ino (P -> PI -> PID -> final -> validation, Fine Tune button
// on the dashboard). It is ticked from loop() after controlTick().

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
constexpr uint32_t STEP_PULSE_US = 3; // STEP high time; the low time is the gap to the next step
constexpr uint32_t MOVE_TIMEOUT_MS = 30000;
constexpr int64_t MAX_MOVE_STEPS = 20000;

constexpr int64_t STEPS_PER_REV =
    static_cast<int64_t>(MOTOR_FULL_STEPS_PER_REV) * MICROSTEPS;
constexpr double DEGREES_PER_STEP = 360.0 / STEPS_PER_REV;

// ---------------- Closed-loop PID tuning ----------------
// Velocity-form position loop. See pid_math.h for the units of the gains.
// If the motor runs *away* from the target instead of toward it, the encoder
// counts the opposite way to the motor: flip ENCODER_DIRECTION to -1.
constexpr int8_t ENCODER_DIRECTION = 1;
constexpr double MAX_SPEED = 1200.0;   // microsteps/s  (~135 deg/s, ~22 RPM)
constexpr double MAX_ACCEL = 4000.0;   // microsteps/s^2
constexpr double TOLERANCE = 0.2;      // deg; inside this the shaft holds still
constexpr uint32_t CONTROL_US = 5000;  // 200 Hz PID update
constexpr uint32_t SETTLE_MS = 300;    // in tolerance this long => "settled"
constexpr uint32_t FEEDBACK_TIMEOUT_US = 60000;  // trip if feedback stalls
constexpr double ENC_JUMP_DEG = 45.0;  // a bigger one-sample jump is a glitch
constexpr double MIN_STEP_RATE = 0.5;  // below this |speed| the drive holds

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
// Kept in sync with the control loop's ENCODER_DIRECTION so the Encoder Lab
// stream and the closed-loop measurement always agree on which way is positive.
bool encReversed = (ENCODER_DIRECTION < 0);
bool encResetFlag = true;      // tells the dashboard to clear its history (boot / re-zero)
EncRead lastRead = {0, 0, false, true};  // most recent decoded read, for /api/status

// High-speed capture buffers (kept static to avoid heap fragmentation).
constexpr uint16_t MAX_CAPTURE = 2000;
uint32_t capRaw[MAX_CAPTURE];
uint32_t capT[MAX_CAPTURE];
uint8_t capFlags[MAX_CAPTURE];

TMC5160Stepper driver(CS_PIN, R_SENSE, MOSI_PIN, MISO_PIN, SCK_PIN);
// The stock WebServer serves one connection at a time and waits up to
// HTTP_MAX_DATA_WAIT (5000 ms) for a newly opened connection to send its
// request. Browsers often open a spare connection and leave it idle, which
// stalled every other request for 5 s and made the dashboard report
// "Controller unavailable: timed out". This drops a connection that has sent
// nothing within IDLE_CLIENT_DROP_MS; real requests arrive within a few ms.
constexpr uint32_t IDLE_CLIENT_DROP_MS = 500;
class DashboardServer : public WebServer {
 public:
  using WebServer::WebServer;
  void handleClient() override {
    if (_currentStatus == HC_WAIT_READ && !_currentClient.available() &&
        millis() - _statusChange > IDLE_CLIENT_DROP_MS) {
      _currentClient.stop();
      _currentClient = NetworkClient();
      _currentStatus = HC_NONE;
    }
    WebServer::handleClient();
  }
};
DashboardServer server(80);

// Open-loop expectation: steps the controller has *commanded*. Compared against
// the encoder on the dashboard so missed steps show up as the two lines
// diverging. Resets to zero at boot and on Zero Calibrate.
int64_t currentStep = 0;
uint32_t lastStepAtUs = 0;
int lastDir = 0;  // +1 / -1 direction currently asserted on DIR_PIN, 0 = none

// Closed-loop controller state. Inherits the PID gains/terms from PidTerms.
struct Controller : PidTerms {
  double target = 0;     // commanded shaft angle, continuous degrees
  double measured = 0;   // encoder shaft angle, continuous degrees (0 at boot)
  double prevAngle = 0;  // last wrapped encoder reading, for unwrapping
  double prevMeasured = 0;
  bool sensor = false;   // a valid encoder reading has been seen
  bool enabled = false;  // drive energized and the loop is running
  bool fault = false;
  bool settled = false;
  bool havePrev = false;         // prevMeasured is valid (for the derivative)
  uint32_t sampleAtUs = 0;       // micros() of the last good encoder read
  uint32_t settledSince = 0;     // millis() when we entered tolerance
  uint32_t moveStartedAt = 0;
  uint32_t outOfToleranceSince = 0;  // millis() the error left tolerance
  uint32_t moveId = 0;
  const char *faultReason = "";
} control;

uint32_t lastControlUs = 0;

// ---------------- Angle helpers ----------------
double normalizeDegrees(double angle) {
  angle = fmod(angle, 360.0);
  return angle < 0.0 ? angle + 360.0 : angle;
}

// Map any angle difference into the shortest signed path, -180..+180.
double shortest(double x) {
  x = fmod(x + 180.0, 360.0);
  if (x < 0.0) x += 360.0;
  return x - 180.0;
}

double encAngleDeg(uint32_t raw) {
  return normalizeDegrees(ENCODER_DIRECTION * 360.0 *
                          static_cast<double>(raw) / ENC_COUNTS_PER_REV);
}

void driveEnable(bool on) {
  digitalWrite(ENABLE_PIN, on ? (ENABLE_ACTIVE_LOW ? LOW : HIGH)
                              : (ENABLE_ACTIVE_LOW ? HIGH : LOW));
}

void resetPid() {
  control.integral = control.derivative = 0;
  control.p = control.i = control.d = control.output = control.speed = 0;
  control.settled = false;
  control.settledSince = 0;
  control.havePrev = false;
}

void stopDrive() {
  control.enabled = false;
  resetPid();
  driveEnable(false);
  digitalWrite(STEP_PIN, LOW);
  lastDir = 0;
}

void trip(const char *reason) {
  control.fault = true;
  control.faultReason = reason;
  stopDrive();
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
  if (result != 0) trip("driver SPI");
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

// Fold one encoder reading into the continuous measured angle that the PID
// tracks. Bad reads are skipped; a stalled feed is caught by the control-tick
// watchdog. A single-sample jump larger than ENC_JUMP_DEG is treated as a
// glitch and trips the fault instead of corrupting the position.
void updateMeasurement(const EncRead &r, uint32_t now) {
  lastRead = r;
  if (r.noSignal || !r.crcOk) return;
  const double angle = encAngleDeg(r.raw);
  if (!control.sensor) {
    control.prevAngle = angle;
    control.sensor = true;
  } else {
    const double change = shortest(angle - control.prevAngle);
    if (fabs(change) > ENC_JUMP_DEG) {
      trip("encoder jump");
    } else {
      control.measured += change;
    }
    control.prevAngle = angle;
  }
  control.sampleAtUs = now;
}

// Samples the encoder into the ring buffer at ENC_INTERVAL_US and folds the
// reading into the control measurement. Called every loop.
void encoderTick() {
  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - encLastSampleUs) < ENC_INTERVAL_US) return;
  encLastSampleUs = now;

  const EncRead r = readEncoder();
  const uint8_t fl = encFlagsFor(r);
  encCountStats(fl);
  updateMeasurement(r, now);

  EncSample &s = encRing[encSeqNext % STREAM_CAP];
  s.tUs = now;
  s.raw = r.raw;
  s.step = static_cast<int32_t>(currentStep);
  s.flags = fl;
  encSeqNext++;
}

// ---------------- Closed-loop control ----------------
// Runs the PID at CONTROL_US using the encoder-derived measured angle and a
// measured dt. Produces control.speed (microsteps/s) for the step generator.
void controlTick() {
  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - lastControlUs) < CONTROL_US) return;
  const double dt = static_cast<double>(static_cast<uint32_t>(now - lastControlUs)) / 1e6;
  lastControlUs = now;

  if (!control.sensor) {
    control.speed = 0;
    return;
  }

  // Feedback watchdog: if good encoder reads stop arriving while enabled, stop.
  if (control.enabled &&
      static_cast<uint32_t>(now - control.sampleAtUs) > FEEDBACK_TIMEOUT_US) {
    trip("feedback deadline missed");
  }

  if (!control.enabled || control.fault) {
    control.speed = 0;
    control.havePrev = false;
    return;
  }

  // A long stall (e.g. a blocking high-speed capture) would otherwise feed a
  // huge dt into the integral/derivative. Skip one tick and re-anchor timing.
  if (dt > 0.2) {
    control.havePrev = false;
    return;
  }

  const double error = control.target - control.measured;
  const double rate =
      control.havePrev ? (control.measured - control.prevMeasured) / dt : 0.0;
  computePid(control, error, rate, dt, MAX_SPEED, MAX_ACCEL, TOLERANCE);
  control.prevMeasured = control.measured;
  control.havePrev = true;

  // Settle detection: in tolerance and essentially stopped for SETTLE_MS.
  if (fabs(error) <= TOLERANCE && fabs(control.speed) < 1.0) {
    if (!control.settledSince) control.settledSince = millis();
    control.settled = (millis() - control.settledSince) >= SETTLE_MS;
  } else {
    control.settledSince = 0;
    control.settled = false;
  }

  // Position timeout: if the error stays out of tolerance too long, fault.
  if (fabs(error) <= TOLERANCE) {
    control.outOfToleranceSince = 0;
  } else if (!control.outOfToleranceSince) {
    control.outOfToleranceSince = millis();
  }
  if (control.outOfToleranceSince &&
      millis() - control.outOfToleranceSince > MOVE_TIMEOUT_MS) {
    trip("position timeout");
  }
}

// Turns control.speed into STEP/DIR pulses. Non-blocking apart from the short
// STEP high pulse. Each pulse also advances the open-loop commanded estimate.
void motionStep() {
  if (!control.enabled || control.fault || fabs(control.speed) < MIN_STEP_RATE) {
    lastDir = 0;
    return;
  }

  const uint32_t now = micros();
  const int dir = control.speed > 0 ? 1 : -1;

  // On a direction change, set DIR and let the interval to the next pulse serve
  // as the (generous) setup time before the first edge in the new direction.
  if (dir != lastDir) {
    const bool clockwise = dir > 0;
    digitalWrite(DIR_PIN, (clockwise == (CLOCKWISE_LEVEL == HIGH)) ? HIGH : LOW);
    lastDir = dir;
    lastStepAtUs = now;
    return;
  }

  const uint32_t interval = static_cast<uint32_t>(1e6 / fabs(control.speed));
  if (static_cast<uint32_t>(now - lastStepAtUs) < interval) return;
  lastStepAtUs = now;

  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
  currentStep += dir;
}

// ---------------- HTTP helpers ----------------
void writeStats(JsonObject stats) {
  stats["reads"] = encStats.reads;
  stats["crcErrors"] = encStats.crcErrors;
  stats["weakField"] = encStats.weakField;
  stats["noSignal"] = encStats.noSignal;
  stats["overspeed"] = encStats.overspeed;
  stats["underVoltage"] = encStats.underVoltage;
}

bool numeric(JsonVariantConst value) {
  return value.is<double>() || value.is<int64_t>() || value.is<uint64_t>();
}

String statusJson() {
  JsonDocument doc;
  const double measured = control.measured;
  const double target = control.target;
  const double expected = static_cast<double>(currentStep) * DEGREES_PER_STEP;

  doc["mode"] = "closed-loop-pid";
  doc["actual"] = normalizeDegrees(measured);     // encoder shaft angle, the truth
  doc["actualContinuous"] = measured;
  doc["target"] = normalizeDegrees(target);
  doc["targetContinuous"] = target;
  doc["expected"] = normalizeDegrees(expected);   // open-loop commanded estimate
  doc["error"] = target - measured;               // real tracking error, degrees
  doc["enabled"] = control.enabled;
  doc["moving"] = fabs(control.speed) >= MIN_STEP_RATE;
  doc["fault"] = control.fault;
  doc["faultReason"] = control.faultReason;
  doc["sensorValid"] = control.sensor;
  doc["settled"] = control.settled;
  doc["state"] = control.fault       ? "fault"
                 : !control.enabled  ? "disabled"
                 : control.settled   ? "settled"
                 : fabs(control.speed) >= MIN_STEP_RATE ? "moving"
                                     : "settling";

  // PID telemetry for the tuning panel.
  doc["kp"] = control.kp;
  doc["ki"] = control.ki;
  doc["kd"] = control.kd;
  doc["p"] = control.p;
  doc["i"] = control.i;
  doc["d"] = control.d;
  doc["output"] = control.output;
  doc["speed"] = control.speed;
  doc["maxSpeed"] = MAX_SPEED;
  doc["maxAcceleration"] = MAX_ACCEL;
  doc["positionTolerance"] = TOLERANCE;
  doc["controlPeriodMs"] = CONTROL_US / 1000;
  doc["moveId"] = control.moveId;
  doc["tuning"] = tunerActive();
  doc["tunePhase"] = tunerPhaseName();

  // Encoder sub-object drives the live needle and encoder tiles on the dash.
  JsonObject enc = doc["encoder"].to<JsonObject>();
  const bool encOk = control.sensor && !lastRead.noSignal;
  enc["connected"] = encOk;
  enc["angle"] = normalizeDegrees(measured);
  enc["diff"] = expected - measured;              // estimate - encoder, degrees
  enc["crcOk"] = lastRead.crcOk;
  enc["weakField"] = (lastRead.status & 0x02) != 0;
  enc["underVoltage"] = (lastRead.status & 0x04) != 0;
  enc["overspeed"] = (lastRead.status & 0x01) != 0;

  String json;
  serializeJson(doc, json);
  return json;
}

void sendStatus() {
  tunerNoteClient();  // the dashboard is still connected (tuner disconnect policy)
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

// Common bookkeeping at the start of a commanded move.
void beginMove() {
  control.integral = 0;
  control.derivative = 0;
  control.havePrev = false;
  control.settled = false;
  control.settledSince = 0;
  control.outOfToleranceSince = millis();
  control.moveStartedAt = millis();
  control.moveId++;
}

bool loopReady() {
  return control.sensor && !control.fault && control.enabled &&
         static_cast<uint32_t>(micros() - control.sampleAtUs) <= FEEDBACK_TIMEOUT_US;
}

// ---------------- Commands shared by the HTTP API and the USB console ----------------
// Each act*() returns nullptr on success, or the reason the command was refused.
// The web handlers and usb_console.ino both call these, so both input paths get
// identical checks (including "refused while auto-tuning is running").
const char ERR_TUNING[] = "Auto-tuning is running. Stop tuning first.";
const char ERR_NOT_READY[] = "Enable the drive and check encoder/fault state first.";
const char ERR_ANGLE[] = "Target angle must be between 0 and 360 degrees.";
const char ERR_STEPS_ZERO[] = "Step count must not be zero.";
const char ERR_STEPS_LIMIT[] = "Step count exceeds the safe move limit.";
const char ERR_GAINS[] = "Gains must be finite values from 0 to 1000.";

// HTTP status for a refusal: bad input => 400, wrong state => 409.
int refusalCode(const char *err) {
  return (err == ERR_ANGLE || err == ERR_STEPS_ZERO || err == ERR_STEPS_LIMIT ||
          err == ERR_GAINS) ? 400 : 409;
}

const char *actMoveTo(double requested) {
  if (tunerActive()) return ERR_TUNING;
  if (!isfinite(requested) || requested < 0.0 || requested > 360.0) return ERR_ANGLE;
  if (!loopReady()) return ERR_NOT_READY;
  // Move the shortest way to the requested absolute angle.
  control.target = control.measured + shortest(requested - normalizeDegrees(control.measured));
  beginMove();
  return nullptr;
}

const char *actMoveSteps(int64_t steps) {
  if (tunerActive()) return ERR_TUNING;
  if (steps == 0) return ERR_STEPS_ZERO;
  if (steps < -MAX_MOVE_STEPS || steps > MAX_MOVE_STEPS) return ERR_STEPS_LIMIT;
  if (!loopReady()) return ERR_NOT_READY;
  control.target = control.measured + static_cast<double>(steps) * DEGREES_PER_STEP;
  beginMove();
  return nullptr;
}

// E-Stop / Halt: stop where we are (drive stays energized and holds).
void actHalt(const char *source) {
  tunerRequestCancel(source);
  control.speed = 0;
  control.integral = 0;
  control.target = control.measured;
  control.settledSince = 0;
  control.outOfToleranceSince = 0;
  lastDir = 0;
}

const char *actEnable(bool on) {
  if (!on) {
    if (control.enabled) {
      tunerRequestCancel("drive disabled");
      stopDrive();
      control.target = control.measured;
    }
    return nullptr;
  }
  if (control.enabled) return nullptr;
  const bool ready = control.sensor && !control.fault &&
      static_cast<uint32_t>(micros() - control.sampleAtUs) <= FEEDBACK_TIMEOUT_US;
  if (!ready) return "Encoder unavailable or fault active.";
  resetPid();
  control.target = control.measured;
  control.enabled = true;
  control.moveStartedAt = millis();
  control.outOfToleranceSince = 0;
  lastControlUs = micros();
  driveEnable(true);
  return nullptr;
}

const char *actResetZero() {
  if (tunerActive()) return ERR_TUNING;
  if (!(control.sensor && !control.enabled))
    return "Disable the drive and check encoder before zeroing.";
  control.measured = 0;
  control.target = 0;
  currentStep = 0;
  resetPid();
  // Re-anchor the encoder angle origin and tell the dashboard to restart history.
  encZeroRaw = readEncoder().raw;
  encResetFlag = true;
  return nullptr;
}

const char *actClearFault() {
  if (!control.sensor) return "Encoder signal must recover before clearing fault.";
  control.fault = false;
  control.faultReason = "";
  control.target = control.measured;
  resetPid();
  control.sampleAtUs = micros();
  lastControlUs = micros();
  return nullptr;
}

const char *actSetPid(double kp, double ki, double kd) {
  if (tunerActive()) return ERR_TUNING;
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || kp < 0 || ki < 0 ||
      kd < 0 || kp > 1000 || ki > 1000 || kd > 1000)
    return ERR_GAINS;
  control.kp = kp;
  control.ki = ki;
  control.kd = kd;
  resetPid();
  return nullptr;
}

const char *actResetIntegral() {
  if (tunerActive()) return ERR_TUNING;
  control.integral = 0;
  control.i = 0;
  return nullptr;
}

// ---------------- HTTP handlers ----------------
void replyAct(const char *err) {
  if (err)
    sendError(refusalCode(err), err);
  else
    sendStatus();
}

void handleMove() {
  JsonDocument body;
  const DeserializationError parseError = deserializeJson(body, server.arg("plain"));
  if (parseError || !numeric(body["target"])) {
    sendError(400, "A numeric target angle is required.");
    return;
  }
  replyAct(actMoveTo(body["target"].as<double>()));
}

void handleMoveSteps() {
  JsonDocument body;
  const DeserializationError parseError = deserializeJson(body, server.arg("plain"));
  if (parseError || !body["steps"].is<int64_t>()) {
    sendError(400, "A signed integer step count is required.");
    return;
  }
  replyAct(actMoveSteps(body["steps"].as<int64_t>()));
}

void handleStop() {
  actHalt("E-Stop / Halt pressed");
  sendStatus();
}

void handleToggleEnable() { replyAct(actEnable(!control.enabled)); }

void handleResetZero() { replyAct(actResetZero()); }

void handleClearFault() { replyAct(actClearFault()); }

void handlePid() {
  JsonDocument body;
  const DeserializationError parseError = deserializeJson(body, server.arg("plain"));
  if (parseError || !numeric(body["kp"]) || !numeric(body["ki"]) || !numeric(body["kd"])) {
    sendError(400, "Numeric kp, ki, kd are required.");
    return;
  }
  replyAct(actSetPid(body["kp"].as<double>(), body["ki"].as<double>(), body["kd"].as<double>()));
}

void handleResetIntegral() { replyAct(actResetIntegral()); }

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
  doc["uptimeMs"] = millis();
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
  if (tunerRejectIfActive()) return;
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

  // The loop was blocked during the burst, so the PID did not run. Re-anchor
  // its timing and feedback deadline so the next tick does not see a huge dt or
  // trip the feedback watchdog.
  lastControlUs = micros();
  control.sampleAtUs = micros();
  control.havePrev = false;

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

// Boot-time MT6835 SPI self-test, mirroring the TMC5160 test_connection() check.
void testEncoder() {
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
    Serial.println("FAILED (no signal - check CSN/GPIO22, MISO/GPIO19, 3V3 and GND)");
  } else if (good == 0) {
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

  // Anchor both the dashboard origin and the control measurement at boot.
  const EncRead r = readEncoder();
  encZeroRaw = r.raw;
  encResetFlag = true;
  lastRead = r;
  if (!r.noSignal && r.crcOk) {
    control.sensor = true;
    control.prevAngle = encAngleDeg(r.raw);
    control.measured = 0;
    control.sampleAtUs = micros();
  } else if (!control.fault) {
    trip("encoder CRC or status");
  }
}

// Wi-Fi is optional: the USB serial console (usb_console.ino) controls
// everything. Boot waits at most WIFI_BOOT_WAIT_MS, then carries on; the ESP32
// keeps reconnecting in the background and the dashboard works whenever the
// link is up.
constexpr uint32_t WIFI_BOOT_WAIT_MS = 8000;
bool wifiWasConnected = false;

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // Faster, steadier replies to the dashboard.
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < WIFI_BOOT_WAIT_MS) {
    delay(300);
    Serial.print('.');
  }
  Serial.println();
  wifiTick();
  if (!wifiWasConnected)
    Serial.println("Wi-Fi not connected yet; continuing. Use the USB console (type help).");
}

// Reports Wi-Fi link changes on the serial console (called every loop).
void wifiTick() {
  const bool up = WiFi.status() == WL_CONNECTED;
  if (up == wifiWasConnected) return;
  wifiWasConnected = up;
  if (up) {
    Serial.print("Wi-Fi connected. Dashboard: http://");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Wi-Fi link lost (reconnecting in background). USB console still active.");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  driveEnable(false);  // Starts disabled; the dashboard Enable button turns it on.

  tunerLoadSaved();  // auto-tuned gains from flash, if a session saved any
  setupDriver();
  setupEncoder();
  lastControlUs = micros();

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
  server.on("/api/pid", HTTP_POST, handlePid);
  server.on("/api/reset-integral", HTTP_POST, handleResetIntegral);
  server.on("/api/encoder/stream", HTTP_GET, handleEncoderStream);
  server.on("/api/encoder/capture", HTTP_POST, handleEncoderCapture);
  server.on("/api/encoder/reset-stats", HTTP_POST, handleEncoderResetStats);
  server.on("/api/tune", HTTP_GET, handleTuneStatus);
  server.on("/api/tune/start", HTTP_POST, handleTuneStart);
  server.on("/api/tune/stop", HTTP_POST, handleTuneStop);
  server.on("/api/tune/forget", HTTP_POST, handleTuneForget);
  server.onNotFound([]() { sendError(404, "Not found."); });
  server.begin();
  Serial.println("Closed-loop PID HTTP controller ready (MT6835 feedback).");
  consoleBegin();
}

void loop() {
  consoleTick();  // USB serial commands (works without Wi-Fi)
  wifiTick();
  server.handleClient();
  encoderTick();
  controlTick();
  tunerTick();  // non-blocking; acts once per new PID update while tuning
  motionStep();
}
