#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <SPI.h>
#include <TMCStepper.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_system.h>
#include <math.h>

// =====================================================================
//  Magnet-Array Encoder Reader  (NO PID / NO closed loop)
// ---------------------------------------------------------------------
//  Goal: accurate angle readings from an MT6835 running over a *magnet
//  array* (many small magnets) instead of a single diametric magnet, and
//  simple open-loop "jog by N degrees, CW or CCW" moves from a dashboard.
//
//  Why a magnet array needs different handling than a single magnet
//  ---------------------------------------------------------------------
//  The MT6835 is a 21-bit ABSOLUTE encoder *for one magnetic pole pair*:
//  with a single diametric magnet its raw count (0 .. 2^21) maps straight
//  to one mechanical revolution. The magnet array presents ~N magnetic
//  periods per revolution, so the raw count sweeps the full 21-bit range
//  ~N times per rev. That buys ~Nx finer resolution (the project target
//  is ~30x) but the raw value is no longer absolute over a whole turn --
//  it only tells you where you are *within the current period*.
//
//  So two things change versus the single-magnet firmware:
//    1. We UNWRAP the periodic raw signal into a continuous count
//       (encContinuous) by accumulating shortest-path deltas every sample.
//    2. We CALIBRATE a scale factor (degrees-per-count) by commanding a
//       known motor move and measuring how many counts the encoder
//       sweeps. There is no way to know this scale in advance -- hence the
//       Calibrate button on the dashboard.
//
//  The stepper geometry (micro-steps -> motor degrees) is known and
//  trusted, so "target angle" is produced open-loop from step counts; the
//  calibrated encoder is shown alongside as the measured truth. No
//  feedback controller runs.
//
//  Hardware wiring, SPI setup, the MT6835 read/CRC stack and the Wi-Fi +
//  LittleFS dashboard transport are reused unchanged from the closed-loop
//  sketch -- only the control logic is replaced.
// =====================================================================

// ---------------- Wi-Fi credentials (same network as before) ----------------
#ifndef WIFI_SSID
#define WIFI_SSID "Dan"
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "mewt6566"
#endif

// ---------------- TMC5160 wiring (identical to the other sketches) ----------------
constexpr uint8_t STEP_PIN = 2;
constexpr uint8_t DIR_PIN = 15;
constexpr uint8_t ENABLE_PIN = 4;  // DRV_ENN: LOW = driver on
constexpr uint8_t CS_PIN = 5;
constexpr uint8_t MOSI_PIN = 23;
constexpr uint8_t MISO_PIN = 19;
constexpr uint8_t SCK_PIN = 18;

constexpr float R_SENSE = 0.075f;
// Lowered from 800 mA to ease the current spike that was crashing the supply
// (repeated reset=POWERON in the log). Raise again once VM has its own supply +
// bulk cap. HOLD_MULTIPLIER cuts the standstill current so the idle draw is low.
constexpr uint16_t MOTOR_CURRENT_MA = 500;
constexpr float HOLD_MULTIPLIER = 0.3f;  // hold current = 30% of run current

constexpr bool ENABLE_ACTIVE_LOW = true;
constexpr int8_t CLOCKWISE_LEVEL = HIGH;  // DIR level that produces +deg (CW)
constexpr uint16_t MOTOR_FULL_STEPS_PER_REV = 200;
constexpr uint16_t MICROSTEPS = 16;
constexpr uint32_t STEP_PULSE_US = 3;  // STEP high time

constexpr int64_t STEPS_PER_REV =
  static_cast<int64_t>(MOTOR_FULL_STEPS_PER_REV) * MICROSTEPS;
constexpr double DEGREES_PER_STEP = 360.0 / STEPS_PER_REV;  // motor deg / micro-step

// ---------------- Motion limits & speed ----------------
// The mechanism only travels ~+-45 deg; we keep everything inside +-30 deg
// of the start position as a safety margin.
constexpr double MAX_TRAVEL_DEG = 30.0;
constexpr int64_t MAX_TRAVEL_STEPS =
  static_cast<int64_t>(MAX_TRAVEL_DEG / DEGREES_PER_STEP);  // ~266 micro-steps

constexpr double MOVE_SPEED_SPS = 600.0;  // micro-steps/s (~67 deg/s) -- gentle
constexpr uint32_t STEP_INTERVAL_US =
  static_cast<uint32_t>(1e6 / MOVE_SPEED_SPS);
constexpr uint32_t SETTLE_MS = 250;  // hold time before a calib checkpoint

// ---------------- MT6835 magnetic encoder ----------------
constexpr uint8_t ENC_CS_PIN = 22;
constexpr uint32_t ENC_SPI_HZ = 1000000;  // SPI mode 3, 1 MHz
// The MT6835 reports a 21-bit angle, but the lowest bits are noise. We keep only
// the top 14 bits (drop the 7 LSBs) for a quieter reading; the full 21-bit value
// is still used to verify the CRC. 14 bits is 16384 counts per magnet period,
// which with the ~30-period array is still far finer than we need.
constexpr uint8_t ENC_RAW_BITS = 21;
constexpr uint8_t ENC_DROP_BITS = 7;  // ignore the 7 noisy LSBs
constexpr int32_t ENC_COUNTS_PER_REV =
  1L << (ENC_RAW_BITS - ENC_DROP_BITS);  // 14-bit, 16384 counts/period
constexpr uint8_t MT6835_OP_ANGLE = 0x0A;
constexpr uint8_t MT6835_REG_ANGLE1 = 0x03;
constexpr uint32_t ENC_INTERVAL_US = 500;  // 2 kHz unwrap sampling

// Single-magnet resolution at the same 14-bit depth, to report the array gain.
constexpr double SINGLE_MAGNET_COUNTS_PER_DEG = ENC_COUNTS_PER_REV / 360.0;  // 45.5
constexpr double MIN_CAL_COUNTS = 500.0;                                     // below this the sweep saw ~no field change

SPISettings encSpiSettings(ENC_SPI_HZ, MSBFIRST, SPI_MODE3);

// Flag bits: F={OVER:1, WEAK:2, UV:4, CRC:8, NOSIG:16}
enum : uint8_t { FLG_OVER = 1,
                 FLG_WEAK = 2,
                 FLG_UV = 4,
                 FLG_CRC = 8,
                 FLG_NOSIG = 16 };

// One decoded MT6835 reading. Declared before any function so the Arduino IDE's
// auto-generated prototypes compile.
struct EncRead {
  uint32_t raw;
  uint8_t status;
  bool crcOk;
  bool noSignal;
};

struct EncStats {
  uint32_t reads;
  uint32_t crcErrors;
  uint32_t weakField;
  uint32_t noSignal;
  uint32_t glitches;  // per-sample jumps too big to be real motion (slip rejected)
};
EncStats encStats = { 0, 0, 0, 0, 0 };

// A real move is tiny per sample (~tens of counts at our speed/rate); a jump this
// large is a magnet-boundary / weak-field glitch and must NOT be integrated, or
// the unwrapped count slips by a whole magnet period.
constexpr int32_t ENC_GLITCH_COUNTS = ENC_COUNTS_PER_REV / 8;  // ~2048 counts
uint32_t lastGlitchLogMs = 0;

TMC5160Stepper driver(CS_PIN, R_SENSE, MOSI_PIN, MISO_PIN, SCK_PIN);
WebServer server(80);

// ---------------- Continuous (unwrapped) encoder state ----------------
int64_t encContinuous = 0;      // running unwrapped count across magnet periods
int64_t encZeroContinuous = 0;  // reference set at boot and on Zero
uint32_t encPrevRaw = 0;        // previous raw reading, for unwrapping
bool encHavePrev = false;
uint32_t encLastSampleUs = 0;
EncRead lastRead = { 0, 0, false, true };

// ---------------- Calibration result ----------------
bool calibrated = false;
double degPerCount = 0.0;     // signed: mechanical deg per unwrapped count
double countsPerDeg = 0.0;    // 1/degPerCount (magnitude = resolution)
double resolutionGain = 0.0;  // vs a single magnet (target ~30x)

// First-order EMA low-pass on the *displayed* mechanical angle. Cosmetic: steadies
// the shown reading / plot. The PID still uses the raw angle so it isn't slowed by
// filter lag. DISP_TAU is the time constant (bigger = smoother but laggier).
constexpr double DISP_TAU = 0.02;  // 20 ms (~8 Hz)
double encMechFilt = 0;
bool encFiltInit = false;

// ---------------- Open-loop motion state ----------------
int64_t currentStep = 0;  // micro-steps actually pulsed (0 at start/zero)
int64_t targetStep = 0;   // commanded micro-step position
uint32_t lastStepAtUs = 0;
int lastDir = 0;  // +1/-1 currently asserted on DIR, 0 = idle

bool driveEnabled = false;
bool fault = false;
const char *faultReason = "";

// ---------------- Diagnostics log ----------------
// A persistent LittleFS log used to catch the ESP dropping Wi-Fi or rebooting
// (e.g. brownout). The file survives Wi-Fi drops and reboots, so each boot
// appends a BOOT line (with the reset reason) and every Wi-Fi connect/drop is
// recorded with a running drop count. Nothing about the existing Wi-Fi connect
// code is changed -- this only *observes* and logs.
constexpr char LOG_PATH[] = "/log.txt";
constexpr size_t MAX_LOG_BYTES = 48 * 1024;  // cap; compacted to the tail past this
constexpr size_t KEEP_LOG_BYTES = 24 * 1024;
bool fsReady = false;
Preferences prefs;
uint32_t bootCount = 0;
const char *resetReasonStr = "UNKNOWN";
uint32_t wifiDrops = 0;       // how many times the link dropped since boot
uint32_t lastDiscReason = 0;  // last disconnect reason code
static uint8_t gLogBuf[KEEP_LOG_BYTES];

// Uptime-based timestamp (no RTC/NTP): +hh:mm:ss since boot. A line jumping back
// to +00:00:xx in the file is the tell-tale of a reboot.
String stamp() {
  char buf[20];
  uint32_t s = millis() / 1000;
  snprintf(buf, sizeof(buf), "+%02u:%02u:%02u", (unsigned)(s / 3600),
           (unsigned)((s / 60) % 60), (unsigned)(s % 60));
  return String(buf);
}

// Keep only the tail of the log once it passes the size cap.
void compactLog() {
  File f = LittleFS.open(LOG_PATH, "r");
  if (!f) return;
  const size_t sz = f.size();
  const size_t skip = (sz > KEEP_LOG_BYTES) ? sz - KEEP_LOG_BYTES : 0;
  f.seek(skip);
  while (f.available()) {  // align to the next line boundary
    if ((char)f.read() == '\n') break;
  }
  size_t n = 0;
  while (f.available() && n < sizeof(gLogBuf)) gLogBuf[n++] = f.read();
  f.close();
  File w = LittleFS.open(LOG_PATH, "w");
  if (!w) return;
  w.println("--- log rotated (size cap) ---");
  w.write(gLogBuf, n);
  w.close();
}

void logLine(const String &msg) {
  const String line = stamp() + "  " + msg;
  Serial.println(line);  // also to serial, in case Wi-Fi is down
  if (!fsReady) return;
  File f = LittleFS.open(LOG_PATH, "a");
  if (!f) return;
  if (f.size() > MAX_LOG_BYTES) {
    f.close();
    compactLog();
    f = LittleFS.open(LOG_PATH, "a");
    if (!f) return;
  }
  f.println(line);
  f.close();
}

const char *resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "UNKNOWN";
  }
}

// Passive Wi-Fi observer: counts and logs drops/reconnects without touching the
// existing connect logic.
void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
      logLine("WIFI connected to AP");
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      logLine(String("WIFI got IP ") + WiFi.localIP().toString() + "  RSSI=" + WiFi.RSSI());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      wifiDrops++;
      lastDiscReason = info.wifi_sta_disconnected.reason;
      logLine(String("WIFI DROP #") + wifiDrops + "  reason=" + lastDiscReason);
      break;
    default:
      break;
  }
}

// ---------------- Calibration sequencer ----------------
enum CalPhase { CAL_IDLE,
                CAL_GO_FWD,
                CAL_SETTLE_FWD,
                CAL_GO_BACK,
                CAL_SETTLE_BACK };
struct Calib {
  CalPhase phase = CAL_IDLE;
  uint32_t settleStart = 0;
  int64_t stepA = 0;    // start step
  int64_t encA = 0;     // start continuous count
  int64_t stepB = 0;    // forward-end step
  int64_t encB = 0;     // forward-end count
  int64_t encC = 0;     // returned-to-start count
  double sweepDeg = 0;  // commanded sweep
  const char *message = "";
} cal;

// ---------------- Helpers ----------------
void driveEnable(bool on) {
  digitalWrite(ENABLE_PIN, on ? (ENABLE_ACTIVE_LOW ? LOW : HIGH)
                              : (ENABLE_ACTIVE_LOW ? HIGH : LOW));
}

void trip(const char *reason) {
  fault = true;
  faultReason = reason;
  driveEnabled = false;
  cal.phase = CAL_IDLE;
  driveEnable(false);
  digitalWrite(STEP_PIN, LOW);
  lastDir = 0;
  logLine(String("FAULT: ") + reason);
}

// Encoder continuous count -> mechanical degrees relative to the zero reference.
double encoderMechDeg() {
  return static_cast<double>(encContinuous - encZeroContinuous) * degPerCount;
}
double targetDeg() {
  return static_cast<double>(targetStep) * DEGREES_PER_STEP;
}
double commandedDeg() {
  return static_cast<double>(currentStep) * DEGREES_PER_STEP;
}

// Reading expressed as electrical angle within the current period (0..360),
// using the top 14 bits of the raw value.
double encElecDeg() {
  return 360.0 * static_cast<double>(lastRead.raw >> ENC_DROP_BITS) / ENC_COUNTS_PER_REV;
}

int64_t clampTravel(int64_t step) {
  if (step > MAX_TRAVEL_STEPS) return MAX_TRAVEL_STEPS;
  if (step < -MAX_TRAVEL_STEPS) return -MAX_TRAVEL_STEPS;
  return step;
}

// ---------------- TMC5160 driver ----------------
void setupDriver() {
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);

  driver.begin();
  driver.toff(4);
  driver.blank_time(24);
  driver.en_pwm_mode(0);
  driver.pwm_autoscale(1);
  driver.rms_current(MOTOR_CURRENT_MA, HOLD_MULTIPLIER);
  driver.microsteps(MICROSTEPS);
  driver.intpol(true);

  const uint8_t result = driver.test_connection();
  Serial.print("TMC5160 SPI test: ");
  Serial.println(result == 0 ? "OK" : "FAILED (check SPI wires and motor power)");
  if (result != 0) trip("driver SPI");
}

// ---------------- MT6835 read + CRC (from the MT6835 test stack) ----------------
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
  uint8_t frame[6] = { static_cast<uint8_t>(MT6835_OP_ANGLE << 4),
                       MT6835_REG_ANGLE1, 0, 0, 0, 0 };
  SPI.beginTransaction(encSpiSettings);
  digitalWrite(ENC_CS_PIN, LOW);
  SPI.transfer(frame, sizeof(frame));
  digitalWrite(ENC_CS_PIN, HIGH);
  SPI.endTransaction();

  EncRead s;
  s.raw = (static_cast<uint32_t>(frame[2]) << 13) | (static_cast<uint32_t>(frame[3]) << 5) | (static_cast<uint32_t>(frame[4]) >> 3);
  s.status = frame[4] & 0x07;
  s.crcOk = frame[5] == calculateAngleCrc(s.raw, s.status);

  const uint8_t orAll = frame[2] | frame[3] | frame[4] | frame[5];
  const uint8_t andAll = frame[2] & frame[3] & frame[4] & frame[5];
  s.noSignal = (orAll == 0x00) || (andAll == 0xFF);
  return s;
}

uint8_t encFlagsFor(const EncRead &r) {
  if (r.noSignal) return FLG_NOSIG;
  uint8_t fl = 0;
  if (r.status & 0x01) fl |= FLG_OVER;
  if (r.status & 0x02) fl |= FLG_WEAK;
  if (r.status & 0x04) fl |= FLG_UV;
  if (!r.crcOk) fl |= FLG_CRC;
  return fl;
}

// Fold one raw reading into the continuous unwrapped count. Assumes the shaft
// moves well under half a magnetic period between samples (true at our 2 kHz
// sampling and gentle move speed), so shortest-path on the 21-bit ring is safe.
void foldEncoder(const EncRead &r) {
  if (r.noSignal || !r.crcOk) return;           // skip bad reads; unwrap continuity is kept
  const uint32_t cur = r.raw >> ENC_DROP_BITS;  // top 14 bits only
  if (!encHavePrev) {
    encPrevRaw = cur;
    encHavePrev = true;
    return;
  }
  int32_t d = static_cast<int32_t>(cur) - static_cast<int32_t>(encPrevRaw);
  if (d > ENC_COUNTS_PER_REV / 2) d -= ENC_COUNTS_PER_REV;
  if (d < -ENC_COUNTS_PER_REV / 2) d += ENC_COUNTS_PER_REV;

  // Reject magnet-boundary / weak-field glitches: a jump this big cannot be real
  // motion at our sample rate, and integrating it would slip a whole period.
  // Re-sync encPrevRaw to the new reading so the glitch's return isn't counted
  // either, but do NOT add it to the continuous position.
  if (d > ENC_GLITCH_COUNTS || d < -ENC_GLITCH_COUNTS) {
    encStats.glitches++;
    encPrevRaw = cur;
    if (millis() - lastGlitchLogMs > 2000) {
      lastGlitchLogMs = millis();
      logLine(String("ENC glitch: jump=") + d + " counts rejected (total " + encStats.glitches + ") -- magnet gap / weak field?");
    }
    return;
  }

  encContinuous += d;
  encPrevRaw = cur;
}

void encoderTick() {
  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - encLastSampleUs) < ENC_INTERVAL_US) return;
  encLastSampleUs = now;

  const EncRead r = readEncoder();
  const uint8_t fl = encFlagsFor(r);
  encStats.reads++;
  if (fl & FLG_NOSIG) encStats.noSignal++;
  if (fl & FLG_CRC) encStats.crcErrors++;
  if (fl & FLG_WEAK) encStats.weakField++;
  lastRead = r;
  foldEncoder(r);

  // EMA low-pass the mechanical angle for display/plot (PID uses the raw value).
  if (calibrated) {
    const double m = encoderMechDeg();
    if (!encFiltInit) {
      encMechFilt = m;
      encFiltInit = true;
    } else {
      const double dt = ENC_INTERVAL_US / 1e6;
      encMechFilt += (dt / (DISP_TAU + dt)) * (m - encMechFilt);
    }
  }
}

// ---------------- Open-loop step generation ----------------
bool atTarget() {
  return currentStep == targetStep;
}

void motionStep() {
  if (!driveEnabled || fault || atTarget()) {
    lastDir = 0;
    return;
  }
  const uint32_t now = micros();
  const int dir = (targetStep > currentStep) ? 1 : -1;

  if (dir != lastDir) {  // set DIR, use the step interval as setup time
    const bool clockwise = dir > 0;
    digitalWrite(DIR_PIN, (clockwise == (CLOCKWISE_LEVEL == HIGH)) ? HIGH : LOW);
    lastDir = dir;
    lastStepAtUs = now;
    return;
  }
  if (static_cast<uint32_t>(now - lastStepAtUs) < STEP_INTERVAL_US) return;
  lastStepAtUs = now;

  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
  currentStep += dir;
}

// ---------------- Calibration state machine ----------------
// Commands a known forward sweep then returns to start, recording the encoder
// continuous count at each checkpoint. degPerCount = commanded deg / counts.
void startCalibration(double sweepDeg) {
  cal.sweepDeg = sweepDeg;
  cal.stepA = currentStep;
  cal.encA = encContinuous;
  int64_t sweepSteps = static_cast<int64_t>(round(sweepDeg / DEGREES_PER_STEP));
  targetStep = clampTravel(cal.stepA + sweepSteps);
  cal.phase = CAL_GO_FWD;
  cal.message = "sweeping forward";
}

void finishCalibration() {
  const double commanded =
    static_cast<double>(cal.stepB - cal.stepA) * DEGREES_PER_STEP;
  const double countsFwd = static_cast<double>(cal.encB - cal.encA);
  const double countsBack = static_cast<double>(cal.encB - cal.encC);
  const double avgCounts = 0.5 * (countsFwd + countsBack);

  if (fabs(avgCounts) < MIN_CAL_COUNTS || fabs(commanded) < 1.0) {
    cal.phase = CAL_IDLE;
    cal.message = "FAILED: encoder barely moved (weak field / magnet gap?)";
    calibrated = false;
    return;
  }
  degPerCount = commanded / avgCounts;
  countsPerDeg = 1.0 / degPerCount;
  resolutionGain = fabs(countsPerDeg) / SINGLE_MAGNET_COUNTS_PER_DEG;
  calibrated = true;
  encFiltInit = false;  // re-seed the display filter at the new scale
  cal.phase = CAL_IDLE;
  cal.message = "calibrated";
  logLine(String("CALIBRATED: ") + fabs(countsPerDeg) + " counts/deg, gain " + resolutionGain + "x, glitches so far " + encStats.glitches);
}

void calibrationTick() {
  if (cal.phase == CAL_IDLE) return;
  switch (cal.phase) {
    case CAL_GO_FWD:
      if (atTarget()) {
        cal.settleStart = millis();
        cal.phase = CAL_SETTLE_FWD;
      }
      break;
    case CAL_SETTLE_FWD:
      if (millis() - cal.settleStart >= SETTLE_MS) {
        cal.stepB = currentStep;
        cal.encB = encContinuous;
        targetStep = cal.stepA;  // return to start
        cal.phase = CAL_GO_BACK;
        cal.message = "returning to start";
      }
      break;
    case CAL_GO_BACK:
      if (atTarget()) {
        cal.settleStart = millis();
        cal.phase = CAL_SETTLE_BACK;
      }
      break;
    case CAL_SETTLE_BACK:
      if (millis() - cal.settleStart >= SETTLE_MS) {
        cal.encC = encContinuous;
        finishCalibration();
      }
      break;
    default:
      break;
  }
}

// ================= Closed-loop PID + auto-tune =================
// A velocity-form position PID: error (deg) -> commanded step rate (steps/s).
// The gains come from a staged auto-tune (Kp, then Ki, then Kd) that drives real
// step moves, kicked off by the dashboard's "PID Calibrate" button. Everything
// is bounded so a bad experiment can't drive past +-30 deg.
constexpr uint32_t PID_PERIOD_US = 5000;   // 200 Hz control update
constexpr double PID_MAX_SPEED = 800.0;    // steps/s (~90 deg/s) output clamp
constexpr double PID_DEADBAND_DEG = 0.03;  // inside this, hold (no dithering)
constexpr double PID_SETTLE_DEG = 0.10;    // within this of setpoint = "holding"
constexpr double MIN_RATE = 1.0;           // steps/s below which the drive holds
constexpr double DERIV_TAU = 0.01;         // 10 ms EMA low-pass on the D-term rate
double derivFilt = 0;                      // filtered derivative state

// Staged auto-tune parameters. The tuner drives repeated step moves and, from
// the measured response of each one, raises Kp first, then Ki, then Kd.
constexpr double TUNE_STEP_DEG = 6.0;         // step-test amplitude (well inside +-30)
constexpr uint32_t TUNE_DRIVE_MS = 2200;      // observe each step response this long
constexpr uint32_t TUNE_RETURN_MS = 1400;     // then drive back to 0
constexpr uint32_t TUNE_SETTLE_MS = 400;      // settle at 0 before the next step
constexpr uint32_t TUNE_SS_MS = 600;          // last part of the window = steady state
constexpr double TUNE_SAFE_DEG = 14.0;        // abort if |angle| ever exceeds this
constexpr uint32_t TUNE_TIMEOUT_MS = 200000;  // overall safety timeout (~3.3 min)
constexpr int TUNE_MAX_TRIALS = 12;           // max trials per stage

constexpr double KP_START = 5.0, KP_FACTOR = 1.5, KP_MAX = 1500.0;
constexpr double KI_START = 2.0, KI_FACTOR = 1.5, KI_MAX = 1500.0;
constexpr double KD_START = 0.5, KD_FACTOR = 1.6, KD_MAX = 500.0;
constexpr double OVERSHOOT_TARGET = 0.15;  // P stage: push Kp until ~15% overshoot
constexpr double OVERSHOOT_LIMIT = 0.30;   // I/D stages: keep overshoot under 30%
constexpr double SS_TOL_DEG = 0.15;        // I stage: null steady-state error to this
constexpr double GAIN_CAP = 2000.0;        // clamp tuned gains to sane values

enum ControlMode { MODE_OPEN,
                   MODE_PID };
ControlMode controlMode = MODE_OPEN;

double kp = 0, ki = 0, kd = 0;
bool pidTuned = false;
double setpointDeg = 0;  // PID target angle (relative to zero)
double pidInteg = 0, pidPrevErr = 0;
bool pidHavePrev = false;
double ctrlSpeed = 0;  // last commanded step rate (steps/s), + = CW
uint32_t lastPidUs = 0;

// Auto-tune state machine. AT_IDLE = not running (kept so the rest of the code
// can keep testing `at.phase != AT_IDLE`); the others are the per-trial phases.
enum AtPhase { AT_IDLE,
               AT_SETTLE,
               AT_DRIVE,
               AT_RETURN,
               AT_EVAL };
enum TuneStage { STAGE_P,
                 STAGE_I,
                 STAGE_D };
struct Autotune {
  AtPhase phase = AT_IDLE;
  TuneStage stage = STAGE_P;
  uint32_t startMs = 0;  // overall start (for timeout)
  uint32_t phaseStart = 0;
  int trial = 0;
  double tKp = 0, tKi = 0, tKd = 0;  // gains under test this trial
  double kpFixed = 0, kiFixed = 0;   // gains locked in from finished stages
  double bestVal = 0;                // best gain value seen in the current stage
  double bestMetric = 1e9;           // best (lowest) overshoot seen (D stage)
  // per-trial measurement
  double maxMeas = 0;  // peak angle reached (for overshoot)
  double ssSum = 0;    // steady-state |error| accumulator
  int ssN = 0;
  const char *message = "";
} at;

double displayTargetDeg() {
  return (controlMode == MODE_PID) ? setpointDeg : targetDeg();
}

bool controllerMoving() {
  if (cal.phase != CAL_IDLE || at.phase != AT_IDLE) return true;
  if (controlMode == MODE_PID)
    return calibrated && fabs(setpointDeg - encoderMechDeg()) > PID_SETTLE_DEG;
  return !atTarget();
}

// Generate STEP pulses at a signed rate (steps/s). Non-blocking; honors the
// +-30 deg travel clamp so neither the PID nor the auto-tune can run away.
void stepAtRate(double speed) {
  if (!driveEnabled || fault || fabs(speed) < MIN_RATE) {
    lastDir = 0;
    return;
  }
  const int dir = speed > 0 ? 1 : -1;
  if (dir > 0 && currentStep >= MAX_TRAVEL_STEPS) {
    lastDir = 0;
    return;
  }
  if (dir < 0 && currentStep <= -MAX_TRAVEL_STEPS) {
    lastDir = 0;
    return;
  }

  const uint32_t now = micros();
  if (dir != lastDir) {
    const bool clockwise = dir > 0;
    digitalWrite(DIR_PIN, (clockwise == (CLOCKWISE_LEVEL == HIGH)) ? HIGH : LOW);
    lastDir = dir;
    lastStepAtUs = now;
    return;
  }
  const uint32_t interval = static_cast<uint32_t>(1e6 / fabs(speed));
  if (static_cast<uint32_t>(now - lastStepAtUs) < interval) return;
  lastStepAtUs = now;
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
  currentStep += dir;
}

void pidControlTick() {
  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - lastPidUs) < PID_PERIOD_US) return;
  const double dt = static_cast<double>(static_cast<uint32_t>(now - lastPidUs)) / 1e6;
  lastPidUs = now;

  if (!driveEnabled || fault || !calibrated) {
    ctrlSpeed = 0;
    pidHavePrev = false;
    return;
  }
  if (dt > 0.1) {  // a long stall; skip one tick to avoid a huge derivative
    pidHavePrev = false;
    return;
  }
  const double meas = encoderMechDeg();
  const double err = setpointDeg - meas;

  pidInteg += err * dt;
  if (ki > 1e-9) {  // anti-windup: clamp the integral to the output range
    const double iMax = PID_MAX_SPEED / ki;
    if (pidInteg > iMax) pidInteg = iMax;
    if (pidInteg < -iMax) pidInteg = -iMax;
  }
  // Derivative with an EMA low-pass so a larger Kd doesn't amplify encoder noise
  // into step jitter (same idea as the old pid_math.h derivative filter).
  const double rawDeriv = pidHavePrev ? (err - pidPrevErr) / dt : 0.0;
  derivFilt += (dt / (DERIV_TAU + dt)) * (rawDeriv - derivFilt);
  pidPrevErr = err;
  pidHavePrev = true;

  double out = kp * err + ki * pidInteg + kd * derivFilt;
  if (fabs(err) < PID_DEADBAND_DEG) out = 0;  // hold band
  if (out > PID_MAX_SPEED) out = PID_MAX_SPEED;
  if (out < -PID_MAX_SPEED) out = -PID_MAX_SPEED;
  ctrlSpeed = out;
}

const char *stageName() {
  return at.stage == STAGE_P ? "P" : at.stage == STAGE_I ? "I"
                                                         : "D";
}

// Apply the gains for the current trial: finished stages are locked in, the
// stage under test uses its trial value.
void applyTrialGains() {
  if (at.stage == STAGE_P) {
    kp = at.tKp;
    ki = 0;
    kd = 0;
  } else if (at.stage == STAGE_I) {
    kp = at.kpFixed;
    ki = at.tKi;
    kd = 0;
  } else {
    kp = at.kpFixed;
    ki = at.kiFixed;
    kd = at.tKd;
  }
}

void tuneAbort(const char *why) {
  at.phase = AT_IDLE;
  at.message = why;
  controlMode = MODE_OPEN;
  targetStep = currentStep;
  ctrlSpeed = 0;
  logLine(String("STAGED TUNE ") + why);
}

void tuneFinish() {
  at.phase = AT_IDLE;
  kp = at.kpFixed;
  ki = at.kiFixed;  // kd already set by the D stage
  if (kp > GAIN_CAP) kp = GAIN_CAP;
  if (ki > GAIN_CAP) ki = GAIN_CAP;
  if (kd > GAIN_CAP) kd = GAIN_CAP;
  pidTuned = true;
  setpointDeg = 0;
  pidInteg = 0;
  pidHavePrev = false;
  lastPidUs = micros();
  controlMode = MODE_PID;
  at.message = "tuned";
  logLine(String("STAGED TUNE done -> Kp=") + kp + " Ki=" + ki + " Kd=" + kd);
}

// Begin the next trial: settle at 0, then step.
void tuneNextTrial() {
  at.trial++;
  at.phase = AT_SETTLE;
  at.phaseStart = millis();
  at.message = at.stage == STAGE_P   ? "tuning P (Kp)"
               : at.stage == STAGE_I ? "tuning I (Ki)"
                                     : "tuning D (Kd)";
  applyTrialGains();
  setpointDeg = 0;
  pidInteg = 0;
  pidHavePrev = false;
  lastPidUs = micros();
}

// Decide what to do after a step response: raise the current gain, lock it in
// and move to the next stage, or finish. Driven by overshoot and steady-state
// error measured from the move the motor just made.
void tuneEvaluate() {
  const double overshoot = (at.maxMeas - TUNE_STEP_DEG) / TUNE_STEP_DEG;
  const double ssError = at.ssN ? at.ssSum / at.ssN : 999.0;
  logLine(String("TUNE ") + stageName() + " trial " + at.trial + ": Kp=" + kp + " Ki=" + ki + " Kd=" + kd + " overshoot=" + (overshoot * 100.0) + "% ssErr=" + ssError + "deg");

  switch (at.stage) {
    case STAGE_P:
      // Raise Kp until the step overshoots ~15% (or we run out of room).
      if (overshoot < OVERSHOOT_TARGET && at.tKp < KP_MAX && at.trial < TUNE_MAX_TRIALS) {
        at.bestVal = at.tKp;  // last stable Kp
        at.tKp *= KP_FACTOR;
      } else {
        at.kpFixed = (at.bestVal > 0 ? at.bestVal : at.tKp * 0.6);  // "good enough" P
        at.stage = STAGE_I;
        at.trial = 0;
        at.bestVal = 0;
        at.tKi = KI_START;
      }
      break;
    case STAGE_I:
      // Raise Ki until steady-state error is nulled, keeping overshoot bounded.
      if (overshoot <= OVERSHOOT_LIMIT) at.bestVal = at.tKi;
      if (ssError <= SS_TOL_DEG && overshoot <= OVERSHOOT_LIMIT) {
        at.kiFixed = at.tKi;
        at.stage = STAGE_D;
        at.trial = 0;
        at.bestVal = 0;
        at.bestMetric = overshoot;  // baseline overshoot to beat with D
        at.tKd = KD_START;
      } else if (overshoot > OVERSHOOT_LIMIT || at.tKi >= KI_MAX || at.trial >= TUNE_MAX_TRIALS) {
        at.kiFixed = (at.bestVal > 0 ? at.bestVal : at.tKi);
        at.stage = STAGE_D;
        at.trial = 0;
        at.bestVal = 0;
        at.bestMetric = 1e9;
        at.tKd = KD_START;
      } else {
        at.tKi *= KI_FACTOR;
      }
      break;
    case STAGE_D:
      // Raise Kd while it keeps reducing overshoot; keep the best.
      if (overshoot < at.bestMetric) {
        at.bestMetric = overshoot;
        at.bestVal = at.tKd;
      }
      if (at.tKd >= KD_MAX || at.trial >= TUNE_MAX_TRIALS) {
        kd = (at.bestVal > 0 ? at.bestVal : 0);
        tuneFinish();
        return;
      }
      at.tKd *= KD_FACTOR;
      break;
  }
  tuneNextTrial();
}

// One tick of the staged tuner. It sets the setpoint and gains; the normal PID
// loop (pidControlTick) does the actual driving, so every trial is a real move.
void autotuneTick() {
  if (at.phase == AT_IDLE) return;
  const double meas = encoderMechDeg();

  if (!driveEnabled || fault || !calibrated) {
    tuneAbort("aborted (drive/fault/cal)");
    return;
  }
  if (fabs(meas) > TUNE_SAFE_DEG) {
    tuneAbort("aborted (exceeded safe angle)");
    return;
  }
  if (millis() - at.startMs > TUNE_TIMEOUT_MS) {
    tuneAbort("aborted (timeout)");
    return;
  }

  const uint32_t el = millis() - at.phaseStart;
  switch (at.phase) {
    case AT_SETTLE:
      setpointDeg = 0;
      if (el >= TUNE_SETTLE_MS) {
        at.phase = AT_DRIVE;
        at.phaseStart = millis();
        setpointDeg = TUNE_STEP_DEG;
        at.maxMeas = meas;
        at.ssSum = 0;
        at.ssN = 0;
        pidInteg = 0;
        pidHavePrev = false;
      }
      break;
    case AT_DRIVE:
      setpointDeg = TUNE_STEP_DEG;
      if (meas > at.maxMeas) at.maxMeas = meas;  // track peak for overshoot
      if (el > TUNE_DRIVE_MS - TUNE_SS_MS) {     // steady-state window
        at.ssSum += fabs(TUNE_STEP_DEG - meas);
        at.ssN++;
      }
      if (el >= TUNE_DRIVE_MS) {
        at.phase = AT_RETURN;
        at.phaseStart = millis();
        setpointDeg = 0;
      }
      break;
    case AT_RETURN:
      setpointDeg = 0;
      if (el >= TUNE_RETURN_MS) at.phase = AT_EVAL;
      break;
    case AT_EVAL:
      tuneEvaluate();
      break;
    default:
      break;
  }
}

// ---------------- HTTP ----------------
void sendError(int status, const char *message) {
  JsonDocument doc;
  doc["error"] = message;
  String json;
  serializeJson(doc, json);
  server.send(status, "application/json", json);
}

String statusJson() {
  JsonDocument doc;
  const bool encOk = !lastRead.noSignal && lastRead.crcOk;
  const bool calibrating = cal.phase != CAL_IDLE;

  const bool autotuning = at.phase != AT_IDLE;
  doc["mode"] = (controlMode == MODE_PID) ? "closed-loop-pid" : "open-loop";
  doc["enabled"] = driveEnabled;
  doc["moving"] = controllerMoving();
  doc["fault"] = fault;
  doc["faultReason"] = faultReason;
  doc["calibrating"] = calibrating;
  doc["calibrated"] = calibrated;
  doc["calMessage"] = cal.message;

  doc["target"] = displayTargetDeg();  // commanded angle, relative to start (deg)
  doc["commanded"] = commandedDeg();   // steps pulsed so far (deg)
  doc["stepsRemaining"] = static_cast<long>(targetStep - currentStep);
  doc["maxTravel"] = MAX_TRAVEL_DEG;

  // PID / auto-tune
  doc["pidMode"] = (controlMode == MODE_PID);
  doc["pidTuned"] = pidTuned;
  doc["autotuning"] = autotuning;
  doc["kp"] = kp;
  doc["ki"] = ki;
  doc["kd"] = kd;
  doc["ctrlSpeed"] = ctrlSpeed;
  doc["pidMessage"] = at.message;

  doc["encoderValid"] = encOk;
  doc["encoderMech"] = calibrated ? encMechFilt : 0.0;          // measured angle, EMA-smoothed
  doc["encoderMechRaw"] = calibrated ? encoderMechDeg() : 0.0;  // unfiltered (PID feedback)
  doc["encoderElec"] = encElecDeg();                            // position within current period (deg)
  doc["encoderRaw"] = lastRead.raw >> ENC_DROP_BITS;            // 14-bit value in use
  doc["encoderContinuous"] = static_cast<double>(encContinuous - encZeroContinuous);
  doc["error"] = calibrated ? (displayTargetDeg() - encMechFilt) : 0.0;

  doc["degPerCount"] = degPerCount;
  doc["countsPerDeg"] = fabs(countsPerDeg);
  doc["resolutionGain"] = resolutionGain;

  doc["weakField"] = (lastRead.status & 0x02) != 0;
  doc["underVoltage"] = (lastRead.status & 0x04) != 0;
  doc["overspeed"] = (lastRead.status & 0x01) != 0;
  doc["crcOk"] = lastRead.crcOk;

  JsonObject stats = doc["stats"].to<JsonObject>();
  stats["reads"] = encStats.reads;
  stats["crcErrors"] = encStats.crcErrors;
  stats["weakField"] = encStats.weakField;
  stats["noSignal"] = encStats.noSignal;
  stats["glitches"] = encStats.glitches;

  JsonObject diag = doc["diag"].to<JsonObject>();
  diag["uptimeMs"] = millis();
  diag["bootCount"] = bootCount;
  diag["resetReason"] = resetReasonStr;
  diag["wifiDrops"] = wifiDrops;
  diag["lastDiscReason"] = lastDiscReason;
  diag["freeHeap"] = ESP.getFreeHeap();
  diag["minFreeHeap"] = ESP.getMinFreeHeap();
  diag["rssi"] = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;

  doc["state"] = fault                       ? "fault"
                 : !driveEnabled             ? "disabled"
                 : autotuning                ? "autotuning"
                 : calibrating               ? "calibrating"
                 : controllerMoving()        ? "moving"
                 : (controlMode == MODE_PID) ? "holding"
                                             : "ready";
  String json;
  serializeJson(doc, json);
  return json;
}

void sendStatus() {
  server.send(200, "application/json", statusJson());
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

bool busyBlocked() {
  return fault || !driveEnabled || cal.phase != CAL_IDLE || at.phase != AT_IDLE;
}

double clampDeg(double d) {
  if (d > MAX_TRAVEL_DEG) return MAX_TRAVEL_DEG;
  if (d < -MAX_TRAVEL_DEG) return -MAX_TRAVEL_DEG;
  return d;
}

// POST /api/jog {deltaDeg}  -- relative move; sign picks CW(+)/CCW(-)
void handleJog() {
  JsonDocument body;
  if (deserializeJson(body, server.arg("plain")) || !body["deltaDeg"].is<double>()) {
    sendError(400, "A numeric deltaDeg is required.");
    return;
  }
  const double delta = body["deltaDeg"].as<double>();
  if (!isfinite(delta)) {
    sendError(400, "deltaDeg must be finite.");
    return;
  }
  if (busyBlocked()) {
    sendError(409, "Enable the drive and wait for calibration/faults to clear.");
    return;
  }
  bool clampedFlag;
  if (controlMode == MODE_PID) {  // move the PID setpoint
    const double wanted = setpointDeg + delta;
    const double clamped = clampDeg(wanted);
    clampedFlag = (clamped != wanted);
    setpointDeg = clamped;
  } else {  // open-loop step target
    const int64_t deltaSteps = static_cast<int64_t>(round(delta / DEGREES_PER_STEP));
    const int64_t wanted = targetStep + deltaSteps;
    const int64_t clamped = clampTravel(wanted);
    clampedFlag = (clamped != wanted);
    targetStep = clamped;
  }
  logLine(String("CMD jog ") + delta + "deg -> target " + displayTargetDeg() + "deg" + (clampedFlag ? " (CLAMPED to +-30)" : ""));
  JsonDocument doc;
  doc["clamped"] = clampedFlag;
  doc["target"] = displayTargetDeg();
  String json;
  serializeJson(doc, json);
  server.send(200, "application/json", json);
}

// POST /api/goto {angle}  -- absolute target relative to start
void handleGoto() {
  JsonDocument body;
  if (deserializeJson(body, server.arg("plain")) || !body["angle"].is<double>()) {
    sendError(400, "A numeric angle is required.");
    return;
  }
  const double angle = body["angle"].as<double>();
  if (!isfinite(angle)) {
    sendError(400, "angle must be finite.");
    return;
  }
  if (busyBlocked()) {
    sendError(409, "Enable the drive and wait for calibration/faults to clear.");
    return;
  }
  if (controlMode == MODE_PID) {
    setpointDeg = clampDeg(angle);
  } else {
    targetStep = clampTravel(static_cast<int64_t>(round(angle / DEGREES_PER_STEP)));
  }
  logLine(String("CMD goto ") + angle + "deg -> target " + displayTargetDeg() + "deg");
  sendStatus();
}

void handleStop() {
  cal.phase = CAL_IDLE;
  cal.message = "stopped";
  at.phase = AT_IDLE;  // abort any auto-tune
  at.message = "stopped";
  ctrlSpeed = 0;
  targetStep = currentStep;  // halt where we are (open-loop)
  if (controlMode == MODE_PID && calibrated)
    setpointDeg = encoderMechDeg();  // hold current angle under PID
  lastDir = 0;
  logLine("CMD stop");
  sendStatus();
}

void handleToggleEnable() {
  if (driveEnabled) {
    driveEnabled = false;
    targetStep = currentStep;
    cal.phase = CAL_IDLE;
    at.phase = AT_IDLE;
    ctrlSpeed = 0;
    driveEnable(false);
  } else {
    if (fault) {
      sendError(409, "Clear the fault first.");
      return;
    }
    targetStep = currentStep;
    driveEnabled = true;
    lastDir = 0;
    driveEnable(true);
  }
  logLine(String("CMD drive ") + (driveEnabled ? "ENABLED" : "disabled"));
  sendStatus();
}

// POST /api/zero  -- make the present position the 0 reference for both the
// encoder reading and the commanded target.
void handleZero() {
  if (cal.phase != CAL_IDLE || at.phase != AT_IDLE) {
    sendError(409, "Stop calibration/auto-tune before zeroing.");
    return;
  }
  encZeroContinuous = encContinuous;
  currentStep = 0;
  targetStep = 0;
  setpointDeg = 0;  // hold the new zero under PID
  pidInteg = 0;
  pidHavePrev = false;
  encFiltInit = false;  // re-seed the display filter at the new zero
  sendStatus();
}

// POST /api/calibrate {sweepDeg}
void handleCalibrate() {
  JsonDocument body;
  double sweepDeg = 20.0;
  if (!deserializeJson(body, server.arg("plain")) && body["sweepDeg"].is<double>()) {
    sweepDeg = body["sweepDeg"].as<double>();
  }
  if (!isfinite(sweepDeg) || sweepDeg < 5.0 || sweepDeg > 25.0) {
    sendError(400, "sweepDeg must be between 5 and 25 degrees.");
    return;
  }
  if (fault || !driveEnabled) {
    sendError(409, "Enable the drive first (and clear any fault).");
    return;
  }
  if (cal.phase != CAL_IDLE || !atTarget()) {
    sendError(409, "Wait for the current motion to finish.");
    return;
  }
  // Keep the whole sweep inside the safe travel window.
  if (fabs(commandedDeg()) + sweepDeg > MAX_TRAVEL_DEG + 0.001) {
    sendError(409, "Return near zero before calibrating (sweep must fit in +-30 deg).");
    return;
  }
  calibrated = false;
  startCalibration(sweepDeg);
  sendStatus();
}

void handleClearFault() {
  fault = false;
  faultReason = "";
  targetStep = currentStep;
  sendStatus();
}

// POST /api/pid-autotune
// Staged auto-tune: drives repeated step moves and, from each measured response,
// raises Kp (to ~15% overshoot), then Ki (to null steady-state error), then Kd
// (to damp overshoot). Hands off to PID holding 0 when done. Every trial is a
// real move, so the gains come straight from this motor + load.
void handlePidAutotune() {
  if (fault || !driveEnabled) {
    sendError(409, "Enable the drive first (and clear any fault).");
    return;
  }
  if (!calibrated) {
    sendError(409, "Calibrate the encoder first.");
    return;
  }
  if (cal.phase != CAL_IDLE || at.phase != AT_IDLE) {
    sendError(409, "Already busy.");
    return;
  }
  if (fabs(encoderMechDeg()) > 3.0) {
    sendError(409, "Return near 0 (Set Zero) before PID auto-tune.");
    return;
  }
  at = Autotune();  // reset all state
  at.stage = STAGE_P;
  at.trial = 0;
  at.tKp = KP_START;
  at.startMs = millis();
  at.message = "tuning P";
  controlMode = MODE_PID;  // the PID loop does the driving; the tuner supervises
  tuneNextTrial();         // sets gains + enters the first settle/step
  logLine("STAGED TUNE start (P -> I -> D)");
  sendStatus();
}

// POST /api/pid-enable  -- toggle PID control on/off (open-loop jog otherwise).
void handlePidEnable() {
  if (controlMode == MODE_PID) {
    controlMode = MODE_OPEN;
    targetStep = currentStep;
    ctrlSpeed = 0;
    logLine("PID disabled (open-loop)");
  } else {
    if (!calibrated) {
      sendError(409, "Calibrate the encoder first.");
      return;
    }
    if (!pidTuned) {
      sendError(409, "Run PID auto-tune (or set gains) first.");
      return;
    }
    setpointDeg = encoderMechDeg();  // hold where we are
    pidInteg = 0;
    pidHavePrev = false;
    lastPidUs = micros();
    controlMode = MODE_PID;
    logLine(String("PID enabled, holding ") + setpointDeg + "deg");
  }
  sendStatus();
}

// POST /api/pid-gains {kp,ki,kd}  -- set gains manually.
void handlePidGains() {
  JsonDocument body;
  if (deserializeJson(body, server.arg("plain")) || !body["kp"].is<double>() || !body["ki"].is<double>() || !body["kd"].is<double>()) {
    sendError(400, "Numeric kp, ki, kd are required.");
    return;
  }
  const double a = body["kp"].as<double>(), b = body["ki"].as<double>(),
               c = body["kd"].as<double>();
  if (!isfinite(a) || !isfinite(b) || !isfinite(c) || a < 0 || b < 0 || c < 0 || a > GAIN_CAP || b > GAIN_CAP || c > GAIN_CAP) {
    sendError(400, "Gains must be 0..2000.");
    return;
  }
  kp = a;
  ki = b;
  kd = c;
  pidTuned = true;
  pidInteg = 0;
  pidHavePrev = false;
  logLine(String("PID gains set Kp=") + kp + " Ki=" + ki + " Kd=" + kd);
  sendStatus();
}

void handleResetStats() {
  encStats = { 0, 0, 0, 0, 0 };
  sendStatus();
}

// GET /api/log  -- stream the diagnostics log for viewing / download.
void handleGetLog() {
  if (!fsReady || !LittleFS.exists(LOG_PATH)) {
    server.send(200, "text/plain", "(log empty)\n");
    return;
  }
  File f = LittleFS.open(LOG_PATH, "r");
  server.streamFile(f, "text/plain");
  f.close();
}

// POST /api/log/clear  -- truncate the log.
void handleClearLog() {
  if (fsReady) {
    File w = LittleFS.open(LOG_PATH, "w");
    if (w) {
      w.println("--- log cleared ---");
      w.close();
    }
  }
  logLine("log cleared via dashboard");
  server.send(200, "application/json", "{\"ok\":true}");
}

// ---------------- Boot ----------------
void testEncoder() {
  constexpr int kReads = 8;
  int good = 0, noSignal = 0;
  EncRead last = { 0, 0, false, true };
  for (int i = 0; i < kReads; i++) {
    last = readEncoder();
    if (last.noSignal) noSignal++;
    else if (last.crcOk) good++;
    delay(2);
  }
  Serial.print("MT6835 SPI test: ");
  if (noSignal == kReads) {
    Serial.println("FAILED (no signal - check CSN/GPIO22, MISO/GPIO19, 3V3, GND)");
  } else if (good == 0) {
    Serial.println("FAILED (responding but CRC bad - check SCK/MOSI and SPI mode 3)");
  } else {
    Serial.print("OK (");
    Serial.print(good);
    Serial.print('/');
    Serial.print(kReads);
    Serial.print(" good, raw=");
    Serial.print(last.raw);
    Serial.println(")");
  }
}

void setupEncoder() {
  SPI.end();
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, ENC_CS_PIN);
  pinMode(ENC_CS_PIN, OUTPUT);
  digitalWrite(ENC_CS_PIN, HIGH);
  delay(10);
  testEncoder();

  const EncRead r = readEncoder();
  lastRead = r;
  encPrevRaw = r.raw >> ENC_DROP_BITS;
  encHavePrev = !r.noSignal && r.crcOk;
  encContinuous = 0;
  encZeroContinuous = 0;  // boot position is the absolute 0 reference
}

void connectWifi() {
  WiFi.onEvent(onWiFiEvent);  // passive: only logs connect/drop events
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print('.');
  }
  Serial.println();
  Serial.print("Dashboard: http://");
  Serial.println(WiFi.localIP());
  logLine(String("WIFI up ") + WiFi.localIP().toString() + " RSSI=" + WiFi.RSSI());
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  driveEnable(false);  // starts de-energized

  // Diagnostics first, so the boot event (and any setup fault) is logged.
  fsReady = LittleFS.begin(false);
  if (!fsReady) Serial.println("LittleFS mount failed; upload the filesystem image.");
  prefs.begin("diag", false);
  bootCount = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootCount);
  prefs.end();
  resetReasonStr = resetReasonName(esp_reset_reason());
  logLine("==== BOOT #" + String(bootCount) + "  reset=" + resetReasonStr + " ====");

  setupDriver();
  setupEncoder();

  connectWifi();
  server.on("/", HTTP_GET, handleRoot);
  server.on("/index.html", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, sendStatus);
  server.on("/api/jog", HTTP_POST, handleJog);
  server.on("/api/goto", HTTP_POST, handleGoto);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/toggle-enable", HTTP_POST, handleToggleEnable);
  server.on("/api/zero", HTTP_POST, handleZero);
  server.on("/api/calibrate", HTTP_POST, handleCalibrate);
  server.on("/api/pid-autotune", HTTP_POST, handlePidAutotune);
  server.on("/api/pid-enable", HTTP_POST, handlePidEnable);
  server.on("/api/pid-gains", HTTP_POST, handlePidGains);
  server.on("/api/clear-fault", HTTP_POST, handleClearFault);
  server.on("/api/reset-stats", HTTP_POST, handleResetStats);
  server.on("/api/log", HTTP_GET, handleGetLog);
  server.on("/api/log/clear", HTTP_POST, handleClearLog);
  server.onNotFound([]() {
    sendError(404, "Not found.");
  });
  server.begin();
  logLine("HTTP server ready");
  Serial.println("Magnet-array encoder reader ready (open-loop, no PID).");
}

void loop() {
  server.handleClient();
  encoderTick();
  calibrationTick();

  // Actuator dispatch: calibration always uses the open-loop step chaser; an
  // active auto-tune or PID drives the rate generator; otherwise open-loop jog.
  if (cal.phase != CAL_IDLE) {
    motionStep();
  } else if (at.phase != AT_IDLE) {
    autotuneTick();    // supervisor: sets setpoint + trial gains
    pidControlTick();  // drives the motor to that setpoint
    stepAtRate(ctrlSpeed);
  } else if (controlMode == MODE_PID) {
    pidControlTick();
    stepAtRate(ctrlSpeed);
  } else {
    motionStep();
  }

  // Log the end of an open-loop move (vs. being cut short by a reboot).
  static bool wasMoving = false;
  const bool moving = driveEnabled && !fault && controlMode == MODE_OPEN && !atTarget();
  if (wasMoving && !moving && cal.phase == CAL_IDLE) {
    logLine(String("move done: target=") + targetDeg() + "deg enc=" + (calibrated ? encoderMechDeg() : 0.0) + "deg step=" + (long)currentStep);
  }
  wasMoving = moving;
}
