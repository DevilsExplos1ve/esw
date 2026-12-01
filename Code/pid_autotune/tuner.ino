// Automated real-time PID fine-tuning: P -> PI -> PID -> final -> validation.
//
// Runs as a non-blocking state machine ticked from loop(), right after
// controlTick(). That is the sketch's existing concurrency model, so the tuner
// never races the encoder/PID/step code and the web server keeps serving the
// dashboard between ticks. Exactly one tuner object exists and only one session
// can be active at a time.
//
// Every experiment uses real encoder feedback (control.measured) and the
// controller's own outputs. Nothing here simulates the plant.
#include <Preferences.h>
#include <stdarg.h>

// ---------------- Test protocol ----------------
// Test-step size confirmed by the user: shaft rotates freely, +/-90 deg steps.
constexpr double TUNE_STEP_DEG = 90.0;
constexpr double TUNE_SMALL_STEP_DEG = 45.0;  // second size used in validation
constexpr double TUNE_START_KP = 40.0;        // requested starting point

// ---------------- Safety limits ----------------
// Hardware limits stay the ones the controller already enforces in
// pid_autotune.ino: MAX_SPEED / MAX_ACCEL clamp every command, and the
// existing trips (encoder CRC/no-signal, ENC_JUMP_DEG, FEEDBACK_TIMEOUT_US,
// MOVE_TIMEOUT_MS) stay active. The tuner adds:
// Leaving home +/- (step + 45 deg) => fault + drive disabled.
constexpr double TUNE_EXCURSION_DEG = TUNE_STEP_DEG + 45.0;
// A stepper that loses sync slips in units of 4 full steps (7.2 deg); a
// commanded-vs-encoder divergence that large means stalled / missed steps.
constexpr double TUNE_STALL_DIVERGENCE_DEG = 7.2;
// Candidate-level aborts (candidate rejected, safe gains restored, tuning goes on).
constexpr double TUNE_OVERSHOOT_ABORT_FRAC = 0.30;  // of the step size
constexpr uint8_t TUNE_OSC_ABORT_CROSSINGS = 4;     // target crossings beyond hysteresis
constexpr double TUNE_CROSS_HYST_DEG = 0.5;
constexpr uint32_t TUNE_STEP_TIMEOUT_MS = 8000;     // per step; unsettled => penalised
constexpr uint32_t TUNE_REST_TIMEOUT_MS = 10000;    // reaching rest before/after a test
constexpr uint32_t TUNE_SETTLE_HOLD_MS = 500;       // must stay in the band this long
constexpr uint32_t TUNE_CLIENT_TIMEOUT_MS = 15000;  // dashboard lost => cancel session
// "Acceptable" candidate (only these can become the best configuration).
constexpr double TUNE_OK_OVERSHOOT_PCT = 10.0;
constexpr uint8_t TUNE_OK_CROSSINGS = 2;
constexpr uint16_t TUNE_OK_REVERSALS = 12;  // speed-command sign flips per step (jitter)

// ---------------- Search bounds / budget ----------------
constexpr double TUNE_KP_MIN = 5.0, TUNE_KP_MAX = 200.0;
constexpr uint8_t TUNE_MAX_SEARCH_EXPERIMENTS = 30;  // excludes validation runs
constexpr double TUNE_MIN_IMPROVEMENT = 0.03;        // 3 % better score to count

// ---------------- Buffers ----------------
constexpr uint8_t TUNE_LOG_LINES = 96;
constexpr uint8_t TUNE_LOG_LEN = 112;
constexpr uint8_t TUNE_MAX_EXPS = 40;
constexpr uint16_t TUNE_TRACE_CAP = 600;     // 12 s at 50 Hz
constexpr uint16_t TUNE_TRACE_RETURN = 300;  // per poll

enum : uint8_t {
  TP_IDLE, TP_CHECK, TP_P, TP_PI, TP_PID, TP_FINAL, TP_VALIDATE,
  TP_DONE, TP_FAILED, TP_CANCELLED
};
const char *const TUNE_PHASE_NAMES[] = {
    "Idle", "Readiness check", "P", "PI", "PID", "Final Optimization",
    "Validation", "Complete", "Failed", "Cancelled"};

class AutoTuner {
 public:
  struct Gains {
    double kp = 0, ki = 0, kd = 0;
  };
  struct Eval {
    bool done = false, ok = false, acceptable = false, unstable = false,
         aborted = false;
    uint8_t steps = 0, settledSteps = 0;
    float rise = NAN, overshoot = NAN, settling = NAN, sse = NAN, satFrac = NAN;
    uint16_t crossings = 0, reversals = 0;
    float score = INFINITY;
    char reason[64] = "";
  };
  struct Cand {
    Gains g;
    Eval e;
  };
  struct Exp {
    uint16_t id = 0;
    uint8_t phase = 0;
    bool validation = false;
    Gains g;
    Eval e;
  };
  struct Row {
    const char *name = "";
    bool present = false;
    Gains g;
    Eval e;
  };
  struct TracePt {
    uint32_t t;
    float target, measured;
    uint16_t exp;
  };

  // ----- shared with the HTTP handlers (same thread, no locking needed) -----
  bool active = false;
  uint32_t session = 0;
  uint8_t phase = TP_IDLE;
  char status[112] = "Idle. Press Fine Tune to start.";
  uint16_t expNo = 0;
  bool expRunning = false;
  Gains current, original, best, applied;
  bool haveBest = false, haveApplied = false, bestValidated = false;
  float bestScore = INFINITY;
  float liveRise = NAN, liveOver = NAN, liveSettle = NAN, liveSse = NAN;
  uint32_t logSeq = 0;
  char logs[TUNE_LOG_LINES][TUNE_LOG_LEN];
  Exp exps[TUNE_MAX_EXPS];
  uint16_t expCount = 0;
  Row rows[4];
  char result[160] = "";
  TracePt trace[TUNE_TRACE_CAP];
  uint32_t traceSeq = 0;
  uint32_t lastClientMs = 0;
  bool savedValid = false;
  bool webSession = false;
  Gains saved;

  // Human-readable summary for the USB console.
  void printSummary() {
    Serial.printf("Tuning: %s | %s\n", TUNE_PHASE_NAMES[phase], status);
    Serial.printf("  experiment #%u (%s)%s\n", expNo,
                  expRunning ? "running" : expCount ? evalStatus(exps[expCount - 1].e) : "none",
                  active ? (webSession ? " | started from web" : " | started from USB") : "");
    Serial.printf("  current Kp=%.4g Ki=%.4g Kd=%.4g | original Kp=%.4g Ki=%.4g Kd=%.4g\n",
                  current.kp, current.ki, current.kd, original.kp, original.ki, original.kd);
    if (haveBest)
      Serial.printf("  best    Kp=%.4g Ki=%.4g Kd=%.4g (score %.3f, %s)\n", best.kp, best.ki,
                    best.kd, bestScore, bestValidated ? "validated" : "not yet validated");
    auto f = [](float v, char *b, size_t n, const char *fmt) {
      if (isfinite(v)) snprintf(b, n, fmt, v); else strlcpy(b, "pending", n);
    };
    char r[16], o[16], t[16], e[16];
    f(liveRise, r, sizeof r, "%.2f s");
    f(liveOver, o, sizeof o, "%.1f %%");
    f(liveSettle, t, sizeof t, "%.2f s");
    f(liveSse, e, sizeof e, "%.3f deg");
    Serial.printf("  this step: rise %s | overshoot %s | settling %s | SS error %s\n", r, o, t, e);
    for (const Row &w : rows) {
      if (!w.present) continue;
      Serial.printf("  %-13s Kp=%-7.4g Ki=%-7.4g Kd=%-7.4g OS %5.1f %% | Ts %5.2f s | SSE %.3f deg | %s\n",
                    w.name, w.g.kp, w.g.ki, w.g.kd, w.e.overshoot, w.e.settling, w.e.sse,
                    evalStatus(w.e));
    }
    if (result[0]) Serial.printf("  %s\n", result);
    if (savedValid)
      Serial.printf("  saved in flash: Kp=%.4g Ki=%.4g Kd=%.4g\n", saved.kp, saved.ki, saved.kd);
  }

  // ---------------- public API ----------------
  void loadSaved() {
    Preferences p;
    if (!p.begin("pidtune", true)) return;  // namespace absent: nothing saved yet
    if (p.getBool("valid", false)) {
      saved.kp = p.getDouble("kp", control.kp);
      saved.ki = p.getDouble("ki", control.ki);
      saved.kd = p.getDouble("kd", control.kd);
      savedValid = true;
      control.kp = saved.kp;
      control.ki = saved.ki;
      control.kd = saved.kd;
      Serial.printf("Loaded auto-tuned gains from NVS: Kp=%.4g Ki=%.4g Kd=%.4g\n",
                    saved.kp, saved.ki, saved.kd);
    }
    p.end();
  }

  void forgetSaved() {
    Preferences p;
    if (p.begin("pidtune", false)) {
      p.clear();
      p.end();
    }
    savedValid = false;
  }

  // Returns nullptr on success, otherwise why the session could not start.
  // fromWeb: started from the dashboard. Only those sessions are cancelled when
  // the dashboard stops polling; a USB-started session does not depend on Wi-Fi.
  const char *start(bool fromWeb) {
    if (active) return "A tuning session is already running.";
    const bool fresh = static_cast<uint32_t>(micros() - control.sampleAtUs) <=
                       FEEDBACK_TIMEOUT_US;
    if (!control.sensor || lastRead.noSignal)
      return "Encoder has no valid reading; check the MT6835 link.";
    if (control.fault) return "Clear the active fault before tuning.";
    if (!fresh) return "Encoder feedback is stale.";
    if (lastRead.status & 0x02) return "Encoder reports a weak magnet field.";

    const bool wasEnabled = control.enabled;
    if (!control.enabled) {
      // Same sequence as the dashboard's Enable Drive (handleToggleEnable).
      resetPid();
      control.target = control.measured;
      control.enabled = true;
      control.moveStartedAt = millis();
      control.outOfToleranceSince = 0;
      lastControlUs = micros();
      driveEnable(true);
    }

    ++session;
    active = true;
    cancelReq = false;
    cancelReason[0] = 0;
    phase = TP_CHECK;
    sub = 0;
    expNo = searchExperiments = 0;
    expCount = 0;
    expRunning = false;
    haveBest = haveApplied = bestValidated = false;
    bestScore = INFINITY;
    for (Row &r : rows) r = Row();
    result[0] = 0;
    original = {control.kp, control.ki, control.kd};
    current = original;
    safe = original;
    home = control.measured;
    rs = RS_PRE_REST;
    rsSince = millis();
    purpose = PU_NONE;
    lastClientMs = millis();
    webSession = fromWeb;
    budgetLogged = false;
    clearLive();

    logf("Fine-tuning started (session %lu, from %s).", static_cast<unsigned long>(session),
         fromWeb ? "web dashboard" : "USB console");
    if (!fromWeb)
      logf("USB session: Wi-Fi drops do not affect it. Type 'tune stop' or 'x' to cancel.");
    logf("Original gains saved for comparison and rollback: Kp=%.4g Ki=%.4g Kd=%.4g",
         original.kp, original.ki, original.kd);
    logf(wasEnabled ? "Controller already running; using the existing loop."
                    : "Drive was disabled; enabled the existing controller (holding position).");
    setStatus("Readiness check: waiting for the shaft to come to rest");
    return nullptr;
  }

  void requestCancel(const char *reason) {
    if (!active || cancelReq) return;
    strlcpy(cancelReason, reason, sizeof cancelReason);
    cancelReq = true;
  }

  // Called once per loop(); does work only when a new PID update has run.
  void tick() {
    if (!active) return;
    if (lastControlUs == seenControlUs) return;
    seenControlUs = lastControlUs;
    const uint32_t now = millis();

    if (webSession && !cancelReq && now - lastClientMs > TUNE_CLIENT_TIMEOUT_MS)
      requestCancel("dashboard disconnected for more than 15 s");
    if (cancelReq) return endSession(END_CANCEL, cancelReason);
    if (control.fault) {
      snprintf(faultText, sizeof faultText, "controller fault: %s", control.faultReason);
      return endSession(END_EXTERNAL_FAULT, faultText);
    }
    if (!control.enabled) return endSession(END_CANCEL, "drive was disabled");
    if (rs != RS_PRE_REST || phase != TP_CHECK) {
      if (fabs(control.measured - home) > TUNE_EXCURSION_DEG) {
        snprintf(faultText, sizeof faultText, "tuning: left home +/-%.0f deg window",
                 TUNE_EXCURSION_DEG);
        return endSession(END_CRITICAL, faultText);
      }
    }
    if ((++tickCount & 3) == 0) recordTrace(now);

    switch (rs) {
      case RS_PRE_REST:
        if (atRest()) {
          if (phase == TP_CHECK) {
            home = control.measured;
            logf("Readiness OK: motor, encoder and controller ready. Home = %.3f deg.", home);
            logf("Safety: hard window home +/-%.0f deg, stall check %.1f deg, candidate abort "
                 "at %.0f%% overshoot or %u target crossings, %.0f s step timeout.",
                 TUNE_EXCURSION_DEG, TUNE_STALL_DIVERGENCE_DEG,
                 TUNE_OVERSHOOT_ABORT_FRAC * 100, TUNE_OSC_ABORT_CROSSINGS,
                 TUNE_STEP_TIMEOUT_MS / 1000.0);
            rs = RS_IDLE;
            phase = TP_P;
            sub = 0;
            return planNext();
          }
          applyGains(run.g);
          rs = RS_APPLY_REST;
          rsSince = now;
          setStatus("#%u: gains applied, PID state reset; waiting for rest", run.id);
        } else if (now - rsSince > TUNE_REST_TIMEOUT_MS) {
          return endSession(END_CRITICAL, "tuning: shaft did not come to rest");
        }
        break;
      case RS_APPLY_REST:
        if (atRest()) {
          startStep(0);
        } else if (now - rsSince > TUNE_REST_TIMEOUT_MS) {
          return endSession(END_CRITICAL, "tuning: shaft did not settle after gain change");
        }
        break;
      case RS_STEP: {
        const int r = updateStep(now);
        if (r == STEP_CONTINUE) break;
        if (r == STEP_CRITICAL) return endSession(END_CRITICAL, faultText);
        if (r == STEP_UNSTABLE) {
          run.e.unstable = true;
          strlcpy(run.e.reason, stepReason, sizeof run.e.reason);
          finishExperiment();
          // Recover with the last measured-safe gains, back to home.
          applyGains(safe);
          commandTarget(home);
          rs = RS_RECOVER;
          rsSince = now;
          setStatus("Candidate rejected; restoring safe gains and returning home");
          break;
        }
        accumulateStep();
        if (run.stepIdx + 1 < run.nTargets) {
          startStep(run.stepIdx + 1);
        } else {
          finishExperiment();
          rs = RS_IDLE;
          return planNext();
        }
        break;
      }
      case RS_RECOVER:
        if (atRest()) {
          logf("  Back at home with safe gains (Kp=%.4g Ki=%.4g Kd=%.4g).", safe.kp,
               safe.ki, safe.kd);
          rs = RS_IDLE;
          return planNext();
        } else if (now - rsSince > TUNE_REST_TIMEOUT_MS) {
          return endSession(END_CRITICAL, "tuning: could not recover after rejected candidate");
        }
        break;
      case RS_IDLE:
        return planNext();
    }
  }

  // ---------------- JSON ----------------
  static void num(JsonObject o, const char *k, double v) {
    if (isfinite(v))
      o[k] = v;
    else
      o[k] = nullptr;
  }
  static void putGains(JsonObject o, const Gains &g) {
    o["kp"] = g.kp;
    o["ki"] = g.ki;
    o["kd"] = g.kd;
  }
  static const char *evalStatus(const Eval &e) {
    if (!e.done) return "running";
    if (e.aborted) return "aborted";
    if (e.unstable) return "rejected (unstable)";
    if (e.acceptable) return "acceptable";
    return "not acceptable";
  }
  static void putEval(JsonObject o, const Eval &e) {
    num(o, "rise", e.rise);
    num(o, "overshoot", e.overshoot);
    num(o, "settling", e.settling);
    num(o, "sse", e.sse);
    num(o, "satFrac", e.satFrac);
    num(o, "score", e.score);
    o["crossings"] = e.crossings;
    o["reversals"] = e.reversals;
    o["settledSteps"] = e.settledSteps;
    o["steps"] = e.steps;
    o["status"] = evalStatus(e);
    o["reason"] = e.reason;
  }

  void writeJson(JsonDocument &doc, uint32_t logSince, uint32_t traceSince,
                 uint32_t expSince) {
    doc["active"] = active;
    doc["session"] = session;
    doc["phase"] = TUNE_PHASE_NAMES[phase];
    doc["status"] = status;
    doc["experiment"] = expNo;
    doc["experimentRunning"] = expRunning;
    doc["experimentStatus"] = expRunning ? "running" : expCount ? evalStatus(exps[expCount - 1].e) : "none";
    putGains(doc["current"].to<JsonObject>(), current);
    putGains(doc["original"].to<JsonObject>(), original);
    if (haveBest) {
      JsonObject b = doc["best"].to<JsonObject>();
      putGains(b, best);
      num(b, "score", bestScore);
      b["validated"] = bestValidated;
    } else {
      doc["best"] = nullptr;
    }
    JsonObject live = doc["live"].to<JsonObject>();
    num(live, "rise", liveRise);
    num(live, "overshoot", liveOver);
    num(live, "settling", liveSettle);
    num(live, "sse", liveSse);
    doc["result"] = result;
    if (haveApplied)
      putGains(doc["applied"].to<JsonObject>(), applied);
    else
      doc["applied"] = nullptr;
    if (savedValid)
      putGains(doc["saved"].to<JsonObject>(), saved);
    else
      doc["saved"] = nullptr;

    // Log lines newer than the client's cursor.
    doc["logSeq"] = logSeq;
    JsonArray lg = doc["log"].to<JsonArray>();
    uint32_t from = logSince;
    if (logSeq > TUNE_LOG_LINES && from < logSeq - TUNE_LOG_LINES) from = logSeq - TUNE_LOG_LINES;
    if (from > logSeq) from = logSeq > TUNE_LOG_LINES ? logSeq - TUNE_LOG_LINES : 0;
    for (uint32_t s = from; s < logSeq; ++s) lg.add(logs[s % TUNE_LOG_LINES]);
    doc["logFrom"] = from;

    // Trace (target/encoder) samples newer than the client's cursor.
    doc["traceSeq"] = traceSeq;
    uint32_t tf = traceSince;
    const uint32_t oldest = traceSeq > TUNE_TRACE_CAP ? traceSeq - TUNE_TRACE_CAP : 0;
    if (tf < oldest || tf > traceSeq) tf = oldest;
    if (traceSeq - tf > TUNE_TRACE_RETURN) tf = traceSeq - TUNE_TRACE_RETURN;
    JsonArray tt = doc["tt"].to<JsonArray>(), tg = doc["tg"].to<JsonArray>(),
              tm = doc["tm"].to<JsonArray>(), te = doc["te"].to<JsonArray>();
    for (uint32_t s = tf; s < traceSeq; ++s) {
      const TracePt &p = trace[s % TUNE_TRACE_CAP];
      tt.add(p.t);
      tg.add(serialized(String(p.target, 3)));
      tm.add(serialized(String(p.measured, 3)));
      te.add(p.exp);
    }

    // Experiment records from index expSince (the last one may still change).
    JsonArray ex = doc["experiments"].to<JsonArray>();
    for (uint32_t i = expSince; i < expCount; ++i) {
      const Exp &x = exps[i];
      JsonObject o = ex.add<JsonObject>();
      o["index"] = i;
      o["id"] = x.id;
      o["phase"] = TUNE_PHASE_NAMES[x.phase];
      o["validation"] = x.validation;
      putGains(o, x.g);
      putEval(o, x.e);
    }
    doc["experimentCount"] = expCount;

    JsonArray rw = doc["comparison"].to<JsonArray>();
    for (const Row &r : rows) {
      if (!r.present) continue;
      JsonObject o = rw.add<JsonObject>();
      o["name"] = r.name;
      putGains(o, r.g);
      putEval(o, r.e);
    }
  }

 private:
  enum : uint8_t { RS_IDLE, RS_PRE_REST, RS_APPLY_REST, RS_STEP, RS_RECOVER };
  enum : uint8_t { PU_NONE, PU_BASE, PU_SEARCH, PU_PROBE, PU_VALIDATE };
  enum : uint8_t { END_CANCEL, END_CRITICAL, END_EXTERNAL_FAULT, END_FAIL, END_DONE };
  enum : int { STEP_CONTINUE, STEP_DONE, STEP_UNSTABLE, STEP_CRITICAL };

  // Adaptive multiplicative line search over one gain. It first tests `first`
  // (and `alt` if that did not help), keeps moving in the improving direction
  // while results improve, then refines around the best value with a smaller
  // factor. All comparisons are done by the planner on measured scores.
  struct LineSearch {
    uint8_t w = 0, stage = 5, steps = 0, maxSteps = 0;
    int8_t dir = 1;
    double startV = 0, first = 0, alt = 0, factor = 2, lo = 0, hi = 0, x = 0,
           pending = 0, base = 0;
    void begin(uint8_t w_, double startV_, double first_, double alt_, double f,
               uint8_t maxS, double lo_, double hi_) {
      w = w_; startV = startV_; first = first_; alt = alt_; factor = f;
      maxSteps = maxS; lo = lo_; hi = hi_; stage = 0; steps = 0; dir = 1;
    }
    bool next(double bestV, double &v) {
      for (;;) {
        switch (stage) {
          case 0: v = pending = first; return true;
          case 1: v = pending = alt; return true;
          case 2:
            if (steps >= maxSteps) { stage = 3; break; }
            pending = dir > 0 ? x * factor : x / factor;
            if (pending < lo || pending > hi) { stage = 3; break; }
            v = pending;
            return true;
          case 3:
            base = bestV;
            if (base <= 0) { stage = 5; break; }
            pending = base * sqrt(factor);
            if (pending > hi) { stage = 4; break; }
            v = pending;
            return true;
          case 4:
            pending = base / sqrt(factor);
            if (pending < lo) { stage = 5; break; }
            v = pending;
            return true;
          default: return false;
        }
      }
    }
    void report(bool improved) {
      switch (stage) {
        case 0:
          if (improved) { x = first; dir = first >= startV ? 1 : -1; stage = 2; }
          else stage = alt > 0 ? 1 : 3;
          break;
        case 1:
          if (improved) { x = alt; dir = alt < first ? -1 : 1; stage = 2; }
          else stage = 3;
          break;
        case 2: ++steps; if (improved) x = pending; else stage = 3; break;
        case 3: stage = 4; break;
        case 4: stage = 5; break;
      }
    }
  };

  struct Run {
    uint16_t id = 0;
    Gains g;
    double targets[4];
    uint8_t nTargets = 0, stepIdx = 0;
    Eval e;
    // accumulators
    float scoreSum = 0, riseSum = 0, settleSum = 0, sseSum = 0, satSum = 0;
    uint8_t riseN = 0;
    int16_t recIdx = -1;
  } run;

  struct StepTrack {
    double start = 0, target = 0, size = 0, sign = 1, band = 0, peak = 0, sseSum = 0;
    int64_t startSteps = 0;
    uint32_t t0 = 0, rise10 = 0, bandStart = 0, samples = 0, satSamples = 0, sseN = 0;
    bool have10 = false, have90 = false, inBand = false;
    int8_t crossState = 1, speedSign = 0;
    Eval e;
  } st;

  bool cancelReq = false;
  char cancelReason[64] = "";
  char faultText[80] = "";
  char stepReason[64] = "";
  uint8_t rs = RS_IDLE, purpose = PU_NONE, sub = 0;
  uint32_t rsSince = 0, seenControlUs = 0, tickCount = 0;
  uint8_t searchExperiments = 0;
  bool budgetLogged = false;
  double home = 0;
  Gains safe;
  Cand bestC, bestP, bestPI, bestPID, finalC;
  LineSearch ls;
  double probeV[6];
  uint8_t probeW[6], probeCount = 0, probeIdx = 0;
  Gains tested[64];
  uint8_t testedCount = 0;
  Eval valRuns[5];
  Gains valGains[5];

  // ---------------- helpers ----------------
  void logf(const char *fmt, ...) {
    char line[TUNE_LOG_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    Serial.print("[TUNE] ");
    Serial.println(line);
    strlcpy(logs[logSeq % TUNE_LOG_LINES], line, TUNE_LOG_LEN);
    ++logSeq;
  }
  void setStatus(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(status, sizeof status, fmt, ap);
    va_end(ap);
  }
  void clearLive() { liveRise = liveOver = liveSettle = liveSse = NAN; }

  static double &gain(Gains &g, uint8_t w) { return w == 0 ? g.kp : w == 1 ? g.ki : g.kd; }
  static double gainOf(const Gains &g, uint8_t w) { return w == 0 ? g.kp : w == 1 ? g.ki : g.kd; }
  static const char *gainName(uint8_t w) { return w == 0 ? "Kp" : w == 1 ? "Ki" : "Kd"; }

  void applyGains(const Gains &g) {
    control.kp = g.kp;
    control.ki = g.ki;
    control.kd = g.kd;
    // Clean PID state for the new gains: integral and derivative history are
    // cleared so neither carries over from the previous candidate.
    resetPid();
    current = g;
  }

  void commandTarget(double target) {
    control.target = target;
    beginMove();  // resets integral/derivative history, like a dashboard move
  }

  bool atRest() const {
    return control.settled && fabs(control.target - control.measured) <= TOLERANCE;
  }

  void recordTrace(uint32_t now) {
    TracePt &p = trace[traceSeq % TUNE_TRACE_CAP];
    p.t = now;
    p.target = static_cast<float>(control.target - home);
    p.measured = static_cast<float>(control.measured - home);
    p.exp = expRunning ? run.id : 0;
    ++traceSeq;
  }

  static bool sameGains(const Gains &a, const Gains &b) {
    auto close = [](double x, double y) {
      return fabs(x - y) <= 0.02 * fmax(fabs(x), fabs(y)) + 1e-9;
    };
    return close(a.kp, b.kp) && close(a.ki, b.ki) && close(a.kd, b.kd);
  }
  bool isTested(const Gains &g) const {
    for (uint8_t i = 0; i < testedCount; ++i)
      if (sameGains(tested[i], g)) return true;
    return false;
  }
  void markTested(const Gains &g) {
    if (testedCount < 64) tested[testedCount++] = g;
  }

  static bool better(const Eval &a, const Eval &b) {
    if (!a.acceptable) return false;
    if (!b.acceptable) return true;
    return a.score < b.score * (1.0f - TUNE_MIN_IMPROVEMENT);
  }

  // Lower is better. Weights follow the priorities: instability is excluded
  // outright; then steady-state error, settling time, overshoot, oscillation,
  // motor effort (command reversals, time at the speed limit).
  static float stepScore(const Eval &e) {
    float j = e.settling + 2.0f * e.sse + 0.03f * e.overshoot + 0.2f * e.crossings +
              0.02f * e.reversals + 0.3f * e.satFrac;
    if (!e.settledSteps) j += 5.0f;
    return j;
  }
  static bool acceptableEval(const Eval &e) {
    return e.ok && e.settledSteps == e.steps && e.overshoot <= TUNE_OK_OVERSHOOT_PCT &&
           e.crossings <= TUNE_OK_CROSSINGS && e.reversals <= TUNE_OK_REVERSALS;
  }

  // ---------------- one step of an experiment ----------------
  void startStep(uint8_t idx) {
    run.stepIdx = idx;
    st = StepTrack();
    st.start = control.measured;
    st.target = run.targets[idx];
    const double dist = st.target - st.start;
    st.size = fabs(dist);
    st.sign = dist >= 0 ? 1 : -1;
    st.band = fmax(0.02 * st.size, TOLERANCE);
    st.crossState = dist >= 0 ? 1 : -1;
    st.startSteps = currentStep;
    st.e.steps = 1;
    commandTarget(st.target);
    st.t0 = millis();
    rs = RS_STEP;
    clearLive();
    setStatus("#%u step %u/%u: %+.1f deg -> %+.1f deg, measuring response", run.id,
              idx + 1, run.nTargets, st.start - home, st.target - home);
    logf("  Step %u/%u: target %+.1f deg (from home). Measuring response...", idx + 1,
         run.nTargets, st.target - home);
  }

  int updateStep(uint32_t now) {
    const uint32_t t = now - st.t0;
    const double meas = control.measured;
    const double err = st.target - meas;
    const double progress = st.sign * (meas - st.start);
    const double over = st.sign * (meas - st.target);
    Eval &e = st.e;

    // Commanded steps vs encoder: a growing gap means the motor lost sync.
    const double commanded = static_cast<double>(currentStep - st.startSteps) * DEGREES_PER_STEP;
    const double divergence = commanded - (meas - st.start);
    if (fabs(divergence) > TUNE_STALL_DIVERGENCE_DEG) {
      snprintf(faultText, sizeof faultText,
               "tuning: stall/missed steps (%.1f deg commanded vs encoder)", divergence);
      return STEP_CRITICAL;
    }

    if (!st.have10 && progress >= 0.1 * st.size) { st.have10 = true; st.rise10 = t; }
    if (!st.have90 && progress >= 0.9 * st.size) {
      st.have90 = true;
      e.rise = (t - st.rise10) / 1000.0f;
    }
    if (over > st.peak) st.peak = over;
    if (st.have90) {
      const int8_t s = err > TUNE_CROSS_HYST_DEG ? 1 : err < -TUNE_CROSS_HYST_DEG ? -1 : 0;
      if (s && s != st.crossState) { ++e.crossings; st.crossState = s; }
    }
    if (over > TUNE_OVERSHOOT_ABORT_FRAC * st.size) {
      snprintf(stepReason, sizeof stepReason, "overshoot above %.0f%% of the step",
               TUNE_OVERSHOOT_ABORT_FRAC * 100);
      return STEP_UNSTABLE;
    }
    if (e.crossings >= TUNE_OSC_ABORT_CROSSINGS) {
      snprintf(stepReason, sizeof stepReason, "oscillation (%u target crossings)", e.crossings);
      return STEP_UNSTABLE;
    }

    ++st.samples;
    if (fabs(control.output) >= MAX_SPEED) ++st.satSamples;
    if (fabs(control.speed) >= MIN_STEP_RATE) {
      const int8_t sg = control.speed > 0 ? 1 : -1;
      if (st.speedSign && sg != st.speedSign) ++e.reversals;
      st.speedSign = sg;
    }

    if (fabs(err) <= st.band) {
      if (!st.inBand) {
        st.inBand = true;
        st.bandStart = t;
        st.sseSum = 0;
        st.sseN = 0;
      }
      if (t - st.bandStart >= TUNE_SETTLE_HOLD_MS / 2) {
        st.sseSum += err;
        ++st.sseN;
      }
    } else {
      st.inBand = false;
    }

    if ((st.samples % 10) == 0 && st.have90) {
      liveRise = e.rise;
      liveOver = fmax(0.0, st.peak) / fmax(st.size, 1e-9) * 100.0;
    }

    bool finished = false;
    if (st.inBand && control.settled && t - st.bandStart >= TUNE_SETTLE_HOLD_MS) {
      e.settledSteps = 1;
      e.settling = st.bandStart / 1000.0f;
      e.sse = st.sseN ? fabs(st.sseSum / st.sseN) : fabs(err);
      finished = true;
    } else if (t >= TUNE_STEP_TIMEOUT_MS) {
      e.settledSteps = 0;
      e.settling = t / 1000.0f;
      e.sse = fabs(err);
      finished = true;
    }
    if (!finished) return STEP_CONTINUE;

    e.ok = true;
    e.overshoot = st.size > 0 ? fmax(0.0, st.peak) / st.size * 100.0 : 0;
    e.satFrac = st.samples ? static_cast<float>(st.satSamples) / st.samples : 0;
    e.score = stepScore(e);
    liveRise = e.rise;
    liveOver = e.overshoot;
    liveSettle = e.settling;
    liveSse = e.sse;
    return STEP_DONE;
  }

  void accumulateStep() {
    const Eval &s = st.e;
    Eval &a = run.e;
    ++a.steps;
    a.settledSteps += s.settledSteps;
    if (isfinite(s.rise)) { run.riseSum += s.rise; ++run.riseN; }
    run.settleSum += s.settling;
    run.sseSum += s.sse;
    run.satSum += s.satFrac;
    run.scoreSum += s.score;
    a.overshoot = isfinite(a.overshoot) ? fmax(a.overshoot, s.overshoot) : s.overshoot;
    if (s.crossings > a.crossings) a.crossings = s.crossings;
    if (s.reversals > a.reversals) a.reversals = s.reversals;
    char settle[24];
    if (s.settledSteps)
      snprintf(settle, sizeof settle, "%.2f s", s.settling);
    else
      snprintf(settle, sizeof settle, "not settled (%.1f s)", s.settling);
    logf("    Rise %s s | Overshoot %.1f %% | Settling %s | SS error %.3f deg | "
         "crossings %u | reversals %u",
         isfinite(s.rise) ? String(s.rise, 2).c_str() : "n/a", s.overshoot, settle, s.sse,
         s.crossings, s.reversals);
  }

  // ---------------- experiment lifecycle ----------------
  void startExperiment(const Gains &g, uint8_t why, bool validation) {
    run = Run();
    run.id = ++expNo;
    run.g = g;
    if (validation) {
      run.targets[0] = home + TUNE_STEP_DEG;
      run.targets[1] = home;
      run.targets[2] = home + TUNE_SMALL_STEP_DEG;
      run.targets[3] = home;
      run.nTargets = 4;
    } else {
      run.targets[0] = home + TUNE_STEP_DEG;
      run.targets[1] = home;
      run.nTargets = 2;
      ++searchExperiments;
    }
    purpose = why;
    markTested(g);
    if (expCount < TUNE_MAX_EXPS) {
      Exp &x = exps[expCount];
      x = Exp();
      x.id = run.id;
      x.phase = phase;
      x.validation = validation;
      x.g = g;
      run.recIdx = expCount++;
    }
    expRunning = true;
    logf("Experiment #%u [%s]: testing Kp=%.4g, Ki=%.4g, Kd=%.4g", run.id,
         TUNE_PHASE_NAMES[phase], g.kp, g.ki, g.kd);
    setStatus("#%u: verifying safety limits and rest before applying gains", run.id);
    rs = RS_PRE_REST;
    rsSince = millis();
  }

  void finishExperiment() {
    Eval &a = run.e;
    if (!a.unstable && a.steps == run.nTargets) {
      a.ok = true;
      a.rise = run.riseN ? run.riseSum / run.riseN : NAN;
      a.settling = run.settleSum / a.steps;
      a.sse = run.sseSum / a.steps;
      a.satFrac = run.satSum / a.steps;
      a.score = run.scoreSum / a.steps;
      a.acceptable = acceptableEval(a);
      if (!a.acceptable) {
        if (a.settledSteps < a.steps) strlcpy(a.reason, "did not settle in time", sizeof a.reason);
        else if (a.overshoot > TUNE_OK_OVERSHOOT_PCT) strlcpy(a.reason, "overshoot above 10%", sizeof a.reason);
        else if (a.crossings > TUNE_OK_CROSSINGS) strlcpy(a.reason, "too oscillatory", sizeof a.reason);
        else strlcpy(a.reason, "command jitter (too many reversals)", sizeof a.reason);
      }
      logf("  Result #%u: score %.3f (%s%s%s)", run.id, a.score,
           a.acceptable ? "acceptable" : "not acceptable", a.reason[0] ? ": " : "", a.reason);
    } else {
      a.score = INFINITY;
      if (a.unstable) a.overshoot = fmax(isfinite(a.overshoot) ? a.overshoot : 0,
                                         fmax(0.0, st.peak) / fmax(st.size, 1e-9) * 100);
      logf("  Result #%u: REJECTED (%s). Experiment stopped early.", run.id, a.reason);
    }
    a.done = true;
    if (run.recIdx >= 0) exps[run.recIdx].e = a;
    expRunning = false;
    onResult(a);
  }

  void abortRunningExperiment(const char *why) {
    if (!expRunning) return;
    run.e.aborted = true;
    run.e.done = true;
    strlcpy(run.e.reason, why, sizeof run.e.reason);
    if (run.recIdx >= 0) exps[run.recIdx].e = run.e;
    expRunning = false;
  }

  // ---------------- planner ----------------
  void noteBest(const Cand &c, const char *what) {
    best = c.g;
    bestScore = c.e.score;
    haveBest = true;
    bestValidated = false;
    if (c.e.acceptable) safe = c.g;  // measured to be well behaved
    logf("  New best %s: Kp=%.4g Ki=%.4g Kd=%.4g (score %.3f).", what, c.g.kp, c.g.ki,
         c.g.kd, c.e.score);
  }

  void onResult(const Eval &e) {
    switch (purpose) {
      case PU_BASE:
        bestC.g = run.g;
        bestC.e = e;
        if (e.acceptable) noteBest(bestC, "P candidate");
        break;
      case PU_SEARCH:
      case PU_PROBE: {
        const bool improved = better(e, bestC.e);
        // While no acceptable candidate exists yet (e.g. Kp=40 overshoots), a
        // less-bad result still steers the search, but is not shown as "best".
        const bool lessBad = !improved && !bestC.e.acceptable && !e.acceptable &&
                             e.score < bestC.e.score;
        if (improved) {
          bestC.g = run.g;
          bestC.e = e;
          noteBest(bestC, TUNE_PHASE_NAMES[phase]);
        } else if (lessBad) {
          bestC.g = run.g;
          bestC.e = e;
          logf("  Still not acceptable, but closer: continuing in this direction.");
        } else {
          logf("  Not better than current best (Kp=%.4g Ki=%.4g Kd=%.4g, score %.3f).",
               bestC.g.kp, bestC.g.ki, bestC.g.kd, bestC.e.score);
        }
        if (purpose == PU_SEARCH) ls.report(improved || lessBad);
        break;
      }
      case PU_VALIDATE:
        if (sub > 0 && sub <= 5) valRuns[sub - 1] = e;
        break;
    }
    purpose = PU_NONE;
  }

  bool budgetLeft() {
    if (searchExperiments < TUNE_MAX_SEARCH_EXPERIMENTS) return true;
    if (!budgetLogged) {
      logf("Experiment budget (%u) reached; finishing with the best result so far.",
           TUNE_MAX_SEARCH_EXPERIMENTS);
      budgetLogged = true;
    }
    return false;
  }

  bool nextSearch() {
    double v;
    while (ls.next(gainOf(bestC.g, ls.w), v)) {
      Gains g = bestC.g;
      gain(g, ls.w) = v;
      if (isTested(g)) { ls.report(false); continue; }
      if (!budgetLeft()) { ls.stage = 5; return false; }
      logf("Selecting next %s candidate: %.4g", gainName(ls.w), v);
      startExperiment(g, PU_SEARCH, false);
      return true;
    }
    return false;
  }

  void setProbes(uint8_t w, double factor) {
    const double v = gainOf(bestC.g, w);
    if (v <= 0) return;
    if (probeCount < 6) { probeW[probeCount] = w; probeV[probeCount++] = v * factor; }
    if (probeCount < 6) { probeW[probeCount] = w; probeV[probeCount++] = v / factor; }
  }

  bool nextProbe() {
    while (probeIdx < probeCount) {
      Gains g = bestC.g;
      const uint8_t w = probeW[probeIdx];
      gain(g, w) = probeV[probeIdx++];
      if (w == 0 && (g.kp < TUNE_KP_MIN || g.kp > TUNE_KP_MAX)) continue;
      if (isTested(g)) continue;
      if (!budgetLeft()) return false;
      logf("Fine adjustment of %s only: %.4g -> %.4g", gainName(w), gainOf(bestC.g, w),
           gainOf(g, w));
      startExperiment(g, PU_PROBE, false);
      return true;
    }
    return false;
  }

  void planNext() {
    for (;;) {
      switch (phase) {
        case TP_P:
          if (sub == 0) {
            logf("Phase 1: Proportional tuning (Ki = 0, Kd = 0).");
            logf("Starting at Kp = %.0f: the command is clamped to +/-%.0f steps/s and "
                 "%.0f steps/s^2 by the controller, so it stays inside existing limits.",
                 TUNE_START_KP, MAX_SPEED, MAX_ACCEL);
            sub = 1;
            startExperiment({TUNE_START_KP, 0, 0}, PU_BASE, false);
            return;
          }
          if (sub == 1) {
            const Eval &e = bestC.e;
            const bool aggressive = e.unstable || (e.ok && (e.overshoot > TUNE_OK_OVERSHOOT_PCT ||
                                                            e.crossings > TUNE_OK_CROSSINGS));
            if (aggressive) {
              logf("Kp=%.0f overshoots/oscillates: decreasing Kp.", TUNE_START_KP);
              ls.begin(0, TUNE_START_KP, TUNE_START_KP / 1.5, -1, 1.5, 4, TUNE_KP_MIN, TUNE_KP_MAX);
            } else {
              logf(e.ok && e.settledSteps < e.steps
                       ? "Kp=%.0f is stable but slow: cautiously increasing Kp."
                       : "Kp=%.0f is stable: checking a higher and a lower Kp.",
                   TUNE_START_KP);
              ls.begin(0, TUNE_START_KP, TUNE_START_KP * 1.5, TUNE_START_KP / 1.5, 1.5, 3,
                       TUNE_KP_MIN, TUNE_KP_MAX);
            }
            sub = 2;
          }
          if (nextSearch()) return;
          if (!bestC.e.acceptable)
            return endSession(END_FAIL, "no acceptable proportional gain was found");
          bestP = bestC;
          logf("Best P gain found: Kp_best_P = %.4g (score %.3f).", bestP.g.kp, bestP.e.score);
          phase = TP_PI;
          sub = 0;
          break;

        case TP_PI:
          if (sub == 0) {
            const double seed = bestC.g.kp * 0.025;
            logf("Phase 2: Integral tuning (Kp = %.4g, Kd = 0). First Ki candidate %.4g.",
                 bestC.g.kp, seed);
            ls.begin(1, 0, seed, seed / 2, 2.0, 3, seed / 4.01, bestC.g.kp * 0.5);
            sub = 1;
          }
          if (sub == 1) {
            if (nextSearch()) return;
            probeCount = probeIdx = 0;
            if (bestC.g.ki > 0) {
              logf("Promising Ki = %.4g. Small Kp refinement with Ki fixed.", bestC.g.ki);
              setProbes(0, 1.15);
            } else {
              logf("Integral action gave no measurable improvement: keeping Ki = 0.");
            }
            sub = 2;
          }
          if (nextProbe()) return;
          bestPI = bestC;
          logf("Best PI: Kp_best_PI = %.4g, Ki_best_PI = %.4g (score %.3f).", bestPI.g.kp,
               bestPI.g.ki, bestPI.e.score);
          phase = TP_PID;
          sub = 0;
          break;

        case TP_PID:
          if (sub == 0) {
            const double seed = bestC.g.kp * 0.00625;
            logf("Phase 3: Derivative tuning (Kp = %.4g, Ki = %.4g). First Kd candidate %.4g.",
                 bestC.g.kp, bestC.g.ki, seed);
            logf("D acts on the filtered measured rate, not the error, so target changes "
                 "cause no derivative kick.");
            ls.begin(2, 0, seed, seed / 2, 2.0, 3, seed / 4.01, bestC.g.kp * 0.1);
            sub = 1;
          }
          if (nextSearch()) return;
          if (bestC.g.kd <= 0) logf("Derivative gave no measurable improvement: keeping Kd = 0.");
          bestPID = bestC;
          logf("Best PID: Kp=%.4g Ki=%.4g Kd=%.4g (score %.3f).", bestPID.g.kp, bestPID.g.ki,
               bestPID.g.kd, bestPID.e.score);
          phase = TP_FINAL;
          sub = 0;
          break;

        case TP_FINAL:
          if (sub == 0) {
            logf("Phase 4: Final optimization (one gain changed per experiment).");
            probeCount = probeIdx = 0;
            for (uint8_t w = 0; w < 3; ++w) setProbes(w, 1.1);
            sub = 1;
          }
          if (nextProbe()) return;
          finalC = bestC;
          safe = finalC.g;
          logf("Final candidate: Kp=%.4g Ki=%.4g Kd=%.4g (score %.3f).", finalC.g.kp,
               finalC.g.ki, finalC.g.kd, finalC.e.score);
          phase = TP_VALIDATE;
          sub = 0;
          break;

        case TP_VALIDATE:
          if (sub == 0) {
            logf("Phase 5: Validation. Each configuration: +%.0f, back, +%.0f, back "
                 "(same protocol for all). Final candidate is run twice.",
                 TUNE_STEP_DEG, TUNE_SMALL_STEP_DEG);
            valGains[0] = original;
            valGains[1] = bestP.g;
            valGains[2] = bestPI.g;
            valGains[3] = finalC.g;
            valGains[4] = finalC.g;
          }
          if (sub < 5) {
            static const char *const names[] = {"Original PID", "Best P", "Best PI",
                                                "Final PID", "Final PID (repeat)"};
            logf("Validating %s.", names[sub]);
            ++sub;
            startExperiment(valGains[sub - 1], PU_VALIDATE, true);
            return;
          }
          return concludeValidation();

        default:
          return;
      }
    }
  }

  static Eval mergeRuns(const Eval &a, const Eval &b) {
    Eval m = a;
    if (!a.ok || !b.ok) {
      m.ok = false;
      m.acceptable = false;
      m.score = INFINITY;
      strlcpy(m.reason, a.ok ? b.reason : a.reason, sizeof m.reason);
      m.unstable = a.unstable || b.unstable;
      return m;
    }
    m.rise = (a.rise + b.rise) / 2;
    m.overshoot = fmax(a.overshoot, b.overshoot);
    m.settling = (a.settling + b.settling) / 2;
    m.sse = (a.sse + b.sse) / 2;
    m.satFrac = (a.satFrac + b.satFrac) / 2;
    m.score = (a.score + b.score) / 2;
    m.crossings = max(a.crossings, b.crossings);
    m.reversals = max(a.reversals, b.reversals);
    m.steps = a.steps + b.steps;
    m.settledSteps = a.settledSteps + b.settledSteps;
    m.acceptable = a.acceptable && b.acceptable;
    if (!m.acceptable) strlcpy(m.reason, a.acceptable ? b.reason : a.reason, sizeof m.reason);
    return m;
  }

  void concludeValidation() {
    rows[0] = {"Original PID", true, original, valRuns[0]};
    rows[1] = {"Best P", true, bestP.g, valRuns[1]};
    rows[2] = {"Best PI", true, bestPI.g, valRuns[2]};
    rows[3] = {"Final PID", true, finalC.g, mergeRuns(valRuns[3], valRuns[4])};
    if (valRuns[3].ok && valRuns[4].ok) {
      const float spread = fabs(valRuns[3].score - valRuns[4].score) /
                           fmax(0.001f, (valRuns[3].score + valRuns[4].score) / 2);
      logf("Final PID repeatability: scores %.3f and %.3f (%.0f%% spread).",
           valRuns[3].score, valRuns[4].score, spread * 100);
    }
    for (int i = 0; i < 4; ++i) {
      const Eval &e = rows[i].e;
      logf("  %s: Kp=%.4g Ki=%.4g Kd=%.4g | overshoot %.1f %% | settling %.2f s | "
           "SS error %.3f deg | score %.3f | %s",
           rows[i].name, rows[i].g.kp, rows[i].g.ki, rows[i].g.kd, e.overshoot, e.settling,
           e.sse, e.score, evalStatus(e));
    }
    // The final candidate wins unless another configuration is measurably
    // better (same 3 % margin as the search), so run-to-run noise between
    // identical gains does not decide the outcome.
    int winner = rows[3].e.acceptable ? 3 : -1;
    for (int i : {2, 1, 0}) {
      if (winner < 0 ? rows[i].e.acceptable : better(rows[i].e, rows[winner].e)) winner = i;
    }
    if (winner < 0)
      return endSession(END_FAIL, "validation failed: no configuration passed every test");

    applied = rows[winner].g;
    haveApplied = true;
    best = applied;
    bestScore = rows[winner].e.score;
    haveBest = true;
    bestValidated = true;
    applyGains(applied);
    commandTarget(home);

    Preferences p;
    bool savedOk = false;
    if (p.begin("pidtune", false)) {
      savedOk = p.putDouble("kp", applied.kp) && p.putDouble("ki", applied.ki) &&
                p.putDouble("kd", applied.kd);
      if (savedOk) p.putBool("valid", true);
      p.end();
    }
    if (savedOk) {
      saved = applied;
      savedValid = true;
    }

    if (winner == 0) {
      snprintf(result, sizeof result,
               "Validation complete. The original gains scored best, so they were kept: "
               "Kp=%.4g Ki=%.4g Kd=%.4g.", applied.kp, applied.ki, applied.kd);
    } else {
      snprintf(result, sizeof result,
               "Validation complete. Applied %s gains: Kp=%.4g Ki=%.4g Kd=%.4g "
               "(score %.3f vs original %s).",
               rows[winner].name, applied.kp, applied.ki, applied.kd, rows[winner].e.score,
               rows[0].e.acceptable ? String(rows[0].e.score, 3).c_str() : "n/a");
    }
    logf("%s", result);
    logf(savedOk ? "Saved to flash (NVS); these gains load at the next boot."
                 : "WARNING: could not save gains to flash (NVS).");
    logf("These are the best gains among the measured candidates, not a global optimum.");
    endSession(END_DONE, nullptr);
  }

  void endSession(uint8_t kind, const char *why) {
    switch (kind) {
      case END_DONE:
        phase = TP_DONE;
        setStatus("Complete: validated gains applied");
        break;
      case END_CANCEL:
        abortRunningExperiment("cancelled");
        phase = TP_CANCELLED;
        applyGains(original);
        {
          const bool holding = control.enabled && !control.fault;
          if (holding) commandTarget(control.measured);  // hold where it is now
          snprintf(result, sizeof result, "Tuning cancelled (%s). Original gains restored; %s.",
                   why, holding ? "motor holding position" : "drive is disabled");
        }
        logf("%s", result);
        setStatus("Cancelled");
        break;
      case END_CRITICAL:
      case END_EXTERNAL_FAULT:
        abortRunningExperiment(why);
        phase = TP_FAILED;
        // trip() keeps the pointer, so the reason must live in faultText.
        if (why != faultText) strlcpy(faultText, why, sizeof faultText);
        if (kind == END_CRITICAL && !control.fault) trip(faultText);
        if (control.enabled) stopDrive();
        control.target = control.measured;
        applyGains(original);
        snprintf(result, sizeof result,
                 "SAFETY ABORT: %s. Drive disabled, original gains restored. "
                 "Check the mechanism, then Clear Fault.", why);
        logf("%s", result);
        setStatus("Aborted for safety");
        break;
      case END_FAIL:
        abortRunningExperiment(why);
        phase = TP_FAILED;
        applyGains(original);
        if (control.enabled && !control.fault) commandTarget(home);
        snprintf(result, sizeof result,
                 "Tuning failed: %s. Original (last verified) gains restored.", why);
        logf("%s", result);
        setStatus("Failed");
        break;
    }
    rs = RS_IDLE;
    expRunning = false;
    active = false;
  }
};

AutoTuner tuner;

// ---------------- glue for pid_autotune.ino ----------------
void tunerLoadSaved() { tuner.loadSaved(); }
void tunerTick() { tuner.tick(); }
bool tunerActive() { return tuner.active; }
const char *tunerPhaseName() { return TUNE_PHASE_NAMES[tuner.phase]; }
void tunerNoteClient() { tuner.lastClientMs = millis(); }
void tunerRequestCancel(const char *reason) { tuner.requestCancel(reason); }

// Sends 409 and returns true when a manual command must wait for tuning to end.
// USB console entry points.
const char *tunerStartFromUsb() { return tuner.start(false); }
void tunerPrintSummary() { tuner.printSummary(); }
void tunerForgetSaved() { tuner.forgetSaved(); }

bool tunerRejectIfActive() {
  if (!tuner.active) return false;
  sendError(409, "Auto-tuning is running. Press Stop Tuning first.");
  return true;
}

void sendTuneJson() {
  JsonDocument doc;
  const uint32_t logSince = server.hasArg("log") ? strtoul(server.arg("log").c_str(), nullptr, 10) : 0;
  const uint32_t traceSince = server.hasArg("trace") ? strtoul(server.arg("trace").c_str(), nullptr, 10) : 0;
  const uint32_t expSince = server.hasArg("exp") ? strtoul(server.arg("exp").c_str(), nullptr, 10) : 0;
  tuner.writeJson(doc, logSince, traceSince, expSince);
  String json;
  serializeJson(doc, json);
  server.send(200, "application/json", json);
}

// GET /api/tune?log=<seq>&trace=<seq>&exp=<index>
void handleTuneStatus() {
  tunerNoteClient();
  sendTuneJson();
}

// POST /api/tune/start
void handleTuneStart() {
  tunerNoteClient();
  const char *why = tuner.start(true);
  if (why) {
    sendError(409, why);
    return;
  }
  sendTuneJson();
}

// POST /api/tune/stop
void handleTuneStop() {
  tunerNoteClient();
  if (!tuner.active) {
    sendError(409, "No tuning session is running.");
    return;
  }
  // Applied on the next control tick (within 5 ms): original gains restored,
  // motor holds its current position.
  tuner.requestCancel("Stop Tuning pressed");
  sendTuneJson();
}

// POST /api/tune/forget  -- erase saved gains (firmware defaults load at next boot)
void handleTuneForget() {
  tuner.forgetSaved();
  sendTuneJson();
}
