// USB serial command console: full control over the USB cable, no Wi-Fi needed.
//
// Open Arduino IDE -> Serial Monitor, 115200 baud, line ending "Newline" (or
// "Both NL & CR"), and type commands. Every command calls the same act*()
// functions as the web dashboard, so the safety checks are identical.
//
// The tuner's progress log ([TUNE] lines) is always printed here too.

constexpr size_t CONSOLE_LINE_MAX = 96;
char consoleBuf[CONSOLE_LINE_MAX];
size_t consoleLen = 0;
uint32_t watchPeriodMs = 0;  // 0 = off
uint32_t lastWatchMs = 0;

void consoleHelp() {
  Serial.println(F(
      "\n=== USB console (115200 baud, Newline) ===\n"
      "  help                 this list\n"
      "  status               controller state, angles, gains, Wi-Fi\n"
      "  enable | disable     energize / de-energize the drive\n"
      "  move <deg>           go to absolute angle 0..360 (shortest path)\n"
      "  jog <deg>            move relative to the current angle (e.g. jog -10)\n"
      "  steps <n>            relative driver microsteps (+/-20000)\n"
      "  x  (or stop)         E-Stop / Halt: stop and hold here; cancels tuning\n"
      "  zero                 set current angle to 0 (drive must be disabled)\n"
      "  clear                clear a fault\n"
      "  pid <kp> <ki> <kd>   set gains\n"
      "  resetint             reset the integral term\n"
      "  tune                 start automatic fine-tuning (P -> PI -> PID -> final -> validation)\n"
      "  tune stop            cancel tuning (original gains restored, motor holds)\n"
      "  tune status          phase, experiment, current/best gains, live metrics, results\n"
      "  tune forget          erase auto-tuned gains saved in flash\n"
      "  watch [ms] | watch off   stream 'target:.. encoder:.. error:.. output:..' lines\n"
      "                       (Tools -> Serial Plotter can graph them; default 100 ms)\n"));
}

void consoleBegin() {
  Serial.println(F("USB console ready. Type 'help' for commands."));
}

void consoleReply(const char *err, const char *okText) {
  if (err) {
    Serial.print(F("ERR "));
    Serial.println(err);
  } else {
    Serial.print(F("OK "));
    Serial.println(okText);
  }
}

void consoleStatus() {
  const char *state = control.fault ? "fault" : !control.enabled ? "disabled"
                      : control.settled ? "settled"
                      : fabs(control.speed) >= MIN_STEP_RATE ? "moving" : "settling";
  Serial.printf("State: %s%s%s | tuning: %s\n", state, control.fault ? " - " : "",
                control.fault ? control.faultReason : "", tunerActive() ? tunerPhaseName() : "no");
  Serial.printf("Target %.3f deg | Encoder %.3f deg | Error %.3f deg\n",
                normalizeDegrees(control.target), normalizeDegrees(control.measured),
                control.target - control.measured);
  Serial.printf("Gains Kp=%.4g Ki=%.4g Kd=%.4g | P %.1f I %.1f D %.1f | output %.1f, speed %.1f steps/s\n",
                control.kp, control.ki, control.kd, control.p, control.i, control.d,
                control.output, control.speed);
  Serial.printf("Encoder link: %s | Wi-Fi: %s\n",
                control.sensor && !lastRead.noSignal ? (lastRead.crcOk ? "OK" : "CRC error") : "NO SIGNAL",
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "not connected");
}

// Parses one number; returns false if the token is missing or not numeric.
bool consoleNumber(char *&cursor, double &out) {
  while (*cursor == ' ') ++cursor;
  if (!*cursor) return false;
  char *end = nullptr;
  out = strtod(cursor, &end);
  if (end == cursor || (*end && *end != ' ')) return false;
  cursor = end;
  return isfinite(out);
}

void consoleExec(char *line) {
  // Lower-case the command word only; trim leading spaces.
  while (*line == ' ') ++line;
  char *args = line;
  while (*args && *args != ' ') {
    *args = static_cast<char>(tolower(*args));
    ++args;
  }
  const size_t cmdLen = args - line;
  auto is = [&](const char *word) {
    return strlen(word) == cmdLen && strncmp(line, word, cmdLen) == 0;
  };
  while (*args == ' ') ++args;
  char *cursor = args;
  double a = 0, b = 0, c = 0;

  if (!cmdLen) return;
  if (is("help") || is("?")) return consoleHelp();
  if (is("status")) return consoleStatus();
  if (is("x") || is("stop") || is("halt")) {
    actHalt("E-Stop / Halt from USB console");
    return consoleReply(nullptr, "halted; holding current position");
  }
  if (is("enable")) return consoleReply(actEnable(true), "drive enabled (holding current position)");
  if (is("disable")) return consoleReply(actEnable(false), "drive disabled");
  if (is("move")) {
    if (!consoleNumber(cursor, a)) return consoleReply("usage: move <deg 0..360>", nullptr);
    return consoleReply(actMoveTo(a), "moving");
  }
  if (is("jog")) {
    if (!consoleNumber(cursor, a)) return consoleReply("usage: jog <deg>", nullptr);
    return consoleReply(actMoveTo(normalizeDegrees(normalizeDegrees(control.measured) + a)), "moving");
  }
  if (is("steps")) {
    if (!consoleNumber(cursor, a) || a != floor(a)) return consoleReply("usage: steps <integer>", nullptr);
    return consoleReply(actMoveSteps(static_cast<int64_t>(a)), "moving");
  }
  if (is("zero")) return consoleReply(actResetZero(), "current angle is now 0");
  if (is("clear")) return consoleReply(actClearFault(), "fault cleared");
  if (is("pid")) {
    if (!consoleNumber(cursor, a) || !consoleNumber(cursor, b) || !consoleNumber(cursor, c))
      return consoleReply("usage: pid <kp> <ki> <kd>", nullptr);
    return consoleReply(actSetPid(a, b, c), "gains applied");
  }
  if (is("resetint")) return consoleReply(actResetIntegral(), "integral reset");
  if (is("tune")) {
    for (char *p = args; *p; ++p) *p = static_cast<char>(tolower(*p));
    if (!*args) return consoleReply(tunerStartFromUsb(), "fine-tuning started (progress follows as [TUNE] lines)");
    if (!strcmp(args, "stop")) {
      if (!tunerActive()) return consoleReply("no tuning session is running", nullptr);
      tunerRequestCancel("Stop Tuning from USB console");
      return consoleReply(nullptr, "stopping tuning");
    }
    if (!strcmp(args, "status") || !strcmp(args, "results")) return tunerPrintSummary();
    if (!strcmp(args, "forget")) {
      if (tunerActive()) return consoleReply("stop tuning first", nullptr);
      tunerForgetSaved();
      return consoleReply(nullptr, "saved gains erased (firmware defaults load at next boot)");
    }
    return consoleReply("usage: tune | tune stop | tune status | tune forget", nullptr);
  }
  if (is("watch")) {
    if (!strcmp(args, "off")) {
      watchPeriodMs = 0;
      return consoleReply(nullptr, "watch off");
    }
    if (!*args) {
      watchPeriodMs = 100;
    } else {
      if (!consoleNumber(cursor, a) || a < 20 || a > 10000)
        return consoleReply("usage: watch [20..10000 ms] | watch off", nullptr);
      watchPeriodMs = static_cast<uint32_t>(a);
    }
    return consoleReply(nullptr, "watch on (type 'watch off' to stop)");
  }
  Serial.print(F("ERR unknown command: "));
  Serial.println(line);
  Serial.println(F("Type 'help' for the list."));
}

// Non-blocking: reads whatever bytes have arrived; runs a command per line.
void consoleTick() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (consoleLen) {
        consoleBuf[consoleLen] = 0;
        Serial.print(F("> "));
        Serial.println(consoleBuf);
        consoleExec(consoleBuf);
        consoleLen = 0;
      }
    } else if (ch >= 32 && ch < 127 && consoleLen < CONSOLE_LINE_MAX - 1) {
      consoleBuf[consoleLen++] = static_cast<char>(ch);
    }
  }
  if (watchPeriodMs && millis() - lastWatchMs >= watchPeriodMs) {
    lastWatchMs = millis();
    // label:value pairs -> Arduino IDE Serial Plotter draws one line per label.
    Serial.printf("target:%.3f encoder:%.3f error:%.3f output:%.1f\n", control.target,
                  control.measured, control.target - control.measured, control.output);
  }
}
