# Magnet-Array Encoder Reader (ESP32 + MT6835)

An open-loop angle console for an MT6835 magnetic encoder running over a
**magnet array** (many small magnets) instead of a single diametric magnet.
It is **open-loop by default** — the goal is accurate encoder readings plus
simple "turn by N degrees, clockwise or anticlockwise" moves from a web
dashboard — with an **optional auto-tuned PID** you can switch on to close the
loop (see §7).

This is a self-contained sketch in its own folder. It does **not** modify or
depend on the earlier sketches (`closedloop`, `v1_encoder_basic`, `pid_*`),
which are kept untouched as backups. The Wi-Fi + web-dashboard transport and the
MT6835/TMC5160 wiring are reused unchanged from the closed-loop sketch — only
the control logic is new.

---

## 1. The problem: single magnet vs. magnet array

The MT6835 is a 21-bit **absolute** encoder designed for **one** magnetic pole
pair. With a single diametric magnet its raw count (`0 … 2²¹ = 2,097,152`) maps
directly to one mechanical revolution:

```
single magnet:   raw 0 ───────────────────────────► raw 2²¹   = 360° mechanical
```

The magnet array presents roughly **N magnetic periods per revolution**
(≈30 here, hence the ~30× resolution claim). The raw count now sweeps the full
21-bit range **N times** per revolution:

```
magnet array:    raw 0→2²¹ repeated N times per 360°   →  ~N× finer resolution
                 but the raw value is NO LONGER absolute over a whole turn
```

So two things must change versus the single-magnet firmware:

1. **Unwrap** the periodic raw signal into a continuous count. Every sample we
   add the shortest-path delta on the 21-bit ring into a running `encContinuous`
   count, so crossing from one magnet period to the next doesn't jump.
2. **Calibrate** the scale. We cannot know degrees-per-count in advance (it
   depends on the exact array geometry), so the firmware measures it: command a
   **known** motor sweep and watch how many counts the encoder moves.
   `degrees_per_count = commanded_degrees / counts_swept`.

The stepper's own geometry (micro-steps → degrees) **is** known and trusted, so
the **target** angle is produced open-loop from step counts, and the calibrated
encoder is displayed next to it as the measured truth. No feedback loop closes
between them.

---

## 2. Assumptions

- **Only the top 14 bits of the encoder are used.** The MT6835 returns a 21-bit
  angle, but its lowest bits are noise, so the firmware drops the 7 LSBs
  (`raw >> 7`, 16384 counts per magnet period) for a quieter reading. The full
  21-bit value is still used to verify the CRC. With the ~30-period array this is
  still far finer than the ±30° task needs.
- **Stepper geometry is the length reference.** 200 full-steps/rev × 16
  micro-steps = 3200 micro-steps/rev = 0.1125°/micro-step. The commanded motor
  angle is taken as accurate; calibration ties the (finer) encoder counts to it.
  Over a 20° sweep this averages many full steps, so micro-step non-linearity
  and the odd missed step wash out.
- **"Degrees" everywhere means motor-output degrees** at the axis the encoder
  measures. Target and encoder readings share this reference, so they are
  directly comparable.
- **The encoder signal is monotonic over the working range.** The array is swept
  smoothly across ±30°, so unwrapping (shortest-path per sample) is unambiguous.
  This holds because we sample at ~2 kHz and move gently (~67°/s): the shaft
  moves far less than half a magnet period between samples.
- **Travel is limited.** The mechanism physically allows ≈±45°; the firmware
  keeps everything inside **±30° of the start position** as a safety margin, and
  clamps every command to it.
- **Boot position = absolute 0.** When the ESP32 starts (or you press *Set
  Zero*), the current position becomes 0° for both the encoder reading and the
  commanded target.
- **Same hardware/wiring as before** — see the pin table below. Wi-Fi SSID and
  password are the same as the closed-loop sketch (edit them at the top of the
  `.ino` before reusing on another network).

---

## 3. How it works (high level)

```
          ┌─────────────┐  SPI   ┌──────────────┐
  magnet  │   MT6835    │◄──────►│              │   STEP/DIR   ┌──────────┐
  array ─►│  encoder    │        │    ESP32     │─────────────►│ TMC5160  │─► stepper
          └─────────────┘        │              │   SPI config └──────────┘
                                 │  Wi-Fi + web │
                                 └──────┬───────┘
                                        │  HTTP/JSON
                                   browser dashboard
```

- **`encoderTick()`** samples the MT6835 at ~2 kHz, validates CRC, and folds each
  good reading into `encContinuous` (unwrapped count).
- **`motionStep()`** is a non-blocking open-loop step generator: it pulses
  STEP/DIR to drive `currentStep` toward `targetStep` at a gentle fixed rate.
  Positive = clockwise.
- **`calibrationTick()`** is a small state machine: record start → sweep forward
  a known angle → settle → sweep back → settle. It then computes
  `degPerCount = commanded° / average_counts` (forward and return averaged to
  cancel backlash), plus `countsPerDeg` and the resolution gain vs. a single
  magnet.
- **`/api/status`** streams everything to the dashboard ~5×/s: measured encoder
  angle, commanded target, raw count, unwrapped count, calibration scale,
  resolution gain, and field/link health.

### HTTP API

| Method & path            | Body                | Action |
|--------------------------|---------------------|--------|
| `GET /api/status`        | –                   | Full state as JSON |
| `POST /api/jog`          | `{"deltaDeg": ±x}`  | Relative move; sign = CW(+)/CCW(−) |
| `POST /api/goto`         | `{"angle": x}`      | Absolute target, relative to start |
| `POST /api/zero`         | –                   | Make here = 0° |
| `POST /api/calibrate`    | `{"sweepDeg": 20}`  | Run the calibration sweep (5–25°) |
| `POST /api/pid-autotune` | –                   | Staged auto-tune → sets Kp/Ki/Kd, then PID holds 0 |
| `POST /api/pid-enable`   | –                   | Toggle PID control on/off (open-loop otherwise) |
| `POST /api/pid-gains`    | `{"kp":..,"ki":..,"kd":..}` | Set PID gains manually |
| `POST /api/toggle-enable`| –                   | Energize / de-energize the driver |
| `POST /api/stop`         | –                   | Halt immediately |
| `POST /api/clear-fault`  | –                   | Clear a latched fault |
| `POST /api/reset-stats`  | –                   | Zero the read/CRC counters |
| `GET /api/log`           | –                   | Download the diagnostics log (plain text) |
| `POST /api/log/clear`    | –                   | Truncate the log |

All commands clamp to ±30° and are rejected while the drive is disabled, faulted,
or mid-calibration.

---

## 4. Wiring (unchanged from the previous sketches)

| Signal            | ESP32 pin |
|-------------------|-----------|
| TMC5160 STEP      | 2  |
| TMC5160 DIR       | 15 |
| TMC5160 ENABLE    | 4  (active LOW) |
| TMC5160 CS        | 5  |
| SPI MOSI (shared) | 23 |
| SPI MISO (shared) | 19 |
| SPI SCK  (shared) | 18 |
| MT6835 CS         | 22 |

The TMC5160 and MT6835 share the VSPI bus with separate chip-selects. Encoder
SPI is mode 3 at 1 MHz; `R_SENSE = 0.075Ω`, motor current 800 mA.

---

## 5. Using the dashboard

1. **Enable Drive** — energizes the TMC5160. Jog/goto/calibrate are blocked until
   this is on.
2. **Set Zero** (optional) — defines the current position as 0° for both the
   target and the encoder. (Boot already does this.)
3. **Calibrate** — with the drive enabled and the shaft near zero, set the sweep
   (default 20°) and press **Calibrate**. The motor rolls forward the sweep
   angle, returns, and the console fills in **counts/degree** and the
   **resolution gain** (expect ~30×). The encoder angle readout and gauge only
   show degrees once calibrated.
4. **Jog** — type an increment in the *Increment* box and press **CW ↻** or
   **↺ CCW**, or use the quick-jog buttons (±0.1° … ±5°). The **target** (amber)
   is the commanded angle; the **encoder** (green) is the measured truth.
5. **Go To** — type an absolute angle (−30…+30° from start) and press **Go To**.
6. **STOP** halts motion instantly; **Clear Fault** recovers after a latched
   fault; **Reset Stats** zeros the read/CRC counters.

The gauge sweeps −30°…+30° (0° straight up). The trace plots target vs. encoder
over time so you can see them track (or diverge, if steps are lost).

---

## 6. Build & run

**Requirements**

- ESP32 Arduino core (`esp32:esp32`, tested on 3.3.12)
- Libraries: **TMCStepper**, **ArduinoJson** (v7)
- A LittleFS upload plugin/tool (Arduino IDE *ESP32 Sketch Data Upload*, or
  `arduino-cli` + `mklittlefs`)

**Steps**

1. Open `encoder_array.ino` in the Arduino IDE (or use `arduino-cli`).
2. Edit `WIFI_SSID` / `WIFI_PASSWORD` near the top if needed.
3. **Upload the sketch** (flash the firmware).
4. **Upload the filesystem image** — the `data/` folder (containing
   `index.html`) must be flashed to LittleFS, or the dashboard returns
   *"Dashboard missing."*
5. Open the **Serial Monitor** at 115200 baud. It prints the TMC5160 and MT6835
   self-test results and then the dashboard IP:
   ```
   Dashboard: http://192.168.x.x
   ```
6. Open that IP in a browser on the same network.

**Command-line build (optional)**

```bash
# from the Code/ directory
arduino-cli compile --fqbn esp32:esp32:esp32 encoder_array
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 encoder_array
# then flash the LittleFS image (data/) with your preferred tool
```

---

## 7. Optional PID control (auto-tuned)

By default moves are open-loop (the encoder just reports the truth). You can also
close the loop with an **auto-tuned PID**:

1. **Calibrate** first (the PID error is in degrees, which needs the scale), and
   **Set Zero** so you're near 0°.
2. Press **PID Calibrate**. This runs a **staged auto-tune that drives the real
   motor**: it performs repeated 6° step moves and, from each measured response
   (overshoot and steady-state error), tunes one gain at a time —
   - **P stage:** raise `Kp` until a step overshoots ~15% → that's "good enough P".
   - **I stage:** with `Kp` fixed, raise `Ki` until the steady-state error is
     nulled (≤0.15°), keeping overshoot under ~30%.
   - **D stage:** with `Kp`,`Ki` fixed, raise `Kd` and keep the value that gives
     the least overshoot.

   Each trial is a genuine move, so the gains come straight from *this* motor and
   load. It takes ~1–3 minutes; every trial is logged
   (`TUNE P trial 3: Kp=… overshoot=…% ssErr=…`). It then switches to PID and
   holds 0°.
3. With **PID on**, every angle you command (jog / Go To) becomes a **setpoint**
   the controller drives to and holds, correcting against the encoder. Turn PID
   **off** to go back to open-loop jogging. You can also type gains by hand.

It's a velocity-form PID (error° → step-rate) running at 200 Hz, output clamped
to ~90°/s. **Safety:** the auto-tune aborts if the shaft ever passes ±14° or if
it times out (~3 min), each stage is capped at 12 trials, the step generator
refuses to cross ±30°, and the final gains are capped. If a stage can't hit its
target (e.g. the motor stalls), it locks in the best value found and moves on.

Perfect calibration is **not** required for PID — it needs the right *sign*,
glitch-free feedback, and a scale within ~10–20%; imperfect scale only costs a
little absolute accuracy, not stability.

## 8. Diagnostics log (catching ESP drops / reboots)

The **Device Diagnostics** panel and a persistent log help pin down whether the
ESP is *dropping Wi-Fi* (board stays up) or *rebooting* (e.g. brownout). The log
lives on LittleFS (`/log.txt`), so it survives Wi-Fi drops **and** reboots. The
existing Wi-Fi connect code is unchanged — a passive event handler only observes.

The log records:
- `==== BOOT #n  reset=REASON ====` on every boot. A `reset=BROWNOUT` /
  `PANIC` / `WDT` here is the smoking gun for a reboot; `POWERON` is a normal
  power-up.
- `WIFI DROP #n  reason=code` for every link drop, with a running count, plus the
  reconnect (`WIFI got IP …`).
- `FAULT: …` whenever the drive trips.

Timestamps are uptime-based (`+hh:mm:ss`); a line jumping back to `+00:00:xx`
means the board rebooted. The panel also shows live **Uptime** (watch it reset),
**Boot Count**, **Reset Reason**, **Wi-Fi Drops**, free heap and RSSI, and the
dashboard logs an `⚠ ESP REBOOTED` line the moment uptime drops.

**To collect it:** run the rig for a while, then press **Download Log** (or
**View Log**) on the dashboard, and **Clear Log** to start a fresh capture.

## 9. Notes & limits

- Moves are **open-loop**: the motor is commanded by step count, and the encoder
  is read back for truth. A persistent target−encoder error means the motor is
  losing steps (reduce load/speed) or calibration drifted (re-calibrate).
- A **WEAK** field flag means the sensor is over a gap in the array or too far
  from the magnets — readings there are unreliable; re-seat the sensor.
- Re-run calibration if you move the sensor/array, change micro-stepping, or see
  the encoder angle disagree with commanded moves.
