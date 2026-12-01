# Optimisations — magnet-array encoder, noise handling, calibration & PID

This document explains the signal-processing and control work in the
`encoder_array` sketch: how the raw encoder is cleaned up, how the
counts→degrees calibration is obtained, and how the PID gains (Kp/Ki/Kd) are
derived by driving the real motor. It's the "why / how it works" companion to
`README.md`.

Everything here runs on the ESP32 in firmware; nothing is pre-baked — the
calibration scale and the PID gains are **measured on your hardware** at runtime.

---

## 1. The starting problem

The MT6835 is a 21-bit *absolute* encoder built for **one** magnet (one magnetic
period per revolution). Over the **magnet array** it sees ~N periods per rev, so:

- resolution goes up ~N× (good — the project target is ~30×), but
- the raw value is no longer absolute over a full turn (it wraps N times), and
- the lowest bits are noise, and the gaps between magnets cause abrupt jumps.

So we need: a clean, continuous, correctly-scaled angle, and then a controller
that can hold/track it without amplifying what noise remains.

---

## 2. Noise-handling pipeline (4 layers)

The reading passes through four independent stages, cheapest/most-important
first. Each targets a *different* kind of error.

### 2.1 Drop the 7 noisy LSBs → 14-bit angle
The MT6835's bottom bits dither even when still. We keep the **top 14 bits**
(`raw >> 7`, 16384 counts/period) for the angle, while still using the **full
21-bit value to check the CRC**.
```
ENC_RAW_BITS = 21,  ENC_DROP_BITS = 7  →  ENC_COUNTS_PER_REV = 2^14 = 16384
```
*Why:* removes the fast ±few-LSB jitter at the source, for free. 14 bits over a
~30-period array is still far finer than the ±30° task needs.

### 2.2 CRC rejection
Every frame carries a CRC-8. A read that fails CRC (or reads all-0x00/0xFF = no
signal) is **discarded** — it never enters the position estimate. This catches
SPI bit errors and dropouts.

### 2.3 Glitch / period-slip rejection
With discrete magnets there are **gaps**; crossing one the field weakens and the
angle jumps. The unwrapper (`foldEncoder`) converts the periodic raw into a
continuous count by adding the shortest-path delta each sample — but a jump at a
gap can be integrated the wrong way and **slip a whole magnet period** (this is
what made an early calibration read ~40° off).

Guard: a real move is tiny per sample (~tens of counts at 67°/s + 2 kHz), so any
per-sample jump larger than **⅛ of a period (~2048 counts)** is treated as a
glitch — **not integrated**, re-synced, counted, and logged.
```
if |Δcount| > ENC_COUNTS_PER_REV/8 : reject, resync, encStats.glitches++
```
*Why:* this is the single most important fix for the array — it stops the
continuous angle (and therefore calibration and PID) from losing a period.

### 2.4 EMA low-pass (display + PID derivative)
A first-order **exponential moving average** smooths what residual noise is left:
```
smoothed += (dt / (τ + dt)) · (new − smoothed)
```
- **Display/plot angle:** `DISP_TAU = 0.02 s` (~8 Hz) — steadies the shown
  reading and the trace.
- **PID derivative:** `DERIV_TAU = 0.01 s` (~16 Hz) — so a larger `Kd` damps
  motion instead of amplifying noise into step buzz.

*Deliberately NOT filtered:* the position the **PID controls on** stays the raw
(glitch-rejected) angle. A low-pass there would add lag and make the loop
sluggish/unstable. Filtering only removes random noise — it never improves
accuracy/bias, it only trades noise for lag, so it's applied lightly and only
where lag is harmless.

**Summary of what each layer fixes**

| Layer | Removes | Cost |
|-------|---------|------|
| 14-bit LSB drop | sensor dither | none |
| CRC reject | SPI bit errors / dropouts | none |
| Glitch reject | magnet-gap period slips | none (adds robustness) |
| EMA low-pass | residual random jitter | small lag (display/D only) |

---

## 3. Calibration — counts ↔ degrees

Over the array the encoder's counts-per-degree is unknown (depends on array
geometry), so we **measure** it by commanding a *known* motor move and watching
the encoder.

**Method** (`startCalibration` → `finishCalibration`), all open-loop:
1. Record start: `encA = encContinuous`, `stepA = currentStep`.
2. Sweep forward a known angle (default 20°) → record `encB`, `stepB`.
3. Return to start → record `encC`.
4. Compute, averaging the forward and return legs (cancels backlash):
```
commanded°  = (stepB − stepA) · DEGREES_PER_STEP          // from the stepper geometry
countsFwd   = encB − encA
countsBack  = encB − encC
avgCounts   = ½ (countsFwd + countsBack)
degPerCount = commanded° / avgCounts        // the scale
countsPerDeg = 1 / degPerCount
resolutionGain = |countsPerDeg| / (16384/360)   // vs a single magnet at 14-bit
```
*Trust model:* the **stepper geometry is the ruler** (200 steps × 16 µsteps =
0.1125°/µstep, accurate over a 20° average). The encoder is calibrated **to**
that. If the encoder barely moves (`|avgCounts| < 500`), calibration fails
(weak field / magnet gap) rather than producing a garbage scale.

After calibration, the mechanical angle is just:
```
encoderMechDeg = (encContinuous − encZeroContinuous) · degPerCount
```

---

## 4. PID control (optional, after calibration)

A **velocity-form position PID**: error in degrees → commanded **step rate**
(steps/s). Runs at 200 Hz; the step generator turns the rate into STEP pulses.

```
err   = setpoint° − measured°                 // measured = raw glitch-rejected angle
I    += err·dt         (anti-windup clamped)
D     = EMA_lowpass( d(err)/dt )              // DERIV_TAU filter, §2.4
out   = Kp·err + Ki·I + Kd·D
out   = clamp(out, ±PID_MAX_SPEED)            // ±800 steps/s (~90°/s)
if |err| < deadband:  out = 0                 // hold, don't dither
```

Protections baked in:
- **Anti-windup:** the integral is clamped to `±PID_MAX_SPEED/Ki`, so the I term
  alone can never exceed the velocity ceiling.
- **Deadband** (`PID_DEADBAND_DEG = 0.03°`): inside it the drive holds, so it
  doesn't hunt around the target.
- **Travel clamp:** the step generator refuses to cross **±30°** in any mode.

With PID on, every angle you command (jog / Go To) becomes a **setpoint** the
loop drives to and holds, correcting against the encoder.

---

## 5. Deriving Kp, Ki, Kd — staged auto-tune (drives the real motor)

Pressing **PID Calibrate** runs a staged search that **moves the motor** and sets
one gain at a time from the measured response. Nothing is hardcoded — the sketch
ships with `Kp=Ki=Kd=0` and these are filled in only after this runs on your rig.

Each **trial** = settle at 0 → **6° step** → observe 2.2 s → return. From each
response it measures:
- **overshoot** = `(peak − 6°)/6°`
- **steady-state error** = average `|6° − angle|` over the last 0.6 s.

**Stage P** — raise `Kp` (`×1.5` each trial) until a step overshoots **~15%**.
The last stable value is "good enough P", locked in.

**Stage I** — with `Kp` fixed, raise `Ki` until the **steady-state error is
nulled** (≤0.15°), while keeping overshoot under **30%**. Locks in `Ki`.

**Stage D** — with `Kp,Ki` fixed, raise `Kd` and keep the value that gives the
**least overshoot** (damps the P+I overshoot).

Then it hands off to PID holding 0°. Every trial is logged, e.g.:
```
TUNE P trial 3: Kp=11.25 Ki=0 Kd=0 overshoot=8.2% ssErr=0.9deg
TUNE I trial 2: Kp=16.8  Ki=4.5 Kd=0 overshoot=18% ssErr=0.05deg
STAGED TUNE done -> Kp=16.8 Ki=4.5 Kd=1.3
```

*Why staged instead of one-shot (relay/Ziegler–Nichols):* it's empirical and
tunable to a target behaviour (small overshoot, zero steady-state error) and the
gains visibly come from *your* motor+load. Trade-off: it's slower (1–3 min) and
uses more travel. (A relay/ZN method is faster but gives aggressive, rougher
gains — see git history for the earlier version.)

**Safety during tuning:** aborts if the shaft passes **±14°** or times out
(~3 min), caps each stage at 12 trials, the step generator never crosses ±30°,
and the final gains are capped. If a stage can't hit its target (motor stalls),
it keeps the best value and moves on.

**Does the tune need perfect calibration?** No — PID needs the right *sign*,
glitch-free feedback, and a scale within ~10–20%. Imperfect scale costs a little
absolute accuracy, not stability.

---

## 6. Tunable constants (where to adjust)

| Constant | Default | Controls |
|----------|---------|----------|
| `ENC_DROP_BITS` | 7 | how many LSBs dropped (noise vs resolution) |
| `ENC_GLITCH_COUNTS` | period/8 | glitch-reject threshold |
| `DISP_TAU` | 0.02 s | display smoothing (bigger = smoother, laggier) |
| `DERIV_TAU` | 0.01 s | PID D-term smoothing |
| `PID_MAX_SPEED` | 800 steps/s | output/velocity clamp (~90°/s) |
| `PID_DEADBAND_DEG` | 0.03° | hold band |
| `MAX_TRAVEL_DEG` | 30° | hard travel limit |
| `TUNE_STEP_DEG` | 6° | auto-tune step size |
| `OVERSHOOT_TARGET / _LIMIT` | 15% / 30% | P stage target, I/D cap |
| `SS_TOL_DEG` | 0.15° | I stage steady-state target |

---

## 7. End-to-end flow

```
MT6835 raw(21b) ─► CRC check ─► drop 7 LSBs(14b) ─► unwrap + glitch reject
     │                                                     │
     │                                            continuous count
     │                                                     ▼
     │                                   × degPerCount (calibration)  = angle°
     │                                                     │
     │                         ┌───────────────────────────┼───────────────┐
     │                         ▼                           ▼                │
     │                  EMA low-pass (display)      raw angle (PID feedback)│
     │                         │                           │                │
     ▼                         ▼                           ▼                │
 dashboard  ◄──────────── shown angle            PID (Kp·e+Ki·∫+Kd·D̂) ─► step rate ─► motor
                                                   gains from staged auto-tune
```
