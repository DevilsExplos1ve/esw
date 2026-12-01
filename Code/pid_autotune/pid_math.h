#pragma once
#include <math.h>

// Position PID for the closed-loop stepper controller.
//
// The controller is a *velocity-form* position loop: the PID output is a
// commanded step rate (microsteps/second) that the step generator turns into
// STEP pulses. Error is in degrees (target - measured, both continuous), and
// `rate` is the measured angular velocity in degrees/second. The gains
// therefore carry units of (steps/s) per degree, per degree-second, and per
// (degree/second) for kp, ki and kd respectively.
//
// All state and the last-computed contributions live in the struct so the
// sketch can both drive the motor from `speed` and report every term to the
// dashboard. Controller inherits this struct.
struct PidTerms {
  // Tunable gains (set live from /api/pid). Conservative starting points.
  double kp = 40.0, ki = 2.0, kd = 0.5;

  // Persistent state across control ticks.
  double integral = 0;    // accumulated error (deg*s), clamped for anti-windup
  double derivative = 0;  // filtered derivative-of-measurement (-rate) fed to kd

  // Last-computed contributions, exposed for display.
  double p = 0, i = 0, d = 0, output = 0;

  // The rate-limited, clamped velocity command actually sent to the motor
  // (microsteps/second). The step generator reads this field directly.
  double speed = 0;
};

// Compute one PID step.
//   error     : target - measured, degrees
//   rate      : d(measured)/dt, degrees/second (used for derivative damping)
//   dt        : seconds since the previous call
//   maxSpeed  : velocity clamp, microsteps/second
//   maxAccel  : how fast `speed` may change, microsteps/second^2
//   tolerance : degrees; inside this band the command is driven to a stop so
//               the shaft holds still instead of dithering around the target.
//   derivTau  : seconds; first-order low-pass on the measured rate used by the
//               D term (cuts encoder/step quantisation noise; ~16 Hz at 10 ms).
inline void computePid(PidTerms &t, double error, double rate, double dt,
                       double maxSpeed, double maxAccel, double tolerance,
                       double derivTau = 0.01) {
  // Proportional.
  t.p = t.kp * error;

  // Derivative on the *measurement* (not the error) to avoid a kick whenever
  // the target changes. It always opposes motion, so it damps the approach.
  // Filtered so a larger kd does not turn sensor noise into step jitter.
  t.derivative += (dt / (derivTau + dt)) * (-rate - t.derivative);
  t.d = t.kd * t.derivative;

  // Integral with anti-windup: (1) while the output is saturated in the
  // direction the error pushes, stop integrating (conditional integration);
  // (2) clamp the accumulator so the integral term can never on its own exceed
  // the velocity ceiling; (3) stop integrating entirely once ki is ~zero.
  if (t.ki > 1e-9) {
    const double trial = t.p + t.ki * (t.integral + error * dt) + t.d;
    const bool windingUp = (trial > maxSpeed && error > 0) || (trial < -maxSpeed && error < 0);
    if (!windingUp) t.integral += error * dt;
    const double integralLimit = maxSpeed / t.ki;
    if (t.integral > integralLimit) t.integral = integralLimit;
    if (t.integral < -integralLimit) t.integral = -integralLimit;
  } else {
    t.integral = 0;
  }
  t.i = t.ki * t.integral;

  // Raw command before limiting.
  double desired = t.p + t.i + t.d;
  t.output = desired;

  // Velocity clamp.
  if (desired > maxSpeed) desired = maxSpeed;
  if (desired < -maxSpeed) desired = -maxSpeed;

  // Acceleration limit: ramp `speed` toward `desired` no faster than maxAccel.
  const double maxDelta = maxAccel * dt;
  double delta = desired - t.speed;
  if (delta > maxDelta) delta = maxDelta;
  if (delta < -maxDelta) delta = -maxDelta;
  t.speed += delta;

  // Deadband: once inside tolerance, hold position instead of hunting.
  if (fabs(error) <= tolerance) t.speed = 0;
}
