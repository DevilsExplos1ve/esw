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
  double derivative = 0;  // last derivative-of-measurement term fed to kd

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
inline void computePid(PidTerms &t, double error, double rate, double dt,
                       double maxSpeed, double maxAccel, double tolerance) {
  // Proportional.
  t.p = t.kp * error;

  // Integral with conditional anti-windup: clamp the accumulator so the
  // integral term can never on its own exceed the velocity ceiling, and stop
  // integrating entirely once ki is effectively zero.
  if (t.ki > 1e-9) {
    t.integral += error * dt;
    const double integralLimit = maxSpeed / t.ki;
    if (t.integral > integralLimit) t.integral = integralLimit;
    if (t.integral < -integralLimit) t.integral = -integralLimit;
  } else {
    t.integral = 0;
  }
  t.i = t.ki * t.integral;

  // Derivative on the *measurement* (not the error) to avoid a kick whenever
  // the target changes. It always opposes motion, so it damps the approach.
  t.derivative = -rate;
  t.d = t.kd * t.derivative;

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
