#include "pin-trajectory.h"
#include <math.h>

namespace {
constexpr float TWO_PI_F = 6.28318531f;

// Smooth step from 0 to 1 over T seconds: 35z^4 - 84z^5 + 70z^6 - 20z^7, z = t/T.
// Velocity, acceleration and jerk are zero at both ends.
PointMotion smoothStep(float t, float T) {
  PointMotion p;
  if (t <= 0.0f) return p;
  if (t >= T) { p.y = 1.0f; return p; }

  const float z = t / T;
  const float z2 = z * z, z3 = z2 * z, z4 = z3 * z;
  const float k = 1.0f / T;
  p.y  = z4 * (35.0f + z * (-84.0f + z * (70.0f - 20.0f * z)));
  p.d1 = z3 * (140.0f + z * (-420.0f + z * (420.0f - 140.0f * z))) * k;
  p.d2 = z2 * (420.0f + z * (-1680.0f + z * (2100.0f - 840.0f * z))) * k * k;
  p.d3 = z * (840.0f + z * (-5040.0f + z * (8400.0f - 4200.0f * z))) * k * k * k;
  p.d4 = (840.0f + z * (-10080.0f + z * (25200.0f - 16800.0f * z))) * k * k * k * k;
  return p;
}
}  // namespace

// ---------------------------------------------------------------------------
Ref PinTrajectory::sampleRel(float t) const {
  const PointMotion p = samplePoint(t);
  Ref r;
  r.theta = p.d2 / GRAVITY;
  r.omega = p.d3 / GRAVITY;
  r.pos   = p.y  - PIN_L_EFF_M * r.theta;
  r.vel   = p.d1 - PIN_L_EFF_M * r.omega;
  r.acc   = p.d2 - PIN_L_EFF_M * p.d4 / GRAVITY;
  return r;
}

// ---------------------------------------------------------------------------
//  Sine: y = envelope(t) * A * sin(w t)
// ---------------------------------------------------------------------------
void PinSineTrajectory::configure(float amplitudeM, float freqHz, int cycles, float rampS) {
  amp_ = amplitudeM;
  freq_ = freqHz;
  duration_ = (float)cycles / freqHz;
  ramp_ = fminf(rampS, 0.5f * duration_);
}

PointMotion PinSineTrajectory::samplePoint(float t) const {
  // Envelope: fade in, 1, fade out (the fade-in run backwards: odd derivatives change sign)
  PointMotion e;
  if (t < 0.5f * duration_) {
    e = smoothStep(t, ramp_);
  } else {
    e = smoothStep(duration_ - t, ramp_);
    e.d1 = -e.d1;
    e.d3 = -e.d3;
  }

  const float w  = TWO_PI_F * freq_;
  const float s0 = amp_ * sinf(w * t);
  const float s1 = amp_ * w * cosf(w * t);
  const float s2 = -w * w * s0;
  const float s3 = -w * w * s1;
  const float s4 = -w * w * s2;

  // Product rule, derivatives 0..4
  PointMotion p;
  p.y  = e.y * s0;
  p.d1 = e.d1 * s0 + e.y * s1;
  p.d2 = e.d2 * s0 + 2.0f * e.d1 * s1 + e.y * s2;
  p.d3 = e.d3 * s0 + 3.0f * e.d2 * s1 + 3.0f * e.d1 * s2 + e.y * s3;
  p.d4 = e.d4 * s0 + 4.0f * e.d3 * s1 + 6.0f * e.d2 * s2 + 4.0f * e.d1 * s3 + e.y * s4;
  return p;
}

// ---------------------------------------------------------------------------
//  Square-ish wave: rising edge, hold, falling edge, hold
// ---------------------------------------------------------------------------
void PinSquareTrajectory::configure(float heightM, float edgeS, float holdS, int cycles) {
  height_ = heightM;
  edge_ = edgeS;
  hold_ = holdS;
  cycles_ = cycles;
}

PointMotion PinSquareTrajectory::samplePoint(float t) const {
  const float half = edge_ + hold_;         // Half period
  const float tc = fmodf(t, 2.0f * half);   // Where in the period are we
  const bool falling = tc >= half;          // Forward or return (=falling)

  PointMotion p = smoothStep(falling ? tc - half : tc, edge_);  // Position factor (0..1) and all deriviates at this time
  const float h = falling ? -height_ : height_;                 // Total movement during edge
  p.y  = p.y * h + (falling ? height_ / 2 : -height_ / 2);      // Scale target position and offet to get +/- height/2 as rel target
  p.d1 *= h;                                                    // Scale deriviates as well
  p.d2 *= h;
  p.d3 *= h;
  p.d4 *= h;
  return p;
}