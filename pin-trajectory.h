#pragma once
#include "trajectory.h"
#include "config.h"

// Trajectories for use while balancing.
//
// They describe the motion y(t) of the point on the pin at distance L_eff above the
// pivot. For small angles that point obeys  y'' = g * theta, so y and its first four
// derivatives give the complete reference state and the feedforward acceleration:
//
//   theta = y'' / g                 omega = y''' / g
//   s     = y  - L_eff * theta      v     = y' - L_eff * omega
//   u_ref = y'' - L_eff * y'''' / g
//
// y, y', y'' and y''' must be continuous. y'''' may jump, but must be bounded.

// Position of the point and its first four time derivatives.
struct PointMotion {
  float y = 0.0f, d1 = 0.0f, d2 = 0.0f, d3 = 0.0f, d4 = 0.0f;
};

class PinTrajectory : public Trajectory {
protected:
  virtual PointMotion samplePoint(float t) const = 0;
  Ref sampleRel(float t) const final;        // point motion -> full state reference
};

// Standing still: every reference is zero, relative to the origin.
class PinHoldTrajectory : public PinTrajectory {
public:
  float duration() const override { return INFINITY; }
  float checkHorizon() const override { return 0.0f; }
protected:
  PointMotion samplePoint(float) const override { return PointMotion(); }
};

// Sine around the origin with smooth fade-in and fade-out. Starts and ends at rest.
class PinSineTrajectory : public PinTrajectory {
public:
  void configure(float amplitudeM, float freqHz, int cycles, float rampS);
  float duration() const override { return duration_; }
  float checkHorizon() const override { return fminf(ramp_ + 1.0f / freq_, duration_); }
protected:
  PointMotion samplePoint(float t) const override;
private:
  float amp_ = 0.0f, freq_ = 1.0f, ramp_ = 1.0f, duration_ = 0.0f;
};

// Square-ish wave: origin -> origin + height -> origin ..., with smooth edges.
// Negative height goes the other way. Starts and ends at rest at the origin.
class PinSquareTrajectory : public PinTrajectory {
public:
  void configure(float heightM, float edgeS, float holdS, int cycles);
  float duration() const override { return (float)cycles_ * 2.0f * (edge_ + hold_); }
  float checkHorizon() const override { return edge_; }   // the falling edge is the mirror image
protected:
  PointMotion samplePoint(float t) const override;
private:
  float height_ = 0.0f, edge_ = 1.0f, hold_ = 1.0f;
  int   cycles_ = 0;
};
