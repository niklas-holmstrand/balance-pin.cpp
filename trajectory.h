#pragma once
#include <Arduino.h>
#include "common-types.h"

// A trajectory produces a reference (pos, vel, acc) as a function of time since start.
// It knows nothing about motors or controllers. The origin is added to every position,
// so a trajectory can be described relative to where the cart happens to be at start.
class Trajectory {
public:
  virtual ~Trajectory() {}

  void setOrigin(float origin) { origin_ = origin; }
  Ref sample(float t) const {
    Ref r = sampleRel(t);
    r.pos += origin_;
    return r;
  }

  virtual float duration() const = 0;        // seconds, INFINITY for endless motions
  virtual float checkHorizon() const = 0;    // seconds to sample when checking limits

  // Samples the trajectory (1 ms steps) and verifies it stays inside the limits.
  // Takes a few milliseconds: call it from the background context, not from a tick.
  int fitsLimits(float posMin, float posMax, float vMax, float aMax, float step = 0.001f) const;

protected:
  virtual Ref sampleRel(float t) const = 0;
  float origin_ = 0.0f;
};

// pos = A * s(t) * sin(2*pi*f*t), with a smooth amplitude fade-in s(t) over rampS seconds.
// Starts at the origin with zero velocity and zero acceleration.
class SineTrajectory : public Trajectory {
public:
  void configure(float amplitudeM, float freqHz, float rampS);
  float duration() const override { return INFINITY; }
  float checkHorizon() const override;
protected:
  Ref sampleRel(float t) const override;
private:
  float amp_ = 0.0f, freq_ = 1.0f, ramp_ = 1.0f;
};

// Waypoints (time, position, velocity) joined by cubic Hermite segments:
// position and velocity are continuous, acceleration is piecewise linear.
class TableTrajectory : public Trajectory {
public:
  static constexpr int MAX_WAYPOINTS = 16;

  void clear() { n_ = 0; }
  bool add(float t, float pos, float vel);   // times must be increasing
  void loadDemo();                           // +0.10 m, -0.10 m, back to start (relative)

  float duration() const override { return n_ > 0 ? wp_[n_ - 1].t : 0.0f; }
  float checkHorizon() const override { return duration(); }
protected:
  Ref sampleRel(float t) const override;
private:
  struct Waypoint { float t, pos, vel; };
  Waypoint wp_[MAX_WAYPOINTS];
  int n_ = 0;
};


// Quick move, accelerate - decelerate and optionally limit speed in between
class QuickMoveTrajectory : public Trajectory {
public:
  //
  // lenght    - Lenght of move, m. Negative number from move in negative direction
  // maxSpeed  - Limit speed at this speed
  // acc       - Acceleration m/s2, always postitive number
  // dec       - Deceleration m/s2, always postitive number
  // 
  void configure(float length, float maxSpeed, float acc, float dec);

  float duration() const override;
  float checkHorizon() const override { return duration(); }
protected:
  Ref sampleRel(float t) const override;

private:
  float length_; 
  float maxSpeed_;
  float acc_;
  float dec_;
  float sign_ = 1.0f;   // +1 or -1, direction of the move

  float ta_, td_, tc_; // Time for acceleration, deceleration, constant speed
};
