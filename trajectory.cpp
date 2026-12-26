#include "trajectory.h"
#include "log-plot.h"
#include <math.h>

namespace {
constexpr float PI_F = 3.14159265f;
}

// ---------------------------------------------------------------------------
int Trajectory::fitsLimits(float posMin, float posMax, float vMax, float aMax) const {
  const float horizon = checkHorizon();
  const float dt = 0.001f;
  for (float t = 0.0f; t <= horizon; t += dt) {
    const Ref r = sample(t);
    if (r.pos < posMin || r.pos > posMax) {
      logPrintf("fitsLimits: position %.3f outside %.3f .. %.3f at t: %0.3f", r.pos, posMin, posMax, t);
      return 1;
    }
    if (fabsf(r.vel) > vMax) {
      logPrintf("fitsLimits: velocity %.3f excceeds %.3f at t: %0.3f", r.vel, vMax, t);
      return 2;
    }
    if (fabsf(r.acc) > aMax) {
      logPrintf("fitsLimits: acc %.3f excceeds %.3f at t: %0.3f", r.acc, aMax, t);
      return 3;
    }
  }
  return 0;
}

// ---------------------------------------------------------------------------
//  Sine with smooth fade-in
//    s(t)  = 0.5 * (1 - cos(pi*t/T))      for t < T, else 1
//    pos   = A * s * sin(w t)
//    vel   = A * (s' sin + s w cos)
//    acc   = A * (s'' sin + 2 s' w cos - s w^2 sin)
// ---------------------------------------------------------------------------
void SineTrajectory::configure(float amplitudeM, float freqHz, float rampS) {
  amp_ = amplitudeM;
  freq_ = freqHz;
  ramp_ = rampS;
}

float SineTrajectory::checkHorizon() const {
  const float horizon = ramp_ + 2.0f / freq_;   // fade-in plus two full cycles
  return horizon > 20.0f ? 20.0f : horizon;
}

Ref SineTrajectory::sampleRel(float t) const {
  const float w = 2.0f * PI_F * freq_;
  float s = 1.0f, s1 = 0.0f, s2 = 0.0f;
  if (ramp_ > 0.0f && t < ramp_) {
    const float k = PI_F / ramp_;
    s  = 0.5f * (1.0f - cosf(k * t));
    s1 = 0.5f * k * sinf(k * t);
    s2 = 0.5f * k * k * cosf(k * t);
  }
  const float sn = sinf(w * t);
  const float cs = cosf(w * t);

  Ref r;
  r.pos = amp_ * s * sn;
  r.vel = amp_ * (s1 * sn + s * w * cs);
  r.acc = amp_ * (s2 * sn + 2.0f * s1 * w * cs - s * w * w * sn);
  return r;
}

// ---------------------------------------------------------------------------
//  Waypoint table, cubic Hermite interpolation
// ---------------------------------------------------------------------------
bool TableTrajectory::add(float t, float pos, float vel) {
  if (n_ >= MAX_WAYPOINTS) return false;
  if (n_ > 0 && t <= wp_[n_ - 1].t) return false;
  wp_[n_++] = {t, pos, vel};
  return true;
}

void TableTrajectory::loadDemo() {
  clear();
  add(0.0f,  0.20f, 0.0f);
  add(1.0f,  0.05f, 0.0f);
  add(1.9f,  0.30f, 0.0f);
  add(2.0f,  0.30f, 0.0f);
  add(3.0f,  0.20f, 0.0f);
  // //add(3.0f, -0.10f, 0.0f);
  // add(4.0f,  0.00f, 0.0f);
}

Ref TableTrajectory::sampleRel(float t) const {
  Ref r;
  if (n_ == 0) return r;
  if (n_ == 1 || t <= wp_[0].t) { r.pos = wp_[0].pos; return r; }
  if (t >= wp_[n_ - 1].t)       { r.pos = wp_[n_ - 1].pos; return r; }

  int i = 0;
  while (i < n_ - 2 && t >= wp_[i + 1].t) i++;
  const Waypoint& a = wp_[i];
  const Waypoint& b = wp_[i + 1];

  const float h = b.t - a.t;
  const float u = (t - a.t) / h;
  const float u2 = u * u, u3 = u2 * u;

  const float h00 = 2 * u3 - 3 * u2 + 1,  h10 = u3 - 2 * u2 + u;
  const float h01 = -2 * u3 + 3 * u2,     h11 = u3 - u2;
  const float d00 = 6 * u2 - 6 * u,       d10 = 3 * u2 - 4 * u + 1;
  const float d01 = -6 * u2 + 6 * u,      d11 = 3 * u2 - 2 * u;
  const float e00 = 12 * u - 6,           e10 = 6 * u - 4;
  const float e01 = -12 * u + 6,          e11 = 6 * u - 2;

  r.pos = h00 * a.pos + h10 * h * a.vel + h01 * b.pos + h11 * h * b.vel;
  r.vel = (d00 * a.pos + d10 * h * a.vel + d01 * b.pos + d11 * h * b.vel) / h;
  r.acc = (e00 * a.pos + e10 * h * a.vel + e01 * b.pos + e11 * h * b.vel) / (h * h);
  return r;
}


// ---------------------------------------------------------------------------
//  Time optimal move
// ---------------------------------------------------------------------------
void QuickMoveTrajectory::configure(float length, float maxSpeed, float acc, float dec) {
  length_ = length;
  maxSpeed_ = maxSpeed;
  acc_ = acc;
  dec_ = dec;

  // Plan times for move

  // First, ignore maxSpeed, calc times
  tc_ = 0.;
  td_ = sqrt((2. * length_) / (dec_ + (sq(dec_) / acc_)) );
  ta_ = td_ * dec_ / acc_;
  float vReached = acc_ * ta_;

  // If reached speed exeeds maxSpeed, add a constant segment
  if(vReached > maxSpeed) {
    ta_ = maxSpeed_ / acc_;    // time to reach max speed
    td_ = maxSpeed_ / dec_;
    float distAccDec = acc_ * sq(ta_) / 2 + dec_ * sq(td_) / 2; // Distance used for acceleration & deceleration
    float distConst = length_ - distAccDec;
    tc_ = distConst / maxSpeed_;
  }

  float logDistAcc = acc_ * sq(ta_) / 2; // Distance used for acceleration & deceleration
  float logDistDec = dec_ * sq(td_) / 2; // Distance used for acceleration & deceleration
  float logDistConst = length_ - (logDistAcc + logDistDec);
  // logPrintf("QuickMoveTrajectory::configure %0.3f, %0.3f, %0.3f, %0.3f, %0.3f, %0.3f,  %0.3f, %0.3f, %0.3f, %0.3f, %0.3f, %0.3f",
  //           length, maxSpeed, acc, dec, ta_, tc_, td_, vReached, logDistAcc, logDistConst, logDistDec, logDistAcc + logDistDec + logDistConst);
  logPrintf("QuickMoveTrajectory::configure l: %0.3f, vMax: %0.3f, acc: %0.3f, dec: %0.3f, ta: %0.3f, tc: %0.3f,  td: %0.3f, vReach: %0.3f, Da: %0.3f, Dc: %0.3f, Dd: %0.3f, D: %0.3f",
            length, maxSpeed, acc, dec, ta_, tc_, td_, vReached, logDistAcc, logDistConst, logDistDec, logDistAcc + logDistDec + logDistConst);
};

float QuickMoveTrajectory::duration() const {
  return ta_ + td_ + tc_;
};

Ref QuickMoveTrajectory::sampleRel(float t) const {
  Ref r;

  // If still accelerating
  if(t < ta_) { 
    r.pos = acc_ * sq(t) / 2;
    r.vel = acc_ * t;
    r.acc = acc_;
    //logPrintf("QuickMoveTrajectory::sampleRel t:%0.3f, Accelerating, r.p %03f, r.v %03f, r.a %03f", t, r.pos, r.vel, r.acc);
    return r;
  }
  float accDistance = acc_ * sq(ta_) / 2;

  // If in constant speed phase
  if(t < ta_ + tc_) {
    r.pos = accDistance + maxSpeed_ * (t - ta_);
    r.vel = maxSpeed_;
    r.acc = 0;
    //logPrintf("QuickMoveTrajectory::sampleRel t:%0.3f, ConstSpeed, r.p %03f, r.v %03f, r.a %03f", t, r.pos, r.vel, r.acc);
    return r;
  }
  
  // Assume now decelerating
  float constDistance = maxSpeed_ * tc_;
  float reachedSpeed = ta_ * acc_;
  r.pos = accDistance + constDistance + (t - ta_ - tc_) * reachedSpeed - sq(t - ta_ - tc_) * dec_ / 2;
  r.vel = reachedSpeed - dec_ * (t - ta_ -tc_); // Reached speed - accumulated deceleration
  r.acc = -dec_;
  //logPrintf("QuickMoveTrajectory::sampleRel t:%0.3f, Decelerating, r.p %03f, r.v %03f, r.a %03f", t, r.pos, r.vel, r.acc);
  return r;
};

