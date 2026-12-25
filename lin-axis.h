#pragma once
#include <Arduino.h>
#include <TMC2209.h>
#include "config.h"

// One linear axis: stepper driver + step generator + end stops + limits + homing.
//
// Tier 1 (fast timer ISR):   stepIsr()
// Tier 2 (control tick):     commandAcceleration(), commandStop(), startHoming(), updateHoming()
// Tier 3 (background loop):  pollDriver()
//
// The axis enforces its own limits on whatever it is commanded: acceleration and
// velocity clamps, soft position limits (it brakes early enough to stop in time),
// and hardware end stops (the ISR refuses to step into a pressed switch).
class Axis {
public:
  enum : uint8_t {
    FAULT_MIN_HIT      = 1,   // MIN end stop reached outside homing
    FAULT_MAX_HIT      = 2,   // MAX end stop reached
    FAULT_HOME_TIMEOUT = 4
  };

  void begin();

  // ---- Tier 1 ----
  void stepIsr();

  // ---- Tier 2 ----
  
  // Per tick to update velocity
  void commandAcceleration(float a, float dt);   // a in m/s^2, clamped and limit-checked
  void commandStop(float dt);                    // brake to standstill at A_MAX
  
  // Homing / change status
  void startHoming();
  bool updateHoming(float dt);                   // true while homing is still running
  void cancelHoming();
  void clearFaults();

  // Getters
  float   position() const;                      // m, from step counting (valid when homed)
  float   velocity() const { return v_; }        // m/s (commanded velocity)
  bool    homed() const { return homed_; }
  bool    homing() const { return homeState_ != HOME_IDLE; }
  uint8_t faults() const;
  float   maxVelocity() const { return vMaxEff_; }
  float   maxPosition() { return maxPosM_; }

  // ---- Tier 3 ----
  void pollDriver();                             // blocks ~1 ms: call only when idle
  bool driverOk() const { return driverOk_; }


private:
  enum HomeState : uint8_t { HOME_IDLE, HOME_SEEK_MIN, HOME_SEEK_MAX, HOME_BACKOFF };

  void setVelocity(float v);
  void driveToVelocity(float vTarget, float dt, float aLimit);
  void setPositionZero();
  void emitStep(bool forward);

  TMC2209 driver_;
  bool driverOk_ = false;
  uint8_t chipVersion_ = 0;

  // Shared with the ISR
  volatile float   stepsPerTick_ = 0.0f;
  volatile int32_t stepPos_      = 0;
  volatile bool    minHit_       = false;
  volatile bool    maxHit_       = false;
  float            acc_          = 0.0f;   // phase accumulator, ISR only
  bool             lastDirFwd_   = true;   // ISR only
  float            maxPosM_      = 100;    // never try to pass max pos, set during homing

  // Tier 2 state
  float     v_          = 0.0f;
  float     vMaxEff_    = V_MAX;
  bool      homed_      = false;
  bool      homeTimeout_ = false;
  HomeState homeState_  = HOME_IDLE;
  uint32_t  homeStartMs_ = 0;

};
