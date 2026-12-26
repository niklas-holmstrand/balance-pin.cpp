#include "lin-axis.h"
#include "log-plot.h"
#include <math.h>

namespace {
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline bool minPressed() { return digitalReadFast(ENDSTOP_MIN_PIN) == ENDSTOP_ACTIVE_LEVEL; }
inline bool maxPressed() { return digitalReadFast(ENDSTOP_MAX_PIN) == ENDSTOP_ACTIVE_LEVEL; }
}  // namespace

// ---------------------------------------------------------------------------
//  Setup
// ---------------------------------------------------------------------------
void Axis::begin() {

  pinMode(ENDSTOP_MIN_PIN, INPUT_PULLUP);
  pinMode(ENDSTOP_MAX_PIN, INPUT_PULLUP);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);

  digitalWriteFast(EN_PIN, HIGH);
  pinMode(EN_PIN, OUTPUT);

  digitalWriteFast(STEP_PIN, LOW);
  digitalWriteFast(DIR_PIN, (true != DIR_INVERT) ? HIGH : LOW);


  // The step ISR emits at most one step per tick; keep 10 % margin.
  const float vHw = 0.9f * (float)STEP_ISR_HZ / STEPS_PER_M;
  vMaxEff_ = fminf(V_MAX, vHw);


  driver_.setHardwareEnablePin(EN_PIN);        // also sets EN HIGH = motor off
  driver_.setup(Serial1, TMC_UART_BAUD, TMC2209::SERIAL_ADDRESS_0);  // ONCE only
  driverOk_ = false;

  int retries = 20;
  while (!driverOk_ && retries-- > 0) {
    delay(500);
    chipVersion_ = driver_.getVersion();       // !! Needed due to known bug in chip!
    if (chipVersion_ == 0x21) {                // version check is also used to check if chip answers: 24 V is on
      delay(50);
      driver_.disableStealthChop();            // also restores UART mode
      driver_.setRunCurrent(RUN_CURRENT_PERCENT);
      driver_.setHoldCurrent(HOLD_CURRENT_PERCENT);
      driver_.setMicrostepsPerStep(MICROSTEPS);
      driver_.enableAutomaticCurrentScaling();
      driver_.enableAutomaticGradientAdaptation();
      driverOk_ = driver_.isSetupAndCommunicating();
    }
    logPrintf("TMC version 0x%02X, setup %s\r\n",
              chipVersion_, driverOk_ ? "ok" : "waiting");
  }
  delay(5);                    // let the chip release the UART line
  driver_.enable();
  delay(5);

  TMC2209::Settings s = driver_.getSettings();
  delay(5);
  logPrintf("TMC 2209-Software enabled: %s, EN pin: %s, microsteps: %u\r\n",
            s.software_enabled ? "yes" : "NO",
            driver_.hardwareDisabled() ? "DISABLED" : "enabled",
            (unsigned)s.microsteps_per_step);           
}

// ---------------------------------------------------------------------------
//  Tier 1: step generation. A phase accumulator turns the commanded velocity
//  into step pulses at a fixed ISR rate (at most one step per tick).
// ---------------------------------------------------------------------------
void Axis::emitStep(bool forward) {
  if (forward != lastDirFwd_) {
    digitalWriteFast(DIR_PIN, (forward != DIR_INVERT) ? HIGH : LOW);
    lastDirFwd_ = forward;
    delayNanoseconds(100);                    // DIR setup time
  }
  digitalWriteFast(STEP_PIN, HIGH);
  delayNanoseconds(2000);                      // TMC2209 needs >= ~100 ns
  digitalWriteFast(STEP_PIN, LOW);
  stepPos_ = stepPos_ + (forward ? 1 : -1);
}

FASTRUN void Axis::stepIsr() {

  acc_ += stepsPerTick_;
  if (acc_ >= 1.0f) {
    acc_ -= 1.0f;
    if (maxPressed()) { 
      maxHit_ = true;      // never step into a pressed switch
    } else { 
      emitStep(true); 
    }
  } else if (acc_ <= -1.0f) {
    acc_ += 1.0f;
    if (minPressed()) { 
      minHit_ = true; 
    } else {
      emitStep(false); 
    }
  }
}

// ---------------------------------------------------------------------------
//  Tier 2: motion commands
// ---------------------------------------------------------------------------
void Axis::setVelocity(float v) {
  v_ = clampf(v, -vMaxEff_, vMaxEff_);
  stepsPerTick_ = v_ * STEPS_PER_M / (float)STEP_ISR_HZ;
  //logPrintf("### stepsPerTick %f", stepsPerTick_);
}

void Axis::driveToVelocity(float vTarget, float dt, float aLimit) {
  const float maxDv = aLimit * dt;
  const float dv = clampf(vTarget - v_, -maxDv, maxDv);
  setVelocity(v_ + dv);
}

void Axis::commandAcceleration(float a, float dt) {
  // Unexpected end-stop contact: stop at once; the position can no longer be trusted.
  if ((minHit_ || maxHit_) && homeState_ == HOME_IDLE) {
    setVelocity(0.0f);
    homed_ = false;
    return;
  }
  // Without a valid home position the axis only brakes; it does not follow commands.
  if (!homed_) {
    driveToVelocity(0.0f, dt, A_MAX);
    return;
  }

  a = clampf(a, -A_MAX, A_MAX);

  // Soft limits: brake early enough to stop before the limit at A_MAX.
  const float pos      = position();
  const float stopDist = v_ * v_ / (2.0f * A_MAX);
  if (v_ > 0.0f) {
    if (pos + stopDist >= maxPosM_) a = -A_MAX;
  } else if (v_ < 0.0f) {
    if (pos - stopDist <= SOFT_MIN_M) a = A_MAX;
  }

  // At or beyond a limit, never accelerate further outward.
  if (v_ <= 0.0f && pos >= maxPosM_ && a > 0.0f) a = 0.0f;
  if (v_ >= 0.0f && pos <= SOFT_MIN_M && a < 0.0f) a = 0.0f;

  //
  // "Discretly step" to other velocity. Since dt is small, this happen often
  // and can approximate a smooth in/decrease of speed.
  //
  setVelocity(v_ + a * dt);
}

void Axis::commandStop(float dt) {
  commandAcceleration(-v_ / dt, dt);          // clamped to A_MAX inside
}

float Axis::position() const {
  const int32_t p = stepPos_;
  return (float)p / STEPS_PER_M;
}

void Axis::setPositionZero() {
  noInterrupts();
  stepPos_ = 0;
  acc_ = 0.0f;
  interrupts();
}

uint8_t Axis::faults() const {
  uint8_t f = 0;
  if (minHit_)      f |= FAULT_MIN_HIT;
  if (maxHit_)      f |= FAULT_MAX_HIT;
  if (homeTimeout_) f |= FAULT_HOME_TIMEOUT;
  return f;
}

void Axis::clearFaults() {
  minHit_ = false;
  maxHit_ = false;
  homeTimeout_ = false;
}

// ---------------------------------------------------------------------------
//  Homing: drive slowly toward the MIN switch, define position 0 there,
//  then back off a few mm. Non-blocking: call updateHoming() every tick.
// ---------------------------------------------------------------------------
void Axis::startHoming() {
  homed_ = false;
  homeTimeout_ = false;
  minHit_ = false;
  maxHit_ = false;
  homeState_ = HOME_SEEK_MIN;
  homeStartMs_ = millis();
}

void Axis::cancelHoming() {
  homeState_ = HOME_IDLE;
}

bool Axis::updateHoming(float dt) {
  if (homeState_ == HOME_IDLE) return false;

  if (millis() - homeStartMs_ > HOME_TIMEOUT_MS) {
    homeTimeout_ = true;
    setVelocity(0.0f);
    homeState_ = HOME_IDLE;
    return false;
  }

  switch (homeState_) {
    case HOME_SEEK_MIN:
      driveToVelocity(-HOME_SPEED_M_S, dt, HOME_ACCEL_M_S2);
      if (minHit_ || minPressed()) {
        setVelocity(0.0f);
        setPositionZero();
        minHit_ = false;
        homeState_ = HOME_SEEK_MAX;
      }
      break;

    case HOME_SEEK_MAX:
      driveToVelocity(HOME_SPEED_M_S, dt, HOME_ACCEL_M_S2);
      if (maxHit_ || maxPressed()) {
        setVelocity(0.0f);
        maxPosM_ = position();
        maxHit_ = false;
        homeState_ = HOME_BACKOFF;
      }
      break;

    case HOME_BACKOFF:
      driveToVelocity(-HOME_SPEED_M_S * 2, dt, HOME_ACCEL_M_S2);
      if (position() < maxPosM_ / 2. && !minPressed()) {
        setVelocity(0.0f);
        minHit_ = false;
        homed_ = true;
        homeState_ = HOME_IDLE;
      }
      break;

    default:
      break;
  }
  return homeState_ != HOME_IDLE;
}

// ---------------------------------------------------------------------------
//  Tier 3
// ---------------------------------------------------------------------------


void Axis::pollDriver() {
//  max one communication per poll    - driverOk_ = driver_.isSetupAndCommunicating();

  if(driverOk_) {

    TMC2209::Status status = driver_.getStatus();

    String statusStr;
    if(status.over_temperature_warning) {     statusStr.append("temp-warning ");  }
    if(status.over_temperature_shutdown) {     statusStr.append("temp-shutdown ");  }
    if(status.short_to_ground_a) {     statusStr.append("short-a ");  }
    if(status.short_to_ground_b) {     statusStr.append("short-b ");  }
    if(status.low_side_short_a) {     statusStr.append("low-short-a ");  }
    if(status.low_side_short_b) {     statusStr.append("low-short-b ");  }
    if(status.open_load_a) {     statusStr.append("open-a ");  }
    if(status.open_load_b) {     statusStr.append("open-b ");  }
    if(status.over_temperature_120c) {     statusStr.append("temp>120 ");  }
    if(status.over_temperature_143c) {     statusStr.append("temp>143 ");  }
    if(status.over_temperature_150c) {     statusStr.append("temp>150 ");  }
    if(status.over_temperature_157c) {     statusStr.append("temp>157 ");  }
    //current_scaling
    //if(status.stealth_chop_mode) {     statusStr.append("chop-mode ");  }
    //if(status.standstill) {     statusStr.append("stand-still ");  }
    if(statusStr.length() != 0) {
      logPrintf("Status flags: %s \r\n", statusStr.c_str());
      driverOk_ = false;
    }
  }

}
