#include "task-handler.h"
#include "log-plot.h"
#include "as5048a.h"
#include <math.h>

void TaskHandler::begin(Axis* axis , PinAngleSensor* pinSensor, Controller* controller, Logger* logger) {
  axis_ = axis;
  pinSensor_ = pinSensor;
  controller_ = controller;
  logger_ = logger;
  task_ = Task::Idle;
}

const char* TaskHandler::taskName() const {
  switch (task_) {
    case Task::Idle:     return "idle";
    case Task::Homing:   return "homing";
    case Task::Tracking: return "tracking";
    case Task::Balance:  return "balance";
    case Task::ControlEnergy:  return "energyControl";
    case Task::PidBalance:  return "pidBalance";
    case Task::Fault:    return "FAULT";
  }
  return "?";
}

void TaskHandler::enterFault(const char* reason) {
  task_ = Task::Fault;
  faultReason_ = reason;
}

// ---------------------------------------------------------------------------
//  Tier 2: one control tick. Must be short and must never block.
// ---------------------------------------------------------------------------
void TaskHandler::tick(float dt) {
  pinSensor_->update(dt);

  PlantState x;
  x.s     = axis_->position();
  x.v     = axis_->velocity();
  // {
  //   float angle = readAngleDeg() -141.7;
  //   if(angle < 0.0) {
  //     angle += 360.0;
  //   }
  //   angle -= 180.0;
  //   x.theta = angle;
  // }
  x.theta = pinSensor_->angle();
  x.omega = pinSensor_->velocity();

  float aCmd = 0.0f;

  // Axis-level faults (unexpected end stop, homing timeout) override everything.
  if (task_ != Task::Homing && task_ != Task::Fault && axis_->faults() != 0) {
    enterFault("Emergency stop, Axis fault");
  }

  switch (task_) {
    case Task::Idle:
    case Task::Fault:
      axis_->commandStop(dt);
      break;

    case Task::Homing:
      if (!axis_->updateHoming(dt)) {
        task_ = Task::Idle;
        if (!axis_->homed()) enterFault("homing failed");
      }
      break;

    case Task::Tracking: {
      const float t = (float)(tickCount_ - startTick_) * dt;
      if (t > activeTrajectory_->duration()) {
        task_ = Task::Idle;
        axis_->commandStop(dt);
        break;
      }
      const Ref r = activeTrajectory_->sample(t);
      bool TRACKING_OPEN_LOOP = false;
      if (TRACKING_OPEN_LOOP) {
        aCmd = (r.vel - axis_->velocity()) / dt;                 // P-regulator but with a P that makes v-next = r.vel in Axis. Clamps to A_MAX.
      } else {
        aCmd = controller_->computeTracking(x, r);
      }
      axis_->commandAcceleration(aCmd, dt);
      break;
    }

    case Task::ControlEnergy: {
      if (!pinSensor_->valid()) {
        enterFault("pin sensor errors");
        axis_->commandStop(dt);
        break;
      }

      // IF catching and balancing is requested AND pin is fairly upright and still
      //   switch to balancing at the same place
      if(catch_ && fabs(x.theta) < 0.35 && fabs(x.omega + 6.9 * x.theta) < 1.5) {
        task_ = Task::Balance;
        balanceRefPos_ = energyRefPos_;
        pinHold_.setOrigin(balanceRefPos_);
        follow(pinHold_);
      }

      aCmd = controller_->computeEnergyControl(x, targetEnergy_, energyRefPos_);
      axis_->commandAcceleration(aCmd, dt);
      break;
    }


    case Task::PidBalance: {
      if (fabsf(x.theta) > PIN_ANGLE_LIMIT_RAD) {
        enterFault("PidBalance pin angle limit exceeded");
        axis_->commandStop(dt);
        break;
      }
      if (!pinSensor_->valid()) {
        enterFault("PidBalance pin sensor errors");
        axis_->commandStop(dt);
        break;
      }

      // float t = (float)(tickCount_ - startTick_) * dt;

      // //
      // // if move is complete switch to stand still
      // // 
      // if (t > activeTrajectory_->duration()) {   // motion finished: stand still again
      //   follow(pinHold_);
      //   t = 0.0f;
      // }

      // //
      // // Let reference follow active trajectory
      // // 
      // const Ref r = activeTrajectory_->sample(t);

      //
      // Compute current wagon acceleration
      //
      aCmd = controller_->computePidBalance(x);
      axis_->commandAcceleration(aCmd, dt);
      break;
    }

    case Task::Balance: {
      if (fabsf(x.theta) > PIN_ANGLE_LIMIT_RAD) {
        enterFault("pin angle limit exceeded");
        axis_->commandStop(dt);
        break;
      }
      if (!pinSensor_->valid()) {
        enterFault("pin sensor errors");
        axis_->commandStop(dt);
        break;
      }

      float t = (float)(tickCount_ - startTick_) * dt;

      //
      // if move is complete switch to stand still
      // 
      if (t > activeTrajectory_->duration()) {   // motion finished: stand still again
        follow(pinHold_);
        t = 0.0f;
      }

      //
      // Let reference follow active trajectory
      // 
      const Ref r = activeTrajectory_->sample(t);

      //
      // Compute current wagon acceleration
      //
      aCmd = controller_->computeBalance(x, r);
      axis_->commandAcceleration(aCmd, dt);
      break;
    }
  }

  if (logger_->enabled()) {
    LogSample s;
    s.t_us  = micros();
    s.s     = x.s;
    s.v     = x.v;
    s.theta = x.theta;
    s.omega = x.omega;
    s.a     = aCmd;
    s.task  = (uint8_t)task_;
    logger_->push(s);
    }

  tickCount_++;
}

// ---------------------------------------------------------------------------
//  Commands (background context, between ticks)
// ---------------------------------------------------------------------------
bool TaskHandler::home() {
  logPrintf("Homing...");
  if (task_ != Task::Idle) return fail("not idle");
  axis_->startHoming();
  task_ = Task::Homing;
  return true;
}

bool TaskHandler::stopOrClear() {
  if (task_ == Task::Fault) {
    axis_->clearFaults();
    pinSensor_->clearFaults();
    task_ = Task::Idle;
    return true;
  }
  if (task_ == Task::Homing) axis_->cancelHoming();
  task_ = Task::Idle;
  return true;
}

bool TaskHandler::beginTracking(Trajectory& tr) {
  if (task_ != Task::Idle)   return fail("not idle");
  if (!axis_->homed())       return fail("axis not homed (use 'h')");
  if (fabsf(axis_->velocity()) > 0.005f) return fail("axis still moving, try again");

  tr.setOrigin(axis_->position());
  switch(tr.fitsLimits(SOFT_MIN_M, axis_->maxPosition(), axis_->maxVelocity(), 1.0f * A_MAX)) {
    case 0:   break;
    case 1:   return fail("trajectory exceeds position limits");
    case 2:   return fail("trajectory exceeds velocity limits");
    case 3:   return fail("trajectory exceeds acceleration limits");
    case 4:   return fail("invalid horizon");
    default:  return fail("unknown reason");
  }
  activeTrajectory_ = &tr;
  startTick_ = tickCount_;
  task_ = Task::Tracking;
  logPrintf("Tracking started, duration %f", tr.duration());
  return true;
}

bool TaskHandler::startSine(float amplitudeM, float freqHz) {
  if (amplitudeM <= 0.0f || freqHz <= 0.0f) return fail("amplitude and frequency must be > 0");
  sine_.configure(amplitudeM, freqHz, SINE_RAMP_S);
  return beginTracking(sine_);
}

// Smooth point-to-point move: cubic with zero end velocities, duration chosen so the
// peak acceleration (6*d/T^2) stays at half of A_MAX and the peak velocity (1.5*d/T)
// at half of V_MAX.
bool TaskHandler::startMoveTo(float targetM) {
  if (task_ != Task::Idle) return fail("not idle");
  if (!axis_->homed())     return fail("axis not homed (use 'h')");

  const float d = targetM - axis_->position();
  const float ad = fabsf(d);
  if (ad < 1e-4f) return true;

  float T = sqrtf(12.0f * ad / A_MAX);
  const float Tv = 3.0f * ad / V_MAX;
  if (Tv > T) T = Tv;
  if (T < 0.5f) T = 0.5f;

  table_.clear();
  table_.add(0.0f, 0.0f, 0.0f);
  table_.add(T, d, 0.0f);
  return beginTracking(table_);
}

bool TaskHandler::startQuickMove(float length, float maxSpeed, float Acc, float Dec) {
  quickTraj_.configure(length, maxSpeed, Acc, Dec);
  return beginTracking(quickTraj_);
}

bool TaskHandler::startDemoTable() {
  table_.loadDemo();
  return beginTracking(table_);
}

bool TaskHandler::startBalance() {
  if (task_ != Task::Idle)           return fail("not idle");
  if (!axis_->homed())               return fail("axis not homed");
  if (!pinSensor_->valid())          return fail("pin sensor not valid");
  if (fabsf(pinSensor_->angle()) > 0.5f * PIN_ANGLE_LIMIT_RAD) return fail("pin not near upright");

  balanceRefPos_ = axis_->position();

  // start by standing still
  pinHold_.setOrigin(balanceRefPos_);
  follow(pinHold_);

  task_ = Task::Balance;
  return true;
}


bool TaskHandler::startPidBalance() {
  if (task_ != Task::Idle)           return fail("not idle");
  if (!axis_->homed())               return fail("axis not homed");
  if (!pinSensor_->valid())          return fail("pin sensor not valid");
  if (fabsf(pinSensor_->angle()) > 0.5f * PIN_ANGLE_LIMIT_RAD) return fail("pin not near upright");

  // // start by standing still
  // pinHold_.setOrigin(balanceRefPos_);
  // follow(pinHold_);
  // logPrintf("kp kd refTeta teta omega s v acc");

  task_ = Task::PidBalance;
  return true;
}


bool TaskHandler::startControlEnergy(float targetEnergy, bool catchPin) {
  if (!axis_->homed())               return fail("axis not homed");
  if (!pinSensor_->valid())          return fail("pin sensor not valid");

  targetEnergy_ = targetEnergy;
  catch_ = catchPin;

  if (task_ == Task::Idle) {
    energyRefPos_ = axis_->position();
  }

  logPrintf("Start energy swing, e:%.3f refPos %.3f", targetEnergy_, energyRefPos_);
  task_ = Task::ControlEnergy;
  return true;
}


bool TaskHandler::canStartPinMotion() {
  if (task_ != Task::Balance)          return fail("not balancing (use 'b' first)");
  if (activeTrajectory_ != &pinHold_) return fail("a pin motion is already running");
  return true;
}

bool TaskHandler::beginPinMotion(PinTrajectory& tr) {
  tr.setOrigin(balanceRefPos_);
  const float step = fmaxf(tr.checkHorizon() / 200.0f, 0.001f);
  if (tr.fitsLimits(SOFT_MIN_M, axis_->maxPosition(), axis_->maxVelocity(),
                    PIN_REF_ACC_MAX, step) != 0) {
    return fail("pin motion exceeds limits");
  }
  follow(tr);
  return true;
}

bool TaskHandler::startPinSine(float amplitudeM, float freqHz, int cycles) {
  if (amplitudeM <= 0.0f || freqHz <= 0.0f || cycles < 1) return fail("invalid sine parameters");
  if (!canStartPinMotion()) return false;
  pinSine_.configure(amplitudeM, freqHz, cycles, PIN_SINE_RAMP_S);
  return beginPinMotion(pinSine_);
}

bool TaskHandler::startPinSquare(float heightM, float edgeS, float holdS, int cycles) {
  if (edgeS <= 0.0f || holdS < 0.0f || cycles < 1) return fail("invalid square parameters");
  if (!canStartPinMotion()) return false;
  pinSquare_.configure(heightM, edgeS, holdS, cycles);
  return beginPinMotion(pinSquare_);
}
