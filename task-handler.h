#pragma once
#include <Arduino.h>
#include "config.h"
#include "lin-axis.h"
#include "as5048a.h"
#include "controller.h"
#include "quick-logger.h"
#include "trajectory.h"
#include "pin-trajectory.h"

enum class Task : uint8_t { Idle = 0, Homing, Tracking, Balance, PidBalance, ControlEnergy, Fault };

// Owns the system-level state machine and runs the control tick:
//   read pin sensor -> build plant state -> produce a command -> hand it to the Axis.
//
// tick() runs at a fixed rate (tier 2). The command methods (home(), startSine(), ...)
// are called from the background loop between ticks, in the same execution context, so
// no locking is needed. Each returns false and sets message() on refusal.
class TaskHandler {
public:
  void begin(Axis* axis , PinAngleSensor* pinSensor, Controller* controller, Logger* logger);

  void tick(float dt);

  bool home();
  bool stopOrClear();                        // stops motion, or clears a latched fault
  bool startSine(float amplitudeM, float freqHz);
  bool startMoveTo(float targetM);
  bool startQuickMove(float length, float maxSpeed, float acc, float dec);
  bool startDemoTable();
  bool startBalance();
  bool startPidBalance();
  bool startControlEnergy(float targetEnergy, bool catchPin); // catch = start balance when suitable i.e. swing up

  bool startPinSine(float amplitudeM, float freqHz, int cycles);
  bool startPinSquare(float heightM, float edgeS, float holdS, int cycles);


  Task        task() const { return task_; }
  const char* taskName() const;
  const char* message() const { return message_; }
  const char* faultReason() const { return faultReason_; }
  uint32_t    tickCount() const { return tickCount_; }

private:
  bool beginTracking(Trajectory& tr);
  bool fail(const char* msg) { message_ = msg; return false; }
  void enterFault(const char* reason);

  bool canStartPinMotion();
  bool beginPinMotion(PinTrajectory& tr);
  void follow(const Trajectory& tr) { activeTrajectory_ = &tr; startTick_ = tickCount_; }

  Axis*             axis_ = nullptr;
  PinAngleSensor*   pinSensor_ = nullptr;
  Controller* controller_ = nullptr;
  Logger*           logger_ = nullptr;

  SineTrajectory  sine_;
  TableTrajectory table_;
  QuickMoveTrajectory quickTraj_;
  const Trajectory* activeTrajectory_ = nullptr;

  PinHoldTrajectory   pinHold_;
  PinSineTrajectory   pinSine_;
  PinSquareTrajectory pinSquare_;

  Task        task_ = Task::Idle;
  uint32_t    tickCount_ = 0;
  uint32_t    startTick_ = 0;
  float       balanceRefPos_ = 0.0f;
  float       energyRefPos_ = 0.0f;
  float       targetEnergy_ = 0.0f;
  const char* message_ = "";
  const char* faultReason_ = "";
  bool        catch_ = false;
};
