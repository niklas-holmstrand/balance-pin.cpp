
#include <SPI.h>
#include "config.h"
#include "task-handler.h"
#include "log-plot.h"
#include "as5048a.h"
#include "lin-axis.h"
#include "controller.h"
#include "quick-logger.h"

Axis        axis;
Logger      logger;
Controller  controller;
TaskHandler tasks;
IntervalTimer stepTimer;
PinAngleSensor pinSensor;

static uint32_t nextTickUs = 0; // Tier2, time for next tick
static uint32_t tickMaxUs  = 0; // Tier2, longest duration of a tick-execution
static uint32_t overruns   = 0; // Tier2, n ticks not executed on time


static enum {NO_SEQUENCE, Q_MOVE_TEST, AUTO_BALANCE} taskSequence = NO_SEQUENCE;
static enum {Q_HOME, Q_MOV_TO_START, Q_QMOVING, Q_DONE} QSequence = Q_DONE;
static enum {AB_WAITING, AB_BALANCING} ABSequence = AB_WAITING;

static float qTestMoveAcc = 2.0;

float sinFq = 1;
float sinAmplM = 0.02;

FASTRUN void stepIsr() { axis.stepIsr(); }

float degToRad(float deg) {return deg * 3.1415 / 180.0; };

/////////////////////////////////////////////////////////////////////////////
//
// Tier 3: keep every piece short and non-blocking.
//
static void printHelp() {
  logPrintf("Commands:");
  logPrintf("  h                 home against the MIN & MAX end stops");
  logPrintf("  e [e]             swing and strive for pin-energy e");
  logPrintf("  f                 swing up and start balance");
  logPrintf("  g <pos_m>         smooth move to absolute position");
  logPrintf("  s <amp_m> <Hz>    sine motion around the current position");
  logPrintf("  a                 swing up and balance");
  logPrintf("  m                 demo waypoint trajectory");
  logPrintf("  b                 balance (needs LQR gains)");
  logPrintf("  c                 calibrate: hold the pin upright, send c");
  logPrintf("  x                 stop / clear fault");
  logPrintf("  l                 toggle CSV logging");
  logPrintf("  q                 test quick move");
  logPrintf("  i                 increase q-test acc");
  logPrintf("  u                 decrease q-test acc");
  logPrintf("  p                 print status");
  logPrintf("  w                      start following sin balance trajectory");
  logPrintf("  r [length, motionTime] start following square balance trajectory");
  logPrintf("  o                 balance with simple pid-algo");
  logPrintf("  j  <kp> <kd> <kpo> <kdo>  set pid gains");
}

static void printStatus() {
  logPrintf("task= %s", tasks.taskName());
  if (tasks.task() == Task::Fault) { 
    logPrintf(" (%s)", tasks.faultReason());
  }
  logPrintf(" homed= %d", axis.homed() ? 1 : 0);
  logPrintf(" any axis faults= 0x%0X", axis.faults());
  logPrintf(" pos= %.4f", axis.position());
  logPrintf(" vel= %.3f", axis.velocity());
  logPrintf(" maxPosition = %.3f", axis.maxPosition());
  logPrintf(" theta=%04f", pinSensor.angle());
  logPrintf(" omega=%03f", pinSensor.velocity());
  logPrintf(" driver= %s", axis.driverOk() ? "ok" : "no-uart");
  logPrintf(" pinSensorErr= %d", pinSensor.errorCount());
  logPrintf(" tickMaxUs= %d", tickMaxUs);
  logPrintf(" overruns= %d", overruns);
  logPrintf(" logDropped= %d", logger.dropped());
  logPrintf(" sequence= %d Qmove %d AB %d", (int) taskSequence, (int) QSequence, (int) ABSequence);
  logPrintf(" pinSensor valid= %d", (int) pinSensor.valid());
  pinSensor.readDiagnostics();
  
}

static void handleLine(char* line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;

  bool ok = true;
  switch (line[0]) {
    case 'j': {
      float kp = 0.0f, kd = 0.0f;
      float kpo = 0.0f, kdo = 0.0f;
      if (sscanf(line + 1, "%f %f %f %f", &kp, &kd, &kpo, &kdo) != 4) { kp = -32.0; kd = 3.0; kpo = 0.5; kdo = -0.25; }
      logPrintf("set pid-balance gains kp: %.3f kd: %.3f kpo: %.3f kdo: %.3f", kp, kd, kpo, kdo);
      controller.setPidGains(kp, kd, kpo, kdo);
      break;
    }
    case 'o': {
      ok = tasks.startPidBalance();
      break;
    }
    case 'h': ok = tasks.home(); break;
    case 'x': {
      resetSequence("Manual stop"); 
      ok = tasks.stopOrClear(); 
      break;
    }
    case 's': {
      if (sscanf(line + 1, "%f %f", &sinAmplM, &sinFq) != 2) { sinAmplM = 0.04; sinFq = 1; }
      logPrintf("Starts sin move;  ampl: %.3f fq: %.2f around %.3f",sinAmplM, sinFq, axis.position());
      ok = tasks.startSine(sinAmplM, sinFq);
      break;
    }
    case 'g': {
      float p = 0.0f;
      if (sscanf(line + 1, "%f", &p) != 1) { logPrintf("usage: g <pos_m>"); return; }
      ok = tasks.startMoveTo(p);
      break;
    }
    case 'e': {
      float e = 0.0f;
      if (sscanf(line + 1, "%f", &e) != 1) { e = -70; }
      ok = tasks.startControlEnergy(e, false);
      break;
    }
    case 'f': {
      ok = tasks.startControlEnergy(10, true);
      break;
    }
    case 'i': {
      qTestMoveAcc += 0.1;
      logPrintf("q-testacc increased, now: %.2f", qTestMoveAcc);
      break;
    }
    case 'u': {
      qTestMoveAcc -= 0.1;
      logPrintf("q-testacc decreased, now: %.2f", qTestMoveAcc);
      break;
    }
    case 'q': {
      taskSequence = Q_MOVE_TEST;
      QSequence = Q_DONE;
      break;
    }
    case 'a': {
      logPrintf("Start auto balance...");
      taskSequence = AUTO_BALANCE;
      ABSequence = AB_WAITING;
      break;
    }

    case 'm': ok = tasks.startDemoTable(); break;
    case 'b': ok = tasks.startBalance(); break;

    case 'w':
      float ampl, freq;
      if (sscanf(line + 1, "%f %f", &ampl, &freq) != 2) { ampl = 0.12; freq = 0.8; }
      logPrintf("sin balance move ampl:%f  freq: %f", ampl, freq);
      ok = tasks.startPinSine(ampl, freq, 5); break; 

    case 'r':
      float length, motionTime;
      if (sscanf(line + 1, "%f %f", &length, &motionTime) != 2) { length = 0.25; motionTime = 0.95; }
      logPrintf("square balance move lenght:%f  motionTime: %f", length, motionTime);
      ok = tasks.startPinSquare(length, motionTime, 1.0f, 5); break;

    case 'c':
      pinSensor.calibrateUpright();
      logPrintf("pinSensor zero set (%0.4f)", pinSensor.getThetaOffset());
      return;
    case 'l':
      logger.enable(!logger.enabled());
      logPrintf(logger.enabled() ? "logging on" : "logging off");
      return;
    case 'p': printStatus(); return;
    default:  printHelp();   return;
  }
  logPrintf(ok ? "ok" : tasks.message());
}

static void pollSerial() {
  static char buf[48];
  static uint8_t len = 0;
  int c = 0;
  while ( (c = getChar()) != NO_CHAR) {
    if (c == '\n' || c == '\r') {
      if (len > 0) { 
        buf[len] = '\0'; 
        handleLine(buf); 
        len = 0; 
      }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = (char) c;
    }
  }
}

static void handleTaskSequence() {
  if(tasks.task() == Task::Fault && taskSequence != NO_SEQUENCE && taskSequence != AUTO_BALANCE) {
    resetSequence("Stop due to fault");
  }

  switch (taskSequence) {
    case NO_SEQUENCE:
      break;

    case AUTO_BALANCE:
      switch (ABSequence) {
        case AB_WAITING:
          tasks.stopOrClear(); 
          if(fabs(pinSensor.angle()) < degToRad(5.0)) {
            logPrintf("Activated balance");
            tasks.startBalance();
            ABSequence = AB_BALANCING;
          }
          break;
        case AB_BALANCING:
          if(tasks.task() == Task::Fault) {
            tasks.stopOrClear(); 
            ABSequence = AB_WAITING;
          }
          break;
      }
      break;

    case Q_MOVE_TEST:
//      const float startPos = 0.02;
      const float startPos = 0.45;
      switch (QSequence) {
        case Q_DONE:
          if(axis.homed()) {
            QSequence = Q_MOV_TO_START;
            if (!tasks.startMoveTo(startPos)) { resetSequence("StartMove fail"); } // duplicated code
            break;
          }
          QSequence = Q_HOME;
          if (!tasks.home()) {resetSequence("Home fail"); }
          break;
        case Q_HOME:
          if(tasks.task() == Task::Homing) {
            break;
          }
          QSequence = Q_MOV_TO_START;
          if (!tasks.startMoveTo(startPos)) { resetSequence("StartMove fail"); }
          break;
        case Q_MOV_TO_START:
          if(tasks.task() == Task::Tracking) {
            break;
          }
          QSequence = Q_QMOVING;
//          if (!tasks.startQuickMove(0.4, 1.2, qTestMoveAcc, 3.5)) { resetSequence("StartQuickMove fail"); }
          if (!tasks.startQuickMove(-0.4, 1.2, qTestMoveAcc, 3.5)) { resetSequence("StartQuickMove fail"); }
          break;
        case Q_QMOVING:
          if(tasks.task() == Task::Tracking) {
            break;
          }
          QSequence = Q_DONE; // loop
//          resetSequence("QuickMove done");
      }
      break;
  }

}

static void resetSequence(String reason)
{
  logPrintf("Reset sequence due to: %s (taskHandler: %s)", reason.c_str(), tasks.message());
  taskSequence = NO_SEQUENCE;
  QSequence = Q_DONE;
}

static void background() {
  pollSerial();
  logger.flush(2);

  handleTaskSequence();

  // The UART status read blocks for about a millisecond: only do it when nothing is moving.
  static uint32_t lastPollMs = 0;
  const Task m = tasks.task();
  if ((m == Task::Idle || m == Task::Fault) && millis() - lastPollMs > 1000) {
    lastPollMs = millis();
    axis.pollDriver();
  }
}

/////////////////////////////////////////////////////////////////////////////

void setup() {

  logger.begin();
  controller.setBalanceGains(-29.5f, -20.7f, -75.4f, -10.5f);

//  pinMode(LED_BUILTIN, OUTPUT);
  pinSensor.begin();
  axis.begin();

  tasks.begin(&axis, &pinSensor, &controller, &logger);
  
  stepTimer.begin(stepIsr, 1000000.0f / (float)STEP_ISR_HZ);

  nextTickUs = micros() + CONTROL_PERIOD_US;
  logPrintf("================== Balance pin test ======================");
  logPrintf(axis.driverOk() ? "TMC2209 UART: ok" : "TMC2209 UART: no answer (STEP/DIR only)");
}




uint32_t tickNr = 0;
void loop() {

  const uint32_t now = micros();

  //
  // Tier 2: fixed-rate control tick, scheduled against an absolute deadline.
  //
  if ((int32_t)(now - nextTickUs) >= 0) {
    nextTickUs += CONTROL_PERIOD_US;
    if ((int32_t)(now - nextTickUs) >= 0) {      // we missed at least one whole tick
      overruns++;
      nextTickUs = now + CONTROL_PERIOD_US;
    }
    const uint32_t t0 = micros();
    tasks.tick(CONTROL_DT);


    const uint32_t dur = micros() - t0;
    if (dur > tickMaxUs) 
      tickMaxUs = dur;

    return;
  }

  //
  // Tier 3: only when there is slack before the next tick.
  //
  if ((int32_t)(nextTickUs - now) > (int32_t)BACKGROUND_GUARD_US) {
    background();
  }

}
