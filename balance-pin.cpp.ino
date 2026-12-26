
#include <SPI.h>
#include "config.h"
#include "task-handler.h"
#include "log-plot.h"
#include "as5048a.h"
#include "lin-axis.h"
//#include "controller.h"
#include "quick-logger.h"

Axis        axis;
Logger      logger;
//Controller  controller;
TaskHandler tasks;
IntervalTimer stepTimer;

static uint32_t nextTickUs = 0; // Tier2, time for next tick
static uint32_t tickMaxUs  = 0; // Tier2, longest duration of a tick-execution
static uint32_t overruns   = 0; // Tier2, n ticks not executed on time


float sinFq = 1;
float sinAmplM = 0.02;

FASTRUN void stepIsr() { axis.stepIsr(); }


/////////////////////////////////////////////////////////////////////////////
//
// Tier 3: keep every piece short and non-blocking.
//
static void printHelp() {
  logPrintf("Commands:");
  logPrintf("  h                 home against the MIN & MAX end stops");
  logPrintf("  g <pos_m>         smooth move to absolute position");
  logPrintf("  s <amp_m> <Hz>    sine motion around the current position");
  logPrintf("  i [m]             Increase sin frequency");
  logPrintf("  u [m]             Decrease sin frequency");
  logPrintf("  k [m]             Increase sin amplitude");
  logPrintf("  j [m]             Decrease sin amplitude");
  logPrintf("  m                 demo waypoint trajectory");
  // logPrintf("  b                 balance (needs LQR gains)");
  // logPrintf("  c                 calibrate: hold the pole upright, then send c");
  logPrintf("  x                 stop / clear fault");
  logPrintf("  l                 toggle CSV logging");
  logPrintf("  p                 print status");
}

static void printStatus() {
  logPrintf("task= %s", tasks.taskName());
  if (tasks.task() == Task::Fault) { 
    logPrintf(" (%s)", tasks.faultReason());
  }
  logPrintf(" homed= %d", axis.homed() ? 1 : 0);
  logPrintf(" pos= %.4f", axis.position());
  logPrintf(" vel= %.3f", axis.velocity());
  logPrintf(" maxPosition = %.3f", axis.maxPosition());
  // logPrintf(" theta=");      logPrintf(pole.angle(), 4);
  // logPrintf(" omega=");      logPrintf(pole.velocity(), 3);
  logPrintf(" driver= %s", axis.driverOk() ? "ok" : "no-uart");
//  logPrintf(" poleErr=");    logPrintf(pole.errorCount());
  logPrintf(" tickMaxUs= %d", tickMaxUs);
  logPrintf(" overruns= %d", overruns);
  logPrintf(" logDropped= %d", logger.dropped());
}

static void handleLine(char* line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;

  bool ok = true;
  switch (line[0]) {
    case 'h': ok = tasks.home(); break;
    case 'x': ok = tasks.stopOrClear(); break;
    case 's': {
      if (sscanf(line + 1, "%f %f", &sinAmplM, &sinFq) != 2) { sinAmplM = 0.04; sinFq = 1; }
      logPrintf("Starts sin move;  ampl: %.3f fq: %.2f around %.3f",sinAmplM, sinFq, axis.position());
      ok = tasks.startSine(sinAmplM, sinFq);
      break;
    }
    case 'i': {
      float mult = 0.;
      if (sscanf(line + 1, "%f", &mult) != 1) { mult = 1.05; }
      sinFq *= mult;
      logPrintf("Increased sin fq: %.2f", sinFq);
      ok = tasks.startSine(sinAmplM, sinFq);
      break;
    }
    case 'u': {
      float mult = 0.;
      if (sscanf(line + 1, "%f", &mult) != 1) { mult = 0.95; }
      sinFq *= mult;
      logPrintf("Decreased sin fq: %.2f", sinFq);
      ok = tasks.startSine(sinAmplM, sinFq);
      break;
    }
    case 'k': {
      float mult = 0.;
      if (sscanf(line + 1, "%f", &mult) != 1) { mult = 1.1; }
      sinAmplM *= mult;
      logPrintf("Increased sin ampl: %.3f", sinAmplM);
      ok = tasks.startSine(sinAmplM, sinFq);
      break;
    }
    case 'j': {
      float mult = 0.;
      if (sscanf(line + 1, "%f", &mult) != 1) { mult = 0.9; }
      sinAmplM *= mult;
      logPrintf("Increased sin ampl: %.3f", sinAmplM);
      ok = tasks.startSine(sinAmplM, sinFq);
      break;
    }
    case 'g': {
      float p = 0.0f;
      if (sscanf(line + 1, "%f", &p) != 1) { logPrintf("usage: g <pos_m>"); return; }
      ok = tasks.startMoveTo(p);
      break;
    }
    case 'q': {

      ok = tasks.startQuickMove(0.4, 1.2, 0.5, 1.8);
      // QuickMoveTrajectory qt;
      // logPrintf("QuickMoveTrajectory::configure l, vMax, acc, dec, ta, tc,  td, vReach, Da, Dc, Dd, D");
      // for(float a = 0.2; a <= 5.0; a += 0.2) {
      //   qt.configure(0.4, 1.2, a, 1.8);
      // }

      break;
    }
     case 'm': ok = tasks.startDemoTable(); break;
    // case 'b': ok = tasks.startBalance(); break;
    // case 'c':
    //   pole.calibrateUpright();
    //   logPrintf("pole zero set");
    //   return;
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




static void background() {
  pollSerial();
  logger.flush(2);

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

//  pinMode(LED_BUILTIN, OUTPUT);
  as5048Init();

  axis.begin();
  // int retry = 10;
  // do {
  //   axis.begin();
  //   if(axis.driverOk()) {       // If power up and UART ok
  //     break;                    // done, break out of loop
  //   }

  //   logPrintf("Stepper driver not ready wait for retry...");
  //   delay(1000);  
  // } while(--retry > 0);


//  pole.begin();
  tasks.begin(&axis/*, &pole, &controller*/, &logger);
  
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


//     if(++tickNr % 50 == 0) {                  // Every 50 tick i.e. 20Hz on 1 kHz ticks, plot angle
//       float angle = readAngleDeg() -141.7;
//       if(angle < 0.0) {
//         angle += 360.0;
//       }
//       angle -= 180.0;
//       plot(32. * angle, 60 - angle);
// //      logPrintf("Angle %lf \r\n", angle);
//     }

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
