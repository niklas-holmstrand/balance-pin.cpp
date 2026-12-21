
#include <SPI.h>
#include "log-plot.h"
#include "as5048a.h"

/////////////////////////////////////////////////////////////////////////////
//
// Temp motor stuff
#include <Arduino.h>
#include <TMC2209.h>

const int STEP_PIN = 2;
const int DIR_PIN  = 3;
const int EN_PIN   = 4;
const int ENDSTOP_MIN_PIN = 5; 
const int ENDSTOP_MAX_PIN = 6;

// ---- Settings to adjust ----
const int      RUN_CURRENT_PERCENT  = 40;   // 0-100 % of the driver's full-scale current. START LOW.
const int      HOLD_CURRENT_PERCENT = 10;   // current when standing still
const uint16_t MICROSTEPS           = 8;   // 1, 2, 4, 8, 16, 32, 64, 128 or 256
const uint32_t STEP_INTERVAL_US     = 800;  // time between steps
const uint32_t PAUSE_MS             = 500;
// ----------------------------

const int STEPS_PER_REV = 200;              // 1.8 degree motor; use 400 for a 0.9 degree motor
const uint32_t UART_BAUD = 115200;

TMC2209 driver;
HardwareSerial & uartPort = Serial1;
bool uartOk = false;

void moveSteps(bool forward, uint32_t steps) {
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  delayMicroseconds(5);
  for (uint32_t i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_INTERVAL_US - 5);
  }
}



// Move 'steps' microsteps with a trapezoidal profile.
// vMax in microsteps/s, accel in microsteps/s^2.
// Speed after n steps of constant acceleration from rest: v = sqrt(2*a*n).
// The same formula applied to the steps REMAINING gives the braking curve.
// Taking the minimum of both and vMax gives a trapezoid, or a triangle for short moves.
void moveStepsRamp(bool forward, uint32_t steps, float vMax, float accel) {
  const float vMin = 50.0f;                 // start/stop speed in microsteps/s (must be > 0)

  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  delayMicroseconds(5);

  uint32_t nextStepTime = micros();
  for (uint32_t i = 0; i < steps; i++) {
    float vAccel = sqrtf(2.0f * accel * (float)(i + 1));       // speed limit from accelerating
    float vDecel = sqrtf(2.0f * accel * (float)(steps - i));   // speed limit from needing to stop
    float v = fminf(fminf(vAccel, vDecel), vMax);
    if (v < vMin) v = vMin;

    while ((int32_t)(micros() - nextStepTime) < 0) {}          // wait for this step's time
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(3);
    digitalWrite(STEP_PIN, LOW);

    nextStepTime += (uint32_t)(1000000.0f / v);                // time until the next step
  }
}

bool getDriverStatus() {
  TMC2209::Status status = driver.getStatus();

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
  if(status.stealth_chop_mode) {     statusStr.append("chop-mode ");  }
  if(status.standstill) {     statusStr.append("stand-still ");  }

  logPrintf("Status flags: %s \r\n", statusStr.c_str());
  //logPrintf("Current-scaling: %d \r\n", (int) status.current_scaling);
  return false;
}



void motorSetup() {
  pinMode(ENDSTOP_MIN_PIN, INPUT_PULLUP);
  pinMode(ENDSTOP_MAX_PIN, INPUT_PULLUP);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  //pinMode(EN_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  //digitalWrite(EN_PIN, HIGH);                 // driver disabled while configuring
  driver.setHardwareEnablePin(EN_PIN);
  driver.setup(uartPort, UART_BAUD, TMC2209::SERIAL_ADDRESS_0);
  delay(100);

  uartOk = driver.isSetupAndCommunicating();
  logPrintf("UART communicating: %s", uartOk ? "yes" : "no");

  if (uartOk) {
    // Version (verify): the TMC2209 should report 0x21
    logPrintf("Chip version: 0x%0Xd", driver.getVersion());

    // Current: percent of full scale. The Vref pot has no effect in this mode.
    driver.setRunCurrent(RUN_CURRENT_PERCENT);
    driver.setHoldCurrent(HOLD_CURRENT_PERCENT);
    driver.enableAutomaticCurrentScaling();
    driver.disableStealthChop();
    // Microstepping (verify): overrides what MS1/MS2 chose at power-up
    driver.setMicrostepsPerStep(MICROSTEPS);

    driver.enable();                          // software enable
  }

  logPrintf("Hardware disabled (EN pin): ");
  logPrintf(driver.hardwareDisabled() ? "yes" : "no");

}

/////////////////////////////////////////////////////////////////////////////


void setup() {
//  pinMode(LED_BUILTIN, OUTPUT);
  as5048Init();

  motorSetup();

  logPlotInit(5.0, {
    {"Anlge", -100., 100.},
    {"myTest", 50., 70.}
    });
}


///////////////////////////////
// const float    MAX_SPEED_RPS        = 32.0f; // cruise speed, revolutions per second
// const float    ACCEL_RPS2           = 70.0f; // acceleration, revolutions per second^2
// const float    MOVE_REVS            = 16.0f; // distance of each move
const float    MAX_SPEED_RPS        = 32.0f; // cruise speed, revolutions per second
float    ACCEL_RPS2           = 16.0f; // acceleration, revolutions per second^2
const float    MOVE_REVS            = 3.0f; // distance of each move


const int32_t RUN_VELOCITY = 20000;
const int32_t STOP_VELOCITY = 0;
const int RUN_DURATION = 2000;
const int STOP_DURATION = 1000;
bool invert_direction = false;
////////////////////////////////////////




int i = 0;
int inChar;
static int32_t lastTime;
void loop() {

  inChar = getChar();
  if(inChar != NO_CHAR) {
    logPrintf("Got Character: <%c>", (char) inChar);

    switch(inChar) {
      case 'l':
        ACCEL_RPS2 = ACCEL_RPS2 * 1.2;
        logPrintf("Acceleration increased: %.2f", ACCEL_RPS2);
        break;
      case 'k':
        ACCEL_RPS2 = ACCEL_RPS2 / 1.2;
        logPrintf("Acceleration decreased: %.2f", ACCEL_RPS2);
        break;
    }
  }


  // Delay, make sure to start on even intervals
  static uint32_t next = micros();
  next += 50000;
  while ((int32_t)(micros() - next) < 0) {}

//  delay(50);



  // uint16_t rawAngle = readAngleRaw();
  // logPrintf("Raw angle: %d  %d\r\n", (int) rawAngle, i++);

  float angle = readAngleDeg()+ 50.2;
  if(angle < 0.0) {
    angle += 360.0;
  }

  angle -= 180.0;
  plot(4. * angle, 60 - angle);
  uint32_t now = micros();
//  logPrintf("Angle %lf  dt=%d \r\n", angle, (int) (now - lastTime) );
  int periodMs = (int) ((now - lastTime)/1000);
  logPrintf("period=%d ms fq=%lf \r\n", periodMs , 1000. / (double) periodMs );
  lastTime = now;

/////////////////////////////////////////////////////////////////////////////
//
// Temp motor stuff

  float stepsPerRev = (float)STEPS_PER_REV * MICROSTEPS;
  uint32_t steps = (uint32_t)(MOVE_REVS * stepsPerRev);
  float vMax  = MAX_SPEED_RPS * stepsPerRev;   // microsteps/s
  float accel = ACCEL_RPS2 * stepsPerRev;      // microsteps/s^2

  moveStepsRamp(true, steps, vMax, accel);
//  delay(PAUSE_MS);
  moveStepsRamp(false, steps, vMax, accel);
//  delay(PAUSE_MS);

////////////////////////////////////////////////////////////////77777
  // driver.moveAtVelocity(STOP_VELOCITY);
  // delay(STOP_DURATION);
  // if (invert_direction)
  // {
  //   driver.enableInverseMotorDirection();
  // }
  // else
  // {
  //   driver.disableInverseMotorDirection();
  // }
  // invert_direction = not invert_direction;

  // driver.moveAtVelocity(RUN_VELOCITY);

  // delay(RUN_DURATION);
///////////////////////////////////////////////////////////////////

  // uint32_t steps = (uint32_t)STEPS_PER_REV * MICROSTEPS;  // one revolution
  // moveSteps(true, steps);
  // delay(PAUSE_MS);
  // moveSteps(false, steps);
  // delay(PAUSE_MS);
///////////////////////////////////////////////////////////////////

  getDriverStatus();
//  logPrintf("End switches min: %d max %d", (int) digitalRead(ENDSTOP_MIN_PIN), (int) digitalRead(ENDSTOP_MAX_PIN));


/////////////////////////////////////////////////////////////////////////////

}
