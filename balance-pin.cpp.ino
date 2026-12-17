
#include <SPI.h>
#include "log-plot.h"
#include "as5048a.h"




void setup() {
//  pinMode(LED_BUILTIN, OUTPUT);
  as5048Init();


  logPlotInit(5.0, {
    {"Anlge", -100., 100.},
    {"myTest", 50., 70.}
    });
}

int i = 0;
static int32_t lastTime;
void loop() {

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
  logPrintf("Angle %lf  dt=%d \r\n", angle, (int) (now - lastTime) );
  lastTime = now;


}
