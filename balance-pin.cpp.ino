
#include <SPI.h>
#include "log-plot.h"


const uint32_t SPI_CLOCK_HZ = 1000000;   // 1 MHz
const int CS_PIN = 10;

bool parityOk(uint16_t v) { return __builtin_parity(v) == 0; }  // even parity over all 16 bits

uint16_t readDiagnostics() {
  SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW);
  
  SPI.transfer16(0x7FFD);          // request diagnostics/AGC
  digitalWrite(CS_PIN, HIGH);
  delayMicroseconds(1);

  digitalWrite(CS_PIN, LOW);
  uint16_t resp = SPI.transfer16(0xC000);  // NOP, returns the AGC register
  digitalWrite(CS_PIN, HIGH);

  SPI.endTransaction();  

  uint8_t agc   = resp & 0xFF;          // 0 to 255
  bool ocf      = resp & (1 << 8);      // offset compensation finished
  bool cof      = resp & (1 << 9);      // CORDIC overflow
  bool compLow  = resp & (1 << 10);     // field too strong
  bool compHigh = resp & (1 << 11);     // field too weak
  bool error    = resp & (1 << 14);     // previous command had an error

  logPrintf("agc %d \r\n", (int) agc);
  logPrintf("offset compensation finished %d \r\n", (int) ocf);
  logPrintf("CORDIC overflow %d \r\n", (int) cof);
  logPrintf("field too strong %d \r\n", (int) compLow);
  logPrintf("field too weak %d \r\n", (int) compHigh);
  logPrintf("error %d \r\n", (int) error);
  return resp;
}


const uint16_t CMD_READ_ANGLE = 0xFFFF; // read | address 0x3FFF | parity.
const uint16_t CMD_NOP = 0xC000; // 
uint16_t readAngleRaw() {
  static uint16_t lastAngle = 0;
  SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE1));
//  digitalWrite(CS_PIN, LOW);
  
  digitalWrite(CS_PIN, LOW);  SPI.transfer16(CMD_READ_ANGLE); digitalWrite(CS_PIN, HIGH);
  delayMicroseconds(1);
  digitalWrite(CS_PIN, LOW);  uint16_t reply = SPI.transfer16(CMD_NOP); digitalWrite(CS_PIN, HIGH);

  if (!parityOk(reply) ) { 
    logPrintf("Parity error rotation encoder\r\n");
    return lastAngle; 
  }
//  uint16_t reply = SPI.transfer16(CMD_READ_ANGLE);
  //uint16_t reply = 73;
  bool error = reply & 0x4000;            // error flag
  uint16_t angle = reply & 0x3FFF;        // 14-bit angle

  if(error) {
    logPrintf("Error flag rotation encoder\r\n");
  }

  if(abs(angle-lastAngle) > 50) {
    logPrintf("Angle step %d %d\r\n", lastAngle, angle);
  }


//  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  logPrintf("Raw angle %d \r\n", (int) angle);
  lastAngle = angle;
  return angle;
}

float readAngleDeg() {
  return readAngleRaw() * (360.0f / 16384.0f);
}



void setup() {
//  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);   // deselect before first use
  SPI.begin();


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

  const int XOFFSET = 50;
  int x;
  if(angle < 180.0) {
    x = (int) angle + XOFFSET;
  } else {
    x = int( angle - 360.0 + XOFFSET);
  }

  //Serial.printf("L-! %*s\r\n", x, "=");
//  logPrintf(" %*s\r\n", x, "=");
//  readDiagnostics();

}
