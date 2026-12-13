
#include <SPI.h>
#include "log-plot.h"


const uint32_t SPI_CLOCK_HZ = 1000000;   // 1 MHz
const uint16_t CMD_READ_ANGLE = 0xFFFF; // read | address 0x3FFF | parity.
const int CS_PIN = 10;

uint16_t readAngleRaw() {
  SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW);
  
  uint16_t reply = SPI.transfer16(CMD_READ_ANGLE);
  //uint16_t reply = 73;
  bool error = reply & 0x4000;            // error flag
  uint16_t angle = reply & 0x3FFF;        // 14-bit angle

  if(error) {
    Serial.printf("Error flag rotation encoder\r\n");
  }

  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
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
const int XOFFSET = 50;
void loop() {
  // uint16_t rawAngle = readAngleRaw();
  // Serial.printf("Raw angle: %d  %d\r\n", (int) rawAngle, i++);
  float angle = readAngleDeg()- 200.0 + 180.0;
  if(angle < 0.0) {
    angle += 360.0;
  }

  angle -= 180.0;
//  Serial.printf("L-Angle: %6.2f  \r\n", angle);
//  Serial.printf("P-%6.2f:67.0\r\n", 4.0 * angle);
  plot(4. * angle, 68 - angle);

  int x;
  if(angle < 180.0) {
    x = (int) angle + XOFFSET;
  } else {
    x = int( angle - 360.0 + XOFFSET);
  }

  //Serial.printf("L-! %*s\r\n", x, "=");
  logPrintf(" %*s\r\n", x, "=");
//  Serial.flush();
  delay(50);

  // digitalWrite(LED_BUILTIN, HIGH);
  // delay(100);
  // digitalWrite(LED_BUILTIN, LOW);

}
