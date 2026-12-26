
#include <SPI.h>
#include "as5048a.h"
#include "log-plot.h"


namespace {
constexpr float PI_F     = 3.14159265f;
constexpr float TWO_PI_F = 6.28318531f;

// AS5048A frames 
//   command: bit15 parity (even), bit14 R/W (1 = read), bits13..0 address
//   0xFFFF = read register 0x3FFF (angle) with parity already included
//   0x0000 = NOP
//   reply:  bit15 parity (even over all 16 bits), bit14 error flag, bits13..0 data
constexpr uint16_t CMD_READ_ANGLE = 0xFFFF;
constexpr uint16_t CMD_NOP        = 0x0000;

inline float wrapPi(float a) {
  while (a >  PI_F) a -= TWO_PI_F;
  while (a < -PI_F) a += TWO_PI_F;
  return a;
}
}  // namespace

void PinAngleSensor::begin() {
  pinMode(AS5048A_CS_PIN, OUTPUT);
  digitalWrite(AS5048A_CS_PIN, HIGH);
  SPI.begin();

  uint16_t raw;
  if (readRaw(raw)) {
    rawRad_ = (float)raw * (TWO_PI_F / 16384.0f);
  }
  angle_ = wrapPi(PIN_SIGN * rawRad_ - zeroRad_);
  prev_ = angle_;
  omega_ = 0.0f;
  resetFilter_ = false;
}

// The AS5048A answers a command in the NEXT frame. Reading twice (command, then NOP)
// returns the angle sampled at the time of the command, at the cost of ~30 us at 1 MHz.
bool PinAngleSensor::readRaw(uint16_t& raw) {
  SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE1));
  digitalWriteFast(AS5048A_CS_PIN, LOW);
  SPI.transfer16(CMD_READ_ANGLE);
  digitalWriteFast(AS5048A_CS_PIN, HIGH);
  delayNanoseconds(500);                      // CS must stay high between frames
  digitalWriteFast(AS5048A_CS_PIN, LOW);
  const uint16_t reply = SPI.transfer16(CMD_NOP);
  digitalWriteFast(AS5048A_CS_PIN, HIGH);
  SPI.endTransaction();

  if (__builtin_parity(reply) != 0) return false;   // parity must be even
  if (reply & 0x4000) return false;                  // error flag
  raw = reply & 0x3FFF;
  return true;
}


uint16_t PinAngleSensor::readDiagnostics() {
  SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE1));
  digitalWrite(AS5048A_CS_PIN, LOW);
  
  SPI.transfer16(0x7FFD);          // request diagnostics/AGC
  digitalWrite(AS5048A_CS_PIN, HIGH);
  delayMicroseconds(1);

  digitalWrite(AS5048A_CS_PIN, LOW);
  uint16_t resp = SPI.transfer16(0xC000);  // NOP, returns the AGC register
  digitalWrite(AS5048A_CS_PIN, HIGH);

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

void PinAngleSensor::update(float dt) {
  uint16_t raw;
  if (readRaw(raw)) {
    consecutiveErrors_ = 0;
    rawRad_ = (float)raw * (TWO_PI_F / 16384.0f);
  } else {
    errors_++;
    if (consecutiveErrors_ < 255) consecutiveErrors_++;
    // keep the previous raw value
  }

  const float ang = wrapPi(PIN_SIGN * rawRad_ - zeroRad_);
  if (resetFilter_) {
    omega_ = 0.0f;
    resetFilter_ = false;
  } else {
    const float w = wrapPi(ang - prev_) / dt;
    const float alpha = dt / (POLE_VEL_FILTER_TAU_S + dt);
    omega_ += alpha * (w - omega_);
  }
  prev_ = ang;
  angle_ = ang;
}

void PinAngleSensor::calibrateUpright() {
  zeroRad_ = PIN_SIGN * rawRad_;
  resetFilter_ = true;
}

