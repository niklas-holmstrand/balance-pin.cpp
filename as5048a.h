#pragma once
#include "config.h"
/*
 * Interface to the rotary encoder AS5048a
 */


class PinAngleSensor {
public:
  void begin();
  void update(float dt);          // tier 2: call once per control tick
  uint16_t readDiagnostics();
  void clearFaults() { consecutiveErrors_ = 0; }
  float angle() const    { return angle_; }
  float velocity() const { return omega_; }
  float getThetaOffset() const { return zeroRad_; }

  void calibrateUpright();        // makes the current pole position the zero angle
  bool valid() const { return consecutiveErrors_ < 5; }
  uint32_t errorCount() const { return errors_; }

private:
  bool readRaw(uint16_t& raw);    // two-frame read, returns false on parity/error flag

  float rawRad_ = 0.0f;           // last good raw angle, 0..2pi
  float zeroRad_ = -2.4747;
  float angle_ = 0.0f;
  float prev_ = 0.0f;
  float omega_ = 0.0f;
  bool  resetFilter_ = true;
  uint32_t errors_ = 0;
  uint8_t consecutiveErrors_ = 0;
};