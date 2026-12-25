#pragma once
#include <Arduino.h>
#include "config.h"

struct LogSample {
  uint32_t t_us;
  float s, v, theta, omega, a;
  uint8_t task;
};

// Non-blocking CSV logger. push() is cheap and never blocks (called from the control
// tick); flush() writes to USB serial only while the serial buffer has room.
class Logger {
public:
  void begin();
  void enable(bool on);
  bool enabled() const { return enabled_; }

  void push(const LogSample& s);
  void flush(int maxLines);

  uint32_t dropped() const { return dropped_; }

private:
  static constexpr uint16_t N = LOG_BUFFER_SAMPLES;
  LogSample buf_[N];
  uint16_t head_ = 0;
  uint16_t tail_ = 0;
  uint32_t dropped_ = 0;
  bool enabled_ = false;
  bool headerPending_ = false;
  int filterCounter = 0;
};
