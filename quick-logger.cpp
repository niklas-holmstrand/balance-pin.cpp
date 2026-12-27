#include "quick-logger.h"
#include "log-plot.h"
#include <math.h>


void Logger::begin() {
  logPlotInit(5.0, {
      {"pos, m", 0., .5},
      {"vel, m/s", -1.5 , 1.5},
      {"acc m/s2", -5., 5.},
      {"angle down deg", -45., 45.},
      {"theta deg", -25., 25.},
      {"thetaDot rad/s", -2., 2.}
    });
}

void Logger::enable(bool on) {
  if (on && !enabled_) {
    head_ = tail_ = 0;
    dropped_ = 0;
    headerPending_ = true;
  }
  enabled_ = on;
}

void Logger::push(const LogSample& s) {
  if (!enabled_) return;
  const uint16_t next = (uint16_t)((head_ + 1) % N);
  if (next == tail_) {                 // buffer full: drop the sample, never block
    dropped_++;
    return;
  }
  buf_[head_] = s;
  head_ = next;
}

void Logger::flush(int maxLines) {
  if (headerPending_ && Serial.availableForWrite() >= 80) {
    logPrintf("t_us,s_m,v_mps,theta_rad,omega_radps,a_cmd_mps2,task");
    headerPending_ = false;
  }
  int lines = 0;
  while (lines < maxLines && tail_ != head_ && Serial.availableForWrite() >= 96) {
    const LogSample& s = buf_[tail_];
    tail_ = (uint16_t)((tail_ + 1) % N);
    lines++;

//     float angle = s.theta * 180.0 / 3.141592;;
    float angle = s.theta + 3.141592;
    if (angle >= 3.141592) {
      angle -= 6.28318531;
    }
    angle *= 180.0 / 3.141592;

    if(++filterCounter %50 == 0) {  // Limit log fq for now
//      logPrintf("%d, %0.5f, %0.4f, %0.5f, %0.3f, %0.3f, %d", s.t_us, s.s, s.v, s.theta, s.omega, s.a, s.task);
      plot(s.s, s.v, s.a, angle, s.theta * 180.0 / 3.141592, s.omega);
    }
  }
}
