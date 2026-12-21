#include <Arduino.h>
#include "log-plot.h"
#include <stdarg.h>
#include <stdio.h>

void logPlotInit(double diagramTimeRange, std::initializer_list<PlotQuantity> quantities){

  String quantitiesString;
  for (const PlotQuantity& q : quantities) {
    quantitiesString.append(":" + q.m_name + ":" + String(q.m_minValue) + ":" + String(q.m_maxValue));
  }

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  // Initialize log-plotter receiver  
  Serial.printf("S-%lf%s\r\n", diagramTimeRange, quantitiesString.c_str());
}


void logPrintf(const char* fmt, ...) {
  char buf[256];

  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (n < 0) return;                       // formatting error

  Serial.printf("L-%s\r\n", buf);
}

int getChar() {
  if (Serial.available() > 0) {
    return (int) Serial.read();
  } 

  return NO_CHAR;
}