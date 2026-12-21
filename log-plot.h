#pragma once

class PlotQuantity {
  public:
  PlotQuantity(  String name, double minValue, double maxValue): 
    m_name(name),  m_minValue(minValue),  m_maxValue(maxValue) {}
  
  String m_name;
  double m_minValue;
  double m_maxValue;
};

void logPlotInit(double diagramTimeRange, std::initializer_list<PlotQuantity> quantities);
void logPrintf(const char* fmt, ...);

template <typename... Args>
void plot(Args... values) {
  static_assert(sizeof...(Args) >= 1, "plot() needs at least one value");
 
  Serial.print("P-");
  // fold expression: prints ":value" for each argument
  ((Serial.print(':'), Serial.print(static_cast<double>(values), 4)), ...);
  Serial.print("\r\n");
}

const int NO_CHAR = -1;
int getChar();