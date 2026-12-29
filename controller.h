#pragma once
#include "common-types.h"
#include "config.h"

//
// Turns plant state + reference into a commanded cart acceleration (m/s^2).
//
class Controller {
public:
  float computeTracking(const PlantState& x, const Ref& r) const;
  float computeBalance(const PlantState& x, const Ref& r) const;
  float computeEnergyControl(const PlantState& x, float targetEnergy, float refPos) const;

  void setBalanceGains(float k0, float k1, float k2, float k3);
  bool balanceReady() const { return gainsSet_; }

private:
  float K_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  bool  gainsSet_ = false;
};
