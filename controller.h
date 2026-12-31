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
  float computePidBalance(const PlantState& x) const;
  float computeEnergyControl(const PlantState& x, float targetEnergy, float refPos) const;

  void setPidGains(float kp, float kd, float kpo, float kdo) {pid_Kp_ = kp; pid_Kd_ = kd; pid_outer_kp_ = kpo; pid_outer_kd_ = kdo; };
  void setBalanceGains(float k0, float k1, float k2, float k3);
  bool balanceReady() const { return gainsSet_; }

private:
  float pid_Kp_ = -32.0;
  float pid_Kd_ = 3.0;
  float pid_outer_kp_ = 0.5;
  float pid_outer_kd_ = -0.25;

  float K_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  bool  gainsSet_ = false;
};
