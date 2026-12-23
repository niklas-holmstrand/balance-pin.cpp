#pragma once
#include "common-types.h"
#include "config.h"

// Turns plant state + reference into a commanded cart acceleration (m/s^2).
//
//   computeTracking(): PD on cart position/velocity with acceleration feedforward.
//                      Use for experiments such as sine motion without a pole.
//   computeBalance():  PLACEHOLDER for the LQR. State feedback u = a_ref - K * (x - x_ref)
//                      with x = [s, v, theta, omega]. Gains are zero until set, and
//                      balanceReady() stays false so the mode manager refuses to balance.
class Controller {
public:
  float computeTracking(const PlantState& x, const Ref& r) const;
  float computeBalance(const PlantState& x, const Ref& r) const;

  void setBalanceGains(float k0, float k1, float k2, float k3);
  bool balanceReady() const { return gainsSet_; }

private:
  float K_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  bool  gainsSet_ = false;
};
