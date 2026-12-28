#include "controller.h"

float Controller::computeTracking(const PlantState& x, const Ref& r) const {
  return r.acc + TRACK_KP * (r.pos - x.s) + TRACK_KD * (r.vel - x.v);
}

// TODO: LQR. Compute K offline (see the cart-pole model: states [s, v, theta, omega],
// input = cart acceleration) and call setBalanceGains() with the four numbers.
// Sign convention: theta > 0 = pole leans toward +s, u > 0 = cart accelerates toward +s.
float Controller::computeBalance(const PlantState& x, const Ref& r) const {
  const float e0 = x.s - r.pos;
  const float e1 = x.v - r.vel;
const float e2 = x.theta - r.theta;
const float e3 = x.omega - r.omega;
  return r.acc - (K_[0] * e0 + K_[1] * e1 + K_[2] * e2 + K_[3] * e3);
}

void Controller::setBalanceGains(float k0, float k1, float k2, float k3) {
  K_[0] = k0; K_[1] = k1; K_[2] = k2; K_[3] = k3;
  gainsSet_ = true;
}
