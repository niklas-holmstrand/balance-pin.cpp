#include "controller.h"
#include "log-plot.h"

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

float Controller::computeEnergyControl(const PlantState& x, float targetEnergy, float refPos) const {

  float k_E = 1.0;    // Gain for energy error feedback
  float k_p = 16.0;   // Gain for position error feedback
  float k_d = 4.0;    // Gain for position deriviate error feedback
  float uMax = 1.8;   // Limit Umax from swing-drive to reduce travel distance

  float E = 0.5 * sq(x.omega) + (GRAVITY / PIN_L_EFF_M) * (cos(x.theta) - 1); // Energy = kinetic energy + potential energy
  float e = E - targetEnergy; // Energy error = E - Etarget

  float uE = k_E * e * x.omega * cos(x.theta); // acc to get to correct E. cos(teta) gives u correct direction
  
  // Limit uE that can get very high
  if(uE > uMax) { uE = uMax; }
  if(uE < -uMax) { uE = -uMax; }

  float uSpring = -k_p * (x.s - refPos) - k_d * x.v;  // Spring to pull wagon to referenc position

  // static int i = 0;
  // if(i++ % 10 == 0) {
  //   logPrintf("e: %0.3f uE: %0.3f uSpring: %0.3f u: %0.3f E: %0.3f ", e, uE, uSpring, uE + uSpring, E );
  // }

  return uE + uSpring;
}


void Controller::setBalanceGains(float k0, float k1, float k2, float k3) {
  K_[0] = k0; K_[1] = k1; K_[2] = k2; K_[3] = k3;
  gainsSet_ = true;
}
