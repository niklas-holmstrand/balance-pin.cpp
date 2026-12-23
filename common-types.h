#pragma once

// Reference for the cart: position (m), velocity (m/s), acceleration (m/s^2).
struct Ref {
  float pos = 0.0f;
  float vel = 0.0f;
  float acc = 0.0f;
};

// Measured plant state used by the controller.
//   s: cart position (m), v: cart velocity (m/s),
//   theta: pole angle (rad, 0 = upright, + = leaning toward +s),
//   omega: pole angular velocity (rad/s).
struct PlantState {
  float s = 0.0f;
  float v = 0.0f;
  float theta = 0.0f;
  float omega = 0.0f;
};
