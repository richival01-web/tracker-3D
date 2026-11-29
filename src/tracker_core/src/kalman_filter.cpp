#include "tracker_core/kalman_filter.hpp"
#include <cmath>

namespace tracker_core {

double wrap_angle(double angle) {
  angle = std::fmod(angle + kPi, 2 * kPi);
  if (angle < 0) {
    angle += 2 * kPi;
  }
  return angle - kPi;
}

double correct_yaw_flip(double predicted_yaw, double measured_yaw) {
  const double diff = wrap_angle(measured_yaw - predicted_yaw);
  if (std::abs(diff) > kPi / 2) {
    measured_yaw += kPi;
  }
  return wrap_angle(measured_yaw);
}

StateMatrix KalmanFilter::transition(double dt) {
  StateMatrix F = StateMatrix::Identity();
  F(kX, kVx) = dt;
  F(kY, kVy) = dt;
  F(kZ, kVz) = dt;
  return F;
}

}  // namespace tracker_core
