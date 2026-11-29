#include "tracker_core/kalman_filter.hpp"
#include <cmath>
#include <stdexcept>

namespace tracker_core {

namespace {

// Default noise parameters, written as standard deviations (sigma) in SI
// units; the filter uses variances, so they are squared in defaults().
// Starting values from physical reasoning, to be tuned in phase 2.

// Measurement noise R: how precise a single detection is.
constexpr double kSigmaPosXyMeas = 0.3;  // m, same order as the simulator's sigma_xy
constexpr double kSigmaPosZMeas = 0.1;   // m
constexpr double kSigmaYawMeas = 0.1;    // rad (~6 deg), after flip correction
constexpr double kSigmaSizeMeas = 0.1;   // m

// Process noise Q per second (Q = diag(q) * dt): how far reality drifts
// from the constant-velocity model.
constexpr double kSigmaPosProc = 0.1;    // m / sqrt(s)
constexpr double kSigmaYawProc = 0.3;    // rad / sqrt(s), no yaw rate in the state
constexpr double kSigmaSizeProc = 0.01;  // m / sqrt(s), rigid objects
constexpr double kSigmaVelXyProc = 1.4;  // m/s / sqrt(s), ~1-2 m/s^2 acceleration
constexpr double kSigmaVelZProc = 0.1;   // m/s / sqrt(s), no vertical motion

// Initial covariance P0 for the unmeasured velocities (the measured
// components start with the measurement noise R).
constexpr double kSigmaVelXyInit = 10.0;  // m/s, unknown speed at track birth
constexpr double kSigmaVelZInit = 1.0;    // m/s

constexpr double sq(double x) { return x * x; }

}  // namespace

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

KalmanFilter::KalmanFilter(const MeasVector& z0, const KalmanParams& params)
  : x_(StateVector::Zero()), P_(params.p0_diag.asDiagonal()), params_(params) {
  x_.head<kMeasDim>() = z0;
  x_(kYaw) = wrap_angle(x_(kYaw));
}

StateMatrix KalmanFilter::transition(double dt) {
  StateMatrix F = StateMatrix::Identity();
  F(kX, kVx) = dt;
  F(kY, kVy) = dt;
  F(kZ, kVz) = dt;
  return F;
}

KalmanParams KalmanParams::defaults() {
  KalmanParams p;
  // Order: x, y, z, yaw, l, w, h (, vx, vy, vz).
  p.r_diag << sq(kSigmaPosXyMeas), sq(kSigmaPosXyMeas), sq(kSigmaPosZMeas),
      sq(kSigmaYawMeas), sq(kSigmaSizeMeas), sq(kSigmaSizeMeas), sq(kSigmaSizeMeas);
  p.q_diag << sq(kSigmaPosProc), sq(kSigmaPosProc), sq(kSigmaPosProc),
      sq(kSigmaYawProc), sq(kSigmaSizeProc), sq(kSigmaSizeProc), sq(kSigmaSizeProc),
      sq(kSigmaVelXyProc), sq(kSigmaVelXyProc), sq(kSigmaVelZProc);
  p.p0_diag.head<kMeasDim>() = p.r_diag;
  p.p0_diag(kVx) = sq(kSigmaVelXyInit);
  p.p0_diag(kVy) = sq(kSigmaVelXyInit);
  p.p0_diag(kVz) = sq(kSigmaVelZInit);
  return p;
}

void KalmanFilter::predict(double dt) {
  if (dt < 0.0) {
    throw std::invalid_argument("The timestep dt must be bigger or equal to 0");
  }
  const StateMatrix F = transition(dt);
  const StateMatrix Q = (params_.q_diag * dt).asDiagonal();
  x_ = F * x_;
  P_ = F * P_ * F.transpose() + Q;
  x_(kYaw) = wrap_angle(x_(kYaw));
}

MeasVector KalmanFilter::predicted_measurement() const {
  return x_.head<kMeasDim>();
}

void KalmanFilter::update(const MeasVector& z) {
  MeasVector z_corr = z;
  const MeasStateMatrix H = MeasStateMatrix::Identity();
  const MeasMatrix R = params_.r_diag.asDiagonal();
  z_corr(kYaw) = correct_yaw_flip(x_(kYaw), z(kYaw));
  MeasVector y = z_corr - predicted_measurement();
  y(kYaw) = wrap_angle(y(kYaw));
  const MeasMatrix S = H * P_ * H.transpose() + R;
  const GainMatrix K = S.ldlt().solve(H * P_).transpose();
  x_ = x_ + K * y;
  x_(kYaw) = wrap_angle(x_(kYaw));
  const StateMatrix I_KH = StateMatrix::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
}

}  // namespace tracker_core
