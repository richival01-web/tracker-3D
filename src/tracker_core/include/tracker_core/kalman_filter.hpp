#pragma once
#include <Eigen/Dense>

namespace tracker_core {

constexpr double kPi = 3.14159265358979323846;
constexpr int kStateDim = 10;
constexpr int kMeasDim = 7;

using StateVector = Eigen::Matrix<double, kStateDim, 1>;
using StateMatrix = Eigen::Matrix<double, kStateDim, kStateDim>;
using MeasVector  = Eigen::Matrix<double, kMeasDim, 1>;
using MeasMatrix  = Eigen::Matrix<double, kMeasDim, kMeasDim>;
using MeasStateMatrix = Eigen::Matrix<double, kMeasDim, kStateDim>;
using GainMatrix = Eigen::Matrix<double, kStateDim, kMeasDim>;

// Indices in the state vector (the first kMeasDim are also the measurement).
enum StateIndex : int { kX = 0, kY, kZ, kYaw, kL, kW, kH, kVx, kVy, kVz };

// Wrap an angle to [-pi, pi), same convention as nusc_tools.scene_loader.wrap_angle.
double wrap_angle(double angle);

// If the measured yaw is more than pi/2 away from the predicted one, return it
// rotated by pi (heading flip), otherwise unchanged. Result in [-pi, pi).
double correct_yaw_flip(double predicted_yaw, double measured_yaw);

struct KalmanParams {
  StateVector q_diag;   // process noise per second (Q = diag(q) * dt), simplified model
  MeasVector r_diag;    // measurement noise
  StateVector p0_diag;  // initial covariance (large on the velocities)
  static KalmanParams defaults();
};

class KalmanFilter {
public:
  // Initializes x = [z0, 0, 0, 0] and P = diag(p0).
  KalmanFilter(const MeasVector& z0, const KalmanParams& params);

  void predict(double dt);           // throws std::invalid_argument if dt < 0
  void update(const MeasVector& z);  // yaw flip correction + wrap inside

  const StateVector& state() const { return x_; }
  const StateMatrix& covariance() const { return P_; }
  MeasVector predicted_measurement() const;  // H x, needed for association in G7

  static StateMatrix transition(double dt);  // F(dt), public so it can be tested

private:
  StateVector x_;
  StateMatrix P_;
  KalmanParams params_;
};

}  // namespace tracker_core
