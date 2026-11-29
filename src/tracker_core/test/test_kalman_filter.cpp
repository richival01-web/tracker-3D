#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "tracker_core/kalman_filter.hpp"

namespace tracker_core {
namespace {

// Below -pi, std::fmod returns a negative remainder (unlike Python's %):
// -4.0 must wrap to -4.0 + 2*pi, not stay at -4.0.
TEST(WrapAngle, NegativeAngleBelowMinusPi) {
  EXPECT_NEAR(wrap_angle(-4.0), -4.0 + 2.0 * kPi, 1e-12);
}

TEST(WrapAngle, AnglesInRangeUnchanged) {
  EXPECT_DOUBLE_EQ(wrap_angle(0.0), 0.0);
  EXPECT_DOUBLE_EQ(wrap_angle(1.0), 1.0);
}

TEST(WrapAngle, WrapPiToMinusPi) {
  EXPECT_DOUBLE_EQ(wrap_angle(kPi), -kPi);
}

TEST(WrapAngle, MinusPiRemainsMinusPi) {
  EXPECT_DOUBLE_EQ(wrap_angle(-kPi), -kPi);
}

TEST(WrapAngle, ThreePiToMinusPi) {
  EXPECT_DOUBLE_EQ(wrap_angle(3 * kPi), -kPi);
}

TEST(WrapAngle, ResultInRange) {
  for (double angle = -20.0; angle <= 20.0; angle += 1.0) {
    const double r = wrap_angle(angle);
    EXPECT_GE(r, -kPi);
    EXPECT_LT(r, kPi);
  }
}

TEST(CorrectYawFlip, NoFlipSmallDifference) {
  EXPECT_NEAR(correct_yaw_flip(0.5, 0.6), 0.6, 1e-12);
}

TEST(CorrectYawFlip, FlipNearOpposite) {
  EXPECT_NEAR(correct_yaw_flip(0.0, 3.0), 3.0 - kPi, 1e-12);
}

TEST(CorrectYawFlip, NoFlipAcrossPiBoundary) {
  EXPECT_NEAR(correct_yaw_flip(3.1, -3.1), -3.1, 1e-12);
}

TEST(CorrectYawFlip, FlipAcrossPiBoundary) {
  EXPECT_NEAR(correct_yaw_flip(3.1, 0.0), -kPi, 1e-12);
}

TEST(CorrectYawFlip, ResultWrapped) {
  EXPECT_NEAR(correct_yaw_flip(0.0, 0.1 + 2 * kPi), 0.1, 1e-12);
}

TEST(Transition, ZeroDtIsIdentity) {
  EXPECT_TRUE(KalmanFilter::transition(0.0).isApprox(StateMatrix::Identity()));
}

TEST(Transition, ConstantVelocityMovesPosition) {
  StateVector x = StateVector::Zero();
  x(kVx) = 2.0;
  x(kVy) = -1.0;
  x(kVz) = 0.4;
  const StateVector x1 = KalmanFilter::transition(0.5) * x;
  EXPECT_NEAR(x1(kX), 1.0, 1e-12);
  EXPECT_NEAR(x1(kY), -0.5, 1e-12);
  EXPECT_NEAR(x1(kZ), 0.2, 1e-12);
  EXPECT_DOUBLE_EQ(x1(kVx), x(kVx));
  EXPECT_DOUBLE_EQ(x1(kVy), x(kVy));
  EXPECT_DOUBLE_EQ(x1(kYaw), 0.0);
  EXPECT_DOUBLE_EQ(x1(kL), 0.0);
  EXPECT_DOUBLE_EQ(x1(kW), 0.0);
  EXPECT_DOUBLE_EQ(x1(kH), 0.0);
}

TEST(KalmanParams, DefaultsArePositive) {
  const KalmanParams p = KalmanParams::defaults();
  EXPECT_TRUE((p.q_diag.array() > 0.0).all());
  EXPECT_TRUE((p.r_diag.array() > 0.0).all());
  EXPECT_TRUE((p.p0_diag.array() > 0.0).all());
}

// Velocities are unknown at track birth: their initial uncertainty must be
// larger than that of the measured position.
TEST(KalmanParams, DefaultsUnknownVelocityHasLargeInitialCovariance) {
  const KalmanParams p = KalmanParams::defaults();
  EXPECT_GT(p.p0_diag(kVx), p.p0_diag(kX));
  EXPECT_GT(p.p0_diag(kVy), p.p0_diag(kY));
}

MeasVector make_measurement() {
  MeasVector z;
  z << 10.0, -5.0, 1.0, 0.7, 4.5, 1.9, 1.6;  // x, y, z, yaw, l, w, h
  return z;
}

TEST(KalmanFilter, ConstructorSetsStateAndCovariance) {
  const KalmanParams p = KalmanParams::defaults();
  const MeasVector z0 = make_measurement();
  const KalmanFilter kf(z0, p);

  EXPECT_TRUE(kf.state().head<kMeasDim>().isApprox(z0));
  EXPECT_DOUBLE_EQ(kf.state()(kVx), 0.0);
  EXPECT_DOUBLE_EQ(kf.state()(kVy), 0.0);
  EXPECT_DOUBLE_EQ(kf.state()(kVz), 0.0);

  const StateMatrix expected_P = p.p0_diag.asDiagonal();
  EXPECT_TRUE(kf.covariance().isApprox(expected_P));
}

TEST(KalmanFilter, ConstructorWrapsYaw) {
  MeasVector z0 = make_measurement();
  z0(kYaw) = 4.0;
  const KalmanFilter kf(z0, KalmanParams::defaults());
  EXPECT_NEAR(kf.state()(kYaw), 4.0 - 2.0 * kPi, 1e-12);
}

// A negative dt (e.g. a scene restart) must throw and leave the filter
// untouched, so the caller can decide to reset the track.
TEST(KalmanFilter, PredictNegativeDtThrows) {
  KalmanFilter kf(make_measurement(), KalmanParams::defaults());
  const StateVector x_before = kf.state();
  const StateMatrix P_before = kf.covariance();

  EXPECT_THROW(kf.predict(-0.1), std::invalid_argument);
  EXPECT_TRUE(kf.state().isApprox(x_before));
  EXPECT_TRUE(kf.covariance().isApprox(P_before));
}

TEST(KalmanFilter, PredictZeroDtKeepsState) {
  KalmanFilter kf(make_measurement(), KalmanParams::defaults());
  const StateVector x_before = kf.state();
  const StateMatrix P_before = kf.covariance();

  kf.predict(0.0);
  EXPECT_TRUE(kf.state().isApprox(x_before));
  EXPECT_TRUE(kf.covariance().isApprox(P_before));
}

// A new track has zero velocity, so predict must not move it, and the
// yaw must be kept (catches wrapping the index kYaw instead of the value).
TEST(KalmanFilter, PredictWithZeroVelocityKeepsPoseAndYaw) {
  const MeasVector z0 = make_measurement();
  KalmanFilter kf(z0, KalmanParams::defaults());

  kf.predict(0.5);
  EXPECT_TRUE(kf.state().head<kMeasDim>().isApprox(z0));
  EXPECT_NEAR(kf.state()(kYaw), z0(kYaw), 1e-12);
}

// Without measurements uncertainty can only grow. For x the exact value is
// P0_xx + dt^2 * P0_vxvx + q_x * dt: F P F^T moves the velocity
// uncertainty into the position.
TEST(KalmanFilter, PredictGrowsCovariance) {
  const KalmanParams p = KalmanParams::defaults();
  KalmanFilter kf(make_measurement(), p);
  const StateMatrix P_before = kf.covariance();
  const double dt = 0.5;

  kf.predict(dt);
  const StateMatrix& P = kf.covariance();
  for (int i = 0; i < kStateDim; ++i) {
    EXPECT_GT(P(i, i), P_before(i, i)) << "state index " << i;
  }
  EXPECT_NEAR(P(kX, kX), p.p0_diag(kX) + dt * dt * p.p0_diag(kVx) + p.q_diag(kX) * dt, 1e-12);
  // Position and velocity become correlated.
  EXPECT_NEAR(P(kX, kVx), dt * p.p0_diag(kVx), 1e-12);
  // The covariance must stay symmetric.
  EXPECT_TRUE(P.isApprox(P.transpose()));
}

// Right after construction P = R on the measured components, so the gain
// is P / (P + R) = 0.5: the estimate moves exactly halfway to the measurement.
TEST(KalmanFilter, UpdateMovesStateHalfwayWhenPEqualsR) {
  const MeasVector z0 = make_measurement();
  KalmanFilter kf(z0, KalmanParams::defaults());
  MeasVector z = z0;
  z(kX) += 1.0;

  kf.update(z);
  EXPECT_NEAR(kf.state()(kX), z0(kX) + 0.5, 1e-12);
  EXPECT_NEAR(kf.state()(kY), z0(kY), 1e-12);
  // No position-velocity correlation yet, so the velocity is not touched.
  EXPECT_NEAR(kf.state()(kVx), 0.0, 1e-12);
}

TEST(KalmanFilter, UpdateShrinksCovariance) {
  KalmanFilter kf(make_measurement(), KalmanParams::defaults());
  const StateMatrix P_before = kf.covariance();

  kf.update(make_measurement());
  const StateMatrix& P = kf.covariance();
  for (int i = 0; i < kMeasDim; ++i) {
    EXPECT_LT(P(i, i), P_before(i, i)) << "state index " << i;
  }
  EXPECT_TRUE(P.isApprox(P.transpose()));
}

// A measurement rotated by pi (front/back confusion) must not turn the box.
TEST(KalmanFilter, UpdateCorrectsYawFlip) {
  MeasVector z0 = make_measurement();
  z0(kYaw) = 0.1;
  KalmanFilter kf(z0, KalmanParams::defaults());
  MeasVector z = z0;
  z(kYaw) = 0.1 + kPi;

  kf.update(z);
  EXPECT_NEAR(kf.state()(kYaw), 0.1, 1e-12);
}

// 3.1 and -3.1 are 0.08 rad apart across +-pi: the estimate must end up
// halfway between them, i.e. at +-pi, not at 0 (catches a missing wrap of
// the yaw innovation).
TEST(KalmanFilter, UpdateYawAcrossPiBoundary) {
  MeasVector z0 = make_measurement();
  z0(kYaw) = 3.1;
  KalmanFilter kf(z0, KalmanParams::defaults());
  MeasVector z = z0;
  z(kYaw) = -3.1;

  kf.update(z);
  EXPECT_NEAR(std::abs(kf.state()(kYaw)), kPi, 1e-9);
}

// G6 "done when": an object moving in a straight line at constant velocity,
// observed with exact positions, must have its velocity estimated correctly
// although velocity is never measured.
TEST(KalmanFilter, ConstantVelocityConverges) {
  const double vx = 2.0;
  const double vy = -1.0;
  const double dt = 0.5;
  MeasVector z = make_measurement();
  z(kX) = 0.0;
  z(kY) = 0.0;
  KalmanFilter kf(z, KalmanParams::defaults());

  for (int step = 1; step <= 20; ++step) {
    kf.predict(dt);
    z(kX) = vx * dt * step;
    z(kY) = vy * dt * step;
    kf.update(z);
  }
  EXPECT_NEAR(kf.state()(kVx), vx, 0.05);
  EXPECT_NEAR(kf.state()(kVy), vy, 0.05);
  EXPECT_NEAR(kf.state()(kVz), 0.0, 0.05);
  EXPECT_NEAR(kf.state()(kX), z(kX), 0.05);
  EXPECT_NEAR(kf.state()(kY), z(kY), 0.05);
}

}  // namespace
}  // namespace tracker_core
