#include <gtest/gtest.h>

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
  const StateVector x1 = KalmanFilter::transition(0.5) * x;
  EXPECT_NEAR(x1(kX), 1.0, 1e-12);
  EXPECT_NEAR(x1(kY), -0.5, 1e-12);
  EXPECT_DOUBLE_EQ(x1(kVx), x(kVx));
  EXPECT_DOUBLE_EQ(x1(kVy), x(kVy));
  EXPECT_DOUBLE_EQ(x1(kYaw), 0.0);
  EXPECT_DOUBLE_EQ(x1(kL), 0.0);
  EXPECT_DOUBLE_EQ(x1(kW), 0.0);
  EXPECT_DOUBLE_EQ(x1(kH), 0.0);
}

}  // namespace
}  // namespace tracker_core
