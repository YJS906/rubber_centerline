#include "autorace_control/pd_controller.hpp"
#include "autorace_control/vehicle_command.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace autorace_control;

TEST(Pd, PositiveErrorSteersLeftAndNegativeRight)
{
  PdController positive, negative;
  ASSERT_TRUE(positive.observe(0.1, 1.0));
  ASSERT_TRUE(negative.observe(-0.1, 1.0));
  positive.command(1.0); negative.command(1.0);
  EXPECT_GT(*positive.command(1.1), 0.0);
  EXPECT_LT(*negative.command(1.1), 0.0);
}
TEST(Pd, DerivativeUsesOnlyNewSamplesAndResetsOnGap)
{
  PdConfig config; config.kp = 0; config.kd = 1;
  PdController pd(config);
  EXPECT_TRUE(pd.observe(0.1, 1.0));
  EXPECT_TRUE(pd.observe(0.2, 1.1));
  EXPECT_NEAR(pd.derivative(), 0.5, 1e-10);
  for (double t : {1.11, 1.12, 1.13}) { pd.command(t); }
  EXPECT_NEAR(pd.derivative(), 0.5, 1e-10);
  EXPECT_FALSE(pd.observe(0.8, 1.1));
  EXPECT_FALSE(pd.observe(0.8, 1.05));
  EXPECT_FALSE(pd.observe(0.8, 1.10001));
  EXPECT_NEAR(pd.derivative(), 0.5, 1e-10);
  EXPECT_TRUE(pd.observe(0.8, 2.0));
  EXPECT_DOUBLE_EQ(pd.derivative(), 0.0);
  pd.reset_derivative();
  EXPECT_TRUE(pd.observe(-0.8, 2.1));
  EXPECT_DOUBLE_EQ(pd.derivative(), 0.0);
}
TEST(Pd, LowPassReducesAlternatingDerivativeNoise)
{
  DerivativeFilter filter({0.1, 0.001, 0.5});
  filter.update(0, 1.0);
  EXPECT_LT(std::abs(*filter.update(0.1, 1.01)), 10.0);
  EXPECT_LT(std::abs(*filter.update(-0.1, 1.02)), 20.0);
}
TEST(Pd, HoldsActualLastCandidateDuringInvalidLane)
{
  PdController pd;
  pd.observe(100, 1.0);
  pd.command(1.0);
  const double last = *pd.command(1.01);
  pd.hold();
  EXPECT_DOUBLE_EQ(*pd.command(1.2), last);
  EXPECT_DOUBLE_EQ(*pd.command(5.0), last);
  pd.observe(-100, 5.1);
  EXPECT_DOUBLE_EQ(pd.derivative(), 0.0);
}
TEST(Pd, InvalidNumericSamplesNeverReachOutput)
{
  PdController pd;
  EXPECT_FALSE(pd.command(1.0));
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(pd.observe(nan, 1.0));
  EXPECT_FALSE(pd.observe(0.1, -1.0));
  EXPECT_FALSE(pd.observe(0.1, nan));
  EXPECT_TRUE(pd.observe(0.1, 1.0));
  EXPECT_DOUBLE_EQ(*pd.command(1.0), 0.0);
  EXPECT_FALSE(pd.command(nan));
  EXPECT_TRUE(pd.observe(0.2, 1.1));
  EXPECT_TRUE(pd.observe(0.3, 1.2));
  EXPECT_FALSE(pd.observe(std::numeric_limits<double>::infinity(), 1.3));
  EXPECT_TRUE(pd.observe(0.4, 1.4));
  EXPECT_DOUBLE_EQ(pd.derivative(), 0.0);
}
TEST(Steering, AngleRateAndRepeatedTimeLimits)
{
  SteeringLimiter limiter({0.3, 0.5});
  EXPECT_DOUBLE_EQ(*limiter.update(1.0, 1.0), 0.0);
  EXPECT_NEAR(*limiter.update(1.0, 1.1), 0.05, 1e-12);
  EXPECT_NEAR(*limiter.update(-1.0, 1.1), 0.05, 1e-12);
  EXPECT_NEAR(*limiter.update(-1.0, 0.9), 0.05, 1e-12);
  EXPECT_DOUBLE_EQ(*limiter.update(1.0, 2.0), 0.3);
  EXPECT_DOUBLE_EQ(*limiter.update(-1.0, 4.0), -0.3);
  EXPECT_FALSE(limiter.update(std::numeric_limits<double>::infinity(), 5.0));
}
TEST(Configuration, RejectsInvalidTuning)
{
  EXPECT_THROW(DerivativeFilter({-1, 0.01, 1}), std::invalid_argument);
  EXPECT_THROW(DerivativeFilter({0.1, 1, 0.01}), std::invalid_argument);
  EXPECT_THROW(SteeringLimiter({0, 1}), std::invalid_argument);
  EXPECT_THROW(SteeringLimiter({2.0 * std::numeric_limits<float>::max(), 1}), std::invalid_argument);
  PdConfig config; config.kp = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(PdController{config}, std::invalid_argument);
}

TEST(VehicleCommand, TwistPreservesCentralSteeringAndLeftRightSigns)
{
  for (double speed : {0.1, 0.5, 1.0}) {
    for (double steering : {-0.3, -0.1, 0.0, 0.1, 0.3}) {
      const auto rate = steering_to_yaw_rate(speed, steering, 0.2);
      ASSERT_TRUE(rate);
      EXPECT_NEAR(std::atan(0.2 * *rate / speed), steering, 1e-12);
    }
  }
  EXPECT_DOUBLE_EQ(*steering_to_yaw_rate(0.0, 0.3, 0.2), 0.0);
  EXPECT_DOUBLE_EQ(*steering_to_yaw_rate(0.5, 0.0, 0.2), 0.0);
}

TEST(VehicleCommand, RejectsInvalidGeometryAndNumericInputs)
{
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(steering_to_yaw_rate(nan, 0.1, 0.2));
  EXPECT_FALSE(steering_to_yaw_rate(-0.1, 0.1, 0.2));
  EXPECT_FALSE(steering_to_yaw_rate(0.5, nan, 0.2));
  EXPECT_FALSE(steering_to_yaw_rate(0.5, 1.5707963267948966, 0.2));
  EXPECT_FALSE(steering_to_yaw_rate(0.5, -1.5707963267948966, 0.2));
  EXPECT_FALSE(steering_to_yaw_rate(0.5, 0.1, 0.0));
  EXPECT_FALSE(steering_to_yaw_rate(0.5, 0.1, nan));
}

TEST(Steering, DefaultPdReachesAckermannDriverInputLimit)
{
  for (double sign : {-1.0, 1.0}) {
    PdController pd;
    ASSERT_TRUE(pd.observe(sign * 10.0, 1.0));
    ASSERT_TRUE(pd.command(1.0));
    const auto steering = pd.command(2.0);
    ASSERT_TRUE(steering);
    EXPECT_DOUBLE_EQ(*steering, sign * 0.511);
    EXPECT_GE(std::abs(static_cast<float>(*steering) / 1.215), 0.42);
  }
}
