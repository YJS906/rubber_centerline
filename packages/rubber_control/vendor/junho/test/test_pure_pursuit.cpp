#include "autorace_control/pure_pursuit.hpp"
#include "autorace_control/vehicle_command.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
using namespace autorace_control;
TEST(PurePursuit, CircleIntersectionAndLimoSteering) {
  auto target = pure_pursuit_target({{0.0, 0.0}, {1.0, 1.0}}, 0.69);
  ASSERT_TRUE(target);
  EXPECT_NEAR(std::hypot(target->point.x, target->point.y), 0.69, 1e-12);
  EXPECT_FALSE(target->used_fallback);
  auto steering = pure_pursuit_steering(target->point, 0.2);
  ASSERT_TRUE(steering);
  EXPECT_NEAR(*steering, std::atan2(0.4 * target->point.y, 0.69 * 0.69), 1e-12);
  auto right = pure_pursuit_steering({target->point.x, -target->point.y}, 0.2);
  ASSERT_TRUE(right);
  EXPECT_NEAR(*right, -*steering, 1e-12);
  EXPECT_NEAR(*steering_to_yaw_rate(0.5, *steering, 0.2),
    0.5 * 2.0 * target->point.y / (0.69 * 0.69), 1e-12);
}
TEST(PurePursuit, StraightAndEndpointFallbacks) {
  auto straight = pure_pursuit_target({{0.1, 0}, {1.0, 0}}, 0.69);
  ASSERT_TRUE(straight);
  EXPECT_DOUBLE_EQ(*pure_pursuit_steering(straight->point, 0.2), 0.0);
  auto short_path = pure_pursuit_target({{0.1, 0}, {0.3, 0.1}}, 0.69);
  ASSERT_TRUE(short_path);
  EXPECT_TRUE(short_path->used_fallback);
  EXPECT_DOUBLE_EQ(short_path->point.x, 0.3);
  auto far = pure_pursuit_target({{1.0, 0.1}, {2.0, 0.1}}, 0.69);
  ASSERT_TRUE(far);
  EXPECT_DOUBLE_EQ(far->point.x, 1.0);
}
TEST(PurePursuit, RejectInvalidAndTooCloseTargets) {
  EXPECT_FALSE(pure_pursuit_target({}, 0.69));
  EXPECT_FALSE(pure_pursuit_target({{1, 0}}, 0));
  EXPECT_FALSE(pure_pursuit_target({{-1, 0}}, 0.69));
  EXPECT_FALSE(pure_pursuit_target({{1, 0}, {2, std::numeric_limits<double>::quiet_NaN()}}, 0.69));
  EXPECT_FALSE(pure_pursuit_steering({0.01, 0}, 0.2));
  EXPECT_FALSE(pure_pursuit_steering({1, 0}, -0.2));
}
