#include "rubber_control/input_guard.hpp"
#include <gtest/gtest.h>
#include <limits>
using rubber_control::invalid_input;
using rubber_control::InputLimits;

TEST(InputGuard, SolidTrackedAndHeldUseTheSameContract) {
  for (const auto state : {"CURRENT", "TRACKED", "HELD"}) {
    EXPECT_TRUE(invalid_input(10., 10.3, 0.5, state, 5, 10.1, .1, InputLimits{}).empty());
  }
}
TEST(InputGuard, StopsEvenWithGeometry) {
  EXPECT_EQ(invalid_input(10., 10.3, 0., "CURRENT", 10, 10.1, .1, InputLimits{}), "planner_stop");
  EXPECT_EQ(invalid_input(10., 10.3, 1., "STOP", 10, 10.1, .1, InputLimits{}), "invalid_state");
}
TEST(InputGuard, AbsoluteAndWallExpiryBothApply) {
  EXPECT_EQ(invalid_input(10., 10.2, .5, "HELD", 10, 10.2, .1, InputLimits{}), "path_expired");
  EXPECT_EQ(invalid_input(10., 10.3, 1., "CURRENT", 10, 10.1, .51, InputLimits{}), "input_wall_timeout");
  EXPECT_EQ(invalid_input(10., 11., 1., "CURRENT", 10, 10.1, .1, InputLimits{}), "invalid_validity_interval");
}
TEST(InputGuard, InvalidNumbersGeometryAndFutureTime) {
  for (double scale : {-1., 1.1, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(invalid_input(10., 10.3, scale, "CURRENT", 5, 10.1, .1, InputLimits{}).empty());
  }
  EXPECT_FALSE(invalid_input(10., 10.3, 1., "CURRENT", 1, 10.1, .1, InputLimits{}).empty());
  EXPECT_FALSE(invalid_input(10., 10.3, 1., "CURRENT", 2001, 10.1, .1, InputLimits{}).empty());
  EXPECT_FALSE(invalid_input(11., 11.3, 1., "CURRENT", 5, 10.1, .1, InputLimits{}).empty());
}
