#include "autorace_control/lane_adapter.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <cmath>
using namespace autorace_control;

TEST(LaneAdapter, InterpolatesAtLookaheadInEitherOrder)
{
  LaneAdapter adapter(0.5);
  EXPECT_NEAR(*adapter.error({{0, 0.1}, {1, 0.3}}), 0.2, 1e-12);
  EXPECT_NEAR(*adapter.error({{1, 0.3}, {0, 0.1}}), 0.2, 1e-12);
  EXPECT_NEAR(*adapter.error({{0, -0.1}, {1, -0.3}}), -0.2, 1e-12);
}
TEST(LaneAdapter, UsesNearestForwardPointWithoutExtrapolation)
{
  LaneAdapter adapter(0.5);
  EXPECT_NEAR(*adapter.error({{-1, 0}, {1, 0.2}}), 0.15, 1e-12);
  EXPECT_DOUBLE_EQ(*adapter.error({{1, 0.1}, {2, 0.2}}), 0.1);
  EXPECT_DOUBLE_EQ(*adapter.error({{0.1, -0.1}}), -0.1);
  EXPECT_FALSE(adapter.error({{-1, 0.1}, {-2, 0.2}}));
}
TEST(LaneAdapter, RejectsInvalidAndAmbiguousPaths)
{
  LaneAdapter adapter;
  EXPECT_FALSE(adapter.error({}));
  EXPECT_FALSE(adapter.error({{0, 1}, {1, std::numeric_limits<double>::quiet_NaN()}}));
  EXPECT_FALSE(adapter.error({{0, 0}, {1, 1}, {0, 2}}));
  EXPECT_FALSE(adapter.error({{0.5, 0}, {0.5, 1}}));
  EXPECT_THROW(LaneAdapter(-1), std::invalid_argument);
}

TEST(LaneAdapter, PrioritizesExactOrInterpolatedReferenceOverFallback)
{
  LaneAdapter adapter;
  const auto interpolated = adapter.target({{0.4, 0.1}, {0.8, 0.5}});
  ASSERT_TRUE(interpolated);
  EXPECT_FALSE(interpolated->used_fallback);
  EXPECT_DOUBLE_EQ(interpolated->point.x, 0.5);
  EXPECT_NEAR(interpolated->point.y, 0.2, 1e-12);
  const auto exact = adapter.target({{0.5, -0.2}});
  ASSERT_TRUE(exact);
  EXPECT_FALSE(exact->used_fallback);
  EXPECT_DOUBLE_EQ(exact->point.y, -0.2);
}

TEST(LaneAdapter, FallsBackToNearestReferencePointWithinOneMetreForward)
{
  LaneAdapter adapter;
  for (const auto & points : {std::vector<Point2>{{0.78, 0.1}, {1.3, -0.4}},
                              std::vector<Point2>{{1.3, -0.4}, {0.78, 0.1}}}) {
    const auto target = adapter.target(points);
    ASSERT_TRUE(target);
    EXPECT_TRUE(target->used_fallback);
    EXPECT_DOUBLE_EQ(target->point.x, 0.78);
    EXPECT_DOUBLE_EQ(target->point.y, 0.1);
  }
  EXPECT_TRUE(adapter.target({{1.0, 0.2}, {1.2, 0.4}}));
  EXPECT_FALSE(adapter.target({{1.000001, 0.2}, {1.2, 0.4}}));
  EXPECT_FALSE(adapter.target({{-0.1, 0.0}, {1.2, 0.4}})->used_fallback);
  EXPECT_FALSE(adapter.target({{-0.1, 0.0}, {-0.2, 0.4}}));
  EXPECT_THROW(LaneAdapter(0.5, 0.0), std::invalid_argument);
  EXPECT_THROW(LaneAdapter(0.5, std::numeric_limits<double>::infinity()), std::invalid_argument);
}

TEST(RadialTarget, CurvedCenterlineAndFirstIntersection)
{
  const auto target = radial_path_target({{0.376, -0.141}, {0.494, -0.262},
    {0.576, -0.432}, {0.547, -0.559}, {0.513, -0.698}, {0.457, -0.845}}, 0.5);
  ASSERT_TRUE(target);
  EXPECT_FALSE(target->used_fallback);
  EXPECT_NEAR(std::hypot(target->point.x, target->point.y), 0.5, 1e-12);
  EXPECT_GT(target->point.x, 0.376);
  EXPECT_LT(target->point.x, 0.494);
  const auto loop = radial_path_target({{0.1, 0}, {0.8, 0}, {0.1, 0.2}}, 0.5);
  ASSERT_TRUE(loop);
  EXPECT_NEAR(loop->point.x, 0.5, 1e-12);
  EXPECT_NEAR(loop->point.y, 0.0, 1e-12);
}
TEST(RadialTarget, OutsideToInsideAndTwoIntersectionsInOneSegment)
{
  auto target = radial_path_target({{0.8, 0.0}, {0.1, 0.0}}, 0.5);
  ASSERT_TRUE(target);
  EXPECT_FALSE(target->used_fallback);
  EXPECT_NEAR(target->point.x, 0.5, 1e-12);
  target = radial_path_target({{0.3, -0.8}, {0.3, 0.8}}, 0.5);
  ASSERT_TRUE(target);
  EXPECT_NEAR(target->point.y, -0.4, 1e-12);
  target = radial_path_target({{0.5, -0.8}, {0.5, 0.8}}, 0.5);
  ASSERT_TRUE(target);
  EXPECT_NEAR(target->point.y, 0.0, 1e-12);
}
TEST(RadialTarget, BoundedEndpointsAndInvalidInputs)
{
  auto target = radial_path_target({{0.1, 0.1}, {0.2, 0.1}}, 0.5);
  ASSERT_TRUE(target);
  EXPECT_TRUE(target->used_fallback);
  EXPECT_DOUBLE_EQ(target->point.x, 0.2);
  target = radial_path_target({{0.7, 0.1}, {0.9, 0.1}}, 0.5);
  ASSERT_TRUE(target);
  EXPECT_TRUE(target->used_fallback);
  EXPECT_DOUBLE_EQ(target->point.x, 0.7);
  EXPECT_FALSE(radial_path_target({{1.1, 0.1}, {1.2, 0.1}}, 0.5));
  EXPECT_FALSE(radial_path_target({{-0.1, 0}, {-0.8, 0}}, 0.5));
  EXPECT_FALSE(radial_path_target({}, 0.5));
  EXPECT_FALSE(radial_path_target({{0.1, 0}}, 0));
  EXPECT_FALSE(radial_path_target({{0.1, 0}, {0.8, std::numeric_limits<double>::quiet_NaN()}}, 0.5));
}
