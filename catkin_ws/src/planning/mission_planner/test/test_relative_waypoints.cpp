#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include "mission_planner/relative_waypoints.h"

using mission_planner::Point3d;
using mission_planner::reachedWaypoint;
using mission_planner::relativeWaypoints;

TEST(RelativeWaypoints, UsesFixedLocalAxesAndSameOrigin)
{
  const auto targets = relativeWaypoints({10.0, -4.0, 0.5},
                                         {{1.0, 2.0, 3.0}, {-2.0, 0.0, 1.0}});
  ASSERT_EQ(targets.size(), 2u);
  EXPECT_DOUBLE_EQ(targets[0].x, 11.0);
  EXPECT_DOUBLE_EQ(targets[0].y, -2.0);
  EXPECT_DOUBLE_EQ(targets[0].z, 3.5);
  EXPECT_DOUBLE_EQ(targets[1].x, 8.0);
  EXPECT_DOUBLE_EQ(targets[1].y, -4.0);
  EXPECT_DOUBLE_EQ(targets[1].z, 1.5);
}

TEST(RelativeWaypoints, RejectsInvalidInputAndOverflow)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double max = std::numeric_limits<double>::max();
  EXPECT_THROW(relativeWaypoints({0.0, 0.0, 0.0}, {}), std::invalid_argument);
  EXPECT_THROW(relativeWaypoints({nan, 0.0, 0.0}, {{1.0, 0.0, 0.0}}), std::invalid_argument);
  EXPECT_THROW(relativeWaypoints({0.0, 0.0, 0.0}, {{0.0, nan, 0.0}}), std::invalid_argument);
  EXPECT_THROW(relativeWaypoints({max, 0.0, 0.0}, {{max, 0.0, 0.0}}), std::invalid_argument);
}

TEST(RelativeWaypoints, ChecksThreeDimensionalDistance)
{
  EXPECT_TRUE(reachedWaypoint({0.3, 0.4, 0.0}, {0.0, 0.0, 0.0}, 0.5));
  EXPECT_FALSE(reachedWaypoint({0.3, 0.4, 0.1}, {0.0, 0.0, 0.0}, 0.5));
  EXPECT_THROW(reachedWaypoint({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0), std::invalid_argument);
  EXPECT_THROW(reachedWaypoint({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0},
                               std::numeric_limits<double>::infinity()), std::invalid_argument);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
