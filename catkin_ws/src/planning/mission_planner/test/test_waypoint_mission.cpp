#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include "mission_planner/waypoint_mission.h"

using namespace mission_planner;

namespace
{
MissionConfig config()
{
  return {1.0, 0.1, 1.0, 0.5, 10.0, 2.0, {{2.0, 0.0, 1.0}, {2.0, 1.0, 1.5}}};
}

MissionInput healthy()
{
  MissionInput input;
  input.connected = input.pose_valid = input.estimator_valid = input.bridge_valid = input.rc_valid = true;
  input.landed = true;
  input.position = {10.0, -2.0, 0.5};
  return input;
}

void prepare(WaypointMission& mission, MissionInput& input)
{
  EXPECT_EQ(mission.update(0.0, input).state, MissionState::PRESTREAM);
  EXPECT_FALSE(mission.start());
  input.mode = FlightMode::OFFBOARD;
  EXPECT_EQ(mission.update(1.0, input).state, MissionState::WAIT_START);
  EXPECT_TRUE(mission.start());
  EXPECT_FALSE(mission.start());
  EXPECT_EQ(mission.update(1.1, input).action, MissionAction::ARM);
  input.armed = true;
  input.landed = false;
  EXPECT_EQ(mission.update(1.2, input).state, MissionState::TAKEOFF);
}
}

TEST(WaypointMission, CompletesRouteOnlyAfterStableArrivalAndConfirmedLanding)
{
  WaypointMission mission(config());
  auto input = healthy();
  prepare(mission, input);
  input.position = {10.0, -2.0, 1.5};
  EXPECT_EQ(mission.update(2.0, input).state, MissionState::TAKEOFF);
  auto output = mission.update(2.5, input);
  EXPECT_EQ(output.state, MissionState::WAYPOINT);
  EXPECT_DOUBLE_EQ(output.target.x, 12.0);
  EXPECT_DOUBLE_EQ(output.target.y, -2.0);
  EXPECT_DOUBLE_EQ(output.target.z, 1.5);
  input.position = {12.0, -2.0, 1.5};
  mission.update(3.0, input);
  output = mission.update(3.5, input);
  EXPECT_DOUBLE_EQ(output.target.y, -1.0);
  EXPECT_DOUBLE_EQ(output.target.z, 2.0);
  input.position = {12.0, -1.0, 2.0};
  mission.update(4.0, input);
  EXPECT_EQ(mission.update(4.5, input).action, MissionAction::LAND);
  input.mode = FlightMode::AUTO_LAND;
  EXPECT_EQ(mission.update(5.0, input).state, MissionState::LANDING);
  input.landed = true;
  EXPECT_EQ(mission.update(5.5, input).state, MissionState::LANDING);
  input.armed = false;
  EXPECT_EQ(mission.update(6.0, input).state, MissionState::COMPLETE);
  EXPECT_FALSE(mission.start());
}

TEST(WaypointMission, ManualTakeoverAndSensorLossStopCommands)
{
  for (int failure = 0; failure < 3; ++failure) {
    WaypointMission mission(config());
    auto input = healthy();
    prepare(mission, input);
    if (failure == 0) input.mode = FlightMode::OTHER;
    if (failure == 1) input.bridge_valid = false;
    if (failure == 2) input.rc_valid = false;
    const auto output = mission.update(2.0, input);
    EXPECT_EQ(output.state, MissionState::ABORTED);
    EXPECT_EQ(output.action, MissionAction::NONE);
    EXPECT_EQ(mission.update(3.0, healthy()).state, MissionState::ABORTED);
  }
}

TEST(WaypointMission, TimeoutHoldsBrieflyThenStops)
{
  WaypointMission mission(config());
  auto input = healthy();
  prepare(mission, input);
  auto output = mission.update(11.3, input);
  EXPECT_EQ(output.state, MissionState::HOLD_FAILURE);
  EXPECT_EQ(output.action, MissionAction::HOLD);
  EXPECT_EQ(mission.update(13.2, input).action, MissionAction::HOLD);
  EXPECT_EQ(mission.update(13.3, input).state, MissionState::ABORTED);
}

TEST(WaypointMission, ArrivalMustRemainWithinTolerance)
{
  WaypointMission mission(config());
  auto input = healthy();
  prepare(mission, input);
  input.position = {10.0, -2.0, 1.5};
  mission.update(2.0, input);
  input.position.z = 1.0;
  EXPECT_EQ(mission.update(2.3, input).state, MissionState::TAKEOFF);
  input.position.z = 1.5;
  EXPECT_EQ(mission.update(2.6, input).state, MissionState::TAKEOFF);
  EXPECT_EQ(mission.update(3.1, input).state, MissionState::WAYPOINT);
}

TEST(WaypointMission, LandingRequestMustBeConfirmedAndManualExitIsFinal)
{
  auto short_route = config();
  short_route.waypoints = {{0.0, 0.0, 1.0}};
  WaypointMission mission(short_route);
  auto input = healthy();
  prepare(mission, input);
  input.position = {10.0, -2.0, 1.5};
  mission.update(2.0, input);
  mission.update(2.5, input);
  mission.update(3.0, input);
  EXPECT_EQ(mission.update(3.5, input).state, MissionState::LAND_REQUEST);
  input.mode = FlightMode::OTHER;
  EXPECT_EQ(mission.update(4.0, input).state, MissionState::ABORTED);
  input.mode = FlightMode::AUTO_LAND;
  EXPECT_EQ(mission.update(4.5, input).state, MissionState::ABORTED);
}

TEST(WaypointMission, RejectsInFlightRestartEarlyOffboardAndInvalidParameters)
{
  auto invalid = config();
  invalid.waypoints[0].z = 0.0;
  EXPECT_THROW(WaypointMission{invalid}, std::invalid_argument);
  auto input = healthy();
  input.armed = true;
  WaypointMission restarted(config());
  EXPECT_EQ(restarted.update(0.0, input).state, MissionState::ABORTED);
  input = healthy();
  WaypointMission early(config());
  early.update(0.0, input);
  input.mode = FlightMode::OFFBOARD;
  EXPECT_EQ(early.update(0.5, input).state, MissionState::ABORTED);
  WaypointMission clock(config());
  clock.update(1.0, healthy());
  EXPECT_EQ(clock.update(0.5, healthy()).state, MissionState::ABORTED);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
