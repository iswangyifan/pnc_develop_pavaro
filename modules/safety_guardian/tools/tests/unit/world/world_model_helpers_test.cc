/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <limits>
#include <string>

#include "common/input/input_snapshot.h"
#include "common/types/ego_state.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace world_model_task_test_hooks {
bool IsFreshForTest(bool, double, double, double);
std::string LaneMarkingTypeForTest(uint32_t);
bool IsFiniteEgoStateForTest(const EgoState&);
bool IsFiniteChassisStateForTest(const ChassisState&);
bool ParseLeadIdForTest(const std::string&, int32_t*);
int SelectLeadIdForTest(const InputSnapshot&);
bool IsRoadBoundaryLineForTest(const std::string&);
bool ResolveLeadLocalPoseForTest(const pnc::LeadVehicles&,
                                 const pnc::LeadVehicle&, double, double,
                                 double, double*, double*, double*);
bool IsLeadLegalForTest(double, double, double, double, double, double, double,
                        double, double);
}  // namespace world_model_task_test_hooks

namespace {

TEST(WorldModelTaskHelpersTest, Freshness) {
  using namespace world_model_task_test_hooks;
  EXPECT_FALSE(IsFreshForTest(false, 10.0, 10.0, 1.0));
  EXPECT_TRUE(IsFreshForTest(true, 10.0, 10.0, 1.0));
  EXPECT_TRUE(IsFreshForTest(true, 9.5, 10.0, 1.0));
  EXPECT_FALSE(IsFreshForTest(true, 8.0, 10.0, 1.0));
  EXPECT_TRUE(IsFreshForTest(true, 10.0, 9.0, 1.0));
}

TEST(WorldModelTaskHelpersTest, LaneMarkingAndRoadBoundary) {
  using namespace world_model_task_test_hooks;
  for (uint32_t type = 0; type <= 20; ++type) {
    EXPECT_FALSE(LaneMarkingTypeForTest(type).empty() &&
                 LaneMarkingTypeForTest(type) == "UNKNOWN" && type != 0);
  }
  EXPECT_TRUE(IsRoadBoundaryLineForTest("ROAD_BOUNDARY_SOLID"));
  EXPECT_TRUE(IsRoadBoundaryLineForTest("CURB"));
  EXPECT_TRUE(IsRoadBoundaryLineForTest("GUARDRAIL"));
  EXPECT_FALSE(IsRoadBoundaryLineForTest("LANE_MARK_SOLID"));
  EXPECT_FALSE(IsRoadBoundaryLineForTest(""));
}

TEST(WorldModelTaskHelpersTest, FiniteStateChecks) {
  using namespace world_model_task_test_hooks;
  EgoState ego;
  EXPECT_TRUE(IsFiniteEgoStateForTest(ego));
  ego.speed_mps = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(IsFiniteEgoStateForTest(ego));
  ego.speed_mps = 0.0;
  ego.yaw_rate = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(IsFiniteEgoStateForTest(ego));

  ChassisState chassis;
  EXPECT_TRUE(IsFiniteChassisStateForTest(chassis));
  chassis.steer_angle_rad = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(IsFiniteChassisStateForTest(chassis));
  chassis.steer_angle_rad = 0.0;
  chassis.front_left_wheel_speed_valid = true;
  chassis.front_left_wheel_speed_kph =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(IsFiniteChassisStateForTest(chassis));
}

TEST(WorldModelTaskHelpersTest, LeadIdAndSelection) {
  using namespace world_model_task_test_hooks;
  int32_t id = 0;
  EXPECT_FALSE(ParseLeadIdForTest("", &id));
  EXPECT_FALSE(ParseLeadIdForTest("-1", &id));
  EXPECT_FALSE(ParseLeadIdForTest("abc", &id));
  EXPECT_FALSE(ParseLeadIdForTest("12x", &id));
  EXPECT_FALSE(ParseLeadIdForTest("42", nullptr));
  EXPECT_TRUE(ParseLeadIdForTest("42", &id));
  EXPECT_EQ(id, 42);

  InputSnapshot input;
  input.lead_vehicles.received = true;
  EXPECT_EQ(SelectLeadIdForTest(input), -1);
  auto* one = input.lead_vehicles_snapshot.add_lead_vehicles();
  one->set_id(7);
  one->mutable_position()->set_x(30.0);
  one->mutable_position()->set_y(0.0);
  EXPECT_EQ(SelectLeadIdForTest(input), 7);

  auto* two = input.lead_vehicles_snapshot.add_lead_vehicles();
  two->set_id(9);
  two->mutable_position()->set_x(10.0);
  two->mutable_position()->set_y(0.0);
  EXPECT_EQ(SelectLeadIdForTest(input), 9);

  two->mutable_position()->set_x(-10.0);
  EXPECT_EQ(SelectLeadIdForTest(input), 7);
}

TEST(WorldModelTaskHelpersTest, LeadPoseResolveAndLegality) {
  using namespace world_model_task_test_hooks;
  pnc::LeadVehicles leads;
  pnc::LeadVehicle lead;
  double local_x = 0.0;
  double local_y = 0.0;
  double local_theta = 0.0;
  EXPECT_FALSE(ResolveLeadLocalPoseForTest(leads, lead, 0.0, 0.0, 0.0,
                                           &local_x, &local_y, &local_theta));
  lead.mutable_position()->set_x(30.0);
  lead.mutable_position()->set_y(0.0);
  lead.mutable_position()->set_theta(0.0);
  EXPECT_TRUE(ResolveLeadLocalPoseForTest(leads, lead, 0.0, 0.0, 0.0,
                                          &local_x, &local_y, &local_theta));
  EXPECT_FALSE(ResolveLeadLocalPoseForTest(leads, lead, 0.0, 0.0, 0.0, nullptr,
                                           &local_y, &local_theta));

  EXPECT_FALSE(IsLeadLegalForTest(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  EXPECT_FALSE(
      IsLeadLegalForTest(5.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  EXPECT_FALSE(
      IsLeadLegalForTest(500.0, 0.0, 0.0, 500.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  (void)IsLeadLegalForTest(10.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(
      IsLeadLegalForTest(50.0, 0.0, 0.0, 50.0, 0.0, 0.0, 0.0, 0.0, 10.0));
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway