/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/classified_alarm_utils.h"

#include <vector>

#include "common/input/input_snapshot.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace classified_alarm {
namespace {

EgoState Ego() {
  EgoState ego;
  ego.valid = true;
  ego.loc_x = 0.0;
  ego.loc_y = 0.0;
  ego.loc_heading = 0.0;
  return ego;
}

std::vector<WorldModelTrajectoryPoint> Path() {
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = 0; i <= 10; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = 5.0 * i;
    path.push_back(point);
  }
  return path;
}

pnc::LeadVehicle* AddLead(InputSnapshot* input, int32_t id, double x, double y,
                          double theta, double length, double width,
                          double speed) {
  auto* lead = input->lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(id);
  lead->mutable_position()->set_x(x);
  lead->mutable_position()->set_y(y);
  lead->mutable_position()->set_theta(theta);
  lead->set_length(length);
  lead->set_width(width);
  lead->set_speed(speed);
  return lead;
}

TEST(ClassifiedAlarmLeadUtilsTest, ParseFollowVehicleId) {
  int32_t id = 0;
  EXPECT_FALSE(ParseFollowVehicleId("", &id));
  EXPECT_FALSE(ParseFollowVehicleId("-1", &id));
  EXPECT_FALSE(ParseFollowVehicleId("abc", &id));
  EXPECT_FALSE(ParseFollowVehicleId("12x", &id));
  EXPECT_FALSE(ParseFollowVehicleId("42", nullptr));
  EXPECT_TRUE(ParseFollowVehicleId("42", &id));
  EXPECT_EQ(id, 42);
}

TEST(ClassifiedAlarmLeadUtilsTest, BuildLeadQueryPath) {
  EgoState ego = Ego();
  EXPECT_EQ(BuildLeadQueryPath({}, ego, 20.0).size(), 2U);
  WorldModelTrajectoryPoint single;
  single.x = 0.0;
  single.s = 0.0;
  EXPECT_EQ(BuildLeadQueryPath({single}, ego, 10.0).size(), 2U);
  const auto path = Path();
  EXPECT_EQ(BuildLeadQueryPath(path, ego, 10.0).size(), path.size());
  EXPECT_EQ(BuildLeadQueryPath(path, ego, 100.0).size(), path.size() + 1U);
}

TEST(ClassifiedAlarmLeadUtilsTest, SelectLeadVehicle) {
  InputSnapshot input;
  EXPECT_EQ(SelectLeadVehicle(input), nullptr);

  input.lead_vehicles.received = true;
  EXPECT_EQ(SelectLeadVehicle(input), nullptr);

  auto* first = AddLead(&input, 1, 30.0, 0.0, 0.0, 10.0, 2.5, 10.0);
  ASSERT_EQ(SelectLeadVehicle(input), first);

  input.planning_snapshot.follow_vehicle_id = "1";
  EXPECT_EQ(SelectLeadVehicle(input), first);

  AddLead(&input, 2, 10.0, 0.0, 0.0, 10.0, 2.5, 10.0);
  input.planning_snapshot.follow_vehicle_id = "2";
  EXPECT_EQ(SelectLeadVehicle(input)->id(), 2);
  input.planning_snapshot.follow_vehicle_id = "abc";
  EXPECT_EQ(SelectLeadVehicle(input)->id(), 2);  // nearest to ego

  input.planning_snapshot.follow_vehicle_id = "";
  input.lead_vehicles_snapshot.mutable_lead_vehicles(0)->mutable_position()->set_x(-5.0);
  input.lead_vehicles_snapshot.mutable_lead_vehicles(1)->mutable_position()->set_x(50.0);
  EXPECT_EQ(SelectLeadVehicle(input)->id(), 2);
}

TEST(ClassifiedAlarmLeadUtilsTest, LeadRearPathS) {
  InputSnapshot input;
  const EgoState ego = Ego();
  const auto path = Path();
  double lead_rear_s = 0.0;
  EXPECT_FALSE(LeadRearPathS(input, ego, path, 1.0, &lead_rear_s));

  input.lead_vehicles.received = true;
  AddLead(&input, 1, 20.0, 0.0, 0.0, 10.0, 2.5, 10.0);
  EXPECT_TRUE(LeadRearPathS(input, ego, path, 1.0, &lead_rear_s));
  EXPECT_GT(lead_rear_s, 0.0);

  auto* lead = input.lead_vehicles_snapshot.mutable_lead_vehicles(0);
  lead->clear_length();
  EXPECT_FALSE(LeadRearPathS(input, ego, path, 1.0, &lead_rear_s));

  lead->set_length(10.0);
  lead->mutable_position()->set_y(100.0);
  EXPECT_FALSE(LeadRearPathS(input, ego, path, 1.0, &lead_rear_s));

  lead->mutable_position()->set_y(0.0);
  EXPECT_TRUE(LeadRearPathSAtTime(input, ego, path, 1.0, 1.0, &lead_rear_s));
  EXPECT_TRUE(LeadRearPathSAtTime(input, ego, path, 0.0, 1.0, &lead_rear_s));
  EXPECT_TRUE(
      LeadRearPathSAtTime(input, ego, path, -1.0, 0.0, &lead_rear_s));

  geometry::Point2D center{20.0, 0.0};
  EXPECT_FALSE(
      LeadRearPathSFromPose(center, 0.0, 0.0, 2.5, ego, path, 1.0, &lead_rear_s));
  EXPECT_FALSE(LeadRearPathSFromPose(center, 0.0, 10.0, 2.5, ego, path, 1.0,
                                     nullptr));
  EXPECT_TRUE(
      LeadRearPathSFromPose(center, 0.0, 10.0, 2.5, ego, path, 1.0, &lead_rear_s));
}

TEST(ClassifiedAlarmLeadUtilsTest, CollisionInterceptHelpers) {
  InputSnapshot input;
  const EgoState ego = Ego();
  const auto path = Path();
  double collision_s = 0.0;
  EXPECT_FALSE(PredictedCrossingCollisionS(WorldModelObstacle{}, ego, nullptr));

  WorldModelObstacle obstacle;
  EXPECT_FALSE(PredictedCrossingCollisionS(obstacle, ego, &collision_s));
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.path_s = 12.0;
  EXPECT_TRUE(PredictedCrossingCollisionS(obstacle, ego, &collision_s));
  EXPECT_DOUBLE_EQ(collision_s, 12.0);

  obstacle.collision_info.path_s = 1.0e9;
  obstacle.collision_info.collision_x = 30.0;
  obstacle.collision_info.collision_y = 0.0;
  EXPECT_TRUE(PredictedCrossingCollisionS(obstacle, ego, &collision_s));
  EXPECT_DOUBLE_EQ(collision_s, 30.0);

  obstacle.collision_info.collision_x = 1.0e9;
  EXPECT_FALSE(PredictedCrossingCollisionS(obstacle, ego, &collision_s));

  WorldModelObstacle target;
  EXPECT_TRUE(CurrentForwardTargetWithinLeadRear(target, ego, input, path, 1.0));
  input.lead_vehicles.received = true;
  AddLead(&input, 1, 40.0, 0.0, 0.0, 10.0, 2.5, 10.0);
  EXPECT_TRUE(CurrentForwardTargetWithinLeadRear(target, ego, input, path, 1.0));

  target.sl_coordinate.valid = true;
  target.sl_coordinate.SL_s = 10.0;
  EXPECT_TRUE(CurrentForwardTargetWithinLeadRear(target, ego, input, path, 1.0));

  EXPECT_FALSE(CrossingCollisionWithinLeadRear(target, ego, input, path, 1.0));
  target.collision_info.has_collision = true;
  target.collision_info.path_s = 10.0;
  EXPECT_TRUE(CrossingCollisionWithinLeadRear(target, ego, input, path, 1.0));
  EXPECT_TRUE(
      CrossingCollisionWithinLeadRearAtTtc(target, ego, input, path, 1.0));
  target.collision_info.ttc_sec = 1.0;
  EXPECT_TRUE(
      CrossingCollisionWithinLeadRearAtTtc(target, ego, input, path, 1.0));
}

}  // namespace
}  // namespace classified_alarm
}  // namespace safety_guardian
}  // namespace deepway