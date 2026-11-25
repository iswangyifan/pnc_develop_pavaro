/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <string>

#include "common/input/debug_lead_offset.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

bool Near(double a, double b) { return std::fabs(a - b) < 1.0e-9; }

pnc::LeadVehicle* AddLead(InputSnapshot* input, int32_t id, double x,
                          double y, double theta, uint32_t perception_id) {
  auto* lead = input->lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(id);
  lead->mutable_position()->set_x(x);
  lead->mutable_position()->set_y(y);
  lead->mutable_position()->set_theta(theta);
  lead->mutable_local_localize()->set_x(100.0 + x);
  lead->mutable_local_localize()->set_y(y);
  lead->mutable_local_localize()->set_theta(theta);
  auto* point = lead->add_prediction_trajectory()->mutable_path_point();
  point->set_x(x + 10.0);
  point->set_y(y);
  point->set_theta(theta);
  lead->set_length(18.0);
  lead->set_width(2.5);
  lead->set_speed(10.0);
  if (perception_id != 0U) {
    lead->set_perception_id(perception_id);
  }
  return lead;
}

void AddPerception(InputSnapshot* input, int32_t id, double x, double y,
                   double heading) {
  auto* obstacle = input->prediction_snapshot.add_prediction_obstacle();
  auto* perception = obstacle->mutable_perception_obstacle();
  perception->set_id(id);
  perception->mutable_position()->set_x(x);
  perception->mutable_position()->set_y(y);
  perception->set_heading(heading);
  auto* corner = perception->add_polygon_point();
  corner->set_x(x - 9.0);
  corner->set_y(y);
  auto* point = obstacle->add_prediction_trajectory()
                    ->mutable_trajectory()
                    ->add_trajectory_point()
                    ->mutable_path_point();
  point->set_x(x + 5.0);
  point->set_y(y);
}

void TestShiftsFollowedLeadAndMatchedPerception() {
  WorldModelConfig config;
  config.debug_lead_backward_offset_enabled = true;
  config.debug_lead_backward_offset_m = 5.0;
  InputSnapshot input;
  input.planning_snapshot.follow_vehicle_id = "7";
  AddLead(&input, 3, 60.0, 3.5, 0.0, 33U);
  AddLead(&input, 7, 40.0, 0.0, 0.0, 77U);
  AddPerception(&input, 77, 40.0, 0.0, 0.0);
  AddPerception(&input, 33, 60.0, 3.5, 0.0);

  const auto* lead = ApplyDebugLeadBackwardOffset(config, &input);
  ExpectTrue(lead != nullptr && lead->id() == 7, "followed lead is selected");
  const auto& leads = input.lead_vehicles_snapshot.lead_vehicles();
  ExpectTrue(Near(leads.Get(1).position().x(), 35.0) &&
                 Near(leads.Get(1).local_localize().x(), 135.0) &&
                 Near(leads.Get(1).prediction_trajectory(0).path_point().x(),
                      45.0),
             "followed lead pose, local pose and prediction move back 5 m");
  ExpectTrue(Near(leads.Get(0).position().x(), 60.0),
             "other leads stay unchanged");
  const auto& matched = input.prediction_snapshot.prediction_obstacle(0);
  ExpectTrue(Near(matched.perception_obstacle().position().x(), 35.0) &&
                 Near(matched.perception_obstacle().polygon_point(0).x(), 26.0) &&
                 Near(matched.prediction_trajectory(0)
                          .trajectory()
                          .trajectory_point(0)
                          .path_point()
                          .x(),
                      40.0),
             "matched perception obstacle moves with the lead");
  ExpectTrue(Near(input.prediction_snapshot.prediction_obstacle(1)
                      .perception_obstacle()
                      .position()
                      .x(),
                  60.0),
             "unmatched perception obstacles stay unchanged");

  pnc::PredictionObstacle published;
  ExpectTrue(BuildDebugLeadPredictionObstacle(*lead, &published) &&
                 published.perception_obstacle().id() ==
                     static_cast<int32_t>(kDebugLeadObstacleId) &&
                 Near(published.perception_obstacle().position().x(), 35.0) &&
                 published.perception_obstacle().polygon_point_size() == 4,
             "published debug lead is obstacle 99990 at the shifted pose");
}

void TestHeadingDirectionAndGuards() {
  WorldModelConfig config;
  config.debug_lead_backward_offset_enabled = true;
  config.debug_lead_backward_offset_m = 2.0;
  InputSnapshot input;
  AddLead(&input, 1, 10.0, 0.0, M_PI / 2.0, 0U);
  ApplyDebugLeadBackwardOffset(config, &input);
  const auto& position = input.lead_vehicles_snapshot.lead_vehicles(0).position();
  ExpectTrue(Near(position.x(), 10.0) && Near(position.y(), -2.0),
             "single lead moves back along its own heading");

  config.debug_lead_backward_offset_enabled = false;
  ExpectTrue(ApplyDebugLeadBackwardOffset(config, &input) == nullptr &&
                 Near(input.lead_vehicles_snapshot.lead_vehicles(0)
                          .position()
                          .y(),
                      -2.0),
             "disabled switch leaves the input untouched");

  config.debug_lead_backward_offset_enabled = true;
  InputSnapshot two;
  AddLead(&two, 1, 10.0, 0.0, 0.0, 0U);
  AddLead(&two, 2, 20.0, 0.0, 0.0, 0U);
  ExpectTrue(ApplyDebugLeadBackwardOffset(config, &two) == nullptr,
             "several leads without follow id shift nothing");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(debug_lead_offset_unit_test, TestShiftsFollowedLeadAndMatchedPerception) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestShiftsFollowedLeadAndMatchedPerception();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(debug_lead_offset_unit_test, TestHeadingDirectionAndGuards) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHeadingDirectionAndGuards();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

