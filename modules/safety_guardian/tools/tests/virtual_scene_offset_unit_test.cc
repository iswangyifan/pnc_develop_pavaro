/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <string>

#include "prediction_obstacle.pb.h"
#include "virtual_scene/virtual_scene_offset.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectNear(double actual, double expected, double tol,
                const std::string& message) {
  if (!std::isfinite(actual) || std::fabs(actual - expected) > tol) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

VirtualSceneEgoInput MakeEgo(double x, double y, double heading) {
  VirtualSceneEgoInput ego;
  ego.loc_valid = true;
  ego.timestamp_sec = 1.0;
  ego.world_x = x;
  ego.world_y = y;
  ego.world_heading = heading;
  return ego;
}

pnc::PredictionObstacles MakeInput(int32_t id, double x, double y) {
  pnc::PredictionObstacles input;
  input.mutable_header()->set_timestamp_sec(1.0);
  input.mutable_localization_pose()->set_x(0.0);
  input.mutable_localization_pose()->set_y(0.0);
  auto* po = input.add_prediction_obstacle();
  po->set_is_static(false);
  auto* obs = po->mutable_perception_obstacle();
  obs->set_id(id);
  obs->mutable_position()->set_x(x);
  obs->mutable_position()->set_y(y);
  obs->set_heading(0.1);
  obs->mutable_velocity()->set_x(8.0);
  obs->mutable_velocity()->set_y(0.5);
  obs->set_type(pnc::PerceptionObstacle::VEHICLE);
  obs->set_length(4.5);
  obs->set_width(1.8);
  auto* poly = obs->add_polygon_point();
  poly->set_x(x - 1.0);
  poly->set_y(y);
  auto* traj_pt = po->add_prediction_trajectory()
                      ->mutable_trajectory()
                      ->add_trajectory_point()
                      ->mutable_path_point();
  traj_pt->set_x(x + 10.0);
  traj_pt->set_y(y);
  return input;
}

VirtualSceneRuntimeConfig MakeOffset(double y_offset) {
  VirtualSceneRuntimeConfig config;
  config.offset.enabled = true;
  config.offset.y_offset = y_offset;
  config.roi_offset.x_min = 0.0;
  config.roi_offset.x_max = 80.0;
  config.roi_offset.y_min = -2.0;
  config.roi_offset.y_max = 2.0;
  return config;
}

void TestCopiesObstacleInRoiAndShiftsY() {
  auto input = MakeInput(17, 40.0, 0.5);
  pnc::PredictionObstacles dest;
  AppendLateralOffsetObstacles(MakeOffset(3.75), MakeEgo(0.0, 0.0, 0.0), input,
                               &dest);
  ExpectTrue(dest.prediction_obstacle_size() == 1, "one offset copy");
  ExpectTrue(input.prediction_obstacle(0).perception_obstacle().id() == 17,
             "original id unchanged");
  ExpectNear(input.prediction_obstacle(0).perception_obstacle().position().y(),
             0.5, 1.0e-9, "original y unchanged");
  const auto& copy = dest.prediction_obstacle(0);
  ExpectTrue(copy.perception_obstacle().id() == 800017, "offset id remapped");
  ExpectNear(copy.perception_obstacle().position().x(), 40.0, 1.0e-6,
             "x unchanged");
  ExpectNear(copy.perception_obstacle().position().y(), 4.25, 1.0e-6,
             "y shifted by offset");
  ExpectNear(copy.perception_obstacle().heading(), 0.1, 1.0e-9,
             "heading unchanged");
  ExpectNear(copy.perception_obstacle().velocity().x(), 8.0, 1.0e-9,
             "vx unchanged");
  ExpectNear(copy.perception_obstacle().polygon_point(0).y(), 4.25, 1.0e-6,
             "polygon y shifted");
  ExpectNear(copy.prediction_trajectory(0).trajectory().trajectory_point(0)
                 .path_point()
                 .y(),
             4.25, 1.0e-6, "trajectory y shifted");
}

void TestSkipsObstacleOutsideRoi() {
  auto input = MakeInput(3, 40.0, 5.0);
  pnc::PredictionObstacles dest;
  AppendLateralOffsetObstacles(MakeOffset(3.75), MakeEgo(0.0, 0.0, 0.0), input,
                               &dest);
  ExpectTrue(dest.prediction_obstacle_size() == 0, "outside ROI is skipped");
}

void TestDisabledDoesNothing() {
  auto input = MakeInput(3, 40.0, 0.0);
  auto config = MakeOffset(3.75);
  config.offset.enabled = false;
  pnc::PredictionObstacles dest;
  AppendLateralOffsetObstacles(config, MakeEgo(0.0, 0.0, 0.0), input, &dest);
  ExpectTrue(dest.prediction_obstacle_size() == 0, "disabled offset");
}

void TestAppendsBesideExistingVirtual() {
  auto input = MakeInput(9, 20.0, 0.0);
  pnc::PredictionObstacles dest;
  dest.add_prediction_obstacle()->mutable_perception_obstacle()->set_id(99991);
  AppendLateralOffsetObstacles(MakeOffset(-3.5), MakeEgo(0.0, 0.0, 0.0), input,
                               &dest);
  ExpectTrue(dest.prediction_obstacle_size() == 2,
             "offset can run with spawned virtual");
  ExpectTrue(dest.prediction_obstacle(0).perception_obstacle().id() == 99991,
             "spawned id kept");
  ExpectTrue(dest.prediction_obstacle(1).perception_obstacle().id() == 800009,
             "offset copy appended");
  ExpectNear(dest.prediction_obstacle(1).perception_obstacle().position().y(),
             -3.5, 1.0e-6, "negative y offset");
}

void TestIgnoresEgoWorldPose() {
  auto input = MakeInput(4, 40.0, 0.5);
  pnc::PredictionObstacles dest;
  AppendLateralOffsetObstacles(
      MakeOffset(3.75), MakeEgo(1234.0, 5678.0, 1.5707963267948966), input,
      &dest);
  ExpectTrue(dest.prediction_obstacle_size() == 1,
             "ROI is already vehicle-frame, ego world pose unused");
  ExpectNear(dest.prediction_obstacle(0).perception_obstacle().position().x(),
             40.0, 1.0e-6, "x stays vehicle-frame");
  ExpectNear(dest.prediction_obstacle(0).perception_obstacle().position().y(),
             4.25, 1.0e-6, "y shifted in vehicle-frame");
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(virtual_scene_offset_unit_test, TestCopiesObstacleInRoiAndShiftsY) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCopiesObstacleInRoiAndShiftsY();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_offset_unit_test, TestSkipsObstacleOutsideRoi) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSkipsObstacleOutsideRoi();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_offset_unit_test, TestDisabledDoesNothing) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDisabledDoesNothing();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_offset_unit_test, TestAppendsBesideExistingVirtual) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAppendsBesideExistingVirtual();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_offset_unit_test, TestIgnoresEgoWorldPose) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestIgnoresEgoWorldPose();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

