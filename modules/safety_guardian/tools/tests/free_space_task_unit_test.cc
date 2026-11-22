/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "tasks/builders/freespace/free_space_task.h"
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

void ExpectNear(double actual, double expected, double tolerance,
                const std::string& message) {
  if (std::fabs(actual - expected) > tolerance) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(
    const SafetyGuardianConfig& config) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

SafetyGuardianConfig MakeFreeSpaceConfig() {
  SafetyGuardianConfig config;
  config.free_space.enabled = true;
  config.free_space.max_consider_path_s_m = 20.0;
  config.free_space.sample_step_m = 5.0;
  config.free_space.road_boundary_search_s_window_m = 6.0;
  config.free_space.use_default_boundary_when_missing = false;
  config.free_space.obstacle_lateral_margin_m = 0.0;
  config.free_space.obstacle_longitudinal_margin_m = 0.0;
  return config;
}

void AddStraightTrajectory(Frame* frame) {
  if (frame == nullptr) {
    return;
  }
  frame->mutable_world_model()->valid = true;
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  for (int i = 0; i <= 4; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = 5.0 * static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.relative_time = static_cast<double>(i);
    primary->planning.trajectory.emplace_back(point);
  }
  auto* ego = frame->mutable_ego_model();
  ego->ego_predicted_trajectory.Clear();
  ego->ego_predicted_trajectory.source = EgoPredictedTrajectorySource::PLANNING;
  for (const auto& source : primary->planning.trajectory) {
    EgoPredictedPathPoint point;
    point.x = source.x;
    point.y = source.y;
    point.theta = source.theta;
    point.kappa = source.kappa;
    point.s = source.s;
    ego->ego_predicted_trajectory.path_points.emplace_back(point);
  }
  ego->ego_predicted_trajectory.path_valid =
      !ego->ego_predicted_trajectory.path_points.empty();
}

void AddRoadBoundaries(WorldModel* world_model) {
  world_model->has_lane_lines = true;
  WorldModelLaneLine left;
  left.id = "left_road_boundary";
  left.type = "LEFT_ROAD_BOUNDARY";
  left.source = "unit_test";
  left.points.push_back(WorldModelLanePoint{0.0, 5.0});
  left.points.push_back(WorldModelLanePoint{20.0, 5.0});
  world_model->lane_lines.emplace_back(left);

  WorldModelLaneLine right;
  right.id = "right_road_boundary";
  right.type = "RIGHT_ROAD_BOUNDARY";
  right.source = "unit_test";
  right.points.push_back(WorldModelLanePoint{0.0, -5.0});
  right.points.push_back(WorldModelLanePoint{20.0, -5.0});
  world_model->lane_lines.emplace_back(right);
}

void AddStaticPredictionObstacle(WorldModel* world_model, uint32_t id,
                                 double x, double y, double length,
                                 double width) {
  world_model->has_prediction_obstacles = true;
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.is_static = true;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = length;
  obstacle.width = width;
  world_model->prediction_obstacles.emplace_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.emplace_back(obstacle);
}

const FreeSpaceSample* FindSampleAtS(const FreeSpace& model, double s) {
  for (const auto& sample : model.samples) {
    if (std::fabs(sample.s - s) <= 1.0e-9) {
      return &sample;
    }
  }
  return nullptr;
}

void TestFreeSpaceWithoutObstaclesUsesRoadBoundaries() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  AddStraightTrajectory(&frame);
  AddRoadBoundaries(world_model);

  GuardianOutput output;
  FreeSpaceTask task(MakeInjector(MakeFreeSpaceConfig()));
  ExpectTrue(task.Execute(&frame, &output), "FreeSpaceTask no obstacle");

  const auto& model = frame.world_model().freespace;
  ExpectTrue(model.valid, "freespace model should be valid");
  ExpectTrue(!model.center_corridor_blocked,
             "center corridor should not be blocked");
  const auto* sample = FindSampleAtS(model, 10.0);
  ExpectTrue(sample != nullptr, "sample at s=10 should exist");
  if (sample != nullptr) {
    ExpectTrue(sample->valid, "sample at s=10 should be valid");
    ExpectNear(sample->road_left_l, 5.0, 1.0e-9, "left road boundary l");
    ExpectNear(sample->road_right_l, -5.0, 1.0e-9, "right road boundary l");
    ExpectTrue(sample->blocked_intervals.empty(),
               "no obstacle should produce no blocked intervals");
    ExpectTrue(sample->free_intervals.size() == 1,
               "full road width should be one free interval");
    if (!sample->free_intervals.empty()) {
      ExpectNear(sample->free_intervals.front().l_min, -5.0, 1.0e-9,
                 "free interval right edge");
      ExpectNear(sample->free_intervals.front().l_max, 5.0, 1.0e-9,
                 "free interval left edge");
    }
  }
}

void TestFreeSpaceCutsStaticSideObstacle() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  AddStraightTrajectory(&frame);
  AddRoadBoundaries(world_model);
  AddStaticPredictionObstacle(world_model, 7, 10.0, 1.5, 2.0, 1.0);

  GuardianOutput output;
  FreeSpaceTask task(MakeInjector(MakeFreeSpaceConfig()));
  ExpectTrue(task.Execute(&frame, &output), "FreeSpaceTask side obstacle");

  const auto& model = frame.world_model().freespace;
  const auto* sample = FindSampleAtS(model, 10.0);
  ExpectTrue(sample != nullptr, "side obstacle sample at s=10 should exist");
  if (sample != nullptr) {
    ExpectTrue(sample->blocked_intervals.size() == 1,
               "side obstacle should create one blocked interval");
    ExpectTrue(sample->free_intervals.size() == 2,
               "side obstacle should split freespace");
    ExpectTrue(!sample->center_blocked,
               "side obstacle should not block center");
    if (!sample->blocked_intervals.empty()) {
      ExpectNear(sample->blocked_intervals.front().l_min, 1.0, 1.0e-9,
                 "side obstacle blocked l min");
      ExpectNear(sample->blocked_intervals.front().l_max, 2.0, 1.0e-9,
                 "side obstacle blocked l max");
    }
  }
}

void TestFreeSpaceDetectsCenterBlocked() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  AddStraightTrajectory(&frame);
  AddRoadBoundaries(world_model);
  AddStaticPredictionObstacle(world_model, 9, 10.0, 0.0, 2.0, 2.0);

  GuardianOutput output;
  FreeSpaceTask task(MakeInjector(MakeFreeSpaceConfig()));
  ExpectTrue(task.Execute(&frame, &output), "FreeSpaceTask center obstacle");

  const auto& model = frame.world_model().freespace;
  ExpectTrue(model.valid, "center obstacle model should be valid");
  ExpectTrue(model.center_corridor_blocked,
             "center obstacle should block center corridor");
  ExpectNear(model.nearest_center_blocked_s, 10.0, 1.0e-9,
             "nearest center blocked s");
  const auto* sample = FindSampleAtS(model, 10.0);
  ExpectTrue(sample != nullptr, "center obstacle sample at s=10 should exist");
  if (sample != nullptr) {
    ExpectTrue(sample->center_blocked,
               "center obstacle sample should be blocked");
    ExpectNear(sample->center_clearance_m, 0.0, 1.0e-9,
               "center blocked clearance");
    ExpectTrue(sample->free_intervals.size() == 2,
               "center obstacle should leave left and right free intervals");
  }
}

void TestFreeSpaceIgnoresClassifiedDynamicPredictionObstacle() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  AddStraightTrajectory(&frame);
  AddRoadBoundaries(world_model);

  WorldModelObstacle obstacle;
  obstacle.id = 11;
  obstacle.is_static = false;
  obstacle.x = 10.0;
  obstacle.y = 0.0;
  obstacle.heading = 0.0;
  obstacle.length = 2.0;
  obstacle.width = 2.0;
  obstacle.vx = 5.0;
  world_model->has_prediction_obstacles = true;
  world_model->prediction_obstacles.emplace_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.emplace_back(obstacle);

  GuardianOutput output;
  FreeSpaceTask task(MakeInjector(MakeFreeSpaceConfig()));
  ExpectTrue(task.Execute(&frame, &output),
             "FreeSpaceTask classified dynamic prediction obstacle");

  const auto& model = frame.world_model().freespace;
  ExpectTrue(model.valid, "dynamic prediction freespace should be valid");
  ExpectTrue(!model.center_corridor_blocked,
             "dynamic prediction should not block static freespace");
  ExpectTrue(model.static_obstacle_count == 0,
             "dynamic prediction should not count as static obstacle");
}

void TestFreeSpaceRequiresRoadBoundary() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  AddStraightTrajectory(&frame);

  GuardianOutput output;
  FreeSpaceTask task(MakeInjector(MakeFreeSpaceConfig()));
  ExpectTrue(task.Execute(&frame, &output), "FreeSpaceTask no boundary");
  ExpectTrue(!frame.world_model().freespace.valid,
             "freespace should be invalid without road boundary");
  ExpectTrue(frame.world_model().freespace.invalid_reason ==
                 "no valid freespace sample",
             "missing road boundary invalid reason");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(free_space_task_unit_test, TestFreeSpaceWithoutObstaclesUsesRoadBoundaries) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFreeSpaceWithoutObstaclesUsesRoadBoundaries();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(free_space_task_unit_test, TestFreeSpaceCutsStaticSideObstacle) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFreeSpaceCutsStaticSideObstacle();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(free_space_task_unit_test, TestFreeSpaceDetectsCenterBlocked) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFreeSpaceDetectsCenterBlocked();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(free_space_task_unit_test, TestFreeSpaceIgnoresClassifiedDynamicPredictionObstacle) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFreeSpaceIgnoresClassifiedDynamicPredictionObstacle();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(free_space_task_unit_test, TestFreeSpaceRequiresRoadBoundary) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFreeSpaceRequiresRoadBoundary();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

