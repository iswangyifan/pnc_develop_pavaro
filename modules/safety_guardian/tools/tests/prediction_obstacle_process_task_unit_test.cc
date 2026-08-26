/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"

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

std::shared_ptr<DependencyInjector> MakeInjector() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_processing.static_speed_threshold_mps = 0.2;
  config.prediction_obstacle_processing
      .static_prediction_displacement_threshold_m = 0.5;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

WorldModelObstacle MakeObstacle(uint32_t id, double length, double width,
                                bool is_static) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.length = length;
  obstacle.width = width;
  obstacle.is_static = is_static;
  obstacle.vx = is_static ? 0.0 : 1.0;
  return obstacle;
}

void TestFiltersInvalidDimensionsAndPreservesActualSize() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(1, 0.002, 0.002, true));
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(2, 4.0, 2.0, false));
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(3, 0.0, 2.0, true));
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(4, 4.0, -1.0, true));
  world_model->prediction_obstacles.emplace_back(MakeObstacle(
      5, std::numeric_limits<double>::quiet_NaN(), 2.0, true));
  world_model->prediction_obstacles.emplace_back(MakeObstacle(
      6, 4.0, std::numeric_limits<double>::infinity(), true));

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask execute");

  ExpectTrue(world_model->prediction_obstacles.size() == 6,
             "raw prediction obstacles should remain unchanged");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 2,
             "only valid prediction obstacles should be processed");
  ExpectTrue(world_model->processed_prediction_obstacles[0].id == 1 &&
                 world_model->processed_prediction_obstacles[1].id == 2,
             "processed prediction order should match raw order");
  ExpectTrue(world_model->processed_prediction_obstacles[0].length == 0.002 &&
                 world_model->processed_prediction_obstacles[0].width == 0.002,
             "small valid dimensions should not be enlarged");
  ExpectTrue(world_model->static_prediction_obstacles.size() == 1 &&
                 world_model->static_prediction_obstacles.front().id == 1,
             "valid static obstacle should be classified");
  ExpectTrue(world_model->dynamic_prediction_obstacles.size() == 1 &&
                 world_model->dynamic_prediction_obstacles.front().id == 2,
             "valid dynamic obstacle should be classified");
  ExpectTrue(world_model->issues.size() == 4,
             "each invalid dimension should create a model issue");
}

void TestClearsProcessedOutputWhenRawInputIsEmpty() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.emplace_back(
      MakeObstacle(1, 4.0, 2.0, true));

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask execute without raw input");
  ExpectTrue(!world_model->HasProcessedPredictionObstacles(),
             "processed prediction output should be cleared");
  ExpectTrue(!world_model->HasStaticPredictionObstacles() &&
                 !world_model->HasDynamicPredictionObstacles(),
             "prediction classifications should be cleared");
}

void TestClassifiesPredictionMotionInsteadOfTrajectoryPresence() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;

  auto parked = MakeObstacle(10, 4.0, 2.0, false);
  parked.vx = 0.05;
  WorldModelObstacle::PredictionTrajectory parked_trajectory;
  WorldModelObstacle::TrajectoryPoint parked_point;
  parked_point.x = 0.2;
  parked_point.relative_time = 5.0;
  parked_trajectory.points.emplace_back(parked_point);
  parked.prediction_trajectories.emplace_back(parked_trajectory);
  world_model->prediction_obstacles.emplace_back(parked);

  auto moving = parked;
  moving.id = 11;
  moving.prediction_trajectories.front().points.front().x = 1.0;
  world_model->prediction_obstacles.emplace_back(moving);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask motion classification");
  ExpectTrue(world_model->static_prediction_obstacles.size() == 1 &&
                 world_model->static_prediction_obstacles.front().id == 10,
             "small prediction displacement should remain static");
  ExpectTrue(world_model->dynamic_prediction_obstacles.size() == 1 &&
                 world_model->dynamic_prediction_obstacles.front().id == 11,
             "large prediction displacement should be dynamic");
}

void TestInvalidRawObstacleDoesNotReachCollisionRisk() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  world_model->has_prediction_obstacles = true;
  WorldModelObstacle obstacle = MakeObstacle(7, 0.0, 0.0, true);
  obstacle.x = 5.0;
  obstacle.y = 0.0;
  world_model->prediction_obstacles.emplace_back(obstacle);

  auto* primary_driver = frame.mutable_primary_driver_model();
  primary_driver->has_planning_behavior = true;
  primary_driver->planning.valid = true;
  WorldModelTrajectoryPoint point;
  point.x = 0.0;
  point.y = 0.0;
  point.s = 0.0;
  primary_driver->planning.trajectory.emplace_back(point);
  auto* ego = frame.mutable_ego_model();
  ego->ego_predicted_trajectory.source = EgoPredictedTrajectorySource::PLANNING;
  EgoPredictedPathPoint path_point;
  path_point.x = point.x;
  path_point.y = point.y;
  path_point.theta = point.theta;
  path_point.kappa = point.kappa;
  path_point.s = point.s;
  ego->ego_predicted_trajectory.path_points.emplace_back(path_point);
  ego->ego_predicted_trajectory.path_valid = true;

  GuardianOutput output;
  auto injector = MakeInjector();
  PredictionObstacleProcessTask process_task(injector);
  PredictionObstacleCollisionTask collision_task(injector);
  ExpectTrue(process_task.Execute(&frame, &output),
             "processing invalid raw prediction obstacle");
  ExpectTrue(collision_task.Execute(&frame, &output),
             "collision task with empty processed prediction input");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "collision task must not fall back to invalid raw obstacle");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::
      TestFiltersInvalidDimensionsAndPreservesActualSize();
  deepway::safety_guardian::TestClearsProcessedOutputWhenRawInputIsEmpty();
  deepway::safety_guardian::
      TestClassifiesPredictionMotionInsteadOfTrajectoryPresence();
  deepway::safety_guardian::
      TestInvalidRawObstacleDoesNotReachCollisionRisk();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "prediction obstacle process tests passed." << std::endl;
  return 0;
}
