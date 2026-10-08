/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <cstdint>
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

std::shared_ptr<DependencyInjector> MakeInjector(
    bool drop_radar_only = true) {
  SafetyGuardianConfig config;
  config.prediction_obstacle_processing.static_speed_threshold_mps = 0.2;
  config.prediction_obstacle_processing
      .static_prediction_displacement_threshold_m = 0.5;
  config.prediction_obstacle_processing.drop_radar_only = drop_radar_only;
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
  // Camera bit so dimension tests are not dropped as unset fusion.
  obstacle.fusion_state = 32;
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
  ExpectTrue(world_model->processed_prediction_obstacles[0].is_static,
             "valid static obstacle should keep is_static");
  ExpectTrue(!world_model->processed_prediction_obstacles[1].is_static,
             "valid dynamic obstacle should keep is_static false");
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
  parked_trajectory.maneuver_type = 4;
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
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 2,
             "both motion-classified obstacles should be processed");
  ExpectTrue(world_model->processed_prediction_obstacles[0].id == 10 &&
                 world_model->processed_prediction_obstacles[0].is_static,
             "small prediction displacement should remain static");
  ExpectTrue(world_model->processed_prediction_obstacles[1].id == 11 &&
                 !world_model->processed_prediction_obstacles[1].is_static,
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

void TestDropsRadarOnlyFromProcessedAndKeepsRaw() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;

  auto radar_only = MakeObstacle(4727, 4.0, 1.6, true);
  radar_only.fusion_state = 2;
  radar_only.is_debug_obstacle = 2;
  world_model->prediction_obstacles.emplace_back(radar_only);

  auto radar_only_primary = MakeObstacle(2647, 4.9, 1.9, false);
  radar_only_primary.fusion_state = 2;
  radar_only_primary.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(radar_only_primary);

  auto radar_and_camera = MakeObstacle(10, 4.0, 2.0, false);
  radar_and_camera.fusion_state = 2 | 32;
  world_model->prediction_obstacles.emplace_back(radar_and_camera);

  auto lod_only = MakeObstacle(11, 4.0, 2.0, false);
  lod_only.fusion_state = 4;
  lod_only.is_debug_obstacle = 2;
  world_model->prediction_obstacles.emplace_back(lod_only);

  auto unset_fusion = MakeObstacle(12, 4.0, 2.0, false);
  unset_fusion.fusion_state = 0;
  unset_fusion.is_debug_obstacle = 2;
  world_model->prediction_obstacles.emplace_back(unset_fusion);

  auto unset_fusion_primary = MakeObstacle(13, 4.0, 2.0, false);
  unset_fusion_primary.fusion_state = 0;
  unset_fusion_primary.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(unset_fusion_primary);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask radar-only drop");
  ExpectTrue(world_model->prediction_obstacles.size() == 6,
             "raw prediction obstacles should keep radar-only tracks");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 4,
             "fusion_state 2 or 0 should drop only when is_debug!=1");
  ExpectTrue(world_model->processed_prediction_obstacles[0].id == 2647 &&
                 world_model->processed_prediction_obstacles[1].id == 10 &&
                 world_model->processed_prediction_obstacles[2].id == 11 &&
                 world_model->processed_prediction_obstacles[3].id == 13,
             "processed should keep debug1 radar-only, fused, lod-only "
             "debug2, and debug1 unset fusion");
  ExpectTrue(world_model->issues.empty(),
             "radar-only skip is a policy drop, not a model issue");
}

void TestDropsOccOnlyFusionAsUnprocessed() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;

  auto occ_only = MakeObstacle(80, 4.0, 1.6, true);
  occ_only.fusion_state = 8;
  occ_only.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(occ_only);

  auto occ_radar = MakeObstacle(83, 4.0, 1.6, true);
  occ_radar.fusion_state = 8 | 2;  // 10
  occ_radar.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(occ_radar);

  auto occ_and_camera = MakeObstacle(81, 4.0, 1.6, false);
  occ_and_camera.fusion_state = 8 | 32;
  world_model->prediction_obstacles.emplace_back(occ_and_camera);

  auto tiny = MakeObstacle(82, 0.001, 2.0, true);
  world_model->prediction_obstacles.emplace_back(tiny);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask occ-consumed drop");
  ExpectTrue(world_model->prediction_obstacles.size() == 4,
             "raw prediction obstacles should keep occ-consumed tracks");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 1 &&
                 world_model->processed_prediction_obstacles[0].id == 81,
             "fusion_state 8 and 10 should leave processed; 8|32 should stay");
  ExpectTrue(world_model->issues.size() == 1,
             "length 0.001 m should record one invalid-dimension issue");
}

void TestDropsLeadMessageSourceFromProcessed() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;

  auto social = MakeObstacle(90, 4.0, 1.6, false);
  social.message_source = 0;
  social.fusion_state = 32;
  social.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(social);

  auto lead_v2v = MakeObstacle(91, 4.0, 1.6, false);
  lead_v2v.message_source = 1;
  lead_v2v.fusion_state = 32;
  lead_v2v.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(lead_v2v);

  auto lead_both = MakeObstacle(92, 4.0, 1.6, false);
  lead_both.message_source = 2;
  lead_both.fusion_state = 32;
  lead_both.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(lead_both);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask lead message_source drop");
  ExpectTrue(world_model->prediction_obstacles.size() == 3,
             "raw prediction keeps lead message_source tracks");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 1 &&
                 world_model->processed_prediction_obstacles[0].id == 90,
             "message_source 1/2 leave processed; 0 stays");
}

void TestRadarOnlyPassThroughWhenDropDisabled() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  auto radar_only = MakeObstacle(4727, 4.0, 1.6, true);
  radar_only.fusion_state = 2;
  world_model->prediction_obstacles.emplace_back(radar_only);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector(/*drop_radar_only=*/false));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask radar-only pass through");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 1 &&
                 world_model->processed_prediction_obstacles[0].id == 4727,
             "drop_radar_only=false should keep fusion_state==2 in processed");
}

void TestKeepsVirtualObstacleMixedWithReal() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  auto real = MakeObstacle(17, 4.0, 2.0, false);
  real.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(real);
  auto virtual_obs = MakeObstacle(900001, 4.5, 1.8, false);
  virtual_obs.is_virtual = true;
  virtual_obs.is_debug_obstacle = 1;
  virtual_obs.x = 40.0;
  world_model->prediction_obstacles.emplace_back(virtual_obs);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask virtual mix execute");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 2,
             "virtual obstacle should enter processed with real tracks");
  bool kept_virtual = false;
  bool kept_real = false;
  for (const auto& obstacle : world_model->processed_prediction_obstacles) {
    if (obstacle.id == 900001) {
      kept_virtual = obstacle.is_virtual;
    }
    if (obstacle.id == 17) {
      kept_real = !obstacle.is_virtual;
    }
  }
  ExpectTrue(kept_virtual && kept_real,
             "processed list should keep virtual flag and real track");
}

void ExpectNear(double value, double expected, double tol,
                const std::string& message) {
  ExpectTrue(std::abs(value - expected) <= tol, message);
}

void TestProcessTaskFittedVelocityFollowsWorldMotion() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_processing.drop_radar_only = false;
  config.prediction_obstacle_collision.obstacle_velocity_source =
      ObstacleVelocitySource::kFitted;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  PredictionObstacleProcessTask task(injector);

  WorldModelObstacle last;
  for (int i = 0; i < 5; ++i) {
    const double t = 0.25 * static_cast<double>(i);
    Frame frame;
    frame.Init(static_cast<uint64_t>(i + 1), t, InputSnapshot{});
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.world_x = 10.0 * t;
    ego->state.speed_mps = 10.0;
    auto* world_model = frame.mutable_world_model();
    world_model->has_prediction_obstacles = true;
    auto obstacle = MakeObstacle(80, 4.0, 2.0, false);
    obstacle.x = 20.0;
    obstacle.y = 0.0;
    obstacle.vx = 0.0;
    obstacle.vy = 4.0;
    world_model->prediction_obstacles.emplace_back(obstacle);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output),
               "fitted velocity process-task execute");
    last = world_model->processed_prediction_obstacles.front();
  }
  ExpectTrue(last.has_fitted_velocity, "process task should expose fitted v");
  ExpectNear(last.vx, 10.0, 0.3, "process-task fitted vx");
  ExpectNear(last.vy, 0.0, 0.3, "process-task fitted vy");
  ExpectTrue(last.velocity_source == "fitted", "process-task source fitted");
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
  deepway::safety_guardian::
      TestDropsRadarOnlyFromProcessedAndKeepsRaw();
  deepway::safety_guardian::TestDropsOccOnlyFusionAsUnprocessed();
  deepway::safety_guardian::TestDropsLeadMessageSourceFromProcessed();
  deepway::safety_guardian::TestRadarOnlyPassThroughWhenDropDisabled();
  deepway::safety_guardian::TestKeepsVirtualObstacleMixedWithReal();
  deepway::safety_guardian::TestProcessTaskFittedVelocityFollowsWorldMotion();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "prediction obstacle process tests passed." << std::endl;
  return 0;
}
