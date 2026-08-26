/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/processing/prediction_obstacle_process_task.h"

#include <cmath>
#include <string>

#include "common/world/prediction_obstacle_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kMinimumObstacleDimensionM = 1.0e-3;
constexpr double kDefaultStaticSpeedThresholdMps = 0.2;

bool IsValidDimension(double value) {
  return std::isfinite(value) && value > kMinimumObstacleDimensionM;
}

void AppendInvalidDimensionIssue(const WorldModelObstacle& obstacle,
                                 const char* code_suffix,
                                 const char* dimension_name,
                                 double value,
                                 WorldModel* world_model) {
  world_model->issues.emplace_back(ModelIssue{
      std::string("PREDICTION_OBSTACLE_") + code_suffix + "_INVALID",
      std::string("prediction obstacle has invalid ") + dimension_name,
      std::to_string(obstacle.id), dimension_name, value, "m", 0.0});
}

}  // namespace

PredictionObstacleProcessTask::PredictionObstacleProcessTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PredictionObstacleProcessTask";
}

bool PredictionObstacleProcessTask::Init() { return true; }

void PredictionObstacleProcessTask::Reset() {}

bool PredictionObstacleProcessTask::Execute(Frame* frame,
                                            GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.clear();
  world_model->static_prediction_obstacles.clear();
  world_model->dynamic_prediction_obstacles.clear();
  world_model->has_processed_prediction_obstacles = false;
  world_model->has_static_prediction_obstacles = false;
  world_model->has_dynamic_prediction_obstacles = false;
  if (!world_model->HasPredictionObstacles()) {
    return true;
  }

  double static_speed_threshold_mps = kDefaultStaticSpeedThresholdMps;
  double static_displacement_threshold_m = 0.5;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& config = injector_->internal()->config()
                             .prediction_obstacle_processing;
    static_speed_threshold_mps = config.static_speed_threshold_mps;
    static_displacement_threshold_m =
        config.static_prediction_displacement_threshold_m;
  }

  // Filter invalid geometry into processed, and make a provisional static /
  // dynamic split. ImprovedPredictionObstacleTask re-splits after enrichment
  // so downstream consumers see derived fields.
  world_model->processed_prediction_obstacles.reserve(
      world_model->prediction_obstacles.size());
  for (const auto& obstacle : world_model->prediction_obstacles) {
    const bool valid_length = IsValidDimension(obstacle.length);
    const bool valid_width = IsValidDimension(obstacle.width);
    if (!valid_length) {
      AppendInvalidDimensionIssue(obstacle, "LENGTH", "length",
                                  obstacle.length, world_model);
    }
    if (!valid_width) {
      AppendInvalidDimensionIssue(obstacle, "WIDTH", "width", obstacle.width,
                                  world_model);
    }
    if (!valid_length || !valid_width) {
      continue;
    }

    world_model->processed_prediction_obstacles.emplace_back(obstacle);
    if (IsStaticPredictionObstacle(obstacle, static_speed_threshold_mps,
                                   static_displacement_threshold_m)) {
      world_model->static_prediction_obstacles.emplace_back(obstacle);
    } else {
      world_model->dynamic_prediction_obstacles.emplace_back(obstacle);
    }
  }

  world_model->has_processed_prediction_obstacles =
      !world_model->processed_prediction_obstacles.empty();
  world_model->has_static_prediction_obstacles =
      !world_model->static_prediction_obstacles.empty();
  world_model->has_dynamic_prediction_obstacles =
      !world_model->dynamic_prediction_obstacles.empty();
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
