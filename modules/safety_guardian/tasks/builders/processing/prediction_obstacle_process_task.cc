/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/processing/prediction_obstacle_process_task.h"

#include <cmath>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kMinimumObstacleDimensionM = 1.0e-3;
constexpr double kDefaultStaticSpeedThresholdMps = 0.2;
constexpr double kDefaultStaticDisplacementThresholdM = 0.5;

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

PredictionObstacleEnrichmentOptions MakeEnrichmentOptions(
    const SafetyGuardianConfig& config) {
  PredictionObstacleEnrichmentOptions options;
  // Prefer region-map body geometry when present; fall back to collision shape.
  options.ego_front_offset_m = config.ego_region_map.ego_front_offset_m;
  options.ego_half_width_m = config.ego_region_map.ego_half_width_m;
  if (options.ego_front_offset_m <= 0.0) {
    options.ego_front_offset_m =
        config.prediction_obstacle_collision.ego_front_offset_m;
  }
  if (options.ego_half_width_m <= 0.0) {
    options.ego_half_width_m =
        config.prediction_obstacle_collision.ego_half_width_m;
  }
  return options;
}

void ClassifyProcessedObstacles(WorldModel* world_model,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m) {
  if (world_model == nullptr) {
    return;
  }
  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    obstacle.is_static = IsStaticPredictionObstacle(
        obstacle, static_speed_threshold_mps,
        static_displacement_threshold_m);
  }
}

}  // namespace

PredictionObstacleProcessTask::PredictionObstacleProcessTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PredictionObstacleProcessTask";
}

bool PredictionObstacleProcessTask::Init() { return true; }

void PredictionObstacleProcessTask::Reset() { accel_filters_.clear(); }

bool PredictionObstacleProcessTask::Execute(Frame* frame,
                                            GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.clear();
  world_model->has_processed_prediction_obstacles = false;
  if (!world_model->HasPredictionObstacles()) {
    accel_filters_.clear();
    return true;
  }

  double static_speed_threshold_mps = kDefaultStaticSpeedThresholdMps;
  double static_displacement_threshold_m = kDefaultStaticDisplacementThresholdM;
  PredictionObstacleEnrichmentOptions enrichment_options;
  const SafetyGuardianConfig* config = nullptr;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = &injector_->internal()->config();
    const auto& processing_config = config->prediction_obstacle_processing;
    static_speed_threshold_mps = processing_config.static_speed_threshold_mps;
    static_displacement_threshold_m =
        processing_config.static_prediction_displacement_threshold_m;
    enrichment_options = MakeEnrichmentOptions(*config);
  }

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
  }

  world_model->has_processed_prediction_obstacles =
      !world_model->processed_prediction_obstacles.empty();
  if (!world_model->has_processed_prediction_obstacles) {
    accel_filters_.clear();
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  if (frame->ego_model().HasState() && ego.valid) {
    const auto planning_path =
        frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();
    const EgoRegionMap* region_map =
        world_model->HasEgoRegionMap() ? &world_model->QueryEgoRegionMap()
                                       : nullptr;
    const double ego_speed_mps = frame->ego_model().SpeedMpsOr(ego.speed_mps);
    const double timestamp_sec = frame->timestamp_sec();
    for (auto& obstacle : world_model->processed_prediction_obstacles) {
      EnrichPredictionObstacle(ego, ego_speed_mps, timestamp_sec, planning_path,
                                 region_map, enrichment_options,
                                 &accel_filters_[obstacle.id], &obstacle);
    }
    PruneObstacleAccelFilters(world_model->processed_prediction_obstacles,
                              &accel_filters_);
  }

  ClassifyProcessedObstacles(world_model, static_speed_threshold_mps,
                             static_displacement_threshold_m);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
