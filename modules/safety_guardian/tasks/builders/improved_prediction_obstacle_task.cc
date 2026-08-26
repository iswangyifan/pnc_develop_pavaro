/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/improved_prediction_obstacle_task.h"

#include "common/config/safety_guardian_config.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"

namespace deepway {
namespace safety_guardian {
namespace {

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

void ResplitStaticDynamic(WorldModel* world_model,
                          double static_speed_threshold_mps,
                          double static_displacement_threshold_m) {
  if (world_model == nullptr) {
    return;
  }
  world_model->static_prediction_obstacles.clear();
  world_model->dynamic_prediction_obstacles.clear();
  world_model->static_prediction_obstacles.reserve(
      world_model->processed_prediction_obstacles.size());
  world_model->dynamic_prediction_obstacles.reserve(
      world_model->processed_prediction_obstacles.size());

  for (const auto& obstacle : world_model->processed_prediction_obstacles) {
    if (IsStaticPredictionObstacle(obstacle, static_speed_threshold_mps,
                                   static_displacement_threshold_m)) {
      world_model->static_prediction_obstacles.push_back(obstacle);
    } else {
      world_model->dynamic_prediction_obstacles.push_back(obstacle);
    }
  }
  world_model->has_static_prediction_obstacles =
      !world_model->static_prediction_obstacles.empty();
  world_model->has_dynamic_prediction_obstacles =
      !world_model->dynamic_prediction_obstacles.empty();
}

}  // namespace

ImprovedPredictionObstacleTask::ImprovedPredictionObstacleTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "ImprovedPredictionObstacleTask";
}

bool ImprovedPredictionObstacleTask::Init() { return true; }

void ImprovedPredictionObstacleTask::Reset() { accel_filters_.clear(); }

bool ImprovedPredictionObstacleTask::Execute(Frame* frame,
                                             GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  auto* world_model = frame->mutable_world_model();
  if (!world_model->HasProcessedPredictionObstacles()) {
    accel_filters_.clear();
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  if (!frame->ego_model().HasState() || !ego.valid) {
    return true;
  }

  const SafetyGuardianConfig* config = nullptr;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = &injector_->internal()->config();
  }

  PredictionObstacleEnrichmentOptions options;
  double static_speed_threshold_mps = 0.2;
  double static_displacement_threshold_m = 0.5;
  if (config != nullptr) {
    options = MakeEnrichmentOptions(*config);
    static_speed_threshold_mps =
        config->prediction_obstacle_processing.static_speed_threshold_mps;
    static_displacement_threshold_m = config->prediction_obstacle_processing
                                          .static_prediction_displacement_threshold_m;
  }

  const auto planning_path =
      frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();
  const EgoRegionMap* region_map =
      world_model->HasEgoRegionMap() ? &world_model->QueryEgoRegionMap()
                                     : nullptr;
  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(ego.speed_mps);
  const double timestamp_sec = frame->timestamp_sec();
  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    EnrichPredictionObstacle(ego, ego_speed_mps, timestamp_sec, planning_path,
                             region_map, options, &accel_filters_[obstacle.id],
                             &obstacle);
  }
  PruneObstacleAccelFilters(world_model->processed_prediction_obstacles,
                            &accel_filters_);

  // Downstream FreeSpace / collision read static & dynamic lists. Rebuild them
  // from the enriched processed set so derived fields stay consistent.
  ResplitStaticDynamic(world_model, static_speed_threshold_mps,
                       static_displacement_threshold_m);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
