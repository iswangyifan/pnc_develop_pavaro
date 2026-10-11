/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_

#include <cstdint>

#include "common/world/world_model.h"
#include "common/config/safety_guardian_config.h"

namespace deepway {
namespace safety_guardian {

// Read an already selected trajectory. Interpolates pose; never reselects or
// performs a new velocity/acceleration prediction. Endpoints are clamped.
bool SampleSelectedPredictionTrajectory(
    const WorldModelObstacle::PredictionTrajectory& trajectory, double time_sec,
    WorldModelObstacle::TrajectoryPoint* point);

// PerceptionObstacle.fusion_state bitmask: 1=fuod, 2=radar, 4=lod, 8=occ,
// 16=v2v, 32=camera.
// Exact 8 (OCC only) and 10 (OCC|radar) are ingested as OCC polygons from
// prediction and skipped as prediction obstacles.
bool IsPredictionOccConsumedFusionState(int32_t fusion_state);

// PerceptionObstacle.message_source: 0=社会障碍物, 1=领航车(v2v)/感知保持,
// 2=领航车(both). Values 1 and 2 are dropped from processed prediction and
// from prediction->OCC polygon ingest.
bool IsLeadVehicleMessageSource(uint32_t message_source);

// True when the obstacle is labeled static, or both current speed and predicted
// displacement stay within the given thresholds.
bool IsStaticPredictionObstacle(const WorldModelObstacle& obstacle,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m);

// UNKNOWN(0) / STATIONARY(1) use constant native velocity from the current state;
// other maneuver types keep the prediction polyline.
bool UsePredictionTrajectoryByManeuver(uint32_t maneuver_type);

// Samples p(t)=p+native_v*t, with constant speed/direction and zero acceleration.
// A stationary native velocity keeps the current body heading.
WorldModelObstacle::PredictionTrajectory BuildKinematicTrajectory(
    const WorldModelObstacle& obstacle, double horizon_sec,
    uint32_t maneuver_type, double sample_dt_sec = 0.5);

// Rewrites prediction_trajectories in place per UsePredictionTrajectoryByManeuver.
void ApplyPredictionTrajectorySourcePolicy(WorldModelObstacle* obstacle,
                                           double horizon_sec);
// Shared by collision evaluation and debug/pause-time visualization.
std::vector<WorldModelObstacle::PredictionTrajectory> SelectCollisionTrajectories(
    const WorldModelObstacle& obstacle, const PredictionObstacleCollisionConfig& config,
    std::string* source, std::string* reason);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
