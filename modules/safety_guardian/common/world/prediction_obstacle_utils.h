/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_

#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// True when the obstacle is labeled static, or both current speed and predicted
// displacement stay within the given thresholds.
bool IsStaticPredictionObstacle(const WorldModelObstacle& obstacle,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m);

// UNKNOWN(0) / STATIONARY(1) use constant-velocity from (vx, vy); other
// maneuver types keep the prediction polyline.
bool UsePredictionTrajectoryByManeuver(uint32_t maneuver_type);

WorldModelObstacle::PredictionTrajectory BuildConstantVelocityTrajectory(
    const WorldModelObstacle& obstacle, double horizon_sec,
    uint32_t maneuver_type, double sample_dt_sec = 0.5);

// Rewrites prediction_trajectories in place per UsePredictionTrajectoryByManeuver.
void ApplyPredictionTrajectorySourcePolicy(WorldModelObstacle* obstacle,
                                           double horizon_sec);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
