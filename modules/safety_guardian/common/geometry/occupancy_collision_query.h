/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_GEOMETRY_OCCUPANCY_COLLISION_QUERY_H_
#define SAFETY_GUARDIAN_COMMON_GEOMETRY_OCCUPANCY_COLLISION_QUERY_H_

#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/collision_query_engine.h"

namespace deepway {
namespace safety_guardian {

struct OccupancyPathCollisionClearance {
  bool valid = false;
  double body_clearance_m = std::numeric_limits<double>::infinity();
  double buffered_clearance_m = std::numeric_limits<double>::infinity();
  WorldModelTrajectoryPoint closest_point;
  CollisionContactDetail contact_detail;
  // Highest cull/query stage reached (coarse_aabb / coarse_window / precise).
  std::string decision_stage;
};

// Query collision against time samples (tractor + optional trailer).
OccupancyPathCollisionClearance QueryOccupancyPathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const std::vector<CollisionQueryObject>& objects,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config,
    bool trailer_jointed,
    double broad_phase_expansion_m);

// Static prediction obstacles: coarse time-window envelopes on samples, then
// per-sample polygon refine inside hit windows.
OccupancyPathCollisionClearance QueryStaticPredictionPathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const std::vector<CollisionQueryObject>& objects,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config,
    bool trailer_jointed,
    double horizon_sec,
    double broad_phase_expansion_m);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_GEOMETRY_OCCUPANCY_COLLISION_QUERY_H_
