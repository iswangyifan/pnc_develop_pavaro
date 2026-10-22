/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_GEOMETRY_PREDICTION_OBSTACLE_COLLISION_EVALUATOR_H_
#define SAFETY_GUARDIAN_COMMON_GEOMETRY_PREDICTION_OBSTACLE_COLLISION_EVALUATOR_H_

#include <limits>

#include "common/ego/ego_model.h"
#include "common/geometry/prediction_obstacle_path_collision.h"

namespace deepway {
namespace safety_guardian {

struct PredictionObstacleCollisionEvaluation {
  WorldModelObstacle::CollisionInfo info;
  bool is_static = false;
  // Static evidence intermediates.
  double body_clearance = std::numeric_limits<double>::infinity();
  double buffered_clearance = std::numeric_limits<double>::infinity();
  double longitudinal_clearance = 0.0;
  double collision_time_sec = 0.0;
  WorldModelTrajectoryPoint geometry_collision_point;
  CollisionContactDetail geometry_contact_detail;
  bool has_geometry_collision_point = false;
  // Dynamic evidence intermediate.
  PredictionObstacleFutureCollision future_result;
};

// Shared body collision check for perception obstacles and the designated lead.
// Uses identical buffers, rear/distance filters and predicted/yaw-rate passes.
PredictionObstacleCollisionEvaluation EvaluatePredictionObstacleCollision(
    const WorldModelObstacle& obstacle, const EgoModel& ego,
    const SafetyGuardianConfig& config,
    PredictionObstacleCollisionDebug* debug = nullptr);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_GEOMETRY_PREDICTION_OBSTACLE_COLLISION_EVALUATOR_H_
