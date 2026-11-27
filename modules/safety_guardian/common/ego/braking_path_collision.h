/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_BRAKING_PATH_COLLISION_H_
#define SAFETY_GUARDIAN_COMMON_EGO_BRAKING_PATH_COLLISION_H_

#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/path_collision_target.h"

namespace deepway {
namespace safety_guardian {

class Frame;

struct BrakingPathCollisionResult {
  bool valid = false;
  bool has_collision = false;
  double deceleration_mps2 = 0.0;  // Positive command magnitude.
  double response_time_sec = 0.0;
  double horizon_sec = 0.0;
  std::string reason;
  EgoPredictedTrajectory trajectory;
  std::vector<PathCollisionTarget> targets;
};

// Retimes the primary (non-escape) path with the actual brake command and
// response delay. Checks through both stopping and the original risk horizon.
// Missing path/prediction coverage returns invalid, never "brake insufficient".
// Rear-origin targets and REAR/REAR_LEFT/REAR_RIGHT contacts do not authorize
// steering. Does not change risk evidence, collision_info or ego trajectory.
BrakingPathCollisionResult EvaluateBrakingPathCollision(
    const Frame& frame, const SafetyGuardianConfig& config,
    double deceleration_mps2);

// Checks rear contacts in the next 3 s along the longitudinal fallback,
// limited by the configured obstacle prediction horizon.
BrakingPathCollisionResult EvaluateBrakingRearCollision(
    const Frame& frame, const SafetyGuardianConfig& config,
    double deceleration_mps2);

// Strict forward-strong-brake admission. Full horizon (default 4s), fresh
// perception and complete predictions required for vehicles whose current body
// reaches behind the active rear bumper. Front targets do not participate.
// Unknown is never rear-safe. Does not use the rear ignore zone or yaw-rate
// collision relief. The legacy
// 3s side-squeeze rear check above is intentionally unchanged.
BrakingPathCollisionResult EvaluateStrongBrakingRearCollision(
    const Frame& frame, const SafetyGuardianConfig& config,
    double deceleration_mps2);

// Same delay, stopping horizon and prediction-coverage checks, applied to an
// explicit escape geometry. Unlike longitudinal admission, rear contacts also
// reject the candidate. Never treats missing coverage as a clear escape.
BrakingPathCollisionResult EvaluateBrakingEscapePathCollision(
    const Frame &frame, const SafetyGuardianConfig &config,
    double deceleration_mps2,
    const std::vector<WorldModelTrajectoryPoint> &escape_path);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_BRAKING_PATH_COLLISION_H_
