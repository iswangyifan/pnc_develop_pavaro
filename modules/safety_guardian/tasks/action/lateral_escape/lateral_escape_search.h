/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SEARCH_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SEARCH_H_

#include <chrono>
#include <vector>

#include "tasks/action/lateral_escape/lateral_escape_option.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "common/debug/lateral_escape_debug.h"
#include "common/ego/ego_capability_limits.h"
#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/primary_driver/primary_driver_model.h"

namespace deepway {
namespace safety_guardian {

LateralEscapeOption EvaluateLateralEscapeOptionWithDynamics(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_trajectory,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const PredictionObstacleCollisionConfig& collision_config,
    const EgoCapabilityLimits& capability_limits,
    const TrailerCollisionConfig& trailer_config,
    int direction_sign,
    double lateral_shift_m,
    const std::chrono::steady_clock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    const LateralEscapeQuinticStitch& prev_stitch = {},
    LateralEscapeQuinticStitch* selected_stitch = nullptr);

LateralEscapeOption EvaluateBestLateralEscapeOptionWithDynamics(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_trajectory,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const PredictionObstacleCollisionConfig& collision_config,
    const EgoCapabilityLimits& capability_limits,
    const TrailerCollisionConfig& trailer_config,
    int direction_sign,
    const std::chrono::steady_clock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    std::vector<LateralEscapeSideDebug>* candidates);

LateralEscapeOption EvaluateBestLateralEscapeOption(
    const WorldModel& world_model,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const PredictionObstacleCollisionConfig& collision_config,
    int direction_sign,
    const std::chrono::steady_clock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    std::vector<LateralEscapeSideDebug>* candidates);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SEARCH_H_
