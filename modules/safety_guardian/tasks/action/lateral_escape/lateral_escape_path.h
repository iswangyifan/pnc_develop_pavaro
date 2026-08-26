/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_PATH_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_PATH_H_

#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/debug/lateral_escape_debug.h"
#include "common/config/safety_guardian_config.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

std::vector<LateralEscapePathPoint> BuildLateralEscapeAvoidancePath(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config);

std::vector<geometry::Polygon2D> BuildLateralEscapeShiftedSweptPolygons(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const LateralEscapeConfig& escape_config,
    const PredictionObstacleCollisionConfig& collision_config,
    int direction_sign,
    double lateral_shift_m);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_PATH_H_

