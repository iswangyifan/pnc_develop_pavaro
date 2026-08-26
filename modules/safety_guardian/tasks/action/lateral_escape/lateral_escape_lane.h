/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_LANE_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_LANE_H_

#include <chrono>
#include <limits>
#include <string>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/debug/lateral_escape_debug.h"
#include "common/config/safety_guardian_config.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

struct LateralEscapeLaneConstraintCheck {
  bool has_lane_data = false;
  bool has_road_boundary = false;
  bool valid = true;
  double min_clearance_m = std::numeric_limits<double>::infinity();
  std::string blocked_reason;
};

LateralEscapeLaneConstraintCheck CheckLateralEscapeLaneConstraints(
    const WorldModel& world_model,
    const std::vector<geometry::Polygon2D>& shifted_swept_polygons,
    const LateralEscapeConfig& config,
    const std::chrono::steady_clock::time_point& deadline,
    LateralEscapeSideDebug* debug);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_LANE_H_
