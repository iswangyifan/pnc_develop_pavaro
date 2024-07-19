/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_UTIL_UTIL_H_
#define PLANNING_COMMON_UTIL_UTIL_H_

#include "common/frame/frame.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/planning_internal/planning_internal.h"

namespace deepway {
namespace planning {
namespace util {

int BuildStopDecision(
    const std::string& stop_wall_id, const double stop_line_s,
    const double stop_distance, Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info);
int BuildStopDecision(
    const Obstacle* obstacle, const double stop_line_s,
    const double stop_distance,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info);

double GetEgoStopDeceleration(const double front_edge_s,
                              const double stop_line_s);

bool CanStopBeforeStopLine(const double front_edge_s, const double stop_line_s,
                           const double init_v, const double init_a,
                           const double min_jerk, const double min_acc);

}  // namespace util
}  // namespace planning
}  // namespace deepway

#endif // PLANNING_COMMON_UTIL_UTIL_H_