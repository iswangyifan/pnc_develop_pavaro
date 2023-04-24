/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common//trajectory_stitcher/trajectory_stitcher.h"

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

std::vector<pnc::TrajectoryPoint> TrajectoryStitcher::ComputeStitchingTrajectory (
    const pnc::TruckState& truck_state, const double current_timestamp,
    const double planning_cycle_time, const ADCTrajectory& prev_trajectory) {
  // for debug
  pnc::TrajectoryPoint pt;
  return {pt};
  // for debug
}

} // namespace planning
} // namespace deepway