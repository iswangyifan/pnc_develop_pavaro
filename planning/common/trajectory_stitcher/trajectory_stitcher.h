/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_TRAJECTORY_STITCHER_TRAJECTORY_STITCHER_H_
#define PLANNING_COMMON_TRAJECTORY_STITCHER_TRAJECTORY_STITCHER_H_

#include <vector>

#include "pnc_point.pb.h"
#include "truck_state.pb.h"
#include "planning.pb.h"

namespace deepway {
namespace planning {

class TrajectoryStitcher {

 public:
  static std::vector<pnc::TrajectoryPoint> ComputeStitchingTrajectory (
    const pnc::TruckState& Truck_state, const double current_timestamp,
    const double planning_cycle_time, const ADCTrajectory& prev_trajectory);

 private:
  TrajectoryStitcher() = delete;
  TrajectoryStitcher(const TrajectoryStitcher&) = delete;
  TrajectoryStitcher &operator=(const TrajectoryStitcher&) = delete;
};

} // namespace planning
} // namesapce deepway

#endif // PLANNING_COMMON_TRAJECTORY_STITCHER_TRAJECTORY_STITCHER_H_