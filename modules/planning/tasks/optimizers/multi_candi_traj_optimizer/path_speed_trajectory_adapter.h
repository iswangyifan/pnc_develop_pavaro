/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_PATH_SPEED_TRAJECTORY_ADAPTER_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_PATH_SPEED_TRAJECTORY_ADAPTER_H_

#include <memory>

#include "common/speed/speed_data.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "planning_task_config.pb.h"
#include "pnc_point.pb.h"
#include "truck_config.pb.h"

namespace deepway {
namespace planning {

// Converts the decoupled PathOptimizer + SpeedOptimizer output into one MCTO
// reference candidate. The adapter is intentionally side-effect free: it never
// writes back to ReferenceLineInfo, so post-optimization failures can safely
// fall back to the original path-speed trajectory.
class PathSpeedTrajectoryAdapter {
 public:
  PathSpeedTrajectoryAdapter() = default;
  ~PathSpeedTrajectoryAdapter() = default;

  void Init(const MultiCandiTrajOptimizerConfig& config,
            const pnc::TruckConfig& truck_config);

  bool BuildCandidate(
      const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
      const pnc::TrajectoryPoint& planning_start_point,
      CandidateTrajectory* const candidate) const;

 private:
  bool SampleSpeedPoint(const SpeedData& speed_data, double t,
                        pnc::SpeedPoint* const speed_point) const;

  bool IsValidState(const State& state) const;

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_PATH_SPEED_TRAJECTORY_ADAPTER_H_
