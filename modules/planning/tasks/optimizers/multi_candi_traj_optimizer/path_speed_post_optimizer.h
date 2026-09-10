/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_PATH_SPEED_POST_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_PATH_SPEED_POST_OPTIMIZER_H_

#include <memory>
#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/path_speed_trajectory_adapter.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"
#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "truck_config.pb.h"

namespace deepway {
namespace planning {

// Single-candidate post optimizer for already planned path-speed trajectories.
// It never mutates ReferenceLineInfo directly; callers decide whether to accept
// optimized output or keep the original path-speed result.
class PathSpeedPostOptimizer {
 public:
  PathSpeedPostOptimizer() = default;
  ~PathSpeedPostOptimizer() = default;

  void Init(const std::shared_ptr<PlanningInternal>& internal,
            const MultiCandiTrajOptimizerConfig& config,
            const pnc::TruckConfig& truck_config);

  void Reset();

  bool Optimize(const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
                Frame* const frame,
                const pnc::TrajectoryPoint& planning_start_point,
                const State& init_state,
                std::vector<State>* const optimized_states,
                std::vector<Control>* const optimized_controls);

 private:
  bool ShouldRunPostOptimization(
      const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
      const pnc::TrajectoryPoint& planning_start_point);

  bool IsLateralShiftTriggered() const;

  bool IsEgoRecenteredToReferenceLine(
      const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
      const pnc::TrajectoryPoint& planning_start_point) const;

  void RecordDebug(const double start_time_sec, const bool active) const;

  std::shared_ptr<PlanningInternal> internal_;
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  PathSpeedTrajectoryAdapter adapter_;
  bool lane_shift_gate_active_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_PATH_SPEED_POST_OPTIMIZER_H_
