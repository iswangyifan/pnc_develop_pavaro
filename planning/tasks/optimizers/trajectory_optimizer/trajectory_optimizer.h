/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER__TRAJECTORY_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER__TRAJECTORY_OPTIMIZER_H_

#include <vector>

#include "tasks/task.h"
#include "pnc_point.pb.h"
#include "task_config.pb.h"
#include "truck_config.pb.h"
#include "tasks/optimizers/trajectory_optimizer/type.h"
#include "tasks/optimizers/trajectory_optimizer/corridor.h"
#include "tasks/optimizers/trajectory_optimizer/ilqr_solver.h"

namespace deepway {
namespace planning {

class TrajectoryOptimizer : public Task {
 public:
  TrajectoryOptimizer(
      const pnc::TaskConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  void Init(const pnc::TaskConfig& config) override;
  
  void Reset() override;

  bool Process(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
      Frame* const frame) override;

  bool Process(Frame* const frame) override;

 private:
  double CalculateDiscRadius();

  bool GetCoarseTrajectory(Frame* const frame);

  bool OptimizeDecoupleTraj(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
      Frame* const frame);
  

 private:
  double disc_radius_;
  pnc::TruckConfig truck_config_;
  TrajectoryOptimizerConfig task_config_;
  std::vector<pnc::TrajectoryPoint> coarse_trajectory_;
  Corridor corridor_;
  CorridorConstraints corridor_constraints_;
  LaneConstraints left_lane_constraints_;
  LaneConstraints right_lane_constraints_;
  IlqrSolver ilqr_;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER__TRAJECTORY_OPTIMIZER_H_