/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_H_

#include "tasks/task.h"

namespace deepway {
namespace planning {

class TrajectoryOptimizer : public Task {
 public:
  TrajectoryOptimizer(
      const pnc::TaskConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  void Init(const pnc::TaskConfig& config) override;
  
  void Reset() override;

  bool Process(Frame* const frame) override;

 private:
  TrajectoryOptimizerConfig task_config_;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_H_