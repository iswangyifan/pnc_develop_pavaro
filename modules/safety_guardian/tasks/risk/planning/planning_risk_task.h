/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_RISK_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_RISK_TASK_H_

#include <memory>

#include "tasks/risk/planning/planning_monitor_task.h"
#include "tasks/risk/planning/planning_trajectory_sanity_task.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Owns planning-risk evaluation while keeping its checks independently testable.
class PlanningRiskTask : public Task {
 public:
  explicit PlanningRiskTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~PlanningRiskTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  PlanningTrajectorySanityTask trajectory_sanity_;
  PlanningMonitorTask behavior_monitor_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_RISK_TASK_H_
