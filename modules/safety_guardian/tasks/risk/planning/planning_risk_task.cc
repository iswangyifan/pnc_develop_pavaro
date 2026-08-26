/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_risk_task.h"

namespace deepway {
namespace safety_guardian {

PlanningRiskTask::PlanningRiskTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector),
      trajectory_sanity_(injector),
      behavior_monitor_(injector) {
  name_ = "PrimaryDriverModelDiagnosticsTask";
}

bool PlanningRiskTask::Init() {
  return trajectory_sanity_.Init() && behavior_monitor_.Init();
}

void PlanningRiskTask::Reset() {
  trajectory_sanity_.Reset();
  behavior_monitor_.Reset();
}

bool PlanningRiskTask::Execute(Frame* frame, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr) {
    return false;
  }
  return trajectory_sanity_.Execute(frame, output) &&
         behavior_monitor_.Execute(frame, output);
}

}  // namespace safety_guardian
}  // namespace deepway
