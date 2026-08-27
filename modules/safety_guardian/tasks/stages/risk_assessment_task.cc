/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/stages/risk_assessment_task.h"

#include "tasks/risk/collision/collision_risk_task.h"
#include "tasks/risk/dynamics/dynamics_monitor_task.h"
#include "tasks/risk/planning/planning_risk_task.h"
#include "tasks/risk/platoon/platoon_safety_task.h"

namespace deepway {
namespace safety_guardian {

RiskAssessmentTask::RiskAssessmentTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "RiskAssessmentTask";
  pipeline_.AddStep(std::make_shared<PlanningRiskTask>(injector));
  pipeline_.AddStep(std::make_shared<DynamicsMonitorTask>(injector));
  pipeline_.AddStep(std::make_shared<CollisionRiskTask>(injector));
  pipeline_.AddStep(std::make_shared<PlatoonSafetyTask>(injector));
}

bool RiskAssessmentTask::Init() { return pipeline_.Init(); }

void RiskAssessmentTask::Reset() { pipeline_.Reset(); }

bool RiskAssessmentTask::Execute(Frame* frame, GuardianOutput* output) {
  return pipeline_.Run(name_, frame, output);
}

}  // namespace safety_guardian
}  // namespace deepway
