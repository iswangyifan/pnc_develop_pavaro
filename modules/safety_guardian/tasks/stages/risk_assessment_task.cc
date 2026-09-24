/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/stages/risk_assessment_task.h"

#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/collision_risk_task.h"
#include "tasks/risk/dynamics/dynamics_monitor_task.h"
#include "tasks/risk/planning/planning_risk_task.h"
#include "tasks/risk/platoon/platoon_safety_task.h"
#include "tasks/stages/stage_info_log.h"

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

void RiskAssessmentTask::Reset() {
  pipeline_.Reset();
  alarm_hold_.Reset();
}

bool RiskAssessmentTask::Execute(Frame* frame, GuardianOutput* output) {
  if (!pipeline_.Run(name_, frame, output)) {
    return false;
  }
  if (frame != nullptr && injector_ != nullptr) {
    auto* ledger =
        &frame->mutable_safety_codriver_model()->risk_ledger;
    for (auto& evidence : *ledger->mutable_evidences()) {
      FillSuggestedAction(&evidence);
    }
    alarm_hold_.Apply(
        &frame->mutable_safety_codriver_model()->alarms,
        frame->timestamp_sec(),
        injector_->internal()->config().risk.min_alarm_hold_sec);
    stage_info::LogRiskAssessmentSummary(frame->safety_codriver_model());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
