/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/stages/risk_assessment_task.h"

#include <sstream>
#include <string>

#include "common/logger.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_identity.h"
#include "tasks/risk/collision/collision_risk_task.h"
#include "tasks/risk/dynamics/dynamics_monitor_task.h"
#include "tasks/risk/planning/planning_risk_task.h"
#include "tasks/risk/platoon/platoon_safety_task.h"
#include "tasks/stages/stage_info_log.h"

namespace deepway {
namespace safety_guardian {
namespace {

std::string ObserverEmUpgradeHits(const RiskLedger& ledger) {
  std::ostringstream hits;
  std::size_t n = 0;
  for (const auto& evidence : ledger.evidences()) {
    if (!evidence.upgraded_by_manual_emergency_brake) {
      continue;
    }
    if (n++ > 0) {
      hits << ",";
    }
    hits << RiskTypeIdToken(evidence.type);
  }
  return n == 0 ? std::string("-") : hits.str();
}

}  // namespace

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
  observer_emergency_confirm_.Reset();
  last_observer_em_brake_ = false;
}

bool RiskAssessmentTask::Execute(Frame* frame, GuardianOutput* output) {
  if (!pipeline_.Run(name_, frame, output)) {
    return false;
  }
  if (frame != nullptr && injector_ != nullptr) {
    auto* ledger =
        &frame->mutable_safety_codriver_model()->risk_ledger;
    const auto& config = injector_->internal()->config();
    const bool enabled =
        config.platoon_safety.observer_emergency_confirm_enabled;
    const bool v2v_brake =
        frame->input_snapshot().chassis_snapshot.has_vehicle_body_info() &&
        frame->input_snapshot()
            .chassis_snapshot.vehicle_body_info()
            .emergency_light_signal();
    const std::size_t hold_before = observer_emergency_confirm_.hold().size();
    observer_emergency_confirm_.Apply(enabled, v2v_brake, ledger);
    const std::size_t hold_after = observer_emergency_confirm_.hold().size();
    const bool brake_on = enabled && v2v_brake;

    if (brake_on && !last_observer_em_brake_) {
      AINFO << "observer_em_confirm: upgrade brake=1 hold=" << hold_after
            << " upgraded=" << ObserverEmUpgradeHits(*ledger);
    } else if (brake_on && hold_after > hold_before) {
      AINFO << "observer_em_confirm: hold+ n=" << hold_after
            << " upgraded=" << ObserverEmUpgradeHits(*ledger);
    } else if (!brake_on && last_observer_em_brake_) {
      AINFO << "observer_em_confirm: clear brake=" << (v2v_brake ? 1 : 0)
            << " enabled=" << (enabled ? 1 : 0)
            << " cleared_hold=" << hold_before;
    }

    last_observer_em_brake_ = brake_on;

    for (auto& evidence : *ledger->mutable_evidences()) {
      FillSuggestedAction(&evidence);
    }
    alarm_hold_.Apply(
        &frame->mutable_safety_codriver_model()->alarms,
        frame->timestamp_sec(),
        config.risk.min_alarm_hold_sec);
    stage_info::LogRiskAssessmentSummary(frame->safety_codriver_model());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
