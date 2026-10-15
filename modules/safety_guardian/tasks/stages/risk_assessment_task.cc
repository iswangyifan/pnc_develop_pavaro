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
    if (!evidence.upgraded_by_observer_emergency) {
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
  last_emergency_light_ = false;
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
    const bool emergency_light =
        frame->input_snapshot().chassis_snapshot.has_vehicle_body_info() &&
        frame->input_snapshot()
            .chassis_snapshot.vehicle_body_info()
            .emergency_light_signal();
    const std::size_t hold_before = observer_emergency_confirm_.hold().size();
    const std::size_t frames_before =
        observer_emergency_confirm_.frames_remaining();
    observer_emergency_confirm_.Apply(
        enabled, emergency_light, frame->timestamp_sec(), ledger,
        config.platoon_safety.observer_emergency_warning_hold_sec,
        config.platoon_safety.observer_emergency_upgrade_hold_frames);
    // Observer confirmation must respect per-risk WARNING-only switches.
    for (auto& evidence : *ledger->mutable_evidences()) {
      const bool warning_only =
          (evidence.type == RiskType::WRONG_WAY &&
           !config.classified_risk.wrong_way_vehicle.upgrade_enabled) ||
          (evidence.type == RiskType::EGO_ROAD_DEPARTURE &&
           !config.planning_monitor.road_departure_upgrade_enabled) ||
          (evidence.type == RiskType::EGO_SWAY &&
           !config.planning_monitor.sway_upgrade_enabled);
      if (warning_only) {
        evidence.severity = RiskSeverity::WARNING;
        evidence.upgraded_by_observer_emergency = false;
        evidence.suggested_action = SuggestedAction{};
      }
    }
    const std::size_t hold_after = observer_emergency_confirm_.hold().size();
    const std::size_t frames_after =
        observer_emergency_confirm_.frames_remaining();
    const bool rising = emergency_light && !last_emergency_light_;

    if (enabled && rising && frames_after > 0) {
      AINFO << "observer_em_confirm: rising upgrade hold=" << hold_before
            << " frames_left=" << frames_after
            << " upgraded=" << ObserverEmUpgradeHits(*ledger);
    } else if (enabled && rising && hold_before == 0) {
      AINFO << "observer_em_confirm: rising ignored hold=0";
    } else if (enabled && hold_after > hold_before) {
      AINFO << "observer_em_confirm: hold+ n=" << hold_after;
    } else if (enabled && frames_before > 0 && frames_after == 0) {
      AINFO << "observer_em_confirm: window done cleared_hold";
    }

    last_emergency_light_ = emergency_light;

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
