/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/search_space_task.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/risk/risk_ordering.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool IsCollisionEvidence(const RiskEvidence& evidence) {
  return evidence.source == RiskSource::COLLISION ||
         evidence.source == RiskSource::OCC_COLLISION;
}

const RiskEvidence* SelectResponseEvidence(const RiskLedger& ledger) {
  const RiskEvidence* selected = nullptr;
  for (const auto& evidence : ledger.evidences()) {
    if (!IsCollisionEvidence(evidence)) {
      continue;
    }
    if (selected == nullptr || BetterRiskEvidence(evidence, *selected)) {
      selected = &evidence;
    }
  }
  return selected;
}

double PositiveOr(double value, double fallback) {
  return std::isfinite(value) && value > 0.0 ? value : fallback;
}

}  // namespace

SearchSpaceTask::SearchSpaceTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SearchSpaceTask";
}

bool SearchSpaceTask::Init() { return true; }

void SearchSpaceTask::Reset() {}

bool SearchSpaceTask::Execute(Frame* frame, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr || injector_ == nullptr) {
    return false;
  }
  auto* search_space = frame->mutable_safety_codriver_model()
                           ->action_workspace.mutable_search_space();
  *search_space = TrajectorySearchSpace{};
  const auto* evidence = SelectResponseEvidence(
      frame->safety_codriver_model().risk_ledger);
  if (evidence == nullptr) {
    return true;
  }

  const auto& config = injector_->internal()->config();
  const auto& limits = frame->ego_model().CapabilityLimits();
  search_space->valid = true;
  search_space->primary_evidence_id = evidence->evidence_id;
  search_space->severity = evidence->severity;
  search_space->source = evidence->source;
  search_space->target_id = evidence->target_id;
  search_space->required_clearance_m =
      PositiveOr(config.lateral_escape.required_clearance_m, 0.8);
  search_space->lateral_shift_max_m =
      std::max(0.0, config.lateral_escape.lateral_shift_m);
  search_space->deceleration_max_mps2 = limits.valid
      ? PositiveOr(limits.max_brake_deceleration_mps2, 5.0)
      : PositiveOr(config.ego_capability_limits.max_brake_deceleration_mps2,
                   5.0);
  search_space->action_start_time_sec = frame->timestamp_sec();
  search_space->horizon_sec = PositiveOr(
      config.prediction_obstacle_collision.future_trajectory_horizon_sec,
      5.0);
  search_space->action_complete_time_sec =
      frame->timestamp_sec() + search_space->horizon_sec;

  if (evidence->severity == RiskSeverity::WARNING) {
    search_space->warning_only = true;
    search_space->reason = "warning evidence does not start trajectory search";
    return true;
  }
  if (RiskSeverityPriority(evidence->severity) <
      RiskSeverityPriority(RiskSeverity::IMMINENT)) {
    return true;
  }

  search_space->search_required = true;
  search_space->allow_brake = true;
  const bool lateral_permission_released =
      static_cast<int>(frame->safety_codriver_model()
                           .control_permission.released_level) >=
      static_cast<int>(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  const bool lateral_scene_valid = config.lateral_escape.enabled &&
      lateral_permission_released &&
      frame->world_model().valid &&
      frame->ego_model().HasTimeTrajectory() &&
      !frame->world_model().QueryLaneLines().empty();
  search_space->allow_left = lateral_scene_valid;
  search_space->allow_right = lateral_scene_valid;
  search_space->reason = lateral_scene_valid
      ? "collision evidence opened brake and lateral search"
      : (lateral_permission_released
             ? "lateral scene incomplete; brake search only"
             : "lateral permission unavailable; brake search only");
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
