/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/search_space_task.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/permission/control_permission.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_ordering.h"
#include "tasks/action/lateral_free_l_space.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool IsPrimarySearchEvidence(const RiskEvidence& evidence) {
  if (RiskSeverityPriority(evidence.severity) <
      RiskSeverityPriority(RiskSeverity::IMMINENT)) {
    return false;
  }
  return IsPrimarySearchRiskType(evidence.type);
}

bool IsImminentOrCritical(RiskSeverity severity) {
  return RiskSeverityPriority(severity) >=
         RiskSeverityPriority(RiskSeverity::IMMINENT);
}

bool IsFrontLikeDemandType(RiskType type) {
  switch (type) {
    case RiskType::FRONT_VEHICLE:
    case RiskType::FRONT_VRU:
    case RiskType::WRONG_WAY:
    case RiskType::MULTIPLE_VRU:
    case RiskType::VRU_ABNORMAL:
    case RiskType::PLATOON_LEAD_FCW:
      return true;
    default:
      return false;
  }
}

bool IsSideDemandType(RiskType type) {
  return IsSideDodgeFirstType(type) || type == RiskType::POTENTIAL_CUT_IN;
}

struct MergedActionConstraints {
  bool hard_forbid_brake = false;
  bool soft_forbid_brake = false;
  bool forbid_in_lane_left = false;
  bool forbid_in_lane_right = false;
  bool forbid_neighbor_left = false;
  bool forbid_neighbor_right = false;
  bool front_demand = false;
  int prefer_direction = 0;
  double min_lateral_offset_m = 0.0;
  double target_deceleration_mps2 = 0.0;
};

void ApplyEvidenceVotes(MergedActionConstraints* merged,
                        const RiskEvidence& evidence) {
  if (merged == nullptr) {
    return;
  }
  const bool imminent = IsImminentOrCritical(evidence.severity);
  if (imminent && IsFrontLikeDemandType(evidence.type)) {
    merged->front_demand = true;
  }

  const auto& action = evidence.suggested_action;
  const bool forbid_left = ForbidsLeft(action.lateral_not_action);
  const bool forbid_right = ForbidsRight(action.lateral_not_action);
  const bool forbid_brake = ForbidsBrake(action.lon_not_action);

  if (evidence.type == RiskType::REAR_FAST_APPROACH) {
    merged->forbid_neighbor_left =
        merged->forbid_neighbor_left || forbid_left;
    merged->forbid_neighbor_right =
        merged->forbid_neighbor_right || forbid_right;
    if (forbid_brake) {
      if (imminent) {
        merged->hard_forbid_brake = true;
      } else {
        merged->soft_forbid_brake = true;
      }
    }
  } else {
    merged->forbid_in_lane_left = merged->forbid_in_lane_left || forbid_left;
    merged->forbid_in_lane_right =
        merged->forbid_in_lane_right || forbid_right;
    merged->forbid_neighbor_left =
        merged->forbid_neighbor_left || forbid_left;
    merged->forbid_neighbor_right =
        merged->forbid_neighbor_right || forbid_right;
    if (forbid_brake && imminent) {
      merged->hard_forbid_brake = true;
    }
  }

  if (imminent && action.min_lateral_offset_m.has_value()) {
    merged->min_lateral_offset_m = std::max(
        merged->min_lateral_offset_m,
        std::fabs(*action.min_lateral_offset_m));
  }
  if (imminent && action.target_deceleration_mps2.has_value() &&
      !forbid_brake) {
    merged->target_deceleration_mps2 = std::max(
        merged->target_deceleration_mps2,
        *action.target_deceleration_mps2);
  }
  if (imminent && IsSideDemandType(evidence.type)) {
    if (forbid_left && !forbid_right) {
      merged->prefer_direction = -1;
    } else if (forbid_right && !forbid_left) {
      merged->prefer_direction = 1;
    }
  }
}

struct PrimaryAndConstraints {
  const RiskEvidence* primary = nullptr;
  MergedActionConstraints constraints;
};

PrimaryAndConstraints SelectPrimaryAndConstraints(const RiskLedger& ledger) {
  PrimaryAndConstraints result;
  for (const auto& evidence : ledger.evidences()) {
    if (IsPrimarySearchEvidence(evidence) &&
        (result.primary == nullptr ||
         BetterRiskEvidence(evidence, *result.primary))) {
      result.primary = &evidence;
    }
    ApplyEvidenceVotes(&result.constraints, evidence);
  }
  return result;
}

double PositiveOr(double value, double fallback) {
  return std::isfinite(value) && value > 0.0 ? value : fallback;
}

enum class LateralDenyCode {
  NONE = 0,
  DISABLED,
  PERMISSION,
  NO_TRAJECTORY,
  LEDGER_FORBID,
};

const char* LateralDenyCodeName(LateralDenyCode code) {
  switch (code) {
    case LateralDenyCode::NONE:
      return "ok";
    case LateralDenyCode::DISABLED:
      return "disabled";
    case LateralDenyCode::PERMISSION:
      return "permission";
    case LateralDenyCode::NO_TRAJECTORY:
      return "no_trajectory";
    case LateralDenyCode::LEDGER_FORBID:
      return "ledger_forbid";
  }
  return "unknown";
}

LateralDenyCode EffectiveLateralDeny(bool enabled, bool permission_released,
                                     bool has_time_trajectory,
                                     bool ledger_forbid) {
  if (!enabled) {
    return LateralDenyCode::DISABLED;
  }
  if (!permission_released) {
    return LateralDenyCode::PERMISSION;
  }
  if (!has_time_trajectory) {
    return LateralDenyCode::NO_TRAJECTORY;
  }
  if (ledger_forbid) {
    return LateralDenyCode::LEDGER_FORBID;
  }
  return LateralDenyCode::NONE;
}

std::string CompatDenyCode(LateralDenyCode neighbor_deny,
                           LateralDenyCode in_lane_deny) {
  if (neighbor_deny != LateralDenyCode::NONE) {
    return LateralDenyCodeName(neighbor_deny);
  }
  return LateralDenyCodeName(in_lane_deny);
}

std::string BuildSearchReason(bool brake_permission_released,
                              bool lateral_permission_released,
                              LateralDenyCode in_lane_left,
                              LateralDenyCode in_lane_right,
                              LateralDenyCode neighbor_left,
                              LateralDenyCode neighbor_right,
                              const MergedActionConstraints& constraints,
                              const TrajectorySearchSpace& space) {
  std::string reason;
  if (!space.allow_brake && !space.allow_left && !space.allow_right) {
    reason = brake_permission_released
                 ? "evidence constraints closed all search axes"
                 : "control permission unavailable; warning only";
  } else if (space.allow_in_lane_left || space.allow_in_lane_right) {
    reason = "unified box opened in-lane dodge";
  } else if (space.allow_brake) {
    reason = space.allow_neighbor_left || space.allow_neighbor_right
                 ? "unified box opened brake and neighbor dodge"
                 : "unified box opened brake search";
  } else {
    reason = "unified box opened neighbor dodge";
  }
  if (!lateral_permission_released) {
    reason += "; lateral permission unavailable";
  }
  if (brake_permission_released && constraints.soft_forbid_brake &&
      constraints.front_demand && space.allow_brake) {
    reason += "; rear_soft_brake_ignored=Y";
  } else if (brake_permission_released && !space.allow_brake) {
    reason += "; brake suppressed by ledger";
  }
  reason += "; in_lane_L=";
  reason += LateralDenyCodeName(in_lane_left);
  reason += "; in_lane_R=";
  reason += LateralDenyCodeName(in_lane_right);
  reason += "; neighbor_L=";
  reason += LateralDenyCodeName(neighbor_left);
  reason += "; neighbor_R=";
  reason += LateralDenyCodeName(neighbor_right);
  reason += "; freespace=";
  reason += space.freespace_status;
  reason += "; prefer_dir=";
  reason += std::to_string(space.prefer_direction);
  return reason;
}

void ApplyShiftFloors(TrajectorySearchSpace* space, double min_offset_m,
                      double in_lane_cap_m) {
  if (space == nullptr || min_offset_m <= 0.0) {
    return;
  }
  const double step = PositiveOr(space->lateral_shift_step_m, 0.2);
  if (min_offset_m <= in_lane_cap_m + 1.0e-6) {
    space->in_lane_shift_min_m =
        std::max(space->in_lane_shift_min_m, min_offset_m);
    space->in_lane_shift_min_m =
        std::min(space->in_lane_shift_min_m, space->in_lane_shift_max_m);
    if (space->in_lane_shift_max_m + 1.0e-6 < step) {
      space->allow_in_lane_left = false;
      space->allow_in_lane_right = false;
    }
  } else {
    space->neighbor_shift_min_m =
        std::max(space->neighbor_shift_min_m, min_offset_m);
    space->neighbor_shift_min_m =
        std::min(space->neighbor_shift_min_m, space->neighbor_shift_max_m);
  }
}

void FillLateralFreeL(const Frame& frame,
                      const SafetyGuardianConfig& config,
                      TrajectorySearchSpace* space) {
  if (space == nullptr) {
    return;
  }
  double ego_front_x_m = 6.521;
  double ego_rear_offset_m = 1.454;
  if (config.ego_region_map.ego_front_offset_m > 0.0) {
    ego_front_x_m = config.ego_region_map.ego_front_offset_m;
  } else if (config.prediction_obstacle_collision.ego_front_offset_m > 0.0) {
    ego_front_x_m = config.prediction_obstacle_collision.ego_front_offset_m;
  }
  if (config.ego_region_map.ego_rear_offset_m > 0.0) {
    ego_rear_offset_m = config.ego_region_map.ego_rear_offset_m;
  } else if (config.prediction_obstacle_collision.ego_rear_offset_m > 0.0) {
    ego_rear_offset_m = config.prediction_obstacle_collision.ego_rear_offset_m;
  }
  const bool trailer_jointed =
      frame.ego_model().HasChassis() && frame.ego_model().Chassis().trailer_jointed;
  const double ego_rear_x_m = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, config.trailer_collision, ego_rear_offset_m);
  const double ego_half_width_m =
      PositiveOr(config.ego_region_map.ego_half_width_m, 1.3);
  const double lat_search_buffer_m =
      std::max(0.0, config.lateral_escape.lat_search_buffer_m);
  const double lat_search_min_width_m =
      std::max(0.0, config.lateral_escape.lat_search_min_width_m);
  space->lateral_free_l = BuildLateralFreeLSpace(
      frame.world_model(), frame.ego_model(), ego_front_x_m, ego_rear_x_m,
      ego_half_width_m, lat_search_buffer_m, lat_search_min_width_m);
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
  const auto selection = SelectPrimaryAndConstraints(
      frame->safety_codriver_model().risk_ledger);
  const auto* evidence = selection.primary;
  if (evidence == nullptr) {
    FillLateralFreeL(*frame, injector_->internal()->config(), search_space);
    return true;
  }

  const auto& config = injector_->internal()->config();
  const auto& limits = frame->ego_model().CapabilityLimits();
  const auto& constraints = selection.constraints;
  const auto& lane_cfg = config.lateral_escape;
  search_space->valid = true;
  search_space->primary_evidence_id = evidence->evidence_id;
  search_space->severity = evidence->severity;
  search_space->source = evidence->type;
  search_space->target_id = EvidenceTargetId(*evidence);
  search_space->prefer_direction = constraints.prefer_direction;
  search_space->required_clearance_m =
      PositiveOr(config.lateral_escape.required_clearance_m, 0.8);
  search_space->lateral_shift_step_m = 0.2;
  const double in_lane_cap =
      PositiveOr(config.lateral_escape.in_lane_max_offset_m, 0.5);
  search_space->in_lane_shift_max_m = in_lane_cap;
  search_space->in_lane_shift_min_m = std::min(
      search_space->in_lane_shift_min_m, search_space->in_lane_shift_max_m);
  search_space->neighbor_shift_max_m =
      std::max(0.0, config.lateral_escape.lateral_shift_m);
  search_space->lateral_shift_max_m = search_space->neighbor_shift_max_m;
  const double neighbor_floor = search_space->in_lane_shift_max_m > 0.0
      ? search_space->in_lane_shift_max_m + search_space->lateral_shift_step_m
      : search_space->lateral_shift_step_m;
  search_space->neighbor_shift_min_m = std::min(
      neighbor_floor, search_space->neighbor_shift_max_m);
  search_space->lateral_shift_min_m = search_space->in_lane_shift_min_m;
  search_space->deceleration_max_mps2 = limits.valid
      ? PositiveOr(limits.max_brake_deceleration_mps2, 5.0)
      : PositiveOr(config.ego_capability_limits.max_brake_deceleration_mps2,
                   5.0);
  const double config_small =
      std::max(0.0, -config.lateral_escape.decelerate_mps2);
  search_space->small_deceleration_mps2 = std::min(
      search_space->deceleration_max_mps2,
      config_small > 0.0 ? config_small : 2.0);
  if (constraints.target_deceleration_mps2 > 0.0) {
    search_space->deceleration_min_mps2 = std::max(
        search_space->deceleration_min_mps2,
        constraints.target_deceleration_mps2);
    search_space->deceleration_min_mps2 = std::min(
        search_space->deceleration_min_mps2, search_space->deceleration_max_mps2);
  }
  search_space->action_start_time_sec = frame->timestamp_sec();
  search_space->horizon_sec = PositiveOr(
      config.prediction_obstacle_collision.future_trajectory_horizon_sec,
      5.0);
  search_space->action_complete_time_sec =
      frame->timestamp_sec() + search_space->horizon_sec;

  const auto configured_level =
      frame->safety_codriver_model().control_permission.configured_level;
  const bool brake_permission_released =
      AllowsLongitudinalBrake(configured_level);
  const bool lateral_permission_released =
      AllowsLateralControl(configured_level);
  const bool has_time_trajectory = frame->ego_model().HasTimeTrajectory();

  const LateralDenyCode in_lane_left_deny = EffectiveLateralDeny(
      lane_cfg.enabled, lateral_permission_released, has_time_trajectory,
      constraints.forbid_in_lane_left);
  const LateralDenyCode in_lane_right_deny = EffectiveLateralDeny(
      lane_cfg.enabled, lateral_permission_released, has_time_trajectory,
      constraints.forbid_in_lane_right);
  const LateralDenyCode neighbor_left_deny = EffectiveLateralDeny(
      lane_cfg.enabled, lateral_permission_released, has_time_trajectory,
      constraints.forbid_neighbor_left);
  const LateralDenyCode neighbor_right_deny = EffectiveLateralDeny(
      lane_cfg.enabled, lateral_permission_released, has_time_trajectory,
      constraints.forbid_neighbor_right);

  const bool ledger_allow_brake =
      !constraints.hard_forbid_brake &&
      !(constraints.soft_forbid_brake && !constraints.front_demand);
  search_space->allow_brake = brake_permission_released && ledger_allow_brake;
  search_space->allow_small_brake =
      brake_permission_released && !constraints.hard_forbid_brake;
  search_space->allow_in_lane_left =
      in_lane_left_deny == LateralDenyCode::NONE;
  search_space->allow_in_lane_right =
      in_lane_right_deny == LateralDenyCode::NONE;
  search_space->allow_neighbor_left =
      neighbor_left_deny == LateralDenyCode::NONE;
  search_space->allow_neighbor_right =
      neighbor_right_deny == LateralDenyCode::NONE;
  ApplyShiftFloors(search_space, constraints.min_lateral_offset_m, in_lane_cap);
  search_space->allow_left =
      search_space->allow_in_lane_left || search_space->allow_neighbor_left;
  search_space->allow_right =
      search_space->allow_in_lane_right || search_space->allow_neighbor_right;
  search_space->in_lane_left_deny_code =
      LateralDenyCodeName(in_lane_left_deny);
  search_space->in_lane_right_deny_code =
      LateralDenyCodeName(in_lane_right_deny);
  search_space->neighbor_left_deny_code =
      LateralDenyCodeName(neighbor_left_deny);
  search_space->neighbor_right_deny_code =
      LateralDenyCodeName(neighbor_right_deny);
  search_space->left_deny_code =
      CompatDenyCode(neighbor_left_deny, in_lane_left_deny);
  search_space->right_deny_code =
      CompatDenyCode(neighbor_right_deny, in_lane_right_deny);
  search_space->freespace_status = "skipped";
  search_space->search_required = search_space->allow_brake ||
      search_space->allow_left || search_space->allow_right;
  search_space->warning_only =
      !search_space->search_required && !brake_permission_released;
  search_space->reason = BuildSearchReason(
      brake_permission_released, lateral_permission_released, in_lane_left_deny,
      in_lane_right_deny, neighbor_left_deny, neighbor_right_deny, constraints,
      *search_space);
  FillLateralFreeL(*frame, config, search_space);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
