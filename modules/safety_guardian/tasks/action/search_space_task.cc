/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/search_space_task.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/logger.h"
#include "common/permission/control_permission.h"
#include "common/risk/risk_ordering.h"
#include "tasks/action/lateral_escape/lateral_neighbor_suppress.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool IsPrimarySearchEvidence(const RiskEvidence& evidence) {
  if (evidence.hazard_class == RiskHazardClass::REAR_FAST_APPROACH) {
    return false;
  }
  if (RiskSeverityPriority(evidence.severity) <
      RiskSeverityPriority(RiskSeverity::IMMINENT)) {
    return false;
  }
  return evidence.source == RiskSource::COLLISION ||
         evidence.source == RiskSource::OCC_COLLISION ||
         evidence.source == RiskSource::PLATOON ||
         evidence.source == RiskSource::CLASSIFIED;
}

struct MergedActionConstraints {
  bool allow_brake = true;
  bool forbid_left = false;
  bool forbid_right = false;
};

bool HasActionConstraintVote(const RiskEvidence& evidence) {
  return !evidence.allow_brake || evidence.forbid_left || evidence.forbid_right;
}

void ApplyConstraintVote(MergedActionConstraints* merged,
                         const RiskEvidence& evidence) {
  if (merged == nullptr) {
    return;
  }
  merged->allow_brake = merged->allow_brake && evidence.allow_brake;
  merged->forbid_left = merged->forbid_left || evidence.forbid_left;
  merged->forbid_right = merged->forbid_right || evidence.forbid_right;
}

struct PrimaryAndConstraints {
  const RiskEvidence* primary = nullptr;
  MergedActionConstraints constraints;
};

// One pass: pick the search primary, and fold constraint votes. Votes are
// independent of the primary gate so WARNING / rear-fast-approach still
// close axes. Default no-op votes (allow brake, forbid neither side) skip.
PrimaryAndConstraints SelectPrimaryAndConstraints(const RiskLedger& ledger) {
  PrimaryAndConstraints result;
  for (const auto& evidence : ledger.evidences()) {
    if (IsPrimarySearchEvidence(evidence) &&
        (result.primary == nullptr ||
         BetterRiskEvidence(evidence, *result.primary))) {
      result.primary = &evidence;
    }
    if (HasActionConstraintVote(evidence)) {
      ApplyConstraintVote(&result.constraints, evidence);
    }
  }
  return result;
}

double PositiveOr(double value, double fallback) {
  return std::isfinite(value) && value > 0.0 ? value : fallback;
}

struct LaneLineView {
  const WorldModelLaneLine* line = nullptr;
  double mean_y = 0.0;
  double min_x = 0.0;
  double max_x = 0.0;
};

LaneLineView MakeLaneLineView(const WorldModelLaneLine& line) {
  LaneLineView view;
  view.line = &line;
  if (line.points.empty()) {
    return view;
  }
  double sum_y = 0.0;
  view.min_x = line.points.front().x;
  view.max_x = line.points.front().x;
  for (const auto& point : line.points) {
    sum_y += point.y;
    view.min_x = std::min(view.min_x, point.x);
    view.max_x = std::max(view.max_x, point.x);
  }
  view.mean_y = sum_y / static_cast<double>(line.points.size());
  return view;
}

bool IsRoadEdgeType(const std::string& type) {
  return type.find("ROAD_BOUNDARY") != std::string::npos ||
         type.find("CURB") != std::string::npos ||
         type.find("GUARDRAIL") != std::string::npos;
}

bool IsLaneCenterType(const std::string& type) {
  return type.find("LANE_CENTER") != std::string::npos;
}

// Ego sits on the inner face of the nearest marking: left-side lines are
// crossed from their right face, right-side lines from their left face.
bool IsDashedFromEgoSide(const std::string& type, int side) {
  if (type == "LANE_MARK_DASHED" || type == "LANE_MARK_DOUBLE_DASHED") {
    return true;
  }
  if (side > 0) {
    return type == "LANE_MARK_LEFT_SOLID_RIGHT_DASHED";
  }
  if (side < 0) {
    return type == "LANE_MARK_RIGHT_SOLID_LEFT_DASHED";
  }
  return false;
}

bool IsCrossableLaneType(const std::string& type, int side,
                         bool require_dashed) {
  if (require_dashed) {
    return IsDashedFromEgoSide(type, side);
  }
  return !IsRoadEdgeType(type);
}

double LaneCoverageEndM(double speed_mps, const LateralEscapeConfig& config) {
  const double min_m = PositiveOr(config.coverage_min_m, 10.0);
  const double decel = PositiveOr(config.coverage_decel_mps2, 2.0);
  const double v_min = PositiveOr(config.coverage_v_min_kph, 10.0) / 3.6;
  const double v_max = PositiveOr(config.coverage_v_max_kph, 90.0) / 3.6;
  if (speed_mps < v_min) {
    return min_m;
  }
  const double v = std::min(speed_mps, v_max);
  return std::max(min_m, v * v / (2.0 * decel));
}

double CoverageStartMaxM(const LateralEscapeConfig& config) {
  if (!std::isfinite(config.coverage_start_max_m)) {
    return 2.0;
  }
  return std::max(0.0, config.coverage_start_max_m);
}

bool LineCoversHorizon(const LaneLineView& line, double end_m,
                       double start_max_m) {
  return line.min_x <= start_max_m && line.max_x >= end_m;
}

std::vector<LaneLineView> LinesOnSide(
    const std::vector<WorldModelLaneLine>& lines, int side) {
  std::vector<LaneLineView> selected;
  for (const auto& line : lines) {
    if (IsLaneCenterType(line.type) || line.points.size() < 2) {
      continue;
    }
    LaneLineView view = MakeLaneLineView(line);
    if (side > 0 && view.mean_y <= 0.0) {
      continue;
    }
    if (side < 0 && view.mean_y >= 0.0) {
      continue;
    }
    selected.push_back(view);
  }
  std::sort(selected.begin(), selected.end(),
            [side](const LaneLineView& lhs, const LaneLineView& rhs) {
              return side > 0 ? lhs.mean_y < rhs.mean_y
                              : lhs.mean_y > rhs.mean_y;
            });
  return selected;
}

enum class LateralDenyCode {
  NONE = 0,
  DISABLED,
  PERMISSION,
  NO_TRAJECTORY,
  NO_LANE_LINE,
  ROAD_EDGE,
  NOT_DASHED,
  INSUFFICIENT_COVERAGE,
  NO_NEIGHBOR,
  FREESPACE_NARROW,
  LEDGER_FORBID,
  NEIGHBOR_OCCUPIED,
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
    case LateralDenyCode::NO_LANE_LINE:
      return "no_lane_line";
    case LateralDenyCode::ROAD_EDGE:
      return "road_edge";
    case LateralDenyCode::NOT_DASHED:
      return "not_dashed";
    case LateralDenyCode::INSUFFICIENT_COVERAGE:
      return "insufficient_coverage";
    case LateralDenyCode::NO_NEIGHBOR:
      return "no_neighbor";
    case LateralDenyCode::FREESPACE_NARROW:
      return "freespace_narrow";
    case LateralDenyCode::LEDGER_FORBID:
      return "ledger_forbid";
    case LateralDenyCode::NEIGHBOR_OCCUPIED:
      return "neighbor_occupied";
  }
  return "unknown";
}

const char* Yn(bool value) { return value ? "Y" : "N"; }

// Nearest marking must be crossable and covered; a neighbor lane (or road
// width >= neighbor_min_abs_l_m) must exist on that side.
LateralDenyCode EvaluateLaneDeny(const WorldModel& world_model, int side,
                                 double speed_mps,
                                 const LateralEscapeConfig& config) {
  const double neighbor_min_abs_l =
      PositiveOr(config.neighbor_min_abs_l_m, 3.0);
  const double end_m = LaneCoverageEndM(speed_mps, config);
  const double start_max_m = CoverageStartMaxM(config);
  const auto lines = LinesOnSide(world_model.QueryLaneLines(), side);
  if (lines.empty()) {
    return LateralDenyCode::NO_LANE_LINE;
  }
  const LaneLineView& nearest = lines.front();
  if (nearest.line == nullptr) {
    return LateralDenyCode::NO_LANE_LINE;
  }
  if (IsRoadEdgeType(nearest.line->type)) {
    return LateralDenyCode::ROAD_EDGE;
  }
  if (!IsCrossableLaneType(nearest.line->type, side,
                           config.require_dashed_marking)) {
    return LateralDenyCode::NOT_DASHED;
  }
  if (!LineCoversHorizon(nearest, end_m, start_max_m)) {
    return LateralDenyCode::INSUFFICIENT_COVERAGE;
  }
  bool has_neighbor = false;
  for (std::size_t i = 1; i < lines.size(); ++i) {
    if (std::fabs(lines[i].mean_y) >= neighbor_min_abs_l) {
      has_neighbor = true;
      break;
    }
  }
  if (!has_neighbor && world_model.HasFreespace()) {
    for (const auto& sample : world_model.freespace.samples) {
      if (!sample.valid || !sample.has_road_boundary) {
        continue;
      }
      if (sample.s < 0.0 || sample.s > end_m) {
        continue;
      }
      const double boundary =
          side > 0 ? sample.road_left_l : sample.road_right_l;
      if (std::fabs(boundary) >= neighbor_min_abs_l) {
        has_neighbor = true;
        break;
      }
    }
  }
  return has_neighbor ? LateralDenyCode::NONE : LateralDenyCode::NO_NEIGHBOR;
}

bool FreeSpaceHasUsableSamples(const FreeSpace& freespace, double max_s_m) {
  if (!freespace.valid || freespace.samples.empty()) {
    return false;
  }
  for (const auto& sample : freespace.samples) {
    if (sample.valid && sample.s >= 0.0 && sample.s <= max_s_m) {
      return true;
    }
  }
  return false;
}

bool FreeSpaceAllowsSide(const FreeSpace& freespace, int side,
                         double min_abs_l, double max_s_m) {
  if (!freespace.valid || freespace.samples.empty()) {
    return true;
  }
  bool saw_sample = false;
  for (const auto& sample : freespace.samples) {
    if (!sample.valid || sample.s < 0.0 || sample.s > max_s_m) {
      continue;
    }
    saw_sample = true;
    for (const auto& interval : sample.free_intervals) {
      if (side > 0 && interval.l_min <= 0.0 && interval.l_max >= min_abs_l) {
        return true;
      }
      if (side < 0 && interval.l_max >= 0.0 && interval.l_min <= -min_abs_l) {
        return true;
      }
    }
  }
  return !saw_sample;
}

LateralDenyCode RawSceneDeny(bool has_time_trajectory,
                             LateralDenyCode lane_deny,
                             LateralDenyCode freespace_deny) {
  if (!has_time_trajectory) {
    return LateralDenyCode::NO_TRAJECTORY;
  }
  if (lane_deny != LateralDenyCode::NONE) {
    return lane_deny;
  }
  if (freespace_deny != LateralDenyCode::NONE) {
    return freespace_deny;
  }
  return LateralDenyCode::NONE;
}

LateralDenyCode EffectiveSideDeny(bool enabled, bool permission_released,
                                  bool hold_open, LateralDenyCode raw_scene,
                                  bool ledger_forbid, bool neighbor_forbid) {
  if (!enabled) {
    return LateralDenyCode::DISABLED;
  }
  if (!permission_released) {
    return LateralDenyCode::PERMISSION;
  }
  // Neighbor OD/OCC and ledger forbids close immediately even while scene hold
  // is latched open (lane flicker must not reopen an occupied adjacent lane).
  if (neighbor_forbid) {
    return LateralDenyCode::NEIGHBOR_OCCUPIED;
  }
  if (ledger_forbid) {
    return LateralDenyCode::LEDGER_FORBID;
  }
  if (hold_open) {
    return LateralDenyCode::NONE;
  }
  if (raw_scene != LateralDenyCode::NONE) {
    return raw_scene;
  }
  return LateralDenyCode::NONE;
}

std::string BuildSearchReason(bool brake_permission_released,
                              bool lateral_permission_released,
                              LateralDenyCode left_deny,
                              LateralDenyCode right_deny,
                              LateralDenyCode left_raw,
                              LateralDenyCode right_raw,
                              const MergedActionConstraints& constraints,
                              bool allow_brake, bool allow_left,
                              bool allow_right,
                              const std::string& freespace_status) {
  std::string reason;
  if (!allow_brake && !allow_left && !allow_right) {
    reason = brake_permission_released
                 ? "evidence constraints or scene closed all search axes"
                 : "control permission unavailable; warning only";
  } else if (allow_left && allow_right) {
    reason = "primary evidence opened brake and lateral search";
  } else if (allow_left || allow_right) {
    reason = "primary evidence opened brake and one-side lateral search";
  } else if (!lateral_permission_released) {
    reason = "lateral permission unavailable; brake search only";
  } else {
    reason = "lateral blocked; brake search only";
  }
  if (brake_permission_released && !constraints.allow_brake) {
    reason += "; brake suppressed by ledger";
  }
  reason += "; left=";
  reason += LateralDenyCodeName(left_deny);
  reason += "; right=";
  reason += LateralDenyCodeName(right_deny);
  if (left_raw != left_deny) {
    reason += "; left_raw=";
    reason += LateralDenyCodeName(left_raw);
  }
  if (right_raw != right_deny) {
    reason += "; right_raw=";
    reason += LateralDenyCodeName(right_raw);
  }
  reason += "; freespace=";
  reason += freespace_status;
  return reason;
}

}  // namespace

SearchSpaceTask::SearchSpaceTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SearchSpaceTask";
}

bool SearchSpaceTask::Init() { return true; }

void SearchSpaceTask::ResetHolds() {
  left_hold_ = SideHold{};
  right_hold_ = SideHold{};
}

void SearchSpaceTask::UpdateHold(bool raw_ok, std::size_t open_frames,
                                 std::size_t close_frames, SideHold* hold) {
  if (hold == nullptr) {
    return;
  }
  const std::size_t open_n = std::max<std::size_t>(1, open_frames);
  const std::size_t close_n = std::max<std::size_t>(1, close_frames);
  if (raw_ok) {
    hold->consecutive_ok = std::min(hold->consecutive_ok + 1, open_n);
    hold->consecutive_deny = 0;
    if (hold->consecutive_ok >= open_n) {
      hold->latched_open = true;
    }
    return;
  }
  hold->consecutive_deny = std::min(hold->consecutive_deny + 1, close_n);
  hold->consecutive_ok = 0;
  if (hold->consecutive_deny >= close_n) {
    hold->latched_open = false;
  }
}

void SearchSpaceTask::Reset() { ResetHolds(); }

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
    ResetHolds();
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

  const auto& constraints = selection.constraints;
  const auto released_level =
      frame->safety_codriver_model().control_permission.released_level;
  const bool brake_permission_released =
      AllowsLongitudinalBrake(released_level);
  const bool lateral_permission_released =
      AllowsLateralControl(released_level);
  const double speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  const double host_width_m =
      2.0 * PositiveOr(config.ego_region_map.ego_half_width_m, 1.3);
  const double free_l_m =
      std::max(search_space->required_clearance_m, host_width_m * 0.5);
  const auto& lane_cfg = config.lateral_escape;
  const double free_s_m = LaneCoverageEndM(speed_mps, lane_cfg);
  const bool has_time_trajectory = frame->ego_model().HasTimeTrajectory();
  const LateralDenyCode left_lane_deny =
      EvaluateLaneDeny(frame->world_model(), 1, speed_mps, lane_cfg);
  const LateralDenyCode right_lane_deny =
      EvaluateLaneDeny(frame->world_model(), -1, speed_mps, lane_cfg);
  const bool freespace_available = FreeSpaceHasUsableSamples(
      frame->world_model().freespace, free_s_m);
  const LateralDenyCode left_free_deny =
      !freespace_available ||
              FreeSpaceAllowsSide(frame->world_model().freespace, 1, free_l_m,
                                  free_s_m)
          ? LateralDenyCode::NONE
          : LateralDenyCode::FREESPACE_NARROW;
  const LateralDenyCode right_free_deny =
      !freespace_available ||
              FreeSpaceAllowsSide(frame->world_model().freespace, -1, free_l_m,
                                  free_s_m)
          ? LateralDenyCode::NONE
          : LateralDenyCode::FREESPACE_NARROW;
  const LateralDenyCode left_raw = RawSceneDeny(
      has_time_trajectory, left_lane_deny, left_free_deny);
  const LateralDenyCode right_raw = RawSceneDeny(
      has_time_trajectory, right_lane_deny, right_free_deny);
  UpdateHold(left_raw == LateralDenyCode::NONE, lane_cfg.lateral_open_frames,
             lane_cfg.lateral_close_frames, &left_hold_);
  UpdateHold(right_raw == LateralDenyCode::NONE, lane_cfg.lateral_open_frames,
             lane_cfg.lateral_close_frames, &right_hold_);

  // eAES CheckNeighbor_* on processed OD/OCC (exclude primary escape target).
  std::string exclude_id = evidence->target_id;
  if (exclude_id.empty()) {
    exclude_id = FindPrimaryNeighborExcludeTargetId(
        frame->safety_codriver_model().risk_ledger);
  }
  LateralNeighborSuppressResult neighbor;
  EvaluateLateralNeighborSuppress(
      *frame, lane_cfg.neighbor,
      PositiveOr(config.ego_region_map.ego_half_width_m, 1.3), speed_mps,
      exclude_id, &neighbor);

  const LateralDenyCode left_deny = EffectiveSideDeny(
      lane_cfg.enabled, lateral_permission_released, left_hold_.latched_open,
      left_raw, constraints.forbid_left, neighbor.forbid_left);
  const LateralDenyCode right_deny = EffectiveSideDeny(
      lane_cfg.enabled, lateral_permission_released, right_hold_.latched_open,
      right_raw, constraints.forbid_right, neighbor.forbid_right);

  search_space->allow_brake =
      brake_permission_released && constraints.allow_brake;
  search_space->allow_left = left_deny == LateralDenyCode::NONE;
  search_space->allow_right = right_deny == LateralDenyCode::NONE;
  search_space->left_deny_code = LateralDenyCodeName(left_deny);
  search_space->right_deny_code = LateralDenyCodeName(right_deny);
  search_space->freespace_status =
      freespace_available ? "ok" : "unavailable";
  search_space->search_required = search_space->allow_brake ||
      search_space->allow_left || search_space->allow_right;
  search_space->warning_only =
      !search_space->search_required && !brake_permission_released;
  search_space->reason = BuildSearchReason(
      brake_permission_released, lateral_permission_released, left_deny,
      right_deny, left_raw, right_raw, constraints, search_space->allow_brake,
      search_space->allow_left, search_space->allow_right,
      search_space->freespace_status);
  {
    std::ostringstream line;
    line << "search space: required=" << Yn(search_space->search_required)
         << " brake=" << Yn(search_space->allow_brake)
         << " left=" << Yn(search_space->allow_left) << "/"
         << search_space->left_deny_code
         << " right=" << Yn(search_space->allow_right) << "/"
         << search_space->right_deny_code
         << " freespace=" << search_space->freespace_status
         << " warning_only=" << Yn(search_space->warning_only)
         << " primary=" << evidence->evidence_id
         << " target=" << evidence->target_id
         << " left_hold=" << left_hold_.consecutive_ok << "/"
         << left_hold_.consecutive_deny
         << " right_hold=" << right_hold_.consecutive_ok << "/"
         << right_hold_.consecutive_deny
         << " neighbor_L=" << Yn(neighbor.forbid_left)
         << " neighbor_R=" << Yn(neighbor.forbid_right)
         << " reason=" << search_space->reason;
    // Stage summary owns INFO; keep deny/hold detail at DEBUG.
    ADEBUG << line.str();
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
