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
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_ordering.h"
#include "common/world/world_model.h"
#include "tasks/action/lateral_escape/lateral_neighbor_suppress.h"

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
  INSUFFICIENT_ROOM,
  IN_LANE_OCCUPIED,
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
    case LateralDenyCode::INSUFFICIENT_ROOM:
      return "insufficient_room";
    case LateralDenyCode::IN_LANE_OCCUPIED:
      return "in_lane_occupied";
  }
  return "unknown";
}

const char* Yn(bool value) { return value ? "Y" : "N"; }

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

struct InLaneRoom {
  LateralDenyCode deny = LateralDenyCode::NONE;
  double max_shift_m = 0.0;
  double line_abs_y = 0.0;
};

InLaneRoom EvaluateInLaneRoom(const WorldModel& world_model, int side,
                              double ego_half_width_m, double in_lane_max_m,
                              double shift_step_m, double default_lane_width_m) {
  InLaneRoom room;
  const auto lines = LinesOnSide(world_model.QueryLaneLines(), side);
  if (lines.empty() || lines.front().line == nullptr) {
    room.line_abs_y = 0.5 * PositiveOr(default_lane_width_m, 3.75);
  } else {
    room.line_abs_y = std::fabs(lines.front().mean_y);
  }
  const double remaining =
      std::max(0.0, room.line_abs_y - std::max(0.0, ego_half_width_m));
  room.max_shift_m = std::min(remaining, PositiveOr(in_lane_max_m, 0.5));
  if (room.max_shift_m + 1.0e-6 < PositiveOr(shift_step_m, 0.2)) {
    room.deny = LateralDenyCode::INSUFFICIENT_ROOM;
    room.max_shift_m = 0.0;
  }
  return room;
}

bool InLaneOccupied(const Frame& frame, int side, double ego_half_width_m,
                    double line_abs_y, double max_s_m,
                    const std::string& exclude_id) {
  const auto& processed =
      frame.world_model().QueryProcessedPredictionObstacles();
  const double inner = std::max(0.0, ego_half_width_m);
  const double outer = std::max(inner, line_abs_y);
  for (const auto& obstacle : processed) {
    const std::string id_str = std::to_string(obstacle.id);
    if (!exclude_id.empty() && id_str == exclude_id) {
      continue;
    }
    if (!std::isfinite(obstacle.x) || !std::isfinite(obstacle.y)) {
      continue;
    }
    if (obstacle.x < -1.0 || obstacle.x > max_s_m) {
      continue;
    }
    const double half_width =
        std::isfinite(obstacle.width) && obstacle.width > 0.0
            ? 0.5 * obstacle.width
            : 0.0;
    const double min_y = obstacle.y - half_width;
    const double max_y = obstacle.y + half_width;
    if (side > 0 && max_y > inner && min_y < outer) {
      return true;
    }
    if (side < 0 && min_y < -inner && max_y > -outer) {
      return true;
    }
  }
  return false;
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

LateralDenyCode EffectiveNeighborDeny(bool enabled, bool permission_released,
                                      bool hold_open, LateralDenyCode raw_scene,
                                      bool ledger_forbid,
                                      bool neighbor_forbid) {
  if (!enabled) {
    return LateralDenyCode::DISABLED;
  }
  if (!permission_released) {
    return LateralDenyCode::PERMISSION;
  }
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

LateralDenyCode EffectiveInLaneDeny(bool enabled, bool permission_released,
                                    bool has_time_trajectory,
                                    LateralDenyCode room_deny,
                                    bool ledger_forbid, bool occupied) {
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
  if (occupied) {
    return LateralDenyCode::IN_LANE_OCCUPIED;
  }
  if (room_deny != LateralDenyCode::NONE) {
    return room_deny;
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
                              LateralDenyCode left_raw,
                              LateralDenyCode right_raw,
                              const MergedActionConstraints& constraints,
                              const TrajectorySearchSpace& space) {
  std::string reason;
  if (!space.allow_brake && !space.allow_left && !space.allow_right) {
    reason = brake_permission_released
                 ? "evidence constraints or scene closed all search axes"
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
  if (left_raw != neighbor_left) {
    reason += "; left_raw=";
    reason += LateralDenyCodeName(left_raw);
  }
  if (right_raw != neighbor_right) {
    reason += "; right_raw=";
    reason += LateralDenyCodeName(right_raw);
  }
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
  const auto& constraints = selection.constraints;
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
  search_space->neighbor_shift_max_m =
      std::max(0.0, config.lateral_escape.lateral_shift_m);
  search_space->lateral_shift_max_m = search_space->neighbor_shift_max_m;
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
  const double speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  const double ego_half_width_m =
      PositiveOr(config.ego_region_map.ego_half_width_m, 1.3);
  const double host_width_m = 2.0 * ego_half_width_m;
  const double free_l_m =
      std::max(search_space->required_clearance_m, host_width_m * 0.5);
  const auto& lane_cfg = config.lateral_escape;
  const double free_s_m = LaneCoverageEndM(speed_mps, lane_cfg);
  const bool has_time_trajectory = frame->ego_model().HasTimeTrajectory();
  const double default_lane_width_m =
      PositiveOr(config.ego_region_map.default_lane_width_m, 3.75);

  const InLaneRoom left_room = EvaluateInLaneRoom(
      frame->world_model(), 1, ego_half_width_m, in_lane_cap,
      search_space->lateral_shift_step_m, default_lane_width_m);
  const InLaneRoom right_room = EvaluateInLaneRoom(
      frame->world_model(), -1, ego_half_width_m, in_lane_cap,
      search_space->lateral_shift_step_m, default_lane_width_m);
  search_space->in_lane_shift_max_m =
      std::max(left_room.max_shift_m, right_room.max_shift_m);
  search_space->in_lane_shift_min_m = std::min(
      search_space->in_lane_shift_min_m,
      search_space->in_lane_shift_max_m);
  const double neighbor_floor = search_space->in_lane_shift_max_m > 0.0
      ? search_space->in_lane_shift_max_m + search_space->lateral_shift_step_m
      : search_space->lateral_shift_step_m;
  search_space->neighbor_shift_min_m = std::min(
      neighbor_floor, search_space->neighbor_shift_max_m);
  search_space->lateral_shift_min_m = search_space->in_lane_shift_min_m;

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

  std::string exclude_id = EvidenceTargetId(*evidence);
  if (exclude_id.empty()) {
    exclude_id = FindPrimaryNeighborExcludeTargetId(
        frame->safety_codriver_model().risk_ledger);
  }
  LateralNeighborSuppressResult neighbor;
  EvaluateLateralNeighborSuppress(
      *frame, lane_cfg.neighbor, ego_half_width_m, speed_mps, exclude_id,
      &neighbor);
  const bool left_in_lane_occupied = InLaneOccupied(
      *frame, 1, ego_half_width_m, left_room.line_abs_y, free_s_m, exclude_id);
  const bool right_in_lane_occupied = InLaneOccupied(
      *frame, -1, ego_half_width_m, right_room.line_abs_y, free_s_m,
      exclude_id);

  const LateralDenyCode in_lane_left_deny = EffectiveInLaneDeny(
      lane_cfg.enabled, lateral_permission_released, has_time_trajectory,
      left_room.deny, constraints.forbid_in_lane_left, left_in_lane_occupied);
  const LateralDenyCode in_lane_right_deny = EffectiveInLaneDeny(
      lane_cfg.enabled, lateral_permission_released, has_time_trajectory,
      right_room.deny, constraints.forbid_in_lane_right,
      right_in_lane_occupied);
  const LateralDenyCode neighbor_left_deny = EffectiveNeighborDeny(
      lane_cfg.enabled, lateral_permission_released, left_hold_.latched_open,
      left_raw, constraints.forbid_neighbor_left, neighbor.forbid_left);
  const LateralDenyCode neighbor_right_deny = EffectiveNeighborDeny(
      lane_cfg.enabled, lateral_permission_released, right_hold_.latched_open,
      right_raw, constraints.forbid_neighbor_right, neighbor.forbid_right);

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
  search_space->freespace_status =
      freespace_available ? "ok" : "unavailable";
  search_space->search_required = search_space->allow_brake ||
      search_space->allow_left || search_space->allow_right;
  search_space->warning_only =
      !search_space->search_required && !brake_permission_released;
  search_space->reason = BuildSearchReason(
      brake_permission_released, lateral_permission_released, in_lane_left_deny,
      in_lane_right_deny, neighbor_left_deny, neighbor_right_deny, left_raw,
      right_raw, constraints, *search_space);
  {
    std::ostringstream line;
    line << "search space: required=" << Yn(search_space->search_required)
         << " brake=" << Yn(search_space->allow_brake)
         << " small=" << Yn(search_space->allow_small_brake)
         << " in_lane=" << Yn(search_space->allow_in_lane_left) << "/"
         << search_space->in_lane_left_deny_code << "|"
         << Yn(search_space->allow_in_lane_right) << "/"
         << search_space->in_lane_right_deny_code
         << " neighbor=" << Yn(search_space->allow_neighbor_left) << "/"
         << search_space->neighbor_left_deny_code << "|"
         << Yn(search_space->allow_neighbor_right) << "/"
         << search_space->neighbor_right_deny_code
         << " freespace=" << search_space->freespace_status
         << " warning_only=" << Yn(search_space->warning_only)
         << " primary=" << evidence->evidence_id
         << " target=" << EvidenceTargetId(*evidence)
         << " left_hold=" << left_hold_.consecutive_ok << "/"
         << left_hold_.consecutive_deny
         << " right_hold=" << right_hold_.consecutive_ok << "/"
         << right_hold_.consecutive_deny
         << " neighbor_L=" << Yn(neighbor.forbid_left)
         << " neighbor_R=" << Yn(neighbor.forbid_right)
         << " reason=" << search_space->reason;
    ADEBUG << line.str();
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
