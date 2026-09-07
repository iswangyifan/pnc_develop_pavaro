/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/search_space_task.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "common/permission/control_permission.h"
#include "common/risk/risk_ordering.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNeighborLaneMinAbsLM = 3.0;
constexpr double kLaneCoverageMinM = 10.0;
constexpr double kLaneCoverageDecelMps2 = 2.0;
constexpr double kLaneCoverageVMinMps = 10.0 / 3.6;
constexpr double kLaneCoverageVMaxMps = 90.0 / 3.6;

bool IsConstraintOnlyHazard(RiskHazardClass hazard) {
  return hazard == RiskHazardClass::REAR_FAST_APPROACH;
}

bool IsPrimarySearchEvidence(const RiskEvidence& evidence) {
  if (IsConstraintOnlyHazard(evidence.hazard_class)) {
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

double MeanPointY(const WorldModelLaneLine& line) {
  if (line.points.empty()) {
    return 0.0;
  }
  double sum = 0.0;
  for (const auto& point : line.points) {
    sum += point.y;
  }
  return sum / static_cast<double>(line.points.size());
}

double MinPointX(const WorldModelLaneLine& line) {
  double min_x = 0.0;
  bool have = false;
  for (const auto& point : line.points) {
    if (!have || point.x < min_x) {
      min_x = point.x;
      have = true;
    }
  }
  return have ? min_x : 0.0;
}

double MaxPointX(const WorldModelLaneLine& line) {
  double max_x = 0.0;
  bool have = false;
  for (const auto& point : line.points) {
    if (!have || point.x > max_x) {
      max_x = point.x;
      have = true;
    }
  }
  return have ? max_x : 0.0;
}

bool IsRoadEdgeType(const std::string& type) {
  return type.find("ROAD_BOUNDARY") != std::string::npos ||
         type.find("CURB") != std::string::npos ||
         type.find("GUARDRAIL") != std::string::npos;
}

bool IsLaneCenterType(const std::string& type) {
  return type.find("LANE_CENTER") != std::string::npos;
}

bool IsCrossableLaneType(const std::string& type) {
  return type == "LANE_MARK_DASHED";
}

double LaneCoverageEndM(double speed_mps) {
  if (speed_mps < kLaneCoverageVMinMps) {
    return kLaneCoverageMinM;
  }
  const double v = std::min(speed_mps, kLaneCoverageVMaxMps);
  return std::max(kLaneCoverageMinM,
                  v * v / (2.0 * kLaneCoverageDecelMps2));
}

bool LineCoversHorizon(const WorldModelLaneLine& line, double end_m) {
  return MinPointX(line) <= 0.0 && MaxPointX(line) >= end_m;
}

std::vector<const WorldModelLaneLine*> LinesOnSide(
    const std::vector<WorldModelLaneLine>& lines, int side) {
  std::vector<const WorldModelLaneLine*> selected;
  for (const auto& line : lines) {
    if (IsLaneCenterType(line.type) || line.points.size() < 2) {
      continue;
    }
    const double lateral = MeanPointY(line);
    if (side > 0 && lateral <= 0.0) {
      continue;
    }
    if (side < 0 && lateral >= 0.0) {
      continue;
    }
    selected.push_back(&line);
  }
  std::sort(selected.begin(), selected.end(),
            [side](const WorldModelLaneLine* lhs,
                   const WorldModelLaneLine* rhs) {
              return side > 0 ? MeanPointY(*lhs) < MeanPointY(*rhs)
                              : MeanPointY(*lhs) > MeanPointY(*rhs);
            });
  return selected;
}

// Mirrors EaesAlgorithm::LaneTypeEvaluator left_denied / right_denied:
// nearest marking must be crossable and covered; a neighbor lane (or road
// width >= 3 m) must exist on that side.
bool LaneTypeDeniesSide(const WorldModel& world_model, int side,
                        double speed_mps, double neighbor_min_abs_l) {
  const double end_m = LaneCoverageEndM(speed_mps);
  const auto lines = LinesOnSide(world_model.QueryLaneLines(), side);
  if (lines.empty()) {
    return true;
  }
  const WorldModelLaneLine* nearest = lines.front();
  if (IsRoadEdgeType(nearest->type) || !IsCrossableLaneType(nearest->type) ||
      !LineCoversHorizon(*nearest, end_m)) {
    return true;
  }
  bool has_neighbor = false;
  for (std::size_t i = 1; i < lines.size(); ++i) {
    if (std::fabs(MeanPointY(*lines[i])) >= neighbor_min_abs_l) {
      has_neighbor = true;
      break;
    }
  }
  if (!has_neighbor && world_model.HasFreespace()) {
    for (const auto& sample : world_model.freespace.samples) {
      if (!sample.valid || !sample.has_road_boundary) {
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
  return !has_neighbor;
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

std::string BuildSearchReason(bool lateral_permission_released,
                              bool left_scene_ok, bool right_scene_ok,
                              const MergedActionConstraints& constraints,
                              bool allow_brake, bool allow_left,
                              bool allow_right) {
  if (!allow_brake && !allow_left && !allow_right) {
    return "evidence constraints or scene closed all search axes";
  }
  std::string reason;
  if (left_scene_ok && right_scene_ok) {
    reason = "primary evidence opened brake and lateral search";
  } else if (left_scene_ok || right_scene_ok) {
    reason = "primary evidence opened brake and one-side lateral search";
  } else if (lateral_permission_released) {
    reason = "lane or freespace blocks lateral; brake search only";
  } else {
    reason = "lateral permission unavailable; brake search only";
  }
  if (!constraints.allow_brake) {
    reason += "; brake suppressed by ledger";
  }
  if (constraints.forbid_left) {
    reason += "; left escape forbidden by ledger";
  }
  if (constraints.forbid_right) {
    reason += "; right escape forbidden by ledger";
  }
  return reason;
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
  const bool lateral_permission_released = AllowsLateralControl(
      frame->safety_codriver_model().control_permission.released_level);
  const double speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  const double host_width_m =
      2.0 * PositiveOr(config.ego_region_map.ego_half_width_m, 1.3);
  const double free_l_m =
      std::max(search_space->required_clearance_m, host_width_m * 0.5);
  const double free_s_m = LaneCoverageEndM(speed_mps);
  const bool left_lane_ok =
      !LaneTypeDeniesSide(frame->world_model(), 1, speed_mps,
                          kNeighborLaneMinAbsLM);
  const bool right_lane_ok =
      !LaneTypeDeniesSide(frame->world_model(), -1, speed_mps,
                          kNeighborLaneMinAbsLM);
  const bool left_free_ok = FreeSpaceAllowsSide(
      frame->world_model().freespace, 1, free_l_m, free_s_m);
  const bool right_free_ok = FreeSpaceAllowsSide(
      frame->world_model().freespace, -1, free_l_m, free_s_m);
  const bool left_scene_ok = config.lateral_escape.enabled &&
      lateral_permission_released &&
      frame->ego_model().HasTimeTrajectory() && left_lane_ok && left_free_ok;
  const bool right_scene_ok = config.lateral_escape.enabled &&
      lateral_permission_released &&
      frame->ego_model().HasTimeTrajectory() && right_lane_ok &&
      right_free_ok;

  search_space->allow_brake = constraints.allow_brake;
  search_space->allow_left = left_scene_ok && !constraints.forbid_left;
  search_space->allow_right = right_scene_ok && !constraints.forbid_right;
  search_space->search_required = search_space->allow_brake ||
      search_space->allow_left || search_space->allow_right;
  search_space->reason = BuildSearchReason(
      lateral_permission_released, left_scene_ok, right_scene_ok, constraints,
      search_space->allow_brake, search_space->allow_left,
      search_space->allow_right);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
