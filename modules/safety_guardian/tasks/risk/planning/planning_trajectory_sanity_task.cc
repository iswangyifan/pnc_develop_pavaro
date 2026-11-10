/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_trajectory_sanity_task.h"

#include <algorithm>
#include <cmath>

#include "common/frame/frame.h"
#include "common/input/hnp_status.h"
#include "common/risk/risk_evidence_builder.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool IsFinite(const WorldModelTrajectoryPoint& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.theta) && std::isfinite(point.kappa) &&
         std::isfinite(point.s) && std::isfinite(point.v) &&
         std::isfinite(point.a) && std::isfinite(point.relative_time);
}

}  // namespace

PlanningTrajectorySanityTask::PlanningTrajectorySanityTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PlanningTrajectorySanityTask";
}

bool PlanningTrajectorySanityTask::Init() { return true; }

void PlanningTrajectorySanityTask::Reset() {}

void PlanningTrajectorySanityTask::RecordIssue(
    const std::string& code, const std::string& reason,
    const std::string& metric_name, double metric_value,
    const std::string& metric_unit, bool invalid, Frame* frame,
    PrimaryDriverModel* model, PlanningTrajectorySummary* summary) const {
  if (model == nullptr || summary == nullptr) {
    return;
  }
  if (invalid) {
    summary->valid = false;
  }
  if (summary->reason.empty()) {
    summary->reason = reason;
  }
  for (const auto& issue : model->issues) {
    if (issue.code == code) {
      return;
    }
  }
  ModelIssue issue;
  issue.code = code;
  issue.reason = reason;
  issue.metric_name = metric_name;
  issue.metric_value = metric_value;
  issue.metric_unit = metric_unit;
  model->issues.emplace_back(std::move(issue));
  if (frame != nullptr) {
    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        BuildEgoPlanningEvidence(RiskType::EGO_TRAJECTORY_SANITY, reason, "",
                                 metric_name, metric_value, metric_unit, 0.0));
  }
}

bool PlanningTrajectorySanityTask::Execute(Frame* frame,
                                           GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  const auto& config =
      injector_->internal()->config().planning_trajectory_sanity;
  auto* primary_driver = frame->mutable_primary_driver_model();
  auto* summary = &primary_driver->planning.trajectory_summary;
  auto* alarm =
      &frame->mutable_safety_codriver_model()->alarms.trajectory_sanity_warn;
  *summary = PlanningTrajectorySummary{};
  alarm->active = false;
  if (!config.enabled) {
    return true;
  }
  // Trajectory quality / estop evidence is only meaningful while HNP is
  // active (CONTROL / MRM). HNP_REJECT / READY / OFF keep stale or fallback
  // trajectories that must not raise EGO_TRAJECTORY_SANITY.
  if (!IsHnpStatusReady(frame->input_snapshot())) {
    return true;
  }
  summary->checked = true;

  const bool planning_fresh =
      primary_driver->planning_input_received &&
      frame->timestamp_sec() - primary_driver->planning_last_receive_time_sec <=
          config.topic_timeout_sec;
  if (!planning_fresh) {
    summary->valid = false;
    summary->reason = "planning input is missing or stale";
    RecordIssue("PLANNING_INPUT_MISSING_OR_STALE", summary->reason,
                "topic_age", frame->timestamp_sec() -
                    primary_driver->planning_last_receive_time_sec,
                "s", true, frame, primary_driver, summary);
    alarm->active = !summary->valid;
    return true;
  }

  if (!primary_driver->planning_message_available) {
    summary->valid = false;
    summary->reason = "planning message is not available";
    RecordIssue("PLANNING_MESSAGE_UNAVAILABLE", summary->reason, "", 0.0,
                "", true, frame, primary_driver, summary);
    alarm->active = !summary->valid;
    return true;
  }

  if (!primary_driver->HasPlanningBehavior()) {
    summary->valid = false;
    summary->reason = "planning behavior is not available";
    RecordIssue("PLANNING_BEHAVIOR_UNAVAILABLE", summary->reason, "", 0.0,
                "", true, frame, primary_driver, summary);
    alarm->active = !summary->valid;
    return true;
  }
  const auto& planning = primary_driver->Planning();

  summary->point_count = planning.trajectory.size();
  if (planning.estop) {
    RecordIssue("PLANNING_ESTOP_REPORTED", "planning reports estop", "", 0.0,
                "", false, frame, primary_driver, summary);
  }
  if (planning.collision_risk) {
    RecordIssue("PLANNING_COLLISION_RISK_REPORTED",
                "planning reports collision risk", "", 0.0, "", false,
                frame, primary_driver, summary);
  }

  if (planning.trajectory.empty()) {
    RecordIssue("PLANNING_TRAJECTORY_EMPTY",
                "planning trajectory point list is empty", "point_count", 0.0,
                "count", true, frame, primary_driver, summary);
  } else if (planning.trajectory.size() <
             config.min_trajectory_point_count) {
    RecordIssue("PLANNING_TRAJECTORY_TOO_FEW_POINTS",
                "planning trajectory point count is too small", "point_count",
                static_cast<double>(planning.trajectory.size()), "count", true,
                frame, primary_driver, summary);
  }

  if (!planning.trajectory.empty()) {
    const auto& first_point = planning.trajectory.front();
    const auto& last_point = planning.trajectory.back();
    summary->horizon_time_sec =
        last_point.relative_time - first_point.relative_time;
    summary->horizon_distance_m = last_point.s - first_point.s;
    summary->min_speed_mps = first_point.v;
    summary->max_speed_mps = first_point.v;

    for (std::size_t i = 0; i < planning.trajectory.size(); ++i) {
      const auto& point = planning.trajectory[i];
      if (!IsFinite(point)) {
        RecordIssue("PLANNING_TRAJECTORY_NON_FINITE",
                    "planning trajectory contains non-finite value",
                    "point_index", static_cast<double>(i), "index", true,
                    frame, primary_driver, summary);
        continue;
      }

      summary->min_speed_mps = std::min(summary->min_speed_mps, point.v);
      summary->max_speed_mps = std::max(summary->max_speed_mps, point.v);
      summary->max_abs_accel_mps2 =
          std::max(summary->max_abs_accel_mps2, std::fabs(point.a));
      summary->max_abs_kappa =
          std::max(summary->max_abs_kappa, std::fabs(point.kappa));

      if (point.v < config.min_speed_mps) {
        RecordIssue("PLANNING_TRAJECTORY_NEGATIVE_SPEED",
                    "planning trajectory contains negative speed", "speed",
                    point.v, "m/s", true, frame, primary_driver, summary);
      } else if (point.v > config.max_speed_mps) {
        RecordIssue("PLANNING_TRAJECTORY_SPEED_LIMIT",
                    "planning trajectory speed is too large", "speed", point.v,
                    "m/s", true, frame, primary_driver, summary);
      }

      if (std::fabs(point.a) > config.max_abs_accel_mps2) {
        RecordIssue("PLANNING_TRAJECTORY_ACCELERATION_LIMIT",
                    "planning trajectory acceleration is too large",
                    "abs_acceleration", std::fabs(point.a), "m/s2", true,
                    frame, primary_driver, summary);
      }
      if (std::fabs(point.kappa) > config.max_abs_kappa) {
        RecordIssue("PLANNING_TRAJECTORY_CURVATURE_LIMIT",
                    "planning trajectory curvature is too large",
                    "abs_curvature", std::fabs(point.kappa), "1/m", true,
                    frame, primary_driver, summary);
      }

      if (i == 0) {
        continue;
      }

      const auto& previous_point = planning.trajectory[i - 1];
      const double delta_time =
          point.relative_time - previous_point.relative_time;
      const double delta_s = point.s - previous_point.s;
      const double distance_gap =
          std::hypot(point.x - previous_point.x, point.y - previous_point.y);

      summary->max_time_gap_sec =
          std::max(summary->max_time_gap_sec, delta_time);
      summary->max_distance_gap_m =
          std::max(summary->max_distance_gap_m, distance_gap);

      if (delta_time < config.min_delta_time_sec) {
        RecordIssue("PLANNING_TRAJECTORY_TIME_NOT_MONOTONIC",
                    "planning trajectory relative_time is not monotonic",
                    "delta_time", delta_time, "s", true, frame, primary_driver,
                    summary);
      }
      if (delta_s < config.min_delta_s) {
        RecordIssue("PLANNING_TRAJECTORY_S_NOT_MONOTONIC",
                    "planning trajectory s is not monotonic", "delta_s",
                    delta_s, "m", true, frame, primary_driver, summary);
      }
      if (delta_time > config.max_time_gap_sec) {
        RecordIssue("PLANNING_TRAJECTORY_TIME_GAP",
                    "planning trajectory time gap is too large", "time_gap",
                    delta_time, "s", true, frame, primary_driver, summary);
      }
      if (distance_gap > config.max_distance_gap_m) {
        RecordIssue("PLANNING_TRAJECTORY_DISTANCE_GAP",
                    "planning trajectory distance gap is too large",
                    "distance_gap", distance_gap, "m", true, frame, primary_driver,
                    summary);
      }
    }

    if (summary->horizon_time_sec < config.min_trajectory_horizon_sec) {
      RecordIssue("PLANNING_TRAJECTORY_HORIZON_TOO_SHORT",
                  "planning trajectory horizon time is too short",
                  "horizon_time", summary->horizon_time_sec, "s", true,
                  frame, primary_driver, summary);
    }
  }

  alarm->active = !summary->valid;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
