/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_trajectory_sanity_task.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <vector>

#include "common/frame/frame.h"
#include "common/input/hnp_status.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/types/trajectory_point.h"
#include "tasks/risk/lane_deviation_side.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr uint32_t kIptsPlatoonFollowMode = 2;

bool IsFinite(const WorldModelTrajectoryPoint& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.theta) && std::isfinite(point.kappa) &&
         std::isfinite(point.s) && std::isfinite(point.v) &&
         std::isfinite(point.a) && std::isfinite(point.relative_time);
}

bool HasFollowVehicleId(const std::string& follow_vehicle_id) {
  return !follow_vehicle_id.empty() && follow_vehicle_id != "-1";
}

std::vector<WorldModelTrajectoryPoint> LeadReferenceToPath(
    const WorldModelLaneLine& line) {
  std::vector<WorldModelTrajectoryPoint> path;
  path.reserve(line.points.size());
  double s = 0.0;
  for (std::size_t i = 0; i < line.points.size(); ++i) {
    const auto& pt = line.points[i];
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
      continue;
    }
    WorldModelTrajectoryPoint sample;
    sample.x = pt.x;
    sample.y = pt.y;
    if (!path.empty()) {
      s += std::hypot(pt.x - path.back().x, pt.y - path.back().y);
    }
    sample.s = s;
    if (path.size() >= 1) {
      sample.theta = std::atan2(pt.y - path.back().y, pt.x - path.back().x);
    }
    path.push_back(sample);
  }
  if (path.size() >= 2) {
    path.front().theta = path[1].theta;
  }
  return path;
}

// Local Frenet projection onto a polyline with cumulative s (vehicle frame).
bool ProjectXYToPath(double px, double py,
                     const std::vector<WorldModelTrajectoryPoint>& path,
                     double* s_out, double* l_out) {
  if (s_out == nullptr || l_out == nullptr || path.size() < 2) {
    return false;
  }
  double best_dist_sq = std::numeric_limits<double>::infinity();
  double best_s = 0.0;
  double best_l = 0.0;
  bool found = false;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto& a = path[i - 1];
    const auto& b = path[i];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len_sq = dx * dx + dy * dy;
    if (len_sq < 1.0e-12) {
      continue;
    }
    const double t =
        std::max(0.0, std::min(1.0, ((px - a.x) * dx + (py - a.y) * dy) / len_sq));
    const double qx = a.x + t * dx;
    const double qy = a.y + t * dy;
    const double ex = px - qx;
    const double ey = py - qy;
    const double dist_sq = ex * ex + ey * ey;
    if (dist_sq >= best_dist_sq) {
      continue;
    }
    const double inv_len = 1.0 / std::sqrt(len_sq);
    const double nx = -dy * inv_len;
    const double ny = dx * inv_len;
    best_dist_sq = dist_sq;
    best_s = a.s + t * (b.s - a.s);
    best_l = ex * nx + ey * ny;
    found = true;
  }
  if (!found) {
    return false;
  }
  *s_out = best_s;
  *l_out = best_l;
  return true;
}

}  // namespace

PlanningTrajectorySanityTask::PlanningTrajectorySanityTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PlanningTrajectorySanityTask";
}

bool PlanningTrajectorySanityTask::Init() { return true; }

void PlanningTrajectorySanityTask::Reset() {
  hnp_control_since_sec_ = -1.0;
  input_miss_streak_ = 0;
  lead_follow_streak_ = 0;
  deviation_suppress_until_sec_ = -1.0;
}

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
  if (frame != nullptr && invalid) {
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

  const auto& root_config = injector_->internal()->config();
  const auto& config = root_config.planning_trajectory_sanity;
  auto* primary_driver = frame->mutable_primary_driver_model();
  auto* summary = &primary_driver->planning.trajectory_summary;
  auto* alarm =
      &frame->mutable_safety_codriver_model()->alarms.trajectory_sanity_warn;
  auto* debug = frame->mutable_trajectory_sanity_debug();
  *summary = PlanningTrajectorySummary{};
  *debug = TrajectorySanityDebug{};
  alarm->active = false;
  debug->enabled = config.enabled;
  if (!config.enabled) {
    return true;
  }
  summary->checked = true;

  const double now = frame->timestamp_sec();
  const bool hnp_control = IsHnpControl(frame->input_snapshot());
  debug->input.channel.enabled = true;
  debug->input.hnp_control = hnp_control;
  debug->input.miss_required = config.input_missing_consecutive_frames;
  debug->input.has_message = primary_driver->planning_message_available;
  debug->input.has_behavior = primary_driver->HasPlanningBehavior();
  const bool planning_fresh =
      primary_driver->planning_input_received &&
      now - primary_driver->planning_last_receive_time_sec <=
          config.topic_timeout_sec;
  debug->input.planning_fresh = planning_fresh;

  // --- A: input ---
  if (!hnp_control) {
    hnp_control_since_sec_ = -1.0;
    input_miss_streak_ = 0;
    debug->input.grace_active = false;
    debug->input.grace_remain_sec = 0.0;
    debug->input.channel.evaluated = false;
    debug->input.channel.info = "skip_non_hnp_control";
  } else {
    if (hnp_control_since_sec_ < 0.0) {
      hnp_control_since_sec_ = now;
    }
    const double grace_sec = std::max(0.0, config.input_hnp_control_grace_sec);
    const double elapsed = now - hnp_control_since_sec_;
    const bool in_grace = elapsed < grace_sec;
    debug->input.grace_active = in_grace;
    debug->input.grace_remain_sec =
        in_grace ? std::max(0.0, grace_sec - elapsed) : 0.0;
    if (in_grace) {
      input_miss_streak_ = 0;
      debug->input.channel.evaluated = false;
      debug->input.channel.info = "skip_hnp_control_grace";
    } else {
      debug->input.channel.evaluated = true;
      const bool input_miss =
          !planning_fresh || !primary_driver->planning_message_available ||
          !primary_driver->HasPlanningBehavior();
      if (!input_miss) {
        input_miss_streak_ = 0;
      } else {
        ++input_miss_streak_;
        std::string code;
        std::string reason;
        std::string metric_name;
        double metric_value = 0.0;
        std::string metric_unit;
        if (!planning_fresh) {
          code = "PLANNING_INPUT_MISSING_OR_STALE";
          reason = "planning input is missing or stale";
          metric_name = "topic_age";
          metric_value =
              now - primary_driver->planning_last_receive_time_sec;
          metric_unit = "s";
        } else if (!primary_driver->planning_message_available) {
          code = "PLANNING_MESSAGE_UNAVAILABLE";
          reason = "planning message is not available";
        } else {
          code = "PLANNING_BEHAVIOR_UNAVAILABLE";
          reason = "planning behavior is not available";
        }
        debug->input.channel.code = code;
        debug->input.channel.reason = reason;
        if (input_miss_streak_ >= config.input_missing_consecutive_frames) {
          RecordIssue(code, reason, metric_name, metric_value, metric_unit,
                      true, frame, primary_driver, summary);
          debug->input.channel.triggered = true;
        } else {
          debug->input.channel.info = "miss_waiting_consecutive_frames";
        }
      }
    }
  }
  debug->input.miss_streak = input_miss_streak_;

  // --- B: geometry (HNP_CONTROL only, and only when planning behavior exists) ---
  debug->geometry.channel.enabled = true;
  if (!hnp_control) {
    debug->geometry.channel.evaluated = false;
    debug->geometry.channel.info = "skip_non_hnp_control";
  } else if (!primary_driver->HasPlanningBehavior()) {
    debug->geometry.channel.evaluated = false;
    debug->geometry.channel.info = "no_planning_behavior";
  } else {
    debug->geometry.channel.evaluated = true;
    const auto& planning = primary_driver->Planning();
    summary->point_count = planning.trajectory.size();
    debug->geometry.point_count = planning.trajectory.size();

    if (planning.trajectory.empty()) {
      RecordIssue("PLANNING_TRAJECTORY_EMPTY",
                  "planning trajectory point list is empty", "point_count", 0.0,
                  "count", true, frame, primary_driver, summary);
      debug->geometry.channel.triggered = true;
      debug->geometry.channel.code = "PLANNING_TRAJECTORY_EMPTY";
      debug->geometry.channel.reason = summary->reason;
    } else if (planning.trajectory.size() < config.min_trajectory_point_count) {
      RecordIssue("PLANNING_TRAJECTORY_TOO_FEW_POINTS",
                  "planning trajectory point count is too small", "point_count",
                  static_cast<double>(planning.trajectory.size()), "count",
                  true, frame, primary_driver, summary);
      debug->geometry.channel.triggered = true;
      debug->geometry.channel.code = "PLANNING_TRAJECTORY_TOO_FEW_POINTS";
      debug->geometry.channel.reason = summary->reason;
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
          debug->geometry.non_finite = true;
          debug->geometry.channel.triggered = true;
          debug->geometry.channel.code = "PLANNING_TRAJECTORY_NON_FINITE";
          continue;
        }

        summary->min_speed_mps = std::min(summary->min_speed_mps, point.v);
        summary->max_speed_mps = std::max(summary->max_speed_mps, point.v);
        summary->max_abs_accel_mps2 =
            std::max(summary->max_abs_accel_mps2, std::fabs(point.a));
        summary->max_abs_kappa =
            std::max(summary->max_abs_kappa, std::fabs(point.kappa));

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
                      "delta_time", delta_time, "s", true, frame,
                      primary_driver, summary);
          debug->geometry.time_not_monotonic = true;
          debug->geometry.channel.triggered = true;
          debug->geometry.channel.code =
              "PLANNING_TRAJECTORY_TIME_NOT_MONOTONIC";
        }
        if (delta_s < config.min_delta_s) {
          RecordIssue("PLANNING_TRAJECTORY_S_NOT_MONOTONIC",
                      "planning trajectory s is not monotonic", "delta_s",
                      delta_s, "m", true, frame, primary_driver, summary);
          debug->geometry.s_not_monotonic = true;
          debug->geometry.channel.triggered = true;
          debug->geometry.channel.code = "PLANNING_TRAJECTORY_S_NOT_MONOTONIC";
        }
      }
      debug->geometry.horizon_time_sec = summary->horizon_time_sec;
      debug->geometry.max_time_gap_sec = summary->max_time_gap_sec;
      debug->geometry.max_distance_gap_m = summary->max_distance_gap_m;
      debug->geometry.max_speed_mps = summary->max_speed_mps;
      debug->geometry.min_speed_mps = summary->min_speed_mps;
      debug->geometry.max_abs_accel_mps2 = summary->max_abs_accel_mps2;
      debug->geometry.max_abs_kappa = summary->max_abs_kappa;
      if (debug->geometry.channel.triggered) {
        debug->geometry.channel.reason = summary->reason;
      }
    }
  }

  // --- C: lead/follow consistency (platoon follow only) ---
  debug->lead_follow.channel.enabled = config.lead_follow_consistency_enabled;
  debug->lead_follow.l_thresh_m = config.lead_follow_max_lateral_offset_m;
  debug->lead_follow.required = config.lead_follow_consecutive_frames;
  if (!config.lead_follow_consistency_enabled) {
    lead_follow_streak_ = 0;
    debug->lead_follow.channel.evaluated = false;
    debug->lead_follow.channel.info = "disabled";
  } else {
    const bool use_platoon = primary_driver->HasPlatoonBehavior();
    const uint32_t ipts_mode =
        use_platoon ? primary_driver->Platoon().ipts_function_mode
                    : (primary_driver->HasPlanningBehavior()
                           ? primary_driver->Planning().ipts_function_mode
                           : frame->input_snapshot()
                                 .planning_snapshot.ipts_function_mode);
    const std::string& follow_id =
        use_platoon ? primary_driver->Platoon().follow_vehicle_id
                    : (primary_driver->HasPlanningBehavior()
                           ? primary_driver->Planning().follow_vehicle_id
                           : frame->input_snapshot()
                                 .planning_snapshot.follow_vehicle_id);
    const bool platoon_follow = ipts_mode == kIptsPlatoonFollowMode;
    const bool follow_id_ok = HasFollowVehicleId(follow_id);
    const bool has_lead_ref = frame->world_model().HasLeadReferenceLine();
    debug->lead_follow.platoon_follow_mode = platoon_follow;
    debug->lead_follow.follow_id_ok = follow_id_ok;
    debug->lead_follow.has_lead_ref = has_lead_ref;

    if (!platoon_follow || !follow_id_ok || !has_lead_ref ||
        !primary_driver->HasPlanningBehavior() ||
        primary_driver->Planning().trajectory.size() < 2) {
      lead_follow_streak_ = 0;
      debug->lead_follow.channel.evaluated = false;
      debug->lead_follow.channel.info = "gate_skip";
    } else {
      const auto& lane_deviation = root_config.lane_deviation;
      const char* lc_source = "none";
      const double ego_half_width_m =
          root_config.ego_geometry.ego_half_width_m;
      // C uses its own mask (default signal|lead). Do not reuse rear_fast's
      // mask=7 which includes path — path residual alone must not suppress C.
      const auto lc_side = lane_intent::ResolveDeviationSide(
          *frame, ego_half_width_m, lane_deviation.path_lateral_eps_m,
          lane_deviation.path_sample_s_min_m,
          lane_deviation.path_sample_s_max_m,
          config.lead_follow_deviation_source_mask, &lc_source);
      const bool raw_deviation =
          lc_side != lane_intent::LaneChangeSide::kNone;
      const double deviation_hold_sec =
          config.lead_follow_deviation_suppress_hold_sec;
      if (raw_deviation && deviation_hold_sec > 0.0) {
        // Refresh hold while cue is active; after release keep suppress until
        // the last refresh + hold_sec.
        deviation_suppress_until_sec_ = now + deviation_hold_sec;
      }
      const bool suppress_deviation_hold =
          deviation_suppress_until_sec_ >= 0.0 &&
          now < deviation_suppress_until_sec_;
      const bool suppress_deviation =
          raw_deviation || suppress_deviation_hold;
      const bool suppress_steer =
          injector_->internal()->HardSteeringSuppressed(now);
      debug->lead_follow.suppress_deviation_side = suppress_deviation;
      debug->lead_follow.deviation_source =
          lc_source != nullptr ? lc_source : "none";
      debug->lead_follow.suppress_safety_steering = suppress_steer;

      if (suppress_deviation || suppress_steer) {
        lead_follow_streak_ = 0;
        debug->lead_follow.channel.evaluated = true;
        if (suppress_steer) {
          debug->lead_follow.channel.info = "suppress_safety_steering";
        } else if (raw_deviation) {
          debug->lead_follow.channel.info = "suppress_deviation_side";
        } else {
          debug->lead_follow.channel.info = "suppress_deviation_side_hold";
        }
      } else {
        debug->lead_follow.channel.evaluated = true;
        const auto lead_path =
            LeadReferenceToPath(frame->world_model().QueryLeadReferenceLine());
        double max_abs_l = 0.0;
        bool any_sample = false;
        for (const auto& point : primary_driver->Planning().trajectory) {
          if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
              !std::isfinite(point.s) ||
              point.s < config.lead_follow_sample_s_min_m ||
              point.s > config.lead_follow_sample_s_max_m) {
            continue;
          }
          double s = 0.0;
          double l = 0.0;
          if (!ProjectXYToPath(point.x, point.y, lead_path, &s, &l)) {
            continue;
          }
          any_sample = true;
          max_abs_l = std::max(max_abs_l, std::fabs(l));
        }
        debug->lead_follow.max_abs_l_m = max_abs_l;
        if (!any_sample) {
          lead_follow_streak_ = 0;
          debug->lead_follow.channel.info = "no_sample_in_window";
        } else if (max_abs_l > config.lead_follow_max_lateral_offset_m) {
          ++lead_follow_streak_;
          if (lead_follow_streak_ >= config.lead_follow_consecutive_frames) {
            RecordIssue("PLANNING_LEAD_FOLLOW_TRAJECTORY_INCONSISTENT",
                        "follow planning trajectory inconsistent with lead "
                        "reference line",
                        "max_abs_l", max_abs_l, "m", true, frame, primary_driver,
                        summary);
            debug->lead_follow.channel.triggered = true;
            debug->lead_follow.channel.code =
                "PLANNING_LEAD_FOLLOW_TRAJECTORY_INCONSISTENT";
            debug->lead_follow.channel.reason = summary->reason;
          } else {
            debug->lead_follow.channel.info = "waiting_consecutive_frames";
          }
        } else {
          lead_follow_streak_ = 0;
        }
      }
    }
  }
  debug->lead_follow.streak = lead_follow_streak_;

  alarm->active = !summary->valid;
  debug->warn_active = alarm->active;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
