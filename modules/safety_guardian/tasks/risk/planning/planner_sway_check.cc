/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_sway_check.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include "common/ego/escape_predicted_trajectory.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kEps = 1.0e-6;

double Clamp01(double value) {
  if (value < 0.0) {
    return 0.0;
  }
  if (value > 1.0) {
    return 1.0;
  }
  return value;
}

std::size_t EffectiveCount(std::size_t configured, std::size_t fallback) {
  return configured == 0 ? fallback : configured;
}

bool PointLateralToPath(const std::vector<WorldModelTrajectoryPoint>& path,
                        double x, double y, double* lateral_m) {
  if (lateral_m == nullptr || path.empty()) {
    return false;
  }
  double best_dist_sq = std::numeric_limits<double>::infinity();
  const WorldModelTrajectoryPoint* matched = nullptr;
  for (const auto& candidate : path) {
    if (!geom::IsFinite(candidate.x) || !geom::IsFinite(candidate.y) ||
        !geom::IsFinite(candidate.theta)) {
      continue;
    }
    const double dist_sq =
        geom::SquaredDistance({x, y}, {candidate.x, candidate.y});
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      matched = &candidate;
    }
  }
  if (matched == nullptr) {
    return false;
  }
  const double dx = x - matched->x;
  const double dy = y - matched->y;
  const double lateral =
      std::cos(matched->theta) * dy - std::sin(matched->theta) * dx;
  if (!geom::IsFinite(lateral)) {
    return false;
  }
  *lateral_m = lateral;
  return true;
}

void AppendFired(std::string* fired, const char* name) {
  if (fired == nullptr || name == nullptr) {
    return;
  }
  if (!fired->empty()) {
    fired->append("|");
  }
  fired->append(name);
}

}  // namespace

void PlannerSwayCheck::ChannelOscillator::Clear() {
  samples_.clear();
  events_.clear();
  filtered_ = 0.0;
  has_filtered_ = false;
  last_left_exceed_time_sec_ = 0.0;
  last_right_exceed_time_sec_ = 0.0;
  state_ = 0;
}

void PlannerSwayCheck::ChannelOscillator::Update(
    double timestamp_sec, double raw_value, const SwayChannelConfig& channel,
    double pair_window_sec, double total_window_sec, double min_half_cycle_sec,
    PlannerSwayChannelDebug* out) {
  PlannerSwayChannelDebug local;
  if (out == nullptr) {
    out = &local;
  }
  out->active = true;
  out->raw = raw_value;

  if (!std::isfinite(raw_value)) {
    out->filtered = filtered_;
    out->events = events_.size();
    out->state = state_;
    return;
  }

  if (channel.filter_alpha > 0.0) {
    const double a = Clamp01(channel.filter_alpha);
    if (!has_filtered_) {
      filtered_ = raw_value;
      has_filtered_ = true;
    } else {
      filtered_ = a * raw_value + (1.0 - a) * filtered_;
    }
  } else {
    filtered_ = raw_value;
    has_filtered_ = true;
  }
  out->filtered = filtered_;

  samples_.push_back(Sample{timestamp_sec, filtered_});
  while (!samples_.empty() &&
         timestamp_sec - samples_.front().timestamp_sec > total_window_sec) {
    samples_.pop_front();
  }

  auto event_iter = events_.begin();
  while (event_iter != events_.end()) {
    if (timestamp_sec - event_iter->timestamp_sec > total_window_sec) {
      event_iter = events_.erase(event_iter);
    } else {
      ++event_iter;
    }
  }

  const double thresh = std::fabs(channel.thresh);
  const bool left_exceed = filtered_ > thresh;
  const bool right_exceed = filtered_ < -thresh;
  const double min_half = std::max(0.0, min_half_cycle_sec);

  if (left_exceed) {
    if (state_ == 2) {
      const double dt = timestamp_sec - last_right_exceed_time_sec_;
      if (dt + kEps < min_half) {
        // Premature opposite spike.
      } else if (dt <= pair_window_sec) {
        events_.push_back(Event{timestamp_sec});
        state_ = 1;
        last_left_exceed_time_sec_ = timestamp_sec;
        last_right_exceed_time_sec_ = 0.0;
      } else {
        state_ = 1;
        last_left_exceed_time_sec_ = timestamp_sec;
      }
    } else if (state_ != 1) {
      state_ = 1;
      last_left_exceed_time_sec_ = timestamp_sec;
    } else {
      last_left_exceed_time_sec_ = timestamp_sec;
    }
  } else if (right_exceed) {
    if (state_ == 1) {
      const double dt = timestamp_sec - last_left_exceed_time_sec_;
      if (dt + kEps < min_half) {
        // Premature opposite spike.
      } else if (dt <= pair_window_sec) {
        events_.push_back(Event{timestamp_sec});
        state_ = 2;
        last_right_exceed_time_sec_ = timestamp_sec;
        last_left_exceed_time_sec_ = 0.0;
      } else {
        state_ = 2;
        last_right_exceed_time_sec_ = timestamp_sec;
      }
    } else if (state_ != 2) {
      state_ = 2;
      last_right_exceed_time_sec_ = timestamp_sec;
    } else {
      last_right_exceed_time_sec_ = timestamp_sec;
    }
  } else if (std::fabs(filtered_) <= thresh) {
    if (timestamp_sec - last_left_exceed_time_sec_ > total_window_sec &&
        timestamp_sec - last_right_exceed_time_sec_ > total_window_sec) {
      state_ = 0;
      last_left_exceed_time_sec_ = 0.0;
      last_right_exceed_time_sec_ = 0.0;
    }
  }

  double min_v = filtered_;
  double max_v = filtered_;
  for (const auto& sample : samples_) {
    min_v = std::min(min_v, sample.value);
    max_v = std::max(max_v, sample.value);
  }
  const double peak_to_peak = max_v - min_v;
  out->peak_to_peak = peak_to_peak;
  out->events = events_.size();
  out->state = state_;

  const std::size_t warn_count = EffectiveCount(channel.warn_count, 3);
  std::size_t brake_count = EffectiveCount(channel.brake_count, 5);
  if (brake_count < warn_count) {
    brake_count = warn_count;
  }
  const bool ptp_warn = peak_to_peak + kEps >= channel.warn_ptp;
  const bool ptp_brake = peak_to_peak + kEps >= channel.brake_ptp;
  out->warn = events_.size() >= warn_count && ptp_warn;
  out->brake_gate =
      (events_.size() >= brake_count) || ptp_brake;
}

void PlannerSwayCheck::ClearCountingState() {
  heading_.Clear();
  lat_.Clear();
  corner_.Clear();
  yaw_.Clear();
  corner_dev_hold_frames_ = 0;
  yaw_abs_hold_frames_ = 0;
  corner_same_sign_ = 0;
  corner_same_sign_start_sec_ = 0.0;
  has_corner_same_sign_start_ = false;
  yaw_abs_history_.clear();
  curve_suppress_until_sec_ = 0.0;
  has_curve_suppress_until_ = false;
}

void PlannerSwayCheck::Reset() { ClearCountingState(); }

PlanningMonitorCheckResult PlannerSwayCheck::Check(
    double timestamp_sec, const EgoModel& ego_model,
    const PlanningMonitorConfig& config, const PlannerSwayContext& context,
    PlannerSwayDebug* debug) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_sway";
  result.metric_name = "sway_count";
  result.metric_unit = "count";
  result.metric = 0.0;

  PlannerSwayDebug local_debug;
  PlannerSwayDebug* dbg = debug != nullptr ? debug : &local_debug;
  *dbg = PlannerSwayDebug{};
  dbg->valid = true;

  if (!config.planner_sway_enabled) {
    return result;
  }

  const bool path_valid =
      context.planning_path != nullptr && !context.planning_path->empty();
  dbg->path_valid = path_valid;

  double l_m = 0.0;
  double psi_rad = 0.0;
  bool tracking_valid = false;
  if (path_valid) {
    tracking_valid =
        ComputePathTrackingError(ego_model, *context.planning_path, &l_m,
                                 &psi_rad);
  }
  dbg->tracking_valid = tracking_valid;
  if (tracking_valid) {
    dbg->l_m = l_m;
    dbg->psi_deg = psi_rad * kRadToDeg;
  }

  double d_fl = 0.0;
  double d_fr = 0.0;
  double corner_signed_excess = 0.0;
  double corner_dev = 0.0;
  double corner_excess = 0.0;
  bool corner_valid = false;
  const double half_w = std::max(0.0, context.ego_half_width_m);
  if (path_valid && ego_model.HasState()) {
    const auto& ego = ego_model.State();
    if (geom::IsFinite(ego.loc_x) && geom::IsFinite(ego.loc_y) &&
        geom::IsFinite(ego.loc_heading)) {
      const auto box = geom::BuildVehicleBoxFromReference(
          {ego.loc_x, ego.loc_y}, ego.loc_heading, context.ego_front_offset_m,
          context.ego_rear_offset_m, context.ego_half_width_m);
      if (box.size() >= 2 &&
          PointLateralToPath(*context.planning_path, box[0].x, box[0].y,
                             &d_fl) &&
          PointLateralToPath(*context.planning_path, box[1].x, box[1].y,
                             &d_fr)) {
        corner_valid = true;
        dbg->d_fl_m = d_fl;
        dbg->d_fr_m = d_fr;
        corner_dev = std::max(std::fabs(d_fl), std::fabs(d_fr));
        corner_excess = std::max(0.0, corner_dev - half_w);
        // Signed excess of the outer corner (on-path ≈ 0, not ±half_w).
        const double outer = std::fabs(d_fl) >= std::fabs(d_fr) ? d_fl : d_fr;
        const double outer_sign = outer >= 0.0 ? 1.0 : -1.0;
        corner_signed_excess = outer_sign * corner_excess;
        dbg->corner_dev_m = corner_dev;
        dbg->corner_excess_m = corner_excess;
        dbg->corner_signed_m = corner_signed_excess;
      }
    }
  }

  if (tracking_valid) {
    heading_.Update(timestamp_sec, dbg->psi_deg, config.sway_heading,
                    config.sway_pair_window_sec, config.sway_total_window_sec,
                    config.sway_min_half_cycle_sec, &dbg->heading);
    lat_.Update(timestamp_sec, dbg->l_m, config.sway_lat,
                config.sway_pair_window_sec, config.sway_total_window_sec,
                config.sway_min_half_cycle_sec, &dbg->lat);
  } else {
    heading_.Clear();
    lat_.Clear();
  }

  if (corner_valid) {
    corner_.Update(timestamp_sec, corner_signed_excess, config.sway_corner,
                   config.sway_pair_window_sec, config.sway_total_window_sec,
                   config.sway_min_half_cycle_sec, &dbg->corner);
    if (config.sway_corner_warn_dev_m > 0.0 &&
        corner_excess + kEps >= config.sway_corner_warn_dev_m) {
      ++corner_dev_hold_frames_;
    } else {
      corner_dev_hold_frames_ = 0;
    }
  } else {
    corner_.Clear();
    corner_dev_hold_frames_ = 0;
  }
  dbg->corner_dev_hold_frames = corner_dev_hold_frames_;
  const std::size_t corner_hold_need =
      std::max<std::size_t>(1, config.sway_corner_dev_hold_frames);
  dbg->corner_mag_warn =
      corner_valid && config.sway_corner_warn_dev_m > 0.0 &&
      corner_dev_hold_frames_ >= corner_hold_need;
  dbg->corner_mag_brake =
      corner_valid && config.sway_corner_brake_dev_m > 0.0 &&
      corner_excess + kEps >= config.sway_corner_brake_dev_m;

  if (ego_model.HasState() && ego_model.State().valid &&
      std::isfinite(ego_model.State().yaw_rate)) {
    dbg->yaw_rate_dps = ego_model.State().yaw_rate * kRadToDeg;
    yaw_.Update(timestamp_sec, dbg->yaw_rate_dps, config.sway_yaw,
                config.sway_pair_window_sec, config.sway_total_window_sec,
                config.sway_min_half_cycle_sec, &dbg->yaw);
    const double abs_yaw = std::fabs(dbg->yaw_rate_dps);
    if (config.sway_yaw_warn_abs_dps > 0.0 &&
        abs_yaw + kEps >= config.sway_yaw_warn_abs_dps) {
      ++yaw_abs_hold_frames_;
    } else {
      yaw_abs_hold_frames_ = 0;
    }
    yaw_abs_history_.push_back({timestamp_sec, abs_yaw});
  } else {
    yaw_.Clear();
    yaw_abs_hold_frames_ = 0;
  }
  // Prune yaw peak window (Type C).
  const double yaw_win = std::max(0.0, config.sway_single_swing_yaw_window_sec);
  while (!yaw_abs_history_.empty() &&
         timestamp_sec - yaw_abs_history_.front().timestamp_sec > yaw_win + kEps) {
    yaw_abs_history_.pop_front();
  }
  double yaw_peak = 0.0;
  for (const auto& sample : yaw_abs_history_) {
    yaw_peak = std::max(yaw_peak, sample.abs_yaw_dps);
  }
  dbg->yaw_peak_window_dps = yaw_peak;

  dbg->yaw_abs_hold_frames = yaw_abs_hold_frames_;
  const std::size_t yaw_hold_need =
      std::max<std::size_t>(1, config.sway_yaw_abs_hold_frames);
  dbg->yaw_mag_warn = config.sway_yaw_warn_abs_dps > 0.0 &&
                      yaw_abs_hold_frames_ >= yaw_hold_need;
  dbg->yaw_mag_brake =
      config.sway_yaw_brake_abs_dps > 0.0 &&
      std::fabs(dbg->yaw_rate_dps) + kEps >= config.sway_yaw_brake_abs_dps;

  // Type B same-sign duration of corner_signed (deadband 0.05 m).
  constexpr double kSameSignDeadband = 0.05;
  int sign = 0;
  if (corner_valid) {
    if (corner_signed_excess > kSameSignDeadband) {
      sign = 1;
    } else if (corner_signed_excess < -kSameSignDeadband) {
      sign = -1;
    }
  }
  if (sign == 0) {
    corner_same_sign_ = 0;
    has_corner_same_sign_start_ = false;
    corner_same_sign_start_sec_ = 0.0;
  } else if (sign != corner_same_sign_ || !has_corner_same_sign_start_) {
    corner_same_sign_ = sign;
    corner_same_sign_start_sec_ = timestamp_sec;
    has_corner_same_sign_start_ = true;
  }
  const double same_sign_sec =
      has_corner_same_sign_start_
          ? std::max(0.0, timestamp_sec - corner_same_sign_start_sec_)
          : 0.0;
  dbg->corner_same_sign_sec = same_sign_sec;
  const bool mag_same_sign_blocked =
      config.sway_mag_max_same_sign_sec > 0.0 &&
      same_sign_sec + kEps > config.sway_mag_max_same_sign_sec;
  dbg->mag_same_sign_blocked = mag_same_sign_blocked;

  dbg->path_kappa = context.path_kappa;
  dbg->path_kappa_valid = context.path_kappa_valid;
  const bool curve_gate_enabled = config.sway_type_b_curve_kappa_on > 0.0;
  const bool curve_instant =
      curve_gate_enabled && context.path_kappa_valid &&
      std::fabs(context.path_kappa) > config.sway_type_b_curve_kappa_on;
  if (curve_instant && config.sway_curve_suppress_hold_sec > 0.0) {
    curve_suppress_until_sec_ =
        timestamp_sec + config.sway_curve_suppress_hold_sec;
    has_curve_suppress_until_ = true;
  }
  const bool curve_hold_active =
      has_curve_suppress_until_ &&
      timestamp_sec + kEps < curve_suppress_until_sec_;
  if (!curve_hold_active && !curve_instant) {
    has_curve_suppress_until_ = false;
    curve_suppress_until_sec_ = 0.0;
  }
  const bool type_b_curve_blocked =
      curve_gate_enabled && (curve_instant || curve_hold_active);
  dbg->type_b_curve_blocked = type_b_curve_blocked;
  dbg->type_b_curve_hold_active = curve_hold_active && !curve_instant;

  // Type A (osc) OR Type B (joint mag) OR Type C (single-swing).
  // Intent gates B/C only; oscillators keep updating (no ClearCountingState).
  // HNP!=CONTROL gates Type A only; B/C keep running.
  const bool suppress_bc = context.lane_change_intent_active;
  const bool suppress_type_a = context.suppress_type_a;
  dbg->intent_suppress_bc = suppress_bc;
  dbg->type_a_suppressed = suppress_type_a;

  const bool warn_heading = dbg->heading.warn && !suppress_type_a;
  const bool warn_lat = dbg->lat.warn && !suppress_type_a;
  const bool warn_corner_osc = dbg->corner.warn && !suppress_type_a;
  const bool warn_yaw_osc = dbg->yaw.warn && !suppress_type_a;
  const bool warn_corner_mag = dbg->corner_mag_warn;
  const bool warn_yaw_mag = dbg->yaw_mag_warn;
  const bool warn_osc =
      warn_heading || warn_lat || warn_corner_osc || warn_yaw_osc;

  // Type B candidate (pre intent-gate; JSONL still shows mag flags).
  const bool warn_mag_both_raw = warn_corner_mag && warn_yaw_mag &&
                                 !mag_same_sign_blocked &&
                                 !type_b_curve_blocked;
  // Type C candidate (pre intent-gate → dbg->single_swing_warn).
  bool warn_single_swing_raw = false;
  if (config.sway_single_swing_enabled && corner_valid &&
      !type_b_curve_blocked) {
    const std::size_t min_events =
        std::max<std::size_t>(1, config.sway_single_swing_min_events);
    const bool events_ok = dbg->corner.events >= min_events;
    const bool amp_ok =
        (config.sway_single_swing_excess_m > 0.0 &&
         corner_excess + kEps >= config.sway_single_swing_excess_m) ||
        (config.sway_single_swing_ptp_m > 0.0 &&
         dbg->corner.peak_to_peak + kEps >= config.sway_single_swing_ptp_m);
    const bool yaw_ok =
        config.sway_single_swing_yaw_peak_dps > 0.0 &&
        yaw_peak + kEps >= config.sway_single_swing_yaw_peak_dps;
    warn_single_swing_raw = events_ok && amp_ok && yaw_ok;
  }
  dbg->single_swing_warn = warn_single_swing_raw;

  const bool warn_mag_both = warn_mag_both_raw && !suppress_bc;
  const bool warn_single_swing = warn_single_swing_raw && !suppress_bc;
  dbg->or_warn = warn_osc || warn_mag_both || warn_single_swing;

  const bool brake_heading = dbg->heading.brake_gate && !suppress_type_a;
  const bool brake_lat = dbg->lat.brake_gate && !suppress_type_a;
  const bool brake_corner_osc = dbg->corner.brake_gate && !suppress_type_a;
  const bool brake_yaw_osc = dbg->yaw.brake_gate && !suppress_type_a;
  const bool brake_corner_mag = dbg->corner_mag_brake && !suppress_bc;
  const bool brake_yaw_mag = dbg->yaw_mag_brake && !suppress_bc;
  const bool any_brake_gate = brake_heading || brake_lat || brake_corner_osc ||
                              brake_yaw_osc || brake_corner_mag ||
                              brake_yaw_mag;
  dbg->or_brake =
      config.sway_upgrade_enabled && dbg->or_warn && any_brake_gate;

  int fired_mask = 0;
  std::string fired;
  if (warn_heading) {
    fired_mask |= 1 << 0;
    AppendFired(&fired, "heading");
  }
  if (warn_lat) {
    fired_mask |= 1 << 1;
    AppendFired(&fired, "lat");
  }
  if (warn_corner_osc) {
    fired_mask |= 1 << 2;
    AppendFired(&fired, "corner_osc");
  }
  if (warn_yaw_osc) {
    fired_mask |= 1 << 3;
    AppendFired(&fired, "yaw_osc");
  }
  // Mag tags only when they contribute after intent gate (Type B or annotate).
  if ((warn_osc || warn_mag_both || warn_single_swing) && warn_corner_mag &&
      !suppress_bc) {
    fired_mask |= 1 << 4;
    AppendFired(&fired, "corner_mag");
  }
  if ((warn_osc || warn_mag_both || warn_single_swing) && warn_yaw_mag &&
      !suppress_bc) {
    fired_mask |= 1 << 5;
    AppendFired(&fired, "yaw_mag");
  }
  if (warn_single_swing) {
    fired_mask |= 1 << 6;
    AppendFired(&fired, "single_swing");
  }
  dbg->fired_mask = fired_mask;
  dbg->fired = fired;

  const std::size_t max_events =
      std::max(dbg->heading.events,
               std::max(dbg->lat.events,
                        std::max(dbg->corner.events, dbg->yaw.events)));
  result.metric = static_cast<double>(max_events);
  result.triggered = dbg->or_warn;
  result.brake_triggered = dbg->or_brake;
  if (result.triggered) {
    result.code = "PLANNER_SWAY";
    std::ostringstream stream;
    stream << "planning monitor sway: fired=" << fired
           << " l_m=" << dbg->l_m << " psi_deg=" << dbg->psi_deg
           << " yaw_dps=" << dbg->yaw_rate_dps
           << " corner_excess_m=" << dbg->corner_excess_m
           << " heading_n=" << dbg->heading.events
           << " lat_n=" << dbg->lat.events
           << " corner_n=" << dbg->corner.events
           << " yaw_n=" << dbg->yaw.events
           << " level=" << (result.brake_triggered ? 2 : 1);
    result.reason = stream.str();
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
