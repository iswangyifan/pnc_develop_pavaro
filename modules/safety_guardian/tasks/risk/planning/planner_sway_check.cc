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
constexpr double kSameSignDeadband = 0.05;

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

// Hold counter: active → ++frames, else reset to 0.
void BumpHold(bool active, std::size_t* frames) {
  if (frames == nullptr) {
    return;
  }
  if (active) {
    ++(*frames);
  } else {
    *frames = 0;
  }
}

// Type C candidate (curve gate applied here; intent applied by caller).
bool SingleSwingWarn(const PlanningMonitorConfig& config, bool corner_valid,
                     bool curve_blocked, double corner_excess,
                     std::size_t corner_events, double yaw_peak_dps) {
  if (!config.sway_single_swing_enabled || !corner_valid || curve_blocked) {
    return false;
  }
  if (config.sway_single_swing_excess_m <= 0.0 ||
      config.sway_single_swing_yaw_peak_dps <= 0.0) {
    return false;
  }
  const std::size_t min_events =
      std::max<std::size_t>(1, config.sway_single_swing_min_events);
  return corner_events >= min_events &&
         corner_excess + kEps >= config.sway_single_swing_excess_m &&
         yaw_peak_dps + kEps >= config.sway_single_swing_yaw_peak_dps;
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

void PlannerSwayCheck::ChannelOscillator::HandleSideExceed(
    int side, double timestamp_sec, double pair_window_sec,
    double min_half_cycle_sec) {
  // side 1 = left, 2 = right; opposite is the other.
  const int opposite = (side == 1) ? 2 : 1;
  double& this_time =
      (side == 1) ? last_left_exceed_time_sec_ : last_right_exceed_time_sec_;
  double& opp_time =
      (side == 1) ? last_right_exceed_time_sec_ : last_left_exceed_time_sec_;

  if (state_ == opposite) {
    const double dt = timestamp_sec - opp_time;
    if (dt + kEps < min_half_cycle_sec) {
      // Premature opposite spike: ignore.
    } else if (dt <= pair_window_sec) {
      events_.push_back(Event{timestamp_sec});
      state_ = side;
      this_time = timestamp_sec;
      opp_time = 0.0;
    } else {
      state_ = side;
      this_time = timestamp_sec;
    }
  } else if (state_ != side) {
    state_ = side;
    this_time = timestamp_sec;
  } else {
    this_time = timestamp_sec;
  }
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
    HandleSideExceed(1, timestamp_sec, pair_window_sec, min_half);
  } else if (right_exceed) {
    HandleSideExceed(2, timestamp_sec, pair_window_sec, min_half);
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

  const std::size_t warn_count = EffectiveCount(channel.warn_count, 2);
  std::size_t brake_count = EffectiveCount(channel.brake_count, 4);
  if (brake_count < warn_count) {
    brake_count = warn_count;
  }
  const bool ptp_warn = peak_to_peak + kEps >= channel.warn_ptp;
  out->warn = events_.size() >= warn_count && ptp_warn;
  // Level-2 osc gate: more reversals, not a larger ptp.
  out->brake_gate = events_.size() >= brake_count;
}

void PlannerSwayCheck::ClearCountingState() {
  heading_.Clear();
  lat_.Clear();
  corner_.Clear();
  corner_dev_hold_frames_ = 0;
  yaw_abs_hold_frames_ = 0;
  corner_same_sign_ = 0;
  corner_same_sign_start_sec_ = 0.0;
  has_corner_same_sign_start_ = false;
  yaw_abs_history_.clear();
  curve_suppress_.Reset();
}

void PlannerSwayCheck::Reset() { ClearCountingState(); }

PlannerSwayCheck::SwayGeometry PlannerSwayCheck::FillGeometry(
    const EgoModel& ego_model, const PlannerSwayContext& context,
    PlannerSwayDebug* dbg) const {
  SwayGeometry geom;
  geom.path_valid =
      context.planning_path != nullptr && !context.planning_path->empty();
  dbg->path_valid = geom.path_valid;

  double l_m = 0.0;
  double psi_rad = 0.0;
  if (geom.path_valid) {
    geom.tracking_valid =
        ComputePathTrackingError(ego_model, *context.planning_path, &l_m,
                                 &psi_rad);
  }
  dbg->tracking_valid = geom.tracking_valid;
  if (geom.tracking_valid) {
    dbg->l_m = l_m;
    dbg->psi_deg = psi_rad * kRadToDeg;
  }

  const double half_w = std::max(0.0, context.ego_half_width_m);
  if (geom.path_valid && ego_model.HasState()) {
    const auto& ego = ego_model.State();
    if (geom::IsFinite(ego.loc_x) && geom::IsFinite(ego.loc_y) &&
        geom::IsFinite(ego.loc_heading)) {
      const auto box = geom::BuildVehicleBoxFromReference(
          {ego.loc_x, ego.loc_y}, ego.loc_heading, context.ego_front_offset_m,
          context.ego_rear_offset_m, context.ego_half_width_m);
      double d_fl = 0.0;
      double d_fr = 0.0;
      if (box.size() >= 2 &&
          PointLateralToPath(*context.planning_path, box[0].x, box[0].y,
                             &d_fl) &&
          PointLateralToPath(*context.planning_path, box[1].x, box[1].y,
                             &d_fr)) {
        geom.corner_valid = true;
        dbg->d_fl_m = d_fl;
        dbg->d_fr_m = d_fr;
        const double corner_dev = std::max(std::fabs(d_fl), std::fabs(d_fr));
        geom.corner_excess = std::max(0.0, corner_dev - half_w);
        // Signed excess of the outer corner (on-path ≈ 0, not ±half_w).
        const double outer = std::fabs(d_fl) >= std::fabs(d_fr) ? d_fl : d_fr;
        const double outer_sign = outer >= 0.0 ? 1.0 : -1.0;
        geom.corner_signed_excess = outer_sign * geom.corner_excess;
        dbg->corner_dev_m = corner_dev;
        dbg->corner_excess_m = geom.corner_excess;
        dbg->corner_signed_m = geom.corner_signed_excess;
      }
    }
  }
  return geom;
}

void PlannerSwayCheck::UpdateTypeAOscillators(
    double timestamp_sec, const PlanningMonitorConfig& config,
    const SwayGeometry& geom, bool suppress_type_a, PlannerSwayDebug* dbg) {
  // Gate not released: do not accumulate while Type A is masked.
  if (suppress_type_a) {
    heading_.Clear();
    lat_.Clear();
    corner_.Clear();
    return;
  }

  if (geom.tracking_valid) {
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

  if (geom.corner_valid) {
    corner_.Update(timestamp_sec, geom.corner_signed_excess, config.sway_corner,
                   config.sway_pair_window_sec, config.sway_total_window_sec,
                   config.sway_min_half_cycle_sec, &dbg->corner);
  } else {
    corner_.Clear();
  }
}

void PlannerSwayCheck::UpdateMagHolds(double timestamp_sec,
                                      const EgoModel& ego_model,
                                      const PlanningMonitorConfig& config,
                                      const SwayGeometry& geom,
                                      PlannerSwayDebug* dbg) {
  // Corner magnitude: warn uses hold frames; brake is instantaneous.
  if (geom.corner_valid) {
    BumpHold(config.sway_corner_warn_dev_m > 0.0 &&
                 geom.corner_excess + kEps >= config.sway_corner_warn_dev_m,
             &corner_dev_hold_frames_);
  } else {
    corner_dev_hold_frames_ = 0;
  }
  dbg->corner_dev_hold_frames = corner_dev_hold_frames_;
  const std::size_t corner_hold_need =
      std::max<std::size_t>(1, config.sway_corner_dev_hold_frames);
  dbg->corner_mag_warn =
      geom.corner_valid && config.sway_corner_warn_dev_m > 0.0 &&
      corner_dev_hold_frames_ >= corner_hold_need;
  dbg->corner_mag_brake =
      geom.corner_valid && config.sway_corner_brake_dev_m > 0.0 &&
      geom.corner_excess + kEps >= config.sway_corner_brake_dev_m;

  // Yaw magnitude + Type C peak window.
  if (ego_model.HasState() && ego_model.State().valid &&
      std::isfinite(ego_model.State().yaw_rate)) {
    dbg->yaw_rate_dps = ego_model.State().yaw_rate * kRadToDeg;
    const double abs_yaw = std::fabs(dbg->yaw_rate_dps);
    BumpHold(config.sway_yaw_warn_abs_dps > 0.0 &&
                 abs_yaw + kEps >= config.sway_yaw_warn_abs_dps,
             &yaw_abs_hold_frames_);
    yaw_abs_history_.push_back({timestamp_sec, abs_yaw});
  } else {
    yaw_abs_hold_frames_ = 0;
  }

  const double yaw_win = std::max(0.0, config.sway_single_swing_yaw_window_sec);
  while (!yaw_abs_history_.empty() &&
         timestamp_sec - yaw_abs_history_.front().timestamp_sec >
             yaw_win + kEps) {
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
}

void PlannerSwayCheck::UpdateSameSignBlock(
    double timestamp_sec, const PlanningMonitorConfig& config,
    const SwayGeometry& geom, PlannerSwayDebug* dbg) {
  int sign = 0;
  if (geom.corner_valid) {
    if (geom.corner_signed_excess > kSameSignDeadband) {
      sign = 1;
    } else if (geom.corner_signed_excess < -kSameSignDeadband) {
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
  dbg->mag_same_sign_blocked =
      config.sway_mag_max_same_sign_sec > 0.0 &&
      same_sign_sec + kEps > config.sway_mag_max_same_sign_sec;
}

void PlannerSwayCheck::UpdateCurveSuppress(
    double timestamp_sec, const PlanningMonitorConfig& config,
    const PlannerSwayContext& context, PlannerSwayDebug* dbg) {
  dbg->path_kappa = context.path_kappa;
  dbg->path_kappa_valid = context.path_kappa_valid;
  const CurveSuppressEval eval = curve_suppress_.Update(
      timestamp_sec, context.path_kappa_valid, context.path_kappa,
      config.sway_type_b_curve_kappa_on, config.sway_curve_suppress_hold_sec);
  dbg->type_b_curve_blocked = eval.blocked;
  dbg->type_b_curve_hold_active = eval.hold_active;
}

PlannerSwayCheck::LevelEval PlannerSwayCheck::EvaluateLevels(
    const PlanningMonitorConfig& config, const PlannerSwayContext& context,
    const SwayGeometry& geom, PlannerSwayDebug* dbg) {
  LevelEval levels;
  levels.suppress_bc = context.lane_change_intent_active;
  const bool suppress_type_a = context.suppress_type_a;
  dbg->intent_suppress_bc = levels.suppress_bc;
  dbg->type_a_suppressed = suppress_type_a;

  levels.warn_heading = dbg->heading.warn && !suppress_type_a;
  levels.warn_lat = dbg->lat.warn && !suppress_type_a;
  levels.warn_corner_osc = dbg->corner.warn && !suppress_type_a;
  levels.warn_corner_mag = dbg->corner_mag_warn;
  levels.warn_yaw_mag = dbg->yaw_mag_warn;
  const int type_a_votes = (levels.warn_heading ? 1 : 0) +
                           (levels.warn_lat ? 1 : 0) +
                           (levels.warn_corner_osc ? 1 : 0);
  levels.warn_osc = type_a_votes >= 2;

  // Type B raw (pre intent); JSONL still shows mag flags.
  const bool warn_mag_both_raw =
      levels.warn_corner_mag && levels.warn_yaw_mag &&
      !dbg->mag_same_sign_blocked && !dbg->type_b_curve_blocked;
  // Type C raw (pre intent); or_warn uses gated result.
  const bool warn_single_swing_raw = SingleSwingWarn(
      config, geom.corner_valid, dbg->type_b_curve_blocked, geom.corner_excess,
      dbg->corner.events, dbg->yaw_peak_window_dps);
  dbg->single_swing_warn = warn_single_swing_raw;

  levels.warn_mag_both = warn_mag_both_raw && !levels.suppress_bc;
  levels.warn_single_swing = warn_single_swing_raw && !levels.suppress_bc;
  dbg->or_warn =
      levels.warn_osc || levels.warn_mag_both || levels.warn_single_swing;

  const bool brake_heading = dbg->heading.brake_gate && !suppress_type_a;
  const bool brake_lat = dbg->lat.brake_gate && !suppress_type_a;
  const bool brake_corner_osc = dbg->corner.brake_gate && !suppress_type_a;
  const bool brake_corner_mag =
      dbg->corner_mag_brake && !levels.suppress_bc;
  const bool brake_yaw_mag = dbg->yaw_mag_brake && !levels.suppress_bc;
  const int type_a_brake_votes = (brake_heading ? 1 : 0) + (brake_lat ? 1 : 0) +
                                 (brake_corner_osc ? 1 : 0);
  const bool any_brake_gate =
      type_a_brake_votes >= 2 || brake_corner_mag || brake_yaw_mag;
  // Type C has no level-2 path: upgrade only from Type A or Type B warn.
  const bool warn_for_upgrade = levels.warn_osc || levels.warn_mag_both;
  dbg->or_brake =
      config.sway_upgrade_enabled && warn_for_upgrade && any_brake_gate;
  return levels;
}

void PlannerSwayCheck::FillFiredAndResult(
    const LevelEval& levels, PlannerSwayDebug* dbg,
    PlanningMonitorCheckResult* result) const {
  int fired_mask = 0;
  std::string fired;
  if (levels.warn_osc && levels.warn_heading) {
    fired_mask |= 1 << 0;
    AppendFired(&fired, "heading");
  }
  if (levels.warn_osc && levels.warn_lat) {
    fired_mask |= 1 << 1;
    AppendFired(&fired, "lat");
  }
  if (levels.warn_osc && levels.warn_corner_osc) {
    fired_mask |= 1 << 2;
    AppendFired(&fired, "corner_osc");
  }
  // Mag tags when they contribute after intent gate (Type B or annotate).
  if ((levels.warn_osc || levels.warn_mag_both || levels.warn_single_swing) &&
      levels.warn_corner_mag && !levels.suppress_bc) {
    fired_mask |= 1 << 4;
    AppendFired(&fired, "corner_mag");
  }
  if ((levels.warn_osc || levels.warn_mag_both || levels.warn_single_swing) &&
      levels.warn_yaw_mag && !levels.suppress_bc) {
    fired_mask |= 1 << 5;
    AppendFired(&fired, "yaw_mag");
  }
  if (levels.warn_single_swing) {
    fired_mask |= 1 << 6;
    AppendFired(&fired, "single_swing");
  }
  dbg->fired_mask = fired_mask;
  dbg->fired = fired;

  const std::size_t max_events = std::max(
      dbg->heading.events, std::max(dbg->lat.events, dbg->corner.events));
  result->metric = static_cast<double>(max_events);
  result->triggered = dbg->or_warn;
  result->brake_triggered = dbg->or_brake;
  if (result->triggered) {
    result->code = "PLANNER_SWAY";
    std::ostringstream stream;
    stream << "planning monitor sway: fired=" << fired
           << " l_m=" << dbg->l_m << " psi_deg=" << dbg->psi_deg
           << " yaw_dps=" << dbg->yaw_rate_dps
           << " corner_excess_m=" << dbg->corner_excess_m
           << " heading_n=" << dbg->heading.events
           << " lat_n=" << dbg->lat.events
           << " corner_n=" << dbg->corner.events
           << " level=" << (result->brake_triggered ? 2 : 1);
    result->reason = stream.str();
  }
}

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

  const SwayGeometry geom = FillGeometry(ego_model, context, dbg);
  UpdateTypeAOscillators(timestamp_sec, config, geom, context.suppress_type_a,
                         dbg);
  UpdateMagHolds(timestamp_sec, ego_model, config, geom, dbg);
  UpdateSameSignBlock(timestamp_sec, config, geom, dbg);
  UpdateCurveSuppress(timestamp_sec, config, context, dbg);
  const LevelEval levels = EvaluateLevels(config, context, geom, dbg);
  FillFiredAndResult(levels, dbg, &result);
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
