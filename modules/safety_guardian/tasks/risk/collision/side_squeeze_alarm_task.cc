/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_squeeze_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>

#include "common/logger.h"
#include "common/risk/risk_ordering.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kEps = 1.0e-3;

using classified_alarm::MetricStr;
using classified_alarm::SeverityName;
using classified_alarm::SideLabel;

bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::FRONT_LEFT;
}

bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

double SideGapM(const WorldModelObstacle& obstacle, double ego_half_width_m) {
  if (obstacle.region.ego_body_area) {
    return 0.0;
  }
  const double abs_l = std::fabs(obstacle.sl_coordinate.SL_l);
  // Default / unset SL_l must not invent a zero-gap CRITICAL/WARNING.
  if (!std::isfinite(abs_l) || abs_l < kEps) {
    return std::numeric_limits<double>::infinity();
  }
  const double obs_half =
      std::max(0.0, 0.5 * (std::isfinite(obstacle.width) ? obstacle.width
                                                         : 0.0));
  return abs_l - std::max(0.0, ego_half_width_m) - obs_half;
}

RiskSeverity GradeSideSqueeze(const WorldModelObstacle& obstacle, bool left,
                              bool right, const SideSqueezeAlarmConfig& config,
                              double ego_half_width_m, double* gap_m_out,
                              double* v_close_out, double* ttc_lat_out,
                              double* ttc_coll_out) {
  const bool side_coll =
      HasLeftBodyCollision(obstacle) || HasRightBodyCollision(obstacle);
  double ttc_coll = std::numeric_limits<double>::infinity();
  if (side_coll &&
      classified_alarm::HasMeaningfulTtc(obstacle.collision_info.ttc_sec)) {
    ttc_coll = obstacle.collision_info.ttc_sec;
  }

  double gap_m = SideGapM(obstacle, ego_half_width_m);
  if (!std::isfinite(gap_m)) {
    gap_m = std::numeric_limits<double>::infinity();
  }

  double v_close = 0.0;
  if (left) {
    v_close = std::max(
        v_close, LateralClosingTowardEgo(true, obstacle.vel_y_rel));
  }
  if (right) {
    v_close = std::max(
        v_close, LateralClosingTowardEgo(false, obstacle.vel_y_rel));
  }
  if (!std::isfinite(v_close)) {
    v_close = 0.0;
  }

  double ttc_lat = std::numeric_limits<double>::infinity();
  if (v_close > kEps) {
    if (gap_m <= 0.0) {
      ttc_lat = 0.0;
    } else if (std::isfinite(gap_m)) {
      ttc_lat = gap_m / v_close;
    }
  }

  if (gap_m_out != nullptr) {
    *gap_m_out = gap_m;
  }
  if (v_close_out != nullptr) {
    *v_close_out = v_close;
  }
  if (ttc_lat_out != nullptr) {
    *ttc_lat_out = ttc_lat;
  }
  if (ttc_coll_out != nullptr) {
    *ttc_coll_out = ttc_coll;
  }

  // CRITICAL: CollisionInfo TTC, then original tight-gap + closing.
  if (side_coll && std::isfinite(ttc_coll) &&
      ttc_coll <= config.critical_ttc_coll_sec) {
    return RiskSeverity::CRITICAL;
  }
  if (gap_m <= config.critical_gap_m && v_close >= 0.2) {
    return RiskSeverity::CRITICAL;
  }

  // IMMINENT: CollisionInfo TTC, then original mid-gap + weak closing.
  if (side_coll && std::isfinite(ttc_coll) &&
      ttc_coll <= config.imminent_ttc_coll_sec) {
    return RiskSeverity::IMMINENT;
  }
  if (gap_m <= config.imminent_gap_m &&
      v_close >= config.weak_closing_mps) {
    return RiskSeverity::IMMINENT;
  }

  // WARNING: soft lateral TTC OR warning_gap only (side area gated in Execute).
  const bool soft_ttc =
      v_close >= config.min_lat_closing_mps && std::isfinite(ttc_lat) &&
      ttc_lat <= config.warning_ttc_lat_sec;
  const bool warning_gap = gap_m <= config.warning_gap_m;
  if (soft_ttc || warning_gap) {
    return RiskSeverity::WARNING;
  }
  return RiskSeverity::NONE;
}

bool BetterCandidate(RiskSeverity severity, double gap_m, double ttc_lat,
                     double ttc_coll, RiskSeverity best_severity,
                     double best_gap, double best_ttc_lat,
                     double best_ttc_coll) {
  const int p = RiskSeverityPriority(severity);
  const int bp = RiskSeverityPriority(best_severity);
  if (p != bp) {
    return p > bp;
  }
  const double coll_a = std::isfinite(ttc_coll)
                            ? ttc_coll
                            : std::numeric_limits<double>::infinity();
  const double coll_b = std::isfinite(best_ttc_coll)
                            ? best_ttc_coll
                            : std::numeric_limits<double>::infinity();
  if (coll_a != coll_b) {
    return coll_a < coll_b;
  }
  const double ttc_a =
      std::isfinite(ttc_lat) ? ttc_lat : std::numeric_limits<double>::infinity();
  const double ttc_b = std::isfinite(best_ttc_lat)
                           ? best_ttc_lat
                           : std::numeric_limits<double>::infinity();
  if (ttc_a != ttc_b) {
    return ttc_a < ttc_b;
  }
  const double gap_a =
      std::isfinite(gap_m) ? gap_m : std::numeric_limits<double>::infinity();
  const double gap_b =
      std::isfinite(best_gap) ? best_gap : std::numeric_limits<double>::infinity();
  return gap_a < gap_b;
}

const char* MissReason(bool enabled, std::size_t processed_n, bool raw_hit,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (!raw_hit) {
    return "no_hit";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

}  // namespace

SideSqueezeAlarmTask::SideSqueezeAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideSqueezeAlarmTask";
}

bool SideSqueezeAlarmTask::Init() { return true; }

void SideSqueezeAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool SideSqueezeAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  return classified_alarm::InSideArea(obstacle, true) &&
         HasLeftBodyCollision(obstacle);
}

bool SideSqueezeAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  return classified_alarm::InSideArea(obstacle, false) &&
         HasRightBodyCollision(obstacle);
}

bool SideSqueezeAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideSqueezeAlarmConfig config;
  double ego_half_width_m = 1.3;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.side_squeeze;
    ego_half_width_m = root.ego_region_map.ego_half_width_m;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->side_squeeze_warn;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    ADEBUG << "side squeeze: enabled=N miss=disabled";
    return true;
  }

  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();

  bool raw_hit = false;
  bool hit_left = false;
  bool hit_right = false;
  uint32_t hit_id = 0;
  RiskSeverity best_severity = RiskSeverity::NONE;
  double best_gap = std::numeric_limits<double>::infinity();
  double best_ttc_lat = std::numeric_limits<double>::infinity();
  double best_v_close = 0.0;
  double best_ttc_coll = std::numeric_limits<double>::infinity();
  const char* best_gate = "-";
  const char* best_contact = "-";
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }
    // Side alarms/actions require ego_left_area or ego_right_area.
    const bool left_area = classified_alarm::InSideArea(obstacle, true);
    const bool right_area = classified_alarm::InSideArea(obstacle, false);
    if (!left_area && !right_area) {
      continue;
    }

    const bool left_coll = HasLeftBodyCollision(obstacle);
    const bool right_coll = HasRightBodyCollision(obstacle);

    double gap_m = 0.0;
    double v_close = 0.0;
    double ttc_lat = 0.0;
    double ttc_coll = 0.0;
    // Side occupancy: prefer region map; SL as fallback for soft/gap metrics.
    const double sl_l = obstacle.sl_coordinate.SL_l;
    const bool on_left =
        left_area ||
        (std::isfinite(sl_l) && sl_l > kEps) ||
        ((!std::isfinite(sl_l) || std::fabs(sl_l) < kEps) &&
         std::isfinite(obstacle.y) && obstacle.y > kEps);
    const bool on_right =
        right_area ||
        (std::isfinite(sl_l) && sl_l < -kEps) ||
        ((!std::isfinite(sl_l) || std::fabs(sl_l) < kEps) &&
         std::isfinite(obstacle.y) && obstacle.y < -kEps);

    const bool probe_left = left_area || left_coll;
    const bool probe_right = right_area || right_coll;
    if (!probe_left && !probe_right) {
      continue;
    }
    RiskSeverity severity = GradeSideSqueeze(
        obstacle, probe_left, probe_right, config, ego_half_width_m, &gap_m,
        &v_close, &ttc_lat, &ttc_coll);

    const bool soft_ttc =
        v_close >= config.min_lat_closing_mps && std::isfinite(ttc_lat) &&
        ttc_lat <= config.warning_ttc_lat_sec;
    const bool left_soft =
        soft_ttc && left_area &&
        LateralClosingTowardEgo(true, obstacle.vel_y_rel) >=
            config.min_lat_closing_mps;
    const bool right_soft =
        soft_ttc && right_area &&
        LateralClosingTowardEgo(false, obstacle.vel_y_rel) >=
            config.min_lat_closing_mps;
    const bool gap_hit =
        severity != RiskSeverity::NONE && std::isfinite(gap_m) &&
        gap_m <= config.warning_gap_m;
    const bool left_gap = gap_hit && left_area && on_left;
    const bool right_gap = gap_hit && right_area && on_right;
    // Coll hit only counts when grading reached IMMINENT/CRITICAL.
    const bool coll_action =
        RiskSeverityPriority(severity) >=
        RiskSeverityPriority(RiskSeverity::IMMINENT);
    const bool left_hit =
        left_area &&
        ((left_coll && coll_action) || left_soft || left_gap);
    const bool right_hit =
        right_area &&
        ((right_coll && coll_action) || right_soft || right_gap);

    if (!(left_hit || right_hit) || severity == RiskSeverity::NONE) {
      continue;
    }

    const char* gate = "none";
    if ((left_coll || right_coll) && coll_action) {
      gate = "coll";
    } else if (gap_m <= config.critical_gap_m && v_close >= 0.2) {
      gate = "critical_gap";
    } else if (gap_m <= config.imminent_gap_m &&
               v_close >= config.weak_closing_mps) {
      gate = "imminent_gap";
    } else if (soft_ttc) {
      gate = "ttc_lat";
    } else if (gap_hit) {
      gate = "warning_gap";
    }

    const char* contact = classified_alarm::ContactRegionName(
        obstacle.collision_info.contact_region);

    ADEBUG << "side squeeze cand id=" << obstacle.id
           << " s=" << MetricStr(obstacle.sl_coordinate.SL_s)
           << " l=" << MetricStr(obstacle.sl_coordinate.SL_l)
           << " area=" << SideLabel(left_area, right_area)
           << " gate=" << gate << " sev=" << SeverityName(severity)
           << " gap=" << MetricStr(gap_m)
           << " v_close=" << MetricStr(v_close)
           << " ttc_lat=" << MetricStr(ttc_lat)
           << " ttc_coll=" << MetricStr(ttc_coll);

    raw_hit = true;
    if (left_hit) {
      hit_left = true;
    }
    if (right_hit) {
      hit_right = true;
    }
    if (BetterCandidate(severity, gap_m, ttc_lat, ttc_coll, best_severity,
                        best_gap, best_ttc_lat, best_ttc_coll)) {
      best_severity = severity;
      best_gap = gap_m;
      best_ttc_lat = ttc_lat;
      best_v_close = v_close;
      best_ttc_coll = ttc_coll;
      best_gate = gate;
      best_contact =
          (gate != nullptr && std::strcmp(gate, "coll") == 0) ? contact : "-";
      hit_id = obstacle.id;
    }
  }

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (alarm->active) {
    if (hit_left) {
      alarms->left_warn.active = true;
    }
    if (hit_right) {
      alarms->right_warn.active = true;
    }
    if (best_severity == RiskSeverity::NONE) {
      best_severity = RiskSeverity::WARNING;
    }
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskHazardClass::SIDE_SQUEEZE, best_severity, "side_squeeze",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }

  // Compact frame summary. WARNING: ttc_lat | warning_gap (need side area).
  // Action: coll | critical_gap | imminent_gap (also need side area).
  std::string info;
  info.reserve(160);
  info += "side squeeze: active=";
  info += classified_alarm::Yn(alarm->active);
  info += " sev=";
  info += SeverityName(best_severity);
  info += " side=";
  info += SideLabel(hit_left, hit_right);
  info += " id=";
  info += std::to_string(hit_id);
  info += " gate=";
  info += best_gate;
  if (best_gate != nullptr && std::strcmp(best_gate, "coll") == 0) {
    info += " contact=";
    info += best_contact;
    info += " ttc_coll=";
    info += MetricStr(best_ttc_coll);
  } else {
    info += " gap=";
    info += MetricStr(best_gap);
    info += " v_close=";
    info += MetricStr(best_v_close);
    if (std::isfinite(best_ttc_lat)) {
      info += " ttc_lat=";
      info += MetricStr(best_ttc_lat);
    }
  }
  info += " consec=";
  info += std::to_string(consecutive_hit_frames_);
  info += "/";
  info += std::to_string(required_frames);
  if (!alarm->active) {
    info += " miss=";
    info += MissReason(true, processed_n, raw_hit, alarm->active);
  }
  classified_alarm::LogClassifiedStatus(alarm->active, info);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
