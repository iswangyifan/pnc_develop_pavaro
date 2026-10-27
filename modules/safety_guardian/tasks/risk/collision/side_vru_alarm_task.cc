/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_vru_alarm_task.h"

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
constexpr double kNearbySideAbsLM = 6.0;
constexpr double kNearbySideSMinM = -15.0;
constexpr double kNearbySideSMaxM = 20.0;

using classified_alarm::MetricStr;
using classified_alarm::SeverityName;
using classified_alarm::SideLabel;

const char* ObstacleTypeName(WorldModelObstacle::ObstacleType type) {
  switch (type) {
    case WorldModelObstacle::ObstacleType::PEDESTRIAN:
      return "PEDESTRIAN";
    case WorldModelObstacle::ObstacleType::BICYCLE:
      return "BICYCLE";
    case WorldModelObstacle::ObstacleType::VEHICLE:
      return "VEHICLE";
    default:
      return "OTHER";
  }
}

bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::REAR_LEFT;
}

bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::FRONT_RIGHT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

double SideGapM(const WorldModelObstacle& obstacle, double ego_half_width_m) {
  if (obstacle.region.ego_body_area) {
    return 0.0;
  }
  const double abs_l = std::fabs(obstacle.sl_coordinate.SL_l);
  if (!std::isfinite(abs_l) || abs_l < kEps) {
    return std::numeric_limits<double>::infinity();
  }
  const double obs_half =
      std::max(0.0, 0.5 * (std::isfinite(obstacle.width) ? obstacle.width
                                                         : 0.0));
  return abs_l - std::max(0.0, ego_half_width_m) - obs_half;
}

bool NearbySide(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s > kNearbySideSMinM &&
         s < kNearbySideSMaxM && std::fabs(l) < kNearbySideAbsLM;
}

RiskSeverity GradeSideVru(const WorldModelObstacle& obstacle, bool left,
                          bool right, const SideVruAlarmConfig& config,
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

  if (side_coll && std::isfinite(ttc_coll) &&
      ttc_coll <= config.critical_ttc_coll_sec) {
    return RiskSeverity::CRITICAL;
  }
  if (gap_m <= config.critical_gap_m) {
    return RiskSeverity::CRITICAL;
  }

  if (side_coll && std::isfinite(ttc_coll) &&
      ttc_coll <= config.imminent_ttc_coll_sec) {
    return RiskSeverity::IMMINENT;
  }
  if (gap_m <= config.imminent_gap_m) {
    return RiskSeverity::IMMINENT;
  }

  // Presence in high-risk band (gated in Execute) is WARNING.
  return RiskSeverity::WARNING;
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

const char* MissReason(bool enabled, std::size_t processed_n, std::size_t vru_n,
                       bool raw_hit, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vru_n == 0) {
    return "no_vru";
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

SideVruAlarmTask::SideVruAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideVruAlarmTask";
}

bool SideVruAlarmTask::Init() { return true; }

void SideVruAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
}

bool SideVruAlarmTask::EvaluateLeft(const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVru(obstacle) &&
         classified_alarm::InHighRiskSideArea(obstacle, true);
}

bool SideVruAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVru(obstacle) &&
         classified_alarm::InHighRiskSideArea(obstacle, false);
}

bool SideVruAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideVruAlarmConfig config;
  double ego_half_width_m = 1.3;
  EgoGeometryConfig ego_geometry;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.side_vru;
    ego_half_width_m = root.ego_geometry.ego_half_width_m;
    ego_geometry = root.ego_geometry;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->side_vru_warn;
  alarm->active = false;
  if (!config.enabled) {
    Reset();
    ADEBUG << "side vru enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "side vru miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  double ego_rear_x = 0.0;
  double ego_front_x = 0.0;
  const bool has_ego_lon_extent = classified_alarm::EgoLonExtent(
      frame->world_model().QueryEgoRegionMap(), ego_geometry, &ego_rear_x,
      &ego_front_x);

  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  const RiskConfig risk_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config().risk
          : RiskConfig{};
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           risk_config.confirmation_max_gap_sec);
  bool raw_hit = false;
  bool hit_left = false;
  bool hit_right = false;
  uint32_t hit_id = 0;
  std::size_t vru_n = 0;
  std::size_t nearby_n = 0;
  RiskSeverity best_severity = RiskSeverity::NONE;
  double best_gap = std::numeric_limits<double>::infinity();
  double best_ttc_lat = std::numeric_limits<double>::infinity();
  double best_v_close = 0.0;
  double best_ttc_coll = std::numeric_limits<double>::infinity();
  const char* best_gate = "-";
  const char* best_contact = "-";

  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVru(obstacle)) {
      continue;
    }
    ++vru_n;

    const bool left_hr = classified_alarm::InHighRiskSideArea(obstacle, true);
    const bool right_hr = classified_alarm::InHighRiskSideArea(obstacle, false);
    if (!left_hr && !right_hr) {
      if (NearbySide(obstacle)) {
        ++nearby_n;
      }
      continue;
    }

    const bool left_coll = HasLeftBodyCollision(obstacle);
    const bool right_coll = HasRightBodyCollision(obstacle);
    const bool nearby = NearbySide(obstacle);
    if (nearby) {
      ++nearby_n;
    }

    const bool probe_left = left_hr || left_coll;
    const bool probe_right = right_hr || right_coll;

    double gap_m = 0.0;
    double v_close = 0.0;
    double ttc_lat = 0.0;
    double ttc_coll = 0.0;
    RiskSeverity severity = GradeSideVru(
        obstacle, probe_left, probe_right, config, ego_half_width_m, &gap_m,
        &v_close, &ttc_lat, &ttc_coll);
    if (!config.upgrade_enabled) {
      severity = RiskSeverity::WARNING;
    }
    // A VRU already clear of the ego body and pulling away keeps the side
    // alarm but must not brake; front tasks own it once it is ahead.
    double lon_gap_rate = 0.0;
    const bool lon_departing =
        has_ego_lon_extent &&
        classified_alarm::IsLongitudinallyDeparting(
            obstacle, ego, ego_rear_x, ego_front_x,
            config.min_lon_departing_mps, &lon_gap_rate);
    if (lon_departing && RiskSeverityPriority(severity) >
                             RiskSeverityPriority(RiskSeverity::WARNING)) {
      severity = RiskSeverity::WARNING;
    }

    // Entering the side high-risk band is enough to alarm that side.
    const bool left_hit = left_hr;
    const bool right_hit = right_hr;
    const bool coll_action =
        RiskSeverityPriority(severity) >=
        RiskSeverityPriority(RiskSeverity::IMMINENT);

    if (!(left_hit || right_hit)) {
      continue;
    }

    const char* gate = "high_risk";
    if (lon_departing) {
      gate = "lon_depart";
    } else if ((left_coll || right_coll) && coll_action) {
      gate = "coll";
    } else if (gap_m <= config.critical_gap_m) {
      gate = "critical_gap";
    } else if (gap_m <= config.imminent_gap_m) {
      gate = "imminent_gap";
    }

    const char* contact = classified_alarm::ContactRegionName(
        obstacle.collision_info.contact_region);

    ADEBUG << "side vru cand id=" << obstacle.id
           << " type=" << ObstacleTypeName(obstacle.type)
           << " s=" << MetricStr(obstacle.sl_coordinate.SL_s)
           << " l=" << MetricStr(obstacle.sl_coordinate.SL_l)
           << " L_hr=" << classified_alarm::Yn(left_hr)
           << " R_hr=" << classified_alarm::Yn(right_hr)
           << " L_coll=" << classified_alarm::Yn(left_coll)
           << " R_coll=" << classified_alarm::Yn(right_coll)
           << " contact=" << contact << " gate=" << gate
           << " sev=" << SeverityName(severity)
           << " gap=" << MetricStr(gap_m)
           << " v_close=" << MetricStr(v_close)
           << " ttc_lat=" << MetricStr(ttc_lat)
           << " ttc_coll=" << MetricStr(ttc_coll)
           << " lon_gap_rate=" << MetricStr(lon_gap_rate);

    severity =
        classified_alarm::CapLateralObstacleEvidenceSeverity(
            severity, obstacle, ego_geometry,
            frame->ego_model().HasChassis() &&
                frame->ego_model().Chassis().trailer_jointed);
    raw_hit = true;
    const bool critical =
        (left_coll || right_coll) &&
        classified_alarm::IsCriticalCollision(
            severity, obstacle, config.critical_ttc_coll_sec);
    if (!confirmation_.Observe(
            obstacle.id, required_frames, critical,
            risk_config.critical_confirm_frames)) {
      continue;
    }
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

  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = best_severity != RiskSeverity::NONE;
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
        RiskType::SIDE_VRU, best_severity, "side_vru",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id),
        std::nullopt, best_gap, best_ttc_lat, best_v_close);
  }

  std::string info;
  info.reserve(192);
  info += "side vru: active=";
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
  info += " raw_pred=";
  info += std::to_string(raw_pred_n);
  info += " processed=";
  info += std::to_string(processed_n);
  info += " vru=";
  info += std::to_string(vru_n);
  info += " nearby=";
  info += std::to_string(nearby_n);
  info += " consec=";
  info += std::to_string(consecutive_hit_frames_);
  info += "/";
  info += std::to_string(required_frames);
  if (!alarm->active) {
    info += " miss=";
    info += MissReason(true, processed_n, vru_n, raw_hit, alarm->active);
  }
  classified_alarm::LogClassifiedStatus(alarm->active, info);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
