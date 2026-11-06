/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_vru_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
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

enum class SideVruGate : std::uint8_t {
  kNone = 0,
  kHighRisk,
  kLonDepart,
  kColl,
  kImminentGap,
};

struct SideVruMetrics {
  double gap_m = std::numeric_limits<double>::infinity();
  double v_close = 0.0;
  double ttc_lat = std::numeric_limits<double>::infinity();
  double ttc_coll = std::numeric_limits<double>::infinity();
  bool side_coll = false;
};

struct SideVruPick {
  RiskSeverity severity = RiskSeverity::NONE;
  SideVruMetrics metrics;
  uint32_t id = 0;
  SideVruGate gate = SideVruGate::kNone;
  const char* contact = "-";
};

const char* GateName(SideVruGate gate) {
  switch (gate) {
    case SideVruGate::kLonDepart:
      return "lon_depart";
    case SideVruGate::kColl:
      return "coll";
    case SideVruGate::kImminentGap:
      return "imminent_gap";
    case SideVruGate::kHighRisk:
      return "high_risk";
    case SideVruGate::kNone:
    default:
      return "-";
  }
}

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

bool IsLeftSideContact(CollisionContactRegion region) {
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::REAR_LEFT;
}

bool IsRightSideContact(CollisionContactRegion region) {
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::FRONT_RIGHT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  return obstacle.collision_info.has_collision &&
         IsLeftSideContact(obstacle.collision_info.contact_region);
}

bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  return obstacle.collision_info.has_collision &&
         IsRightSideContact(obstacle.collision_info.contact_region);
}

double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

// VRU side gap uses raw width/2 (no heading-projected half-extent). Keep this
// distinct from classified_alarm::SideGapM used by squeeze.
double VruSideGapM(const WorldModelObstacle& obstacle, double ego_half_width_m) {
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

double FiniteOrInf(double value) {
  return std::isfinite(value) ? value : std::numeric_limits<double>::infinity();
}

SideVruMetrics MeasureSideVru(const WorldModelObstacle& obstacle, bool left,
                              bool right, double ego_half_width_m) {
  SideVruMetrics m;
  m.side_coll =
      HasLeftBodyCollision(obstacle) || HasRightBodyCollision(obstacle);
  if (m.side_coll &&
      classified_alarm::HasMeaningfulTtc(obstacle.collision_info.ttc_sec)) {
    m.ttc_coll = obstacle.collision_info.ttc_sec;
  }

  m.gap_m = FiniteOrInf(VruSideGapM(obstacle, ego_half_width_m));

  double v_close = 0.0;
  if (left) {
    v_close = std::max(v_close,
                       LateralClosingTowardEgo(true, obstacle.vel_y_rel));
  }
  if (right) {
    v_close = std::max(v_close,
                       LateralClosingTowardEgo(false, obstacle.vel_y_rel));
  }
  m.v_close = std::isfinite(v_close) ? v_close : 0.0;

  if (m.v_close > kEps) {
    if (m.gap_m <= 0.0) {
      m.ttc_lat = 0.0;
    } else if (std::isfinite(m.gap_m)) {
      m.ttc_lat = m.gap_m / m.v_close;
    }
  }
  return m;
}

RiskSeverity GradeSideVru(const SideVruMetrics& m,
                          const SideVruAlarmConfig& config) {
  if (m.side_coll && std::isfinite(m.ttc_coll) &&
      m.ttc_coll <= config.imminent_ttc_coll_sec) {
    return RiskSeverity::IMMINENT;
  }
  if (m.gap_m <= config.imminent_gap_m) {
    return RiskSeverity::IMMINENT;
  }
  // Presence in the high-risk band (caller-gated) is WARNING.
  return RiskSeverity::WARNING;
}

bool BetterCandidate(const SideVruPick& cand, const SideVruPick& best) {
  const int p = RiskSeverityPriority(cand.severity);
  const int bp = RiskSeverityPriority(best.severity);
  if (p != bp) {
    return p > bp;
  }
  const double coll_a = FiniteOrInf(cand.metrics.ttc_coll);
  const double coll_b = FiniteOrInf(best.metrics.ttc_coll);
  if (coll_a != coll_b) {
    return coll_a < coll_b;
  }
  const double ttc_a = FiniteOrInf(cand.metrics.ttc_lat);
  const double ttc_b = FiniteOrInf(best.metrics.ttc_lat);
  if (ttc_a != ttc_b) {
    return ttc_a < ttc_b;
  }
  return FiniteOrInf(cand.metrics.gap_m) < FiniteOrInf(best.metrics.gap_m);
}

SideVruGate ResolveGate(bool lon_departing, bool side_coll, bool coll_action,
                        double gap_m, double imminent_gap_m) {
  if (lon_departing) {
    return SideVruGate::kLonDepart;
  }
  if (side_coll && coll_action) {
    return SideVruGate::kColl;
  }
  if (gap_m <= imminent_gap_m) {
    return SideVruGate::kImminentGap;
  }
  return SideVruGate::kHighRisk;
}

const char* MissReason(std::size_t processed_n, std::size_t vru_n, bool raw_hit,
                       bool active) {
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
  std::size_t vru_n = 0;
  std::size_t nearby_n = 0;
  SideVruPick best;

  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVru(obstacle)) {
      continue;
    }
    ++vru_n;

    const bool left_hr = classified_alarm::InHighRiskSideArea(obstacle, true);
    const bool right_hr = classified_alarm::InHighRiskSideArea(obstacle, false);
    const bool nearby = NearbySide(obstacle);
    if (nearby) {
      ++nearby_n;
    }
    // Hit rule: high-risk band only. Soft/coll/gap do not create a side hit.
    if (!left_hr && !right_hr) {
      continue;
    }

    const bool left_coll = HasLeftBodyCollision(obstacle);
    const bool right_coll = HasRightBodyCollision(obstacle);
    // Closing rate may include opposite-side body contact on the same object.
    const SideVruMetrics metrics = MeasureSideVru(
        obstacle, left_hr || left_coll, right_hr || right_coll,
        ego_half_width_m);

    RiskSeverity severity = GradeSideVru(metrics, config);
    if (!config.upgrade_enabled) {
      severity = RiskSeverity::WARNING;
    }

    // Clear of the ego body and pulling away: keep the side HMI, no brake.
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

    const bool coll_action = RiskSeverityPriority(severity) >=
                             RiskSeverityPriority(RiskSeverity::IMMINENT);
    const SideVruGate gate =
        ResolveGate(lon_departing, left_coll || right_coll, coll_action,
                    metrics.gap_m, config.imminent_gap_m);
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
           << " contact=" << contact << " gate=" << GateName(gate)
           << " sev=" << SeverityName(severity)
           << " gap=" << MetricStr(metrics.gap_m)
           << " v_close=" << MetricStr(metrics.v_close)
           << " ttc_lat=" << MetricStr(metrics.ttc_lat)
           << " ttc_coll=" << MetricStr(metrics.ttc_coll)
           << " lon_gap_rate=" << MetricStr(lon_gap_rate);

    severity = classified_alarm::CapLateralObstacleEvidenceSeverity(
        severity, obstacle, ego_geometry,
        frame->ego_model().HasChassis() &&
            frame->ego_model().Chassis().trailer_jointed);
    raw_hit = true;
    if (!confirmation_.Observe(obstacle.id, required_frames)) {
      continue;
    }

    hit_left = hit_left || left_hr;
    hit_right = hit_right || right_hr;

    SideVruPick cand;
    cand.severity = severity;
    cand.metrics = metrics;
    cand.id = obstacle.id;
    cand.gate = gate;
    cand.contact = (gate == SideVruGate::kColl) ? contact : "-";
    if (BetterCandidate(cand, best)) {
      best = cand;
    }
  }

  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(best.id);
  alarm->active = best.severity != RiskSeverity::NONE;
  if (alarm->active) {
    if (hit_left) {
      alarms->left_warn.active = true;
    }
    if (hit_right) {
      alarms->right_warn.active = true;
    }
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::SIDE_VRU, best.severity, "side_vru",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, best.id),
        std::nullopt, best.metrics.gap_m, best.metrics.ttc_lat,
        best.metrics.v_close);
  }

  std::string info;
  info.reserve(192);
  info += "side vru: active=";
  info += classified_alarm::Yn(alarm->active);
  info += " sev=";
  info += SeverityName(best.severity);
  info += " side=";
  info += SideLabel(hit_left, hit_right);
  info += " id=";
  info += std::to_string(best.id);
  info += " gate=";
  info += GateName(best.gate);
  if (best.gate == SideVruGate::kColl) {
    info += " contact=";
    info += best.contact;
    info += " ttc_coll=";
    info += MetricStr(best.metrics.ttc_coll);
  } else {
    info += " gap=";
    info += MetricStr(best.metrics.gap_m);
    info += " v_close=";
    info += MetricStr(best.metrics.v_close);
    if (std::isfinite(best.metrics.ttc_lat)) {
      info += " ttc_lat=";
      info += MetricStr(best.metrics.ttc_lat);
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
    info += MissReason(processed_n, vru_n, raw_hit, alarm->active);
  }
  classified_alarm::LogClassifiedStatus(alarm->active, info);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
