/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_vru_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_set>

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

using classified_alarm::FiniteOrInf;
using classified_alarm::HasLeftBodyCollision;
using classified_alarm::HasRightBodyCollision;
using classified_alarm::HasSideBodyCollision;
using classified_alarm::LateralClosingTowardEgo;
using classified_alarm::LateralDepartingFromEgo;
using classified_alarm::MetricStr;
using classified_alarm::ObstacleLonExtent;
using classified_alarm::SeverityName;
using classified_alarm::SideLabel;

enum class SideVruGate : std::uint8_t {
  kNone = 0,
  kHighRisk,
  kLonDepart,
  kBehindImmRear,
  kImminentColl,
  kImminentGap,
};

struct SideVruMetrics {
  double gap_m = std::numeric_limits<double>::infinity();
  double v_close = 0.0;
  // Positive when the high-risk side is moving away from ego. Static targets
  // stay 0 so residual vel_y_rel does not block the gap upgrade.
  double v_depart = 0.0;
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
  bool lon_departing = false;
  double lon_gap_rate = 0.0;
  bool cutout = false;
  bool behind_imm_rear = false;
};

const char* GateName(SideVruGate gate) {
  switch (gate) {
    case SideVruGate::kLonDepart:
      return "lon_depart";
    case SideVruGate::kBehindImmRear:
      return "behind_imm_rear";
    case SideVruGate::kImminentColl:
      return "imminent_coll";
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

// <0 disables the departing ceiling (same polarity as min_lon_departing_mps).
bool GapDepartingAllowsImminent(double v_depart, double max_depart_mps) {
  if (!(max_depart_mps >= 0.0)) {
    return true;
  }
  return std::isfinite(v_depart) && v_depart <= max_depart_mps;
}

SideVruMetrics MeasureSideVru(const WorldModelObstacle& obstacle, bool left,
                              bool right, bool left_hr, bool right_hr,
                              double ego_half_width_m) {
  SideVruMetrics m;
  m.side_coll = HasSideBodyCollision(obstacle);
  if (m.side_coll &&
      classified_alarm::HasMeaningfulTtc(obstacle.collision_info.ttc_sec)) {
    m.ttc_coll = obstacle.collision_info.ttc_sec;
  }

  m.gap_m = FiniteOrInf(VruSideGapM(obstacle, ego_half_width_m));

  const double lat_rate = obstacle.is_static ? 0.0 : obstacle.vel_y_rel;
  double v_close = 0.0;
  if (left) {
    v_close = std::max(v_close, LateralClosingTowardEgo(true, lat_rate));
  }
  if (right) {
    v_close = std::max(v_close, LateralClosingTowardEgo(false, lat_rate));
  }
  m.v_close = std::isfinite(v_close) ? v_close : 0.0;

  // Departing uses the high-risk side only. Opposite-side body contact is
  // included in v_close, but must not flip this into |vy|.
  double v_depart = 0.0;
  if (left_hr) {
    v_depart = std::max(v_depart, LateralDepartingFromEgo(true, lat_rate));
  }
  if (right_hr) {
    v_depart = std::max(v_depart, LateralDepartingFromEgo(false, lat_rate));
  }
  m.v_depart = std::isfinite(v_depart) ? v_depart : 0.0;

  if (m.v_close > kEps) {
    if (m.gap_m <= 0.0) {
      m.ttc_lat = 0.0;
    } else if (std::isfinite(m.gap_m)) {
      m.ttc_lat = m.gap_m / m.v_close;
    }
  }
  return m;
}

// Same lookup as side-squeeze D-IMM. Empty or size-mismatched tables fall
// back to imminent_gap_m. Cut-out then takes the tighter confirm gap.
double SideVruImminentGapM(bool cutout, double ego_speed_mps,
                           const SideVruAlarmConfig& config,
                           double cutout_confirm_gap_m) {
  double effective = config.imminent_gap_m;
  if (!config.imminent_gap_speed_kph.empty() &&
      config.imminent_gap_speed_kph.size() ==
          config.imminent_gap_m_by_speed.size()) {
    const double speed_kph =
        std::isfinite(ego_speed_mps) ? std::fabs(ego_speed_mps) * 3.6 : 0.0;
    effective = PiecewiseClampLookup(
        config.imminent_gap_speed_kph.data(),
        config.imminent_gap_m_by_speed.data(),
        static_cast<int>(config.imminent_gap_speed_kph.size()), speed_kph);
  }
  if (!std::isfinite(effective) || effective < 0.0) {
    effective = config.imminent_gap_m;
  }
  return cutout ? std::min(effective, cutout_confirm_gap_m) : effective;
}

// Front past the tractor rear uses imminent_ttc_coll_sec. Otherwise, or when
// the longitudinal extent is unknown, use the tighter before-rear TTC.
// A negative before-rear config falls back to the past-rear value.
double SideVruTierTtcCollSec(const SideVruAlarmConfig& config,
                             bool past_tractor_rear) {
  if (past_tractor_rear ||
      !(config.imminent_ttc_coll_before_tractor_rear_sec >= 0.0)) {
    return config.imminent_ttc_coll_sec;
  }
  return config.imminent_ttc_coll_before_tractor_rear_sec;
}

RiskSeverity GradeSideVru(const SideVruMetrics& m,
                          const SideVruAlarmConfig& config,
                          double imminent_gap_m, double imminent_ttc_coll_sec,
                          bool cutout) {
  // Cut-out: coll IMM also needs gap ≤ confirm (imminent_gap_m already
  // min'd with cutout_side_coll_confirm_gap_m by the caller).
  if (m.side_coll && std::isfinite(m.ttc_coll) &&
      std::isfinite(imminent_ttc_coll_sec) &&
      m.ttc_coll <= imminent_ttc_coll_sec &&
      (!cutout || m.gap_m <= imminent_gap_m)) {
    return RiskSeverity::IMMINENT;
  }
  if (m.gap_m <= imminent_gap_m &&
      GapDepartingAllowsImminent(m.v_depart,
                                 config.imminent_gap_max_lat_departing_mps)) {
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
                        double gap_m, double imminent_gap_m,
                        bool gap_depart_ok) {
  if (lon_departing) {
    return SideVruGate::kLonDepart;
  }
  if (side_coll && coll_action) {
    return SideVruGate::kImminentColl;
  }
  if (gap_m <= imminent_gap_m && gap_depart_ok) {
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

std::string BuildSideVruStatus(bool active, const SideVruPick& best,
                               bool hit_left, bool hit_right,
                               std::size_t raw_pred_n, std::size_t processed_n,
                               std::size_t vru_n, std::size_t nearby_n,
                               std::size_t consecutive_hit_frames,
                               std::size_t required_frames, bool raw_hit) {
  std::string info;
  info.reserve(192);
  info += "side vru: active=";
  info += classified_alarm::Yn(active);
  info += " sev=";
  info += SeverityName(best.severity);
  info += " side=";
  info += SideLabel(hit_left, hit_right);
  info += " id=";
  info += std::to_string(best.id);
  info += " gate=";
  info += GateName(best.gate);
  if (best.gate == SideVruGate::kImminentColl) {
    info += " contact=";
    info += best.contact;
    info += " ttc_coll=";
    info += MetricStr(best.metrics.ttc_coll);
  } else {
    info += " gap=";
    info += MetricStr(best.metrics.gap_m);
    info += " v_close=";
    info += MetricStr(best.metrics.v_close);
    info += " v_depart=";
    info += MetricStr(best.metrics.v_depart);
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
  info += std::to_string(consecutive_hit_frames);
  info += "/";
  info += std::to_string(required_frames);
  if (!active) {
    info += " miss=";
    info += MissReason(processed_n, vru_n, raw_hit, active);
  }
  return info;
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
  cutout_hold_until_sec_.clear();
}

bool SideVruAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideVruAlarmConfig config;
  classified_alarm::CutoutParams cutout_params;
  double ego_half_width_m = 1.3;
  EgoGeometryConfig ego_geometry;
  RiskConfig risk_config;
  bool allow_non_primary_imminent_control = false;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.side_vru;
    cutout_params = classified_alarm::CutoutParamsFromSideSqueeze(
        root.classified_risk.side_squeeze);
    allow_non_primary_imminent_control =
        root.classified_risk.allow_non_primary_imminent_control;
    ego_half_width_m = root.ego_geometry.ego_half_width_m;
    ego_geometry = root.ego_geometry;
    risk_config = root.risk;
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
  // IMM tiers compare the obstacle front to the tractor rear only. Path
  // lateral shift does not move this bumper onto the trailer. lon_depart
  // still uses the trailer-expanded ego_rear_x.
  const double tractor_rear_x = -ego_geometry.ego_rear_offset_m;
  double ego_rear_x = tractor_rear_x;
  double ego_front_x = ego_geometry.ego_front_offset_m;
  const bool has_ego_lon_extent = classified_alarm::EgoLonExtent(
      frame->world_model().QueryEgoRegionMap(), ego_geometry, &ego_rear_x,
      &ego_front_x);

  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           risk_config.confirmation_max_gap_sec);

  std::unordered_set<uint32_t> cutout_hold_seen;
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
        obstacle, left_hr || left_coll, right_hr || right_coll, left_hr,
        right_hr, ego_half_width_m);

    double obstacle_rear_x = 0.0;
    double obstacle_front_x = 0.0;
    const bool has_lon_extent =
        ObstacleLonExtent(obstacle, ego, &obstacle_rear_x, &obstacle_front_x);
    const bool cutout = classified_alarm::ResolveCutoutScenario(
        has_lon_extent, ego_front_x, obstacle_rear_x, obstacle_front_x,
        ego_speed_mps, obstacle, cutout_params, frame->timestamp_sec(),
        &cutout_hold_until_sec_, &cutout_hold_seen);
    // Unknown extent stays on the tighter before-rear tier.
    const bool past_tractor_rear =
        has_lon_extent && obstacle_front_x > tractor_rear_x + kEps;
    const bool behind_imm_rear = !past_tractor_rear;
    const double tier_ttc_coll_sec =
        SideVruTierTtcCollSec(config, past_tractor_rear);
    const double effective_imminent_gap = SideVruImminentGapM(
        cutout, ego_speed_mps, config,
        cutout_params.cutout_side_coll_confirm_gap_m);

    RiskSeverity graded = GradeSideVru(metrics, config, effective_imminent_gap,
                                       tier_ttc_coll_sec, cutout);
    if (!config.upgrade_enabled) {
      graded = RiskSeverity::WARNING;
    }

    // Clear of the ego body and pulling away: keep the side HMI, no brake.
    double lon_gap_rate = 0.0;
    const bool lon_departing =
        has_ego_lon_extent &&
        classified_alarm::IsLongitudinallyDeparting(
            obstacle, ego, ego_rear_x, ego_front_x,
            config.min_lon_departing_mps, &lon_gap_rate);
    if (lon_departing && RiskSeverityPriority(graded) >
                             RiskSeverityPriority(RiskSeverity::WARNING)) {
      graded = RiskSeverity::WARNING;
    }

    const bool coll_action = RiskSeverityPriority(graded) >=
                             RiskSeverityPriority(RiskSeverity::IMMINENT);
    const bool any_coll = left_coll || right_coll;
    const bool gap_depart_ok = GapDepartingAllowsImminent(
        metrics.v_depart, config.imminent_gap_max_lat_departing_mps);
    const SideVruGate gate = ResolveGate(
        lon_departing, any_coll, coll_action, metrics.gap_m,
        effective_imminent_gap, gap_depart_ok);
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
           << " sev=" << SeverityName(graded)
           << " gap=" << MetricStr(metrics.gap_m)
           << " v_close=" << MetricStr(metrics.v_close)
           << " v_depart=" << MetricStr(metrics.v_depart)
           << " ttc_lat=" << MetricStr(metrics.ttc_lat)
           << " ttc_coll=" << MetricStr(metrics.ttc_coll)
           << " cutout=" << classified_alarm::Yn(cutout)
           << " behind_imm_rear=" << classified_alarm::Yn(behind_imm_rear)
           << " lon_gap_rate=" << MetricStr(lon_gap_rate);

    raw_hit = true;
    if (!confirmation_.Observe(obstacle.id, required_frames)) {
      continue;
    }

    hit_left = hit_left || left_hr;
    hit_right = hit_right || right_hr;

    SideVruPick cand;
    cand.severity = graded;
    cand.metrics = metrics;
    cand.id = obstacle.id;
    cand.gate = gate;
    cand.contact = (gate == SideVruGate::kImminentColl) ? contact : "-";
    cand.lon_departing = lon_departing;
    cand.lon_gap_rate = lon_gap_rate;
    cand.cutout = cutout;
    cand.behind_imm_rear = behind_imm_rear;
    if (BetterCandidate(cand, best)) {
      best = cand;
    }
  }

  confirmation_.EndFrame();
  for (auto it = cutout_hold_until_sec_.begin();
       it != cutout_hold_until_sec_.end();) {
    if (cutout_hold_seen.find(it->first) == cutout_hold_seen.end()) {
      it = cutout_hold_until_sec_.erase(it);
    } else {
      ++it;
    }
  }

  consecutive_hit_frames_ = confirmation_.Count(best.id);
  alarm->active = best.severity != RiskSeverity::NONE;
  if (alarm->active) {
    if (hit_left) {
      alarms->left_warn.active = true;
    }
    if (hit_right) {
      alarms->right_warn.active = true;
    }
    ObstacleNearDebugFields near_dbg;
    near_dbg.gate = GateName(best.gate);
    if (best.gate == SideVruGate::kImminentColl) {
      if (best.contact != nullptr && best.contact[0] != '\0' &&
          best.contact[0] != '-') {
        near_dbg.contact = best.contact;
      }
      if (std::isfinite(best.metrics.ttc_coll)) {
        near_dbg.ttc_coll_sec = best.metrics.ttc_coll;
      }
    }
    if (std::isfinite(best.metrics.gap_m)) {
      near_dbg.body_gap_m = best.metrics.gap_m;
    }
    near_dbg.has_cutout = true;
    near_dbg.cutout = best.cutout;
    near_dbg.imm_rear_mode = "tractor";
    near_dbg.lon_departing = best.lon_departing;
    if (best.lon_departing) {
      near_dbg.has_lon_gap_rate = true;
      near_dbg.lon_gap_rate_mps = best.lon_gap_rate;
    }
    near_dbg.has_behind_imm_rear = true;
    near_dbg.behind_imm_rear = best.behind_imm_rear;
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::SIDE_VRU, best.severity, "side_vru",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, best.id),
        std::nullopt, best.metrics.gap_m, best.metrics.ttc_lat,
        best.metrics.v_close, nullptr, near_dbg,
        allow_non_primary_imminent_control);
  }

  classified_alarm::LogClassifiedStatus(
      alarm->active,
      BuildSideVruStatus(alarm->active, best, hit_left, hit_right, raw_pred_n,
                         processed_n, vru_n, nearby_n, consecutive_hit_frames_,
                         required_frames, raw_hit));
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
