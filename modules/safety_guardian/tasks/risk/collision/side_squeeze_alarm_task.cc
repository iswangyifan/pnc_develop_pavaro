/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_squeeze_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_set>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_ordering.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/lane_deviation_side.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kEps = 1.0e-3;

using classified_alarm::EgoLonExtent;
using classified_alarm::ExpandX;
using classified_alarm::FiniteOrInf;
using classified_alarm::HasBoxCorners;
using classified_alarm::HasLeftBodyCollision;
using classified_alarm::HasRightBodyCollision;
using classified_alarm::IsLongitudinallyDeparting;
using classified_alarm::LateralClosingTowardEgo;
using classified_alarm::LateralDepartingFromEgo;
using classified_alarm::MetricStr;
using classified_alarm::ObstacleLonExtent;
using classified_alarm::SeverityName;
using classified_alarm::SideGapM;
using classified_alarm::SideLabel;

enum class SideSqueezeGate : std::uint8_t {
  kNone = 0,
  kImminentColl,
  kDrivingColl,
  kFitColl,
  kImminentGap,
  kTtcLat,
  kWarningGap,
  kHrDwell,
  kSignalHr,
};

struct SideSqueezeMetrics {
  double gap_m = std::numeric_limits<double>::infinity();
  double v_close = 0.0;
  double v_depart = 0.0;
  double ttc_lat = std::numeric_limits<double>::infinity();
  double ttc_coll = std::numeric_limits<double>::infinity();
  bool side_coll = false;
  bool soft_ttc = false;
};

struct SideHit {
  bool soft = false;
  bool gap = false;
  bool coll = false;
  bool dwell = false;
  bool signal_hr = false;
};

struct SideSqueezePick {
  RiskSeverity severity = RiskSeverity::NONE;
  double gap_m = std::numeric_limits<double>::infinity();
  double body_gap_m = std::numeric_limits<double>::infinity();
  double ttc_lat = std::numeric_limits<double>::infinity();
  double ttc_coll = std::numeric_limits<double>::infinity();
  double v_close = 0.0;
  uint32_t id = 0;
  SideSqueezeGate gate = SideSqueezeGate::kNone;
  bool cutout = false;
  bool lon_departing = false;
  double lon_gap_rate = 0.0;
};

bool IsCollisionGate(SideSqueezeGate gate) {
  return gate == SideSqueezeGate::kImminentColl ||
         gate == SideSqueezeGate::kDrivingColl ||
         gate == SideSqueezeGate::kFitColl;
}

const char* GateName(SideSqueezeGate gate) {
  switch (gate) {
    case SideSqueezeGate::kImminentColl:
      return "imminent_coll";
    case SideSqueezeGate::kDrivingColl:
      return "driving_coll";
    case SideSqueezeGate::kFitColl:
      return "fit_coll";
    case SideSqueezeGate::kImminentGap:
      return "imminent_gap";
    case SideSqueezeGate::kTtcLat:
      return "ttc_lat";
    case SideSqueezeGate::kWarningGap:
      return "warning_gap";
    case SideSqueezeGate::kHrDwell:
      return "hr_dwell";
    case SideSqueezeGate::kSignalHr:
      return "signal_hr";
    case SideSqueezeGate::kNone:
    default:
      return "-";
  }
}

// side: 0 = left, 1 = right.
uint64_t HighRiskDwellKey(uint32_t obstacle_id, bool left_side) {
  return (static_cast<uint64_t>(obstacle_id) << 1) | (left_side ? 0u : 1u);
}

// Accumulates wall-time while in_band; EndFrame prunes keys absent from seen.
bool UpdateHighRiskDwell(uint32_t obstacle_id, bool in_band, bool left_side,
                         double now_sec, double dwell_sec,
                         const std::unordered_set<uint32_t>& reported_ids,
                         std::unordered_map<uint64_t, double>* first_sec,
                         std::unordered_set<uint64_t>* seen) {
  if (first_sec == nullptr || seen == nullptr || !std::isfinite(now_sec) ||
      !(dwell_sec > 0.0) || !in_band) {
    return false;
  }
  const uint64_t key = HighRiskDwellKey(obstacle_id, left_side);
  seen->insert(key);
  if (reported_ids.find(obstacle_id) != reported_ids.end()) {
    return false;
  }
  const auto inserted = first_sec->emplace(key, now_sec);
  return (now_sec - inserted.first->second) > dwell_sec;
}

bool PassesSideCollisionTtc(const WorldModelObstacle& obstacle,
                            double ttc_limit_sec) {
  const double ttc = obstacle.collision_info.ttc_sec;
  return classified_alarm::HasMeaningfulTtc(ttc) && ttc < ttc_limit_sec;
}

bool HasSideCollisionContact(const WorldModelObstacle& obstacle, bool left,
                             bool right) {
  return (left && HasLeftBodyCollision(obstacle)) ||
         (right && HasRightBodyCollision(obstacle));
}

double BaseSideCollisionTtcLimit(const WorldModelObstacle& obstacle,
                                 const SideSqueezeAlarmConfig& config,
                                 bool past_ego_front) {
  if (!past_ego_front) {
    return std::min(config.not_past_front_ttc_coll_sec,
                    config.imminent_ttc_coll_sec);
  }
  // Body heading, not fitted velocity direction: weak inward motion should
  // not turn a buffered side contact into an early imminent squeeze.
  constexpr double kWeakHeadingClosingMps = 0.15;
  constexpr double kWeakHeadingTtcSec = 0.5;
  const double lat_speed =
      std::hypot(obstacle.vx, obstacle.vy) *
      std::sin(classified_alarm::PathRelativeHeading(obstacle));
  const bool weak_closing =
      std::isfinite(obstacle.heading) &&
      std::isfinite(obstacle.sl_coordinate.path_heading) &&
      std::isfinite(lat_speed) &&
      ((HasLeftBodyCollision(obstacle) &&
        -lat_speed <= kWeakHeadingClosingMps) ||
       (HasRightBodyCollision(obstacle) &&
        lat_speed <= kWeakHeadingClosingMps));
  return weak_closing
             ? std::min(kWeakHeadingTtcSec, config.imminent_ttc_coll_sec)
             : config.imminent_ttc_coll_sec;
}

// Intruding into front driving area widens the TTC ceiling; never tightens.
double SideCollisionTtcLimit(const WorldModelObstacle& obstacle,
                             const SideSqueezeAlarmConfig& config,
                             bool past_ego_front) {
  const double limit = BaseSideCollisionTtcLimit(obstacle, config, past_ego_front);
  return obstacle.region.front_driving_area &&
                 config.intruding_ttc_coll_sec > 0.0
             ? std::max(limit, config.intruding_ttc_coll_sec)
             : limit;
}

double FitClosingTowardEgo(const WorldModelObstacle& obstacle, bool left_side) {
  const auto& fit = obstacle.frenet_fit;
  if (obstacle.is_static || !fit.valid || fit.mode != "FRENET" ||
      !std::isfinite(fit.l_dot)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return LateralClosingTowardEgo(left_side, fit.l_dot);
}

// Static objects keep residual vy / SL_l_dot; TTC must ignore that motion.
double EffectiveVelYRel(const WorldModelObstacle& obstacle) {
  return obstacle.is_static ? 0.0 : obstacle.vel_y_rel;
}

double EffectiveLatTtcRate(const WorldModelObstacle& obstacle,
                           const SideSqueezeAlarmConfig& config) {
  if (obstacle.is_static) {
    return 0.0;
  }
  return classified_alarm::LateralRateForLatTtc(obstacle,
                                                config.use_frenet_lat_ttc);
}

// Occupancy hug band: negative clearance is already inside half-width.
bool OccupancyGapEligible(double gap_m, double max_gap_m) {
  return std::isfinite(gap_m) && gap_m >= 0.0 && gap_m <= max_gap_m;
}

// Cut-out ContourGap confirm: ContourGap <= confirm band (default 0.3).
bool ActualContourCollisionRisk(double occupancy_gap_m, double confirm_gap_m) {
  return std::isfinite(occupancy_gap_m) && occupancy_gap_m <= confirm_gap_m;
}

// Path E ContourGap confirm when cut-out or low-speed body-confirm is on.
// Path D uses the same confirm band via occupancy_imminent_gap_m.
bool BufferedSideCollConfirmed(bool require_body_confirm,
                               double occupancy_gap_m, double confirm_gap_m) {
  return !require_body_confirm ||
         ActualContourCollisionRisk(occupancy_gap_m, confirm_gap_m);
}

bool RequirePathEBodyConfirm(bool cutout_scenario, double ego_speed_mps,
                             const SideSqueezeAlarmConfig& config) {
  if (cutout_scenario) {
    return true;
  }
  if (!(config.path_e_body_confirm_max_speed_kph > 0.0)) {
    return false;
  }
  const double speed_kph =
      std::isfinite(ego_speed_mps) ? std::fabs(ego_speed_mps) * 3.6 : 0.0;
  return speed_kph <= config.path_e_body_confirm_max_speed_kph;
}

double ObstacleAbsSpeedMps(const WorldModelObstacle& obstacle) {
  if (obstacle.is_static) {
    return 0.0;
  }
  if (std::isfinite(obstacle.history_speed_mps) &&
      obstacle.history_speed_mps >= 0.0) {
    return obstacle.history_speed_mps;
  }
  if (std::isfinite(obstacle.vx) && std::isfinite(obstacle.vy)) {
    return std::hypot(obstacle.vx, obstacle.vy);
  }
  return 0.0;
}

double ObstacleLatSpeedAbsMps(const WorldModelObstacle& obstacle) {
  const double body = EffectiveVelYRel(obstacle);
  if (std::isfinite(body)) {
    return std::fabs(body);
  }
  return std::isfinite(obstacle.vy) ? std::fabs(obstacle.vy) : 0.0;
}

// Cut-out: lon overlap + ego much faster longitudinally + target barely
// moving laterally. Obstacles fully behind the bumper fail lon overlap.
bool IsCutoutScenario(bool has_lon_extent, double ego_front_x,
                      double obstacle_rear_x, double obstacle_front_x,
                      double ego_speed_mps,
                      const WorldModelObstacle& obstacle,
                      const SideSqueezeAlarmConfig& config) {
  if (!has_lon_extent) {
    return false;
  }
  const bool lon_overlap =
      ego_front_x > obstacle_rear_x + kEps && obstacle_front_x > ego_front_x;
  if (!lon_overlap) {
    return false;
  }
  if (!std::isfinite(ego_speed_mps)) {
    return false;
  }
  const double rel_lon_mps = ego_speed_mps - ObstacleAbsSpeedMps(obstacle);
  if (!(std::isfinite(rel_lon_mps) &&
        rel_lon_mps >= config.cutout_min_rel_lon_speed_mps)) {
    return false;
  }
  return ObstacleLatSpeedAbsMps(obstacle) <=
         config.cutout_max_obs_lat_speed_mps;
}

// Raw cut-out plus per-ID exit hold so D-IMM does not bounce when ContourGap
// is still in (confirm, imminent_gap] right after lon-overlap ends.
bool ResolveCutoutScenario(bool has_lon_extent, double ego_front_x,
                           double obstacle_rear_x, double obstacle_front_x,
                           double ego_speed_mps,
                           const WorldModelObstacle& obstacle,
                           const SideSqueezeAlarmConfig& config,
                           double now_sec,
                           std::unordered_map<uint32_t, double>* hold_until_sec,
                           std::unordered_set<uint32_t>* hold_seen) {
  const bool raw = IsCutoutScenario(has_lon_extent, ego_front_x, obstacle_rear_x,
                                    obstacle_front_x, ego_speed_mps, obstacle,
                                    config);
  if (hold_until_sec == nullptr) {
    return raw;
  }
  if (hold_seen != nullptr) {
    hold_seen->insert(obstacle.id);
  }
  const double hold_sec = config.cutout_exit_hold_sec;
  if (!(hold_sec > 0.0) || !std::isfinite(now_sec)) {
    hold_until_sec->erase(obstacle.id);
    return raw;
  }
  if (raw) {
    (*hold_until_sec)[obstacle.id] = now_sec + hold_sec;
    return true;
  }
  const auto it = hold_until_sec->find(obstacle.id);
  if (it != hold_until_sec->end() && now_sec <= it->second) {
    return true;
  }
  if (it != hold_until_sec->end()) {
    hold_until_sec->erase(it);
  }
  return false;
}

geometry::Polygon2D ObstacleCornersEgo(const WorldModelObstacle& obstacle,
                                       const EgoState& ego) {
  geometry::Polygon2D box;
  if (HasBoxCorners(obstacle.box_corners)) {
    const auto& c = obstacle.box_corners;
    box = {{c.box_lt_x, c.box_lt_y},
           {c.box_rt_x, c.box_rt_y},
           {c.box_rb_x, c.box_rb_y},
           {c.box_lb_x, c.box_lb_y}};
  } else {
    box = geometry::BuildOrientedBox(
        {obstacle.x, obstacle.y}, obstacle.heading,
        std::max(0.0, obstacle.length) * 0.5,
        std::max(0.0, obstacle.width) * 0.5);
  }
  const double c = std::cos(ego.loc_heading);
  const double s = std::sin(ego.loc_heading);
  for (auto& p : box) {
    const double dx = p.x - ego.loc_x;
    const double dy = p.y - ego.loc_y;
    p.x = dx * c + dy * s;
    p.y = -dx * s + dy * c;
  }
  return box;
}

bool IsCrossingHeading(const WorldModelObstacle& obstacle, const EgoState& ego,
                       const SideSqueezeAlarmConfig& config) {
  if (!ego.valid) {
    return false;
  }
  const double min_deg = config.crossing_heading_min_deg;
  const double max_deg = config.crossing_heading_max_deg;
  if (!std::isfinite(min_deg) || !std::isfinite(max_deg) || min_deg >= max_deg) {
    return false;
  }
  const double hd_deg = classified_alarm::HeadingAbsDiffDeg(obstacle, ego);
  return hd_deg > min_deg && hd_deg < max_deg;
}

// Contour lateral clearance vs tractor/trailer body. When
// high_risk_front_extend_m > 0, also samples the same-width forward corridor
// [front_x, front_x+extend]. Pass 0 to measure body-only (IMMINENT occupancy).
// Lateral reference is the body flank (±half_width), not the high-risk outer.
double CurrentOverlapGap(const WorldModelObstacle& obstacle, const EgoState& ego,
                         const EgoRegionMap& regions, double rear_x,
                         double front_x, double half_width,
                         double high_risk_front_extend_m) {
  using geometry::Polygon2D;
  const Polygon2D box = ObstacleCornersEgo(obstacle, ego);
  auto slice = [](const Polygon2D& polygon, double x, double* low, double* high) {
    *low = std::numeric_limits<double>::infinity();
    *high = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < polygon.size(); ++i) {
      const auto& a = polygon[i];
      const auto& b = polygon[(i + 1) % polygon.size()];
      if (x < std::min(a.x, b.x) - 1e-9 ||
          x > std::max(a.x, b.x) + 1e-9) {
        continue;
      }
      if (std::fabs(b.x - a.x) < 1e-9) {
        *low = std::min(*low, std::min(a.y, b.y));
        *high = std::max(*high, std::max(a.y, b.y));
      } else {
        const double y = a.y + (x - a.x) / (b.x - a.x) * (b.y - a.y);
        *low = std::min(*low, y);
        *high = std::max(*high, y);
      }
    }
    return std::isfinite(*low) && std::isfinite(*high);
  };
  const Polygon2D fallback = {{rear_x, half_width},
                              {front_x, half_width},
                              {front_x, -half_width},
                              {rear_x, -half_width}};
  double gap = std::numeric_limits<double>::infinity();
  auto compare = [&](const Polygon2D& body) {
    if (body.empty()) {
      return;
    }
    double obs_min = std::numeric_limits<double>::infinity();
    double obs_max = -obs_min;
    double body_min = obs_min;
    double body_max = obs_max;
    for (const auto& p : box) {
      ExpandX(p.x, &obs_min, &obs_max);
    }
    for (const auto& p : body) {
      ExpandX(p.x, &body_min, &body_max);
    }
    if (std::min(obs_max, body_max) <= std::max(obs_min, body_min)) {
      return;
    }
    auto sample = [&](double x) {
      double ol = 0.0;
      double oh = 0.0;
      double el = 0.0;
      double eh = 0.0;
      if (slice(box, x, &ol, &oh) && slice(body, x, &el, &eh)) {
        gap = std::min(gap, obstacle.sl_coordinate.SL_l >= 0.0 ? ol - eh
                                                              : el - oh);
      }
    };
    for (const auto& p : box) {
      sample(p.x);
    }
    for (const auto& p : body) {
      sample(p.x);
    }
  };
  if (regions.tractor_polygon.empty()) {
    compare(fallback);
  } else {
    compare(regions.tractor_polygon);
  }
  compare(regions.trailer_polygon);
  if (std::isfinite(high_risk_front_extend_m) &&
      high_risk_front_extend_m > 0.0) {
    const Polygon2D forward = {
        {front_x, half_width},
        {front_x + high_risk_front_extend_m, half_width},
        {front_x + high_risk_front_extend_m, -half_width},
        {front_x, -half_width}};
    compare(forward);
  }
  return gap;
}

bool OnLeftSide(const WorldModelObstacle& obstacle, bool left_area,
                bool left_high_risk) {
  const double sl_l = obstacle.sl_coordinate.SL_l;
  return left_area || left_high_risk ||
         (std::isfinite(sl_l) && sl_l > kEps) ||
         ((!std::isfinite(sl_l) || std::fabs(sl_l) < kEps) &&
          std::isfinite(obstacle.y) && obstacle.y > kEps);
}

bool OnRightSide(const WorldModelObstacle& obstacle, bool right_area,
                 bool right_high_risk) {
  const double sl_l = obstacle.sl_coordinate.SL_l;
  return right_area || right_high_risk ||
         (std::isfinite(sl_l) && sl_l < -kEps) ||
         ((!std::isfinite(sl_l) || std::fabs(sl_l) < kEps) &&
          std::isfinite(obstacle.y) && obstacle.y < -kEps);
}

bool PassesSideInwardHeading(bool left_side, const WorldModelObstacle& obstacle,
                             const SideSqueezeAlarmConfig& config,
                             bool gap_ok) {
  if (gap_ok) {
    return true;
  }
  const double abs_body_deg =
      std::fabs(classified_alarm::PathRelativeHeading(obstacle)) /
      classified_alarm::kDegToRad;
  if (abs_body_deg <= 90.0) {
    return classified_alarm::PassesInwardHeadingBoth(
        left_side, obstacle, config.min_inward_heading_deg);
  }
  return classified_alarm::PassesOncomingHeadingBoth(
      left_side, obstacle, config.min_inward_heading_deg,
      config.crossing_heading_min_deg);
}

SideSqueezeMetrics MeasureSideSqueeze(const WorldModelObstacle& obstacle,
                                      bool left, bool right,
                                      const SideSqueezeAlarmConfig& config,
                                      double ego_half_width_m) {
  SideSqueezeMetrics m;
  m.gap_m = FiniteOrInf(SideGapM(obstacle, ego_half_width_m));

  const double ttc_rate = EffectiveLatTtcRate(obstacle, config);
  const double body_rate = EffectiveVelYRel(obstacle);
  double v_close = 0.0;
  double v_depart = 0.0;
  if (left) {
    v_close = std::max(v_close, LateralClosingTowardEgo(true, ttc_rate));
    v_depart = std::max(v_depart, LateralDepartingFromEgo(true, body_rate));
  }
  if (right) {
    v_close = std::max(v_close, LateralClosingTowardEgo(false, ttc_rate));
    v_depart = std::max(v_depart, LateralDepartingFromEgo(false, body_rate));
  }
  m.v_close = std::isfinite(v_close) ? v_close : 0.0;
  m.v_depart = (std::isfinite(v_depart) && v_depart >= 0.0) ? v_depart : 0.0;
  m.ttc_lat = classified_alarm::LatTtcFromGap(m.gap_m, m.v_close,
                                              config.lat_ttc_safety_margin_m);

  m.side_coll = HasSideCollisionContact(obstacle, left, right);
  if (m.side_coll &&
      classified_alarm::HasMeaningfulTtc(obstacle.collision_info.ttc_sec)) {
    m.ttc_coll = obstacle.collision_info.ttc_sec;
  }
  m.soft_ttc = classified_alarm::PassesLatTtc(
      m.v_close, m.ttc_lat, config.min_lat_closing_mps,
      config.warning_ttc_lat_sec);
  return m;
}

bool FitArmClosingOk(bool left_side, const WorldModelObstacle& obstacle,
                     const SideSqueezeAlarmConfig& config) {
  return FitClosingTowardEgo(obstacle, left_side) >=
             config.fit_closing_min_lat_mps &&
         PassesSideCollisionTtc(obstacle, config.fit_closing_ttc_coll_sec);
}

bool SideCollBandOk(bool left_side, const WorldModelObstacle& obstacle) {
  return left_side ? obstacle.region.ego_left_high_risk_area
                   : obstacle.region.ego_right_high_risk_area;
}

double OccupancyImminentGapM(bool cutout_scenario, double ego_speed_mps,
                             const SideSqueezeAlarmConfig& config) {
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
  return cutout_scenario
             ? std::min(effective, config.cutout_side_coll_confirm_gap_m)
             : effective;
}

void AssignLedgerGap(double* gap_for_ledger, double gap_m) {
  if (gap_for_ledger != nullptr) {
    *gap_for_ledger = gap_m;
  }
}

// Shared Path E IMM predicate (Grade + hit.coll): high-risk band body contact,
// gap, cut-out confirm, then dyn TTC OR Frenet-fit arm.
bool SideCollImminentOk(bool left_side, bool allow_motion_paths,
                        bool past_imm_rear, bool side_coll_confirmed,
                        double gap_m, bool past_ego_front,
                        const WorldModelObstacle& obstacle,
                        const SideSqueezeAlarmConfig& config) {
  const bool body_coll = left_side ? HasLeftBodyCollision(obstacle)
                                   : HasRightBodyCollision(obstacle);
  if (!(allow_motion_paths && past_imm_rear && side_coll_confirmed &&
        body_coll && SideCollBandOk(left_side, obstacle) &&
        std::isfinite(gap_m) && gap_m < config.fit_closing_max_gap_m)) {
    return false;
  }
  if (FitArmClosingOk(left_side, obstacle, config)) {
    return true;
  }
  return PassesSideCollisionTtc(
      obstacle, SideCollisionTtcLimit(obstacle, config, past_ego_front));
}

RiskSeverity GradeSideSqueeze(const SideSqueezeMetrics& m,
                              const WorldModelObstacle& obstacle,
                              const SideSqueezeAlarmConfig& config,
                              bool past_ego_front, bool past_imm_rear,
                              bool allow_motion_paths, bool cutout_scenario,
                              double ego_speed_mps, double body_gap_m,
                              double corridor_gap_m, double* gap_for_ledger) {
  // Path E / D IMM: past_imm_rear is tractor rear by default, or full ego rear
  // (incl. trailer) when InferPathLaneChangeSide reports path lateral shift.
  // Path E ContourGap confirm: always in cut-out; also at low ego speed.
  const double occupancy_imminent_gap_m =
      OccupancyImminentGapM(cutout_scenario, ego_speed_mps, config);
  const bool require_body_confirm =
      RequirePathEBodyConfirm(cutout_scenario, ego_speed_mps, config);
  const bool side_coll_confirmed = BufferedSideCollConfirmed(
      require_body_confirm, body_gap_m, occupancy_imminent_gap_m);
  const bool close_side_collision =
      SideCollImminentOk(true, allow_motion_paths, past_imm_rear,
                         side_coll_confirmed, m.gap_m, past_ego_front, obstacle,
                         config) ||
      SideCollImminentOk(false, allow_motion_paths, past_imm_rear,
                         side_coll_confirmed, m.gap_m, past_ego_front, obstacle,
                         config);
  if (close_side_collision) {
    AssignLedgerGap(gap_for_ledger, m.gap_m);
    return RiskSeverity::IMMINENT;
  }
  if (past_imm_rear &&
      OccupancyGapEligible(body_gap_m, occupancy_imminent_gap_m)) {
    AssignLedgerGap(gap_for_ledger, body_gap_m);
    return RiskSeverity::IMMINENT;
  }

  // WARNING occupancy may use the forward high-risk corridor ContourGap.
  const bool warning_gap =
      OccupancyGapEligible(corridor_gap_m, config.warning_gap_m) &&
      m.v_depart <= config.warning_max_lat_departing_mps;
  if (m.soft_ttc || warning_gap) {
    AssignLedgerGap(gap_for_ledger, warning_gap ? corridor_gap_m : m.gap_m);
    return RiskSeverity::WARNING;
  }
  AssignLedgerGap(gap_for_ledger, m.gap_m);
  return RiskSeverity::NONE;
}

// Shared flags. Inward heading and which side the target sits on are computed
// inside the path that reads them.
struct SidePathInput {
  bool side_area = false;
  bool high_risk = false;
  bool dwell = false;
};

// C. Wide side band, soft lateral TTC, inward heading, and closing speed.
// gap_ok is the shared warning-occupancy bit also used by gap_hit.
bool HitSoft(bool left_side, const SidePathInput& side,
             bool allow_motion_paths, bool soft_ttc, bool gap_ok,
             const WorldModelObstacle& obstacle,
             const SideSqueezeAlarmConfig& config) {
  const double ttc_rate = EffectiveLatTtcRate(obstacle, config);
  const bool inward =
      PassesSideInwardHeading(left_side, obstacle, config, gap_ok);
  return allow_motion_paths && soft_ttc && side.side_area && inward &&
         LateralClosingTowardEgo(left_side, ttc_rate) >=
             config.min_lat_closing_mps;
}

// D. High-risk band. gap_hit already includes motion, grade, and occupancy.
bool HitGap(bool left_side, const SidePathInput& side, bool gap_hit,
            const WorldModelObstacle& obstacle,
            const SideSqueezeAlarmConfig& config) {
  const bool on_side = left_side
                           ? OnLeftSide(obstacle, side.side_area, side.high_risk)
                           : OnRightSide(obstacle, side.side_area, side.high_risk);
  const double vel_y_rel = EffectiveVelYRel(obstacle);
  return gap_hit && side.high_risk && on_side &&
         LateralDepartingFromEgo(left_side, vel_y_rel) <=
             config.warning_max_lat_departing_mps;
}

// A. Wide-side dwell pulse. Timer update sits in Execute before the motion
// veto. ContourGap presence_max gates both A and B.
bool HitDwell(const SidePathInput& side, bool presence_gap_ok) {
  return side.dwell && presence_gap_ok;
}

// B. Wide-side turn intent. intent_side is resolved once per frame. The
// motion-veto skip also keeps a target when that side is set, so this path
// can still run while C–E are off.
bool HitSignal(bool left_side, const SidePathInput& side, bool presence_gap_ok,
               lane_intent::LaneChangeSide intent_side) {
  return side.side_area && presence_gap_ok &&
         intent_side == (left_side ? lane_intent::LaneChangeSide::kLeft
                                   : lane_intent::LaneChangeSide::kRight);
}

// A/B ContourGap gate: same CurrentOverlapGap as D-WARN. <=0 disables.
bool PresenceGapOk(double corridor_gap_m, double presence_max_gap_m) {
  if (!(presence_max_gap_m > 0.0)) {
    return true;
  }
  return OccupancyGapEligible(corridor_gap_m, presence_max_gap_m);
}

bool SideFired(const SideHit& hit, bool side_area) {
  // coll already requires high_risk inside SideCollImminentOk / SideCollBandOk.
  return (side_area && hit.soft) || hit.coll || hit.gap || hit.dwell ||
         hit.signal_hr;
}

SidePathInput MakeSidePathInput(bool side_area, bool high_risk, bool dwell) {
  SidePathInput in;
  in.side_area = side_area;
  in.high_risk = high_risk;
  in.dwell = dwell;
  return in;
}

// One side's A–E predicates. Left/right only flip the side-sensitive gates.
SideHit EvaluateSideHit(bool left_side, const SidePathInput& side,
                        bool allow_motion_paths, bool soft_ttc, bool gap_ok,
                        bool gap_hit, bool past_imm_rear,
                        bool side_coll_confirmed, double gap_m,
                        bool past_ego_front, bool presence_gap_ok,
                        lane_intent::LaneChangeSide intent_side,
                        const WorldModelObstacle& obstacle,
                        const SideSqueezeAlarmConfig& config) {
  SideHit hit;
  hit.soft = HitSoft(left_side, side, allow_motion_paths, soft_ttc, gap_ok,
                     obstacle, config);
  hit.gap = HitGap(left_side, side, gap_hit, obstacle, config);
  hit.coll = SideCollImminentOk(left_side, allow_motion_paths, past_imm_rear,
                                side_coll_confirmed, gap_m, past_ego_front,
                                obstacle, config);
  hit.dwell = HitDwell(side, presence_gap_ok);
  hit.signal_hr = HitSignal(left_side, side, presence_gap_ok, intent_side);
  return hit;
}

void LogMotionVeto(const char* tag, uint32_t id, bool crossing,
                   bool lon_departing, const WorldModelObstacle& obstacle,
                   const EgoState& ego, double lon_gap_rate) {
  ADEBUG << "side squeeze " << tag << " id=" << id
         << (crossing ? " crossing" : "")
         << (lon_departing ? " lon_depart" : "") << " hd="
         << MetricStr(classified_alarm::HeadingAbsDiffDeg(obstacle, ego))
         << " vxr=" << MetricStr(obstacle.vel_x_rel)
         << " gap_rate=" << MetricStr(lon_gap_rate);
}

SideSqueezeGate ResolveGate(const SideHit& left, const SideHit& right,
                            bool soft_ttc, bool allow_motion_paths,
                            bool gap_hit, bool imminent_gap, bool past_ego_front,
                            const WorldModelObstacle& obstacle,
                            const SideSqueezeAlarmConfig& config) {
  if (left.coll || right.coll) {
    if (PassesSideCollisionTtc(
            obstacle,
            BaseSideCollisionTtcLimit(obstacle, config, past_ego_front))) {
      return SideSqueezeGate::kImminentColl;
    }
    const bool fit_arm =
        (left.coll && FitArmClosingOk(true, obstacle, config)) ||
        (right.coll && FitArmClosingOk(false, obstacle, config));
    if (fit_arm) {
      return SideSqueezeGate::kFitColl;
    }
    return SideSqueezeGate::kDrivingColl;
  }
  if (imminent_gap) {
    return SideSqueezeGate::kImminentGap;
  }
  if (soft_ttc && allow_motion_paths) {
    return SideSqueezeGate::kTtcLat;
  }
  if (gap_hit) {
    return SideSqueezeGate::kWarningGap;
  }
  if (left.dwell || right.dwell) {
    return SideSqueezeGate::kHrDwell;
  }
  if (left.signal_hr || right.signal_hr) {
    return SideSqueezeGate::kSignalHr;
  }
  return SideSqueezeGate::kNone;
}

bool BetterCandidate(const SideSqueezePick& cand, const SideSqueezePick& best) {
  const int p = RiskSeverityPriority(cand.severity);
  const int bp = RiskSeverityPriority(best.severity);
  if (p != bp) {
    return p > bp;
  }
  const double ttc_a = FiniteOrInf(cand.ttc_lat);
  const double ttc_b = FiniteOrInf(best.ttc_lat);
  if (ttc_a != ttc_b) {
    return ttc_a < ttc_b;
  }
  return FiniteOrInf(cand.gap_m) < FiniteOrInf(best.gap_m);
}

const char* MissReason(std::size_t processed_n, bool raw_hit, bool active) {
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

std::string BuildSideSqueezeStatus(bool active, const SideSqueezePick& best,
                                   bool hit_left, bool hit_right,
                                   std::size_t consecutive_hit_frames,
                                   std::size_t required_frames,
                                   std::size_t processed_n, bool raw_hit) {
  std::string info;
  info.reserve(160);
  info += "side squeeze: active=";
  info += classified_alarm::Yn(active);
  info += " sev=";
  info += SeverityName(best.severity);
  info += " side=";
  info += SideLabel(hit_left, hit_right);
  info += " id=";
  info += std::to_string(best.id);
  info += " gate=";
  info += GateName(best.gate);
  info += " gap=";
  info += MetricStr(best.gap_m);
  info += " v_close=";
  info += MetricStr(best.v_close);
  if (std::isfinite(best.ttc_lat)) {
    info += " ttc_lat=";
    info += MetricStr(best.ttc_lat);
  }
  info += " consec=";
  info += std::to_string(consecutive_hit_frames);
  info += "/";
  info += std::to_string(required_frames);
  if (!active) {
    info += " miss=";
    info += MissReason(processed_n, raw_hit, active);
  }
  return info;
}

}  // namespace

SideSqueezeAlarmTask::SideSqueezeAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideSqueezeAlarmTask";
}

bool SideSqueezeAlarmTask::Init() { return true; }

void SideSqueezeAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
  high_risk_dwell_first_sec_.clear();
  high_risk_dwell_reported_ids_.clear();
  cutout_hold_until_sec_.clear();
}

bool SideSqueezeAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideSqueezeAlarmConfig config;
  EgoGeometryConfig ego_geometry;
  LaneDeviationConfig lane_deviation;
  double ego_half_width_m = 1.3;
  double high_risk_front_extend_m = 8.0;
  bool allow_non_primary_imminent_control = false;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.side_squeeze;
    allow_non_primary_imminent_control =
        root.classified_risk.allow_non_primary_imminent_control;
    ego_geometry = root.ego_geometry;
    lane_deviation = root.lane_deviation;
    ego_half_width_m = ego_geometry.ego_half_width_m;
    high_risk_front_extend_m = root.ego_region_map.high_risk_front_extend_m;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->side_squeeze_warn;
  alarm->active = false;

  if (!config.enabled) {
    Reset();
    ADEBUG << "side squeeze: enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "side squeeze: miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  // Path E / D-IMM rear gate: tractor rear by default; full ego rear (incl.
  // trailer) when InferPathLaneChangeSide reports path lateral shift.
  // ContourGap / lon-depart / A-B still use trailer-expanded ego_rear_x.
  const double tractor_rear_x = -ego_geometry.ego_rear_offset_m;
  double ego_rear_x = tractor_rear_x;
  double ego_front_x = ego_geometry.ego_front_offset_m;
  EgoLonExtent(frame->world_model().QueryEgoRegionMap(), ego_geometry,
               &ego_rear_x, &ego_front_x);
  const bool path_lat_shift =
      lane_intent::InferPathLaneChangeSide(
          *frame, lane_deviation.path_lateral_eps_m,
          lane_deviation.path_sample_s_min_m,
          lane_deviation.path_sample_s_max_m) !=
      lane_intent::LaneChangeSide::kNone;
  const double imm_rear_x = path_lat_shift ? ego_rear_x : tractor_rear_x;
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const EgoRegionMap& regions = frame->world_model().QueryEgoRegionMap();

  const RiskConfig risk_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config().risk
          : RiskConfig{};
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           risk_config.confirmation_max_gap_sec);
  const double now_sec = frame->timestamp_sec();
  // B: one turn side for the frame. HitSignal owns the left/right compare.
  const lane_intent::LaneChangeSide intent_side =
      lane_intent::ResolveSignalOrLeadSide(*frame);

  std::unordered_set<uint64_t> dwell_seen;
  std::unordered_set<uint32_t> cutout_hold_seen;
  bool raw_hit = false;
  bool hit_left = false;
  bool hit_right = false;
  SideSqueezePick best;

  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }
    const bool left_area = classified_alarm::InSideArea(obstacle, true);
    const bool right_area = classified_alarm::InSideArea(obstacle, false);
    const bool left_high_risk =
        classified_alarm::InHighRiskSideArea(obstacle, true);
    const bool right_high_risk =
        classified_alarm::InHighRiskSideArea(obstacle, false);
    if (!left_area && !right_area && !left_high_risk && !right_high_risk) {
      continue;
    }

    double obstacle_rear_x = 0.0;
    double obstacle_front_x = 0.0;
    const bool has_lon_extent =
        ObstacleLonExtent(obstacle, ego, &obstacle_rear_x, &obstacle_front_x);

    // IMMINENT occupancy / cut-out confirm: body ContourGap only.
    // WARNING occupancy + A/B presence: may include forward high-risk corridor.
    const double body_gap_m = CurrentOverlapGap(
        obstacle, ego, regions, ego_rear_x, ego_front_x, ego_half_width_m,
        /*high_risk_front_extend_m=*/0.0);
    const double corridor_gap_m = CurrentOverlapGap(
        obstacle, ego, regions, ego_rear_x, ego_front_x, ego_half_width_m,
        high_risk_front_extend_m);
    const bool presence_gap_ok =
        PresenceGapOk(corridor_gap_m, config.presence_max_gap_m);

    // A: count dwell while in wide side band and ContourGap within presence max.
    const bool left_dwell = UpdateHighRiskDwell(
        obstacle.id, left_area && presence_gap_ok, true, now_sec,
        config.high_risk_dwell_sec, high_risk_dwell_reported_ids_,
        &high_risk_dwell_first_sec_, &dwell_seen);
    const bool right_dwell = UpdateHighRiskDwell(
        obstacle.id, right_area && presence_gap_ok, false, now_sec,
        config.high_risk_dwell_sec, high_risk_dwell_reported_ids_,
        &high_risk_dwell_first_sec_, &dwell_seen);

    const bool crossing = IsCrossingHeading(obstacle, ego, config);
    double lon_gap_rate = 0.0;
    const bool lon_departing = IsLongitudinallyDeparting(
        obstacle, ego, ego_rear_x, ego_front_x, config.min_lon_departing_mps,
        &lon_gap_rate);
    // Crossing / lon-depart turns C–E off. Keep the target when A has elapsed
    // or B still has a turn side; otherwise both presence paths are impossible.
    const bool allow_motion_paths = !(crossing || lon_departing);
    const bool dwell_elapsed = left_dwell || right_dwell;
    const bool signal_possible =
        intent_side != lane_intent::LaneChangeSide::kNone && presence_gap_ok;
    if (!allow_motion_paths && !dwell_elapsed && !signal_possible) {
      LogMotionVeto("skip", obstacle.id, crossing, lon_departing, obstacle, ego,
                    lon_gap_rate);
      continue;
    }
    if (!allow_motion_paths) {
      LogMotionVeto("skip-motion", obstacle.id, crossing, lon_departing,
                    obstacle, ego, lon_gap_rate);
    }

    const bool grade_left = left_area || left_high_risk;
    const bool grade_right = right_area || right_high_risk;

    const bool past_ego_front = has_lon_extent && obstacle_front_x > ego_front_x;
    const bool past_imm_rear =
        has_lon_extent && obstacle_front_x > imm_rear_x + kEps;
    const bool cutout_scenario = ResolveCutoutScenario(
        has_lon_extent, ego_front_x, obstacle_rear_x, obstacle_front_x,
        ego_speed_mps, obstacle, config, now_sec, &cutout_hold_until_sec_,
        &cutout_hold_seen);
    const double occupancy_imminent_gap_m =
        OccupancyImminentGapM(cutout_scenario, ego_speed_mps, config);
    const bool require_body_confirm =
        RequirePathEBodyConfirm(cutout_scenario, ego_speed_mps, config);

    const SideSqueezeMetrics metrics = MeasureSideSqueeze(
        obstacle, grade_left, grade_right, config, ego_half_width_m);
    double gap_m = metrics.gap_m;
    RiskSeverity severity = GradeSideSqueeze(
        metrics, obstacle, config, past_ego_front, past_imm_rear,
        allow_motion_paths, cutout_scenario, ego_speed_mps, body_gap_m,
        corridor_gap_m, &gap_m);

    const bool gap_ok =
        OccupancyGapEligible(corridor_gap_m, config.warning_gap_m);
    const bool gap_hit = allow_motion_paths &&
                         severity != RiskSeverity::NONE && gap_ok;
    const bool side_coll_confirmed = BufferedSideCollConfirmed(
        require_body_confirm, body_gap_m, occupancy_imminent_gap_m);

    const SidePathInput left_in =
        MakeSidePathInput(left_area, left_high_risk, left_dwell);
    const SidePathInput right_in =
        MakeSidePathInput(right_area, right_high_risk, right_dwell);
    const SideHit left = EvaluateSideHit(
        true, left_in, allow_motion_paths, metrics.soft_ttc, gap_ok, gap_hit,
        past_imm_rear, side_coll_confirmed, gap_m, past_ego_front,
        presence_gap_ok, intent_side, obstacle, config);
    const SideHit right = EvaluateSideHit(
        false, right_in, allow_motion_paths, metrics.soft_ttc, gap_ok, gap_hit,
        past_imm_rear, side_coll_confirmed, gap_m, past_ego_front,
        presence_gap_ok, intent_side, obstacle, config);

    const bool left_hit = SideFired(left, left_area);
    const bool right_hit = SideFired(right, right_area);
    if (left.gap || right.gap) {
      gap_m = (past_imm_rear &&
               OccupancyGapEligible(body_gap_m, occupancy_imminent_gap_m))
                  ? body_gap_m
                  : corridor_gap_m;
    }
    if (!(left_hit || right_hit)) {
      continue;
    }
    if (severity == RiskSeverity::NONE) {
      // A/B (dwell / turn-intent) grade as WARNING when motion paths are off.
      severity = RiskSeverity::WARNING;
    }

    const SideSqueezeGate gate = ResolveGate(
        left, right, metrics.soft_ttc, allow_motion_paths, gap_hit,
        past_imm_rear &&
            OccupancyGapEligible(body_gap_m, occupancy_imminent_gap_m),
        past_ego_front, obstacle, config);

    ADEBUG << "side squeeze cand id=" << obstacle.id
           << " s=" << MetricStr(obstacle.sl_coordinate.SL_s)
           << " l=" << MetricStr(obstacle.sl_coordinate.SL_l)
           << " area=" << SideLabel(left_area, right_area)
           << " gate=" << GateName(gate) << " sev=" << SeverityName(severity)
           << " gap=" << MetricStr(gap_m)
           << " v_close=" << MetricStr(metrics.v_close)
           << " ttc_lat=" << MetricStr(metrics.ttc_lat);

    raw_hit = true;
    if (!confirmation_.Observe(obstacle.id, required_frames)) {
      continue;
    }

    // Consume dwell after confirmation so the same ID only pulses once.
    if (left_dwell || right_dwell) {
      high_risk_dwell_reported_ids_.insert(obstacle.id);
    }

    hit_left = hit_left || left_hit;
    hit_right = hit_right || right_hit;

    SideSqueezePick cand;
    cand.severity = severity;
    cand.gap_m = gap_m;
    cand.body_gap_m = body_gap_m;
    cand.ttc_lat = metrics.ttc_lat;
    cand.ttc_coll = metrics.ttc_coll;
    cand.v_close = metrics.v_close;
    cand.id = obstacle.id;
    cand.gate = gate;
    cand.cutout = cutout_scenario;
    cand.lon_departing = lon_departing;
    cand.lon_gap_rate = lon_gap_rate;
    if (BetterCandidate(cand, best)) {
      best = cand;
    }
  }

  confirmation_.EndFrame();
  for (auto it = high_risk_dwell_first_sec_.begin();
       it != high_risk_dwell_first_sec_.end();) {
    if (dwell_seen.find(it->first) == dwell_seen.end()) {
      it = high_risk_dwell_first_sec_.erase(it);
    } else {
      ++it;
    }
  }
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
    const WorldModelObstacle* best_obs =
        classified_alarm::FindProcessedObstacle(processed, best.id);
    ObstacleNearDebugFields near_dbg;
    near_dbg.gate = GateName(best.gate);
    if (IsCollisionGate(best.gate) && best_obs != nullptr) {
      near_dbg.contact = classified_alarm::ContactRegionName(
          best_obs->collision_info.contact_region);
      if (std::isfinite(best.ttc_coll)) {
        near_dbg.ttc_coll_sec = best.ttc_coll;
      }
    }
    if (std::isfinite(best.body_gap_m)) {
      near_dbg.body_gap_m = best.body_gap_m;
    }
    near_dbg.has_cutout = true;
    near_dbg.cutout = best.cutout;
    near_dbg.imm_rear_mode = path_lat_shift ? "ego" : "tractor";
    near_dbg.lon_departing = best.lon_departing;
    if (best.lon_departing) {
      near_dbg.has_lon_gap_rate = true;
      near_dbg.lon_gap_rate_mps = best.lon_gap_rate;
    }
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::SIDE_SQUEEZE, best.severity, "side_squeeze",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true, best_obs, std::nullopt, best.gap_m, best.ttc_lat,
        best.v_close, nullptr, near_dbg, allow_non_primary_imminent_control);
  }

  classified_alarm::LogClassifiedStatus(
      alarm->active,
      BuildSideSqueezeStatus(alarm->active, best, hit_left, hit_right,
                             consecutive_hit_frames_, required_frames,
                             processed_n, raw_hit));
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
