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
#include "common/risk/risk_ordering.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/lane_deviation_side.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kEps = 1.0e-3;

// side: 0 = left, 1 = right.
uint64_t HighRiskDwellKey(uint32_t obstacle_id, bool left_side) {
  return (static_cast<uint64_t>(obstacle_id) << 1) | (left_side ? 0u : 1u);
}

bool UpdateHighRiskDwell(uint32_t obstacle_id, bool in_high_risk, bool left_side,
                         double now_sec, double dwell_sec,
                         std::unordered_map<uint64_t, double>* first_sec,
                         std::unordered_set<uint64_t>* seen) {
  if (first_sec == nullptr || seen == nullptr || !std::isfinite(now_sec) ||
      !(dwell_sec > 0.0)) {
    return false;
  }
  const uint64_t key = HighRiskDwellKey(obstacle_id, left_side);
  if (!in_high_risk) {
    return false;
  }
  seen->insert(key);
  const auto inserted = first_sec->emplace(key, now_sec);
  const double first = inserted.first->second;
  return (now_sec - first) > dwell_sec;
}

using classified_alarm::EgoLonExtent;
using classified_alarm::ExpandX;
using classified_alarm::HasBoxCorners;
using classified_alarm::IsLongitudinallyDeparting;
using classified_alarm::MetricStr;
using classified_alarm::ObstacleLonExtent;
using classified_alarm::SeverityName;
using classified_alarm::SideGapM;
using classified_alarm::SideLabel;

double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

double LateralDepartingFromEgo(bool left_side, double vel_y_rel) {
  return -LateralClosingTowardEgo(left_side, vel_y_rel);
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

// A body already inside the ego front driving area is squeezing into the ego
// path, so it gets the wider intruding ceiling. It never tightens the base.
double SideCollisionTtcLimit(const WorldModelObstacle& obstacle,
                             const SideSqueezeAlarmConfig& config,
                             bool past_ego_front) {
  const double limit = BaseSideCollisionTtcLimit(obstacle, config, past_ego_front);
  return obstacle.region.front_driving_area &&
                 config.intruding_ttc_coll_sec > 0.0
             ? std::max(limit, config.intruding_ttc_coll_sec)
             : limit;
}

// History-fit l_dot toward ego on that side; NaN without a valid Frenet fit.
double FitClosingTowardEgo(const WorldModelObstacle& obstacle, bool left_side) {
  const auto& fit = obstacle.frenet_fit;
  if (obstacle.is_static || !fit.valid || fit.mode != "FRENET" ||
      !std::isfinite(fit.l_dot)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return LateralClosingTowardEgo(left_side, fit.l_dot);
}

// Static prediction objects keep residual vy / SL_l_dot; TTC must not treat
// that as a squeeze. Occupancy still uses the parked-car gap path.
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

// Occupancy is a positive hug band. Negative clearance means the corner is
// already inside the ego half-width, which is not a squeeze occupancy hit.
bool OccupancyGapEligible(double gap_m, double max_gap_m) {
  return std::isfinite(gap_m) && gap_m >= 0.0 && gap_m <= max_gap_m;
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

// Min |y|-half_w of the four corners that sit in that side's high-risk
// polygon. Empty polygon (unit tests): region flag + same-side y.
double HighRiskCornerMinClearance(const WorldModelObstacle& obstacle,
                                  const EgoState& ego,
                                  const EgoRegionMap& regions, bool left_side,
                                  double ego_half_width_m) {
  const geometry::Polygon2D& zone =
      left_side ? regions.ego_left_high_risk_area
                : regions.ego_right_high_risk_area;
  const bool have_zone = zone.size() >= 3U;
  const bool flag = left_side ? obstacle.region.ego_left_high_risk_area
                              : obstacle.region.ego_right_high_risk_area;
  if (!have_zone && !flag) {
    return std::numeric_limits<double>::infinity();
  }
  const double half = std::max(0.0, ego_half_width_m);
  double min_gap = std::numeric_limits<double>::infinity();
  for (const auto& p : ObstacleCornersEgo(obstacle, ego)) {
    if (!geometry::IsFinitePoint(p)) {
      continue;
    }
    const bool in_zone =
        have_zone ? geometry::IsPointInsidePolygon(p, zone)
                  : (left_side ? p.y > kEps : p.y < -kEps);
    if (!in_zone) {
      continue;
    }
    const double clearance = left_side ? (p.y - half) : (-p.y - half);
    min_gap = std::min(min_gap, clearance);
  }
  return min_gap;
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

double CurrentOverlapGap(const WorldModelObstacle& obstacle, const EgoState& ego,
                         const EgoRegionMap& regions, double rear_x,
                         double front_x, double half_width) {
  using geometry::Polygon2D;
  auto box = geometry::BuildOrientedBox(
      {obstacle.x, obstacle.y}, obstacle.heading,
      obstacle.length * 0.5, obstacle.width * 0.5);
  if (HasBoxCorners(obstacle.box_corners)) {
    const auto& c = obstacle.box_corners;
    box = {{c.box_lt_x, c.box_lt_y}, {c.box_rt_x, c.box_rt_y},
           {c.box_rb_x, c.box_rb_y}, {c.box_lb_x, c.box_lb_y}};
  }
  for (auto& p : box) {
    const double dx = p.x - ego.loc_x;
    const double dy = p.y - ego.loc_y;
    p.x = dx * std::cos(ego.loc_heading) + dy * std::sin(ego.loc_heading);
    p.y = -dx * std::sin(ego.loc_heading) + dy * std::cos(ego.loc_heading);
  }
  auto slice = [](const Polygon2D& polygon, double x, double* low, double* high) {
    *low = std::numeric_limits<double>::infinity();
    *high = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < polygon.size(); ++i) {
      const auto& a = polygon[i];
      const auto& b = polygon[(i + 1) % polygon.size()];
      if (x < std::min(a.x, b.x) - 1e-9 ||
          x > std::max(a.x, b.x) + 1e-9) continue;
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
  const Polygon2D fallback = {{rear_x, half_width}, {front_x, half_width},
                             {front_x, -half_width}, {rear_x, -half_width}};
  double gap = std::numeric_limits<double>::infinity();
  auto compare = [&](const Polygon2D& body) {
    if (body.empty()) return;
    double obs_min = std::numeric_limits<double>::infinity();
    double obs_max = -obs_min;
    double body_min = obs_min;
    double body_max = obs_max;
    for (const auto& p : box) ExpandX(p.x, &obs_min, &obs_max);
    for (const auto& p : body) ExpandX(p.x, &body_min, &body_max);
    if (std::min(obs_max, body_max) <= std::max(obs_min, body_min)) return;
    auto sample = [&](double x) {
      double ol, oh, el, eh;
      if (slice(box, x, &ol, &oh) && slice(body, x, &el, &eh)) {
        gap = std::min(gap, obstacle.sl_coordinate.SL_l >= 0.0
                               ? ol - eh : el - oh);
      }
    };
    for (const auto& p : box) sample(p.x);
    for (const auto& p : body) sample(p.x);
  };
  if (regions.tractor_polygon.empty()) compare(fallback);
  else compare(regions.tractor_polygon);
  compare(regions.trailer_polygon);
  return gap;
}

RiskSeverity GradeSideSqueeze(const WorldModelObstacle& obstacle, bool left,
                              bool right, const SideSqueezeAlarmConfig& config,
                              double ego_half_width_m, bool past_ego_front,
                              bool past_ego_rear,
                              double occupancy_gap_m,
                              double* gap_m_out,
                              double* v_close_out, double* ttc_lat_out) {
  double gap_m = SideGapM(obstacle, ego_half_width_m);
  if (!std::isfinite(gap_m)) {
    gap_m = std::numeric_limits<double>::infinity();
  }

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
  if (!std::isfinite(v_close)) {
    v_close = 0.0;
  }
  if (!std::isfinite(v_depart) || v_depart < 0.0) {
    v_depart = 0.0;
  }

  const double ttc_lat = classified_alarm::LatTtcFromGap(
      gap_m, v_close, config.lat_ttc_safety_margin_m);

  if (gap_m_out != nullptr) {
    *gap_m_out = gap_m;
  }
  if (v_close_out != nullptr) {
    *v_close_out = v_close;
  }
  if (ttc_lat_out != nullptr) {
    *ttc_lat_out = ttc_lat;
  }

  const bool side_coll = HasSideCollisionContact(obstacle, left, right);
  double ttc_coll = std::numeric_limits<double>::infinity();
  if (side_coll &&
      classified_alarm::HasMeaningfulTtc(obstacle.collision_info.ttc_sec)) {
    ttc_coll = obstacle.collision_info.ttc_sec;
  }

  const double collision_ttc_limit =
      SideCollisionTtcLimit(obstacle, config, past_ego_front);
  const bool close_side_collision = side_coll && past_ego_rear &&
                                    std::isfinite(gap_m) &&
                                    gap_m < config.side_coll_max_gap_m &&
                                    std::isfinite(ttc_coll) &&
                                    ttc_coll < collision_ttc_limit;
  if (close_side_collision) {
    return RiskSeverity::IMMINENT;
  }
  if (OccupancyGapEligible(occupancy_gap_m, config.imminent_gap_m)) {
    if (gap_m_out != nullptr) *gap_m_out = occupancy_gap_m;
    return RiskSeverity::IMMINENT;
  }

  const bool soft_ttc = classified_alarm::PassesLatTtc(
      v_close, ttc_lat, config.min_lat_closing_mps, config.warning_ttc_lat_sec);
  // Occupancy can warn stationary or slowly departing vehicles.
  // Reject negative body clearance and fast departures.
  const bool warning_gap =
      OccupancyGapEligible(occupancy_gap_m, config.warning_gap_m) &&
      v_depart <= config.warning_max_lat_departing_mps;
  if (soft_ttc || warning_gap) {
    return RiskSeverity::WARNING;
  }
  return RiskSeverity::NONE;
}

bool BetterCandidate(RiskSeverity severity, double gap_m, double ttc_lat,
                     RiskSeverity best_severity, double best_gap,
                     double best_ttc_lat) {
  const int p = RiskSeverityPriority(severity);
  const int bp = RiskSeverityPriority(best_severity);
  if (p != bp) {
    return p > bp;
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

void SideSqueezeAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
  fit_closing_confirmation_.Reset();
  high_risk_dwell_first_sec_.clear();
}

bool SideSqueezeAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVehicle(obstacle) &&
         classified_alarm::InSideArea(obstacle, true);
}

bool SideSqueezeAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVehicle(obstacle) &&
         classified_alarm::InSideArea(obstacle, false);
}

bool SideSqueezeAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideSqueezeAlarmConfig config;
  EgoGeometryConfig ego_geometry;
  double ego_half_width_m = 1.3;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.side_squeeze;
    ego_geometry = root.ego_geometry;
    ego_half_width_m = ego_geometry.ego_half_width_m;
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
  double ego_rear_x = -ego_geometry.ego_rear_offset_m;
  double ego_front_x = ego_geometry.ego_front_offset_m;
  EgoLonExtent(frame->world_model().QueryEgoRegionMap(), ego_geometry,
               &ego_rear_x, &ego_front_x);
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();

  const RiskConfig risk_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config().risk
          : RiskConfig{};
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           risk_config.confirmation_max_gap_sec);
  fit_closing_confirmation_.BeginFrame(frame->timestamp_sec(),
                                       risk_config.confirmation_max_gap_sec);
  const std::size_t fit_closing_frames =
      classified_alarm::RequiredFrames(config.fit_closing_consecutive_frames);
  const double now_sec = frame->timestamp_sec();
  const bool presence_intent_or = config.presence_intent_or_enabled;
  if (!presence_intent_or) {
    high_risk_dwell_first_sec_.clear();
  }
  const lane_intent::LaneChangeSide intent_side =
      presence_intent_or ? lane_intent::ResolveSignalOrLeadSide(*frame)
                         : lane_intent::LaneChangeSide::kNone;
  std::unordered_set<uint64_t> dwell_seen;
  bool raw_hit = false;
  bool hit_left = false;
  bool hit_right = false;
  uint32_t hit_id = 0;
  RiskSeverity best_severity = RiskSeverity::NONE;
  double best_gap = std::numeric_limits<double>::infinity();
  double best_ttc_lat = std::numeric_limits<double>::infinity();
  double best_v_close = 0.0;
  const char* best_gate = "-";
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
    // Dwell tracks high-risk presence only (before crossing / lon filters).
    const bool left_dwell =
        presence_intent_or &&
        UpdateHighRiskDwell(obstacle.id, left_high_risk, true, now_sec,
                            config.high_risk_dwell_sec,
                            &high_risk_dwell_first_sec_, &dwell_seen);
    const bool right_dwell =
        presence_intent_or &&
        UpdateHighRiskDwell(obstacle.id, right_high_risk, false, now_sec,
                            config.high_risk_dwell_sec,
                            &high_risk_dwell_first_sec_, &dwell_seen);
    if (!left_area && !right_area && !left_high_risk && !right_high_risk) {
      continue;
    }

    const bool crossing = IsCrossingHeading(obstacle, ego, config);
    double lon_gap_rate = 0.0;
    const bool lon_departing = IsLongitudinallyDeparting(
        obstacle, ego, ego_rear_x, ego_front_x, config.min_lon_departing_mps,
        &lon_gap_rate);
    // Dwell / turn-intent OR arms still fire under crossing or lon-depart.
    const bool allow_motion_paths = !(crossing || lon_departing);
    if (!allow_motion_paths && !left_dwell && !right_dwell &&
        intent_side == lane_intent::LaneChangeSide::kNone) {
      ADEBUG << "side squeeze skip id=" << obstacle.id
             << (crossing ? " crossing" : "")
             << (lon_departing ? " lon_depart" : "")
             << " hd="
             << MetricStr(classified_alarm::HeadingAbsDiffDeg(obstacle, ego))
             << " vxr=" << MetricStr(obstacle.vel_x_rel)
             << " gap_rate=" << MetricStr(lon_gap_rate);
      continue;
    }
    if (!allow_motion_paths) {
      ADEBUG << "side squeeze skip-motion id=" << obstacle.id
             << (crossing ? " crossing" : "")
             << (lon_departing ? " lon_depart" : "")
             << " hd="
             << MetricStr(classified_alarm::HeadingAbsDiffDeg(obstacle, ego))
             << " vxr=" << MetricStr(obstacle.vel_x_rel)
             << " gap_rate=" << MetricStr(lon_gap_rate);
    }

    double gap_m = 0.0;
    double v_close = 0.0;
    double ttc_lat = 0.0;
    // Side occupancy: prefer region map; SL as fallback for soft/gap metrics.
    const double sl_l = obstacle.sl_coordinate.SL_l;
    const bool on_left =
        left_area || left_high_risk ||
        (std::isfinite(sl_l) && sl_l > kEps) ||
        ((!std::isfinite(sl_l) || std::fabs(sl_l) < kEps) &&
         std::isfinite(obstacle.y) && obstacle.y > kEps);
    const bool on_right =
        right_area || right_high_risk ||
        (std::isfinite(sl_l) && sl_l < -kEps) ||
        ((!std::isfinite(sl_l) || std::fabs(sl_l) < kEps) &&
         std::isfinite(obstacle.y) && obstacle.y < -kEps);

    // Grade needs the active side so v_depart works for high-risk-only
    // occupancy (left_area/right_area may both be false).
    const bool grade_left = left_area || left_high_risk;
    const bool grade_right = right_area || right_high_risk;
    double obstacle_rear_x = 0.0;
    double obstacle_front_x = 0.0;
    // Current box extent in the ego frame, never a predicted future box.
    const bool has_lon_extent =
        ObstacleLonExtent(obstacle, ego, &obstacle_rear_x, &obstacle_front_x);
    const bool past_ego_front = has_lon_extent && obstacle_front_x > ego_front_x;
    const bool past_ego_rear =
        has_lon_extent && obstacle_front_x > ego_rear_x + kEps;
    const double overlap_gap_m = CurrentOverlapGap(
        obstacle, ego, frame->world_model().QueryEgoRegionMap(), ego_rear_x,
        ego_front_x, ego_half_width_m);
    RiskSeverity severity = GradeSideSqueeze(
        obstacle, grade_left, grade_right, config, ego_half_width_m,
        past_ego_front, past_ego_rear,
        overlap_gap_m, &gap_m,
        &v_close, &ttc_lat);

    const double vel_y_rel = EffectiveVelYRel(obstacle);
    const double ttc_rate = EffectiveLatTtcRate(obstacle, config);
    const bool soft_ttc = classified_alarm::PassesLatTtc(
        v_close, ttc_lat, config.min_lat_closing_mps, config.warning_ttc_lat_sec);
    const bool gap_ok = OccupancyGapEligible(overlap_gap_m, config.warning_gap_m);
    const double abs_body_deg =
        std::fabs(classified_alarm::PathRelativeHeading(obstacle)) /
        classified_alarm::kDegToRad;
    const bool same_dir_heading = abs_body_deg <= 90.0;
    const bool inward_L =
        gap_ok ||
        (same_dir_heading
             ? classified_alarm::PassesInwardHeadingBoth(
                   true, obstacle, config.min_inward_heading_deg)
             : classified_alarm::PassesOncomingHeadingBoth(
                   true, obstacle, config.min_inward_heading_deg,
                   config.crossing_heading_min_deg));
    const bool inward_R =
        gap_ok ||
        (same_dir_heading
             ? classified_alarm::PassesInwardHeadingBoth(
                   false, obstacle, config.min_inward_heading_deg)
             : classified_alarm::PassesOncomingHeadingBoth(
                   false, obstacle, config.min_inward_heading_deg,
                   config.crossing_heading_min_deg));
    const bool left_soft =
        allow_motion_paths && soft_ttc && left_area && inward_L &&
        LateralClosingTowardEgo(true, ttc_rate) >=
            config.min_lat_closing_mps;
    const bool right_soft =
        allow_motion_paths && soft_ttc && right_area && inward_R &&
        LateralClosingTowardEgo(false, ttc_rate) >=
            config.min_lat_closing_mps;
    const bool gap_hit =
        allow_motion_paths && severity != RiskSeverity::NONE &&
        OccupancyGapEligible(overlap_gap_m, config.warning_gap_m);
    const bool left_gap =
        gap_hit && left_high_risk && on_left &&
        LateralDepartingFromEgo(true, vel_y_rel) <=
            config.warning_max_lat_departing_mps;
    const bool right_gap =
        gap_hit && right_high_risk && on_right &&
        LateralDepartingFromEgo(false, vel_y_rel) <=
            config.warning_max_lat_departing_mps;
    const double collision_ttc_limit =
        SideCollisionTtcLimit(obstacle, config, past_ego_front);
    const bool left_coll =
        allow_motion_paths && past_ego_rear && std::isfinite(gap_m) &&
        gap_m < config.side_coll_max_gap_m &&
        HasLeftBodyCollision(obstacle) &&
        PassesSideCollisionTtc(obstacle, collision_ttc_limit);
    const bool right_coll =
        allow_motion_paths && past_ego_rear && std::isfinite(gap_m) &&
        gap_m < config.side_coll_max_gap_m &&
        HasRightBodyCollision(obstacle) &&
        PassesSideCollisionTtc(obstacle, collision_ttc_limit);
    // History-fit closing: body yaw often lags a slow lateral drift, so this
    // path skips heading gates and relies on fitted l_dot instead.
    const bool fit_base = allow_motion_paths && config.fit_closing_enabled &&
                          past_ego_rear && std::isfinite(gap_m) &&
                          gap_m < config.fit_closing_max_gap_m;
    const bool left_fit_raw =
        fit_base && (left_area || left_high_risk) &&
        HasLeftBodyCollision(obstacle) &&
        PassesSideCollisionTtc(obstacle, config.fit_closing_ttc_coll_sec) &&
        FitClosingTowardEgo(obstacle, true) >= config.fit_closing_min_lat_mps;
    const bool right_fit_raw =
        fit_base && (right_area || right_high_risk) &&
        HasRightBodyCollision(obstacle) &&
        PassesSideCollisionTtc(obstacle, config.fit_closing_ttc_coll_sec) &&
        FitClosingTowardEgo(obstacle, false) >= config.fit_closing_min_lat_mps;
    const bool fit_closing =
        (left_fit_raw || right_fit_raw) &&
        fit_closing_confirmation_.Observe(obstacle.id, fit_closing_frames);
    if (fit_closing && RiskSeverityPriority(severity) <
                           RiskSeverityPriority(RiskSeverity::IMMINENT)) {
      severity = RiskSeverity::IMMINENT;
    }
    const bool left_signal_hr =
        presence_intent_or && left_high_risk &&
        intent_side == lane_intent::LaneChangeSide::kLeft;
    const bool right_signal_hr =
        presence_intent_or && right_high_risk &&
        intent_side == lane_intent::LaneChangeSide::kRight;
    const bool left_hit = (left_area && (left_soft || left_coll)) || left_gap ||
                          (fit_closing && left_fit_raw) || left_dwell ||
                          left_signal_hr;
    const bool right_hit = (right_area && (right_soft || right_coll)) ||
                           right_gap || (fit_closing && right_fit_raw) ||
                           right_dwell || right_signal_hr;

    if (left_gap || right_gap) {
      gap_m = overlap_gap_m;
    }
    if (!(left_hit || right_hit)) {
      continue;
    }
    if (severity == RiskSeverity::NONE) {
      // New OR arms (dwell / turn-intent) grade as WARNING.
      severity = RiskSeverity::WARNING;
    }

    const char* gate = "none";
    if (left_coll || right_coll) {
      gate = PassesSideCollisionTtc(
                 obstacle,
                 BaseSideCollisionTtcLimit(obstacle, config, past_ego_front))
                 ? "imminent_coll"
                 : "intruding_coll";
    } else if (OccupancyGapEligible(overlap_gap_m, config.imminent_gap_m)) {
      gate = "imminent_gap";
    } else if (fit_closing) {
      gate = "fit_closing";
    } else if (soft_ttc && allow_motion_paths) {
      gate = "ttc_lat";
    } else if (gap_hit) {
      gate = "warning_gap";
    } else if (left_dwell || right_dwell) {
      gate = "hr_dwell";
    } else if (left_signal_hr || right_signal_hr) {
      gate = "signal_hr";
    }

    ADEBUG << "side squeeze cand id=" << obstacle.id
           << " s=" << MetricStr(obstacle.sl_coordinate.SL_s)
           << " l=" << MetricStr(obstacle.sl_coordinate.SL_l)
           << " area=" << SideLabel(left_area, right_area)
           << " gate=" << gate << " sev=" << SeverityName(severity)
           << " gap=" << MetricStr(gap_m)
           << " v_close=" << MetricStr(v_close)
           << " ttc_lat=" << MetricStr(ttc_lat);

    severity =
        classified_alarm::CapLateralObstacleEvidenceSeverity(
            severity, obstacle, ego_geometry,
            frame->ego_model().HasChassis() &&
                frame->ego_model().Chassis().trailer_jointed);
    raw_hit = true;
    // fit_closing already carries its own consecutive-frame confirmation.
    if (!confirmation_.Observe(obstacle.id, required_frames) && !fit_closing) {
      continue;
    }
    if (left_hit) {
      hit_left = true;
    }
    if (right_hit) {
      hit_right = true;
    }
    if (BetterCandidate(severity, gap_m, ttc_lat, best_severity, best_gap,
                        best_ttc_lat)) {
      best_severity = severity;
      best_gap = gap_m;
      best_ttc_lat = ttc_lat;
      best_v_close = v_close;
      best_gate = gate;
      hit_id = obstacle.id;
    }
  }

  confirmation_.EndFrame();
  fit_closing_confirmation_.EndFrame();
  for (auto it = high_risk_dwell_first_sec_.begin();
       it != high_risk_dwell_first_sec_.end();) {
    if (dwell_seen.find(it->first) == dwell_seen.end()) {
      it = high_risk_dwell_first_sec_.erase(it);
    } else {
      ++it;
    }
  }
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
        RiskType::SIDE_SQUEEZE, best_severity, "side_squeeze",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id),
        std::nullopt, best_gap, best_ttc_lat, best_v_close);
  }

  // Compact frame summary. WARNING TTC_lat 3s; gap 0.90/0.50/0.30.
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
  info += " gap=";
  info += MetricStr(best_gap);
  info += " v_close=";
  info += MetricStr(best_v_close);
  if (std::isfinite(best_ttc_lat)) {
    info += " ttc_lat=";
    info += MetricStr(best_ttc_lat);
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
