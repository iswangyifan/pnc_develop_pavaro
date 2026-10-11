/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_squeeze_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"
#include "common/risk/risk_ordering.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kEps = 1.0e-3;

using classified_alarm::MetricStr;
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

bool HasSideCollisionTtc(const WorldModelObstacle& obstacle, bool left,
                         bool right, double ttc_limit_sec) {
  return HasSideCollisionContact(obstacle, left, right) &&
         PassesSideCollisionTtc(obstacle, ttc_limit_sec);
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

// Occupancy is a positive hug band. Negative SideGapM means the SL+half-width
// model already overlaps, which is not a squeeze occupancy hit.
bool OccupancyGapEligible(double gap_m, double max_gap_m) {
  return std::isfinite(gap_m) && gap_m >= 0.0 && gap_m <= max_gap_m;
}

void PointToEgoX(double world_x, double world_y, const EgoState& ego,
                 double* ego_x) {
  if (ego_x == nullptr) {
    return;
  }
  const double dx = world_x - ego.loc_x;
  const double dy = world_y - ego.loc_y;
  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  *ego_x = dx * cos_h + dy * sin_h;
}

void ExpandX(double x, double* min_x, double* max_x) {
  if (min_x == nullptr || max_x == nullptr || !std::isfinite(x)) {
    return;
  }
  *min_x = std::min(*min_x, x);
  *max_x = std::max(*max_x, x);
}

bool ExpandPolygonX(const geometry::Polygon2D& polygon, double* min_x,
                    double* max_x) {
  bool any = false;
  for (const auto& point : polygon) {
    if (!std::isfinite(point.x)) {
      continue;
    }
    ExpandX(point.x, min_x, max_x);
    any = true;
  }
  return any;
}

bool EgoLonExtent(const EgoRegionMap& regions,
                  const EgoGeometryConfig& ego_geometry, double* rear_x,
                  double* front_x) {
  if (rear_x == nullptr || front_x == nullptr) {
    return false;
  }
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  const bool has_tractor =
      ExpandPolygonX(regions.tractor_polygon, &min_x, &max_x);
  const bool has_trailer =
      ExpandPolygonX(regions.trailer_polygon, &min_x, &max_x);
  const bool any_body = has_tractor || has_trailer;
  if (any_body) {
    *rear_x = min_x;
    *front_x = max_x;
    return std::isfinite(min_x) && std::isfinite(max_x) && max_x >= min_x;
  }
  *front_x = ego_geometry.ego_front_offset_m;
  *rear_x = -ego_geometry.ego_rear_offset_m;
  return std::isfinite(*rear_x) && std::isfinite(*front_x) &&
         *front_x >= *rear_x;
}

bool HasBoxCorners(const WorldModelObstacle::BoxCorners& corners) {
  const double xs[4] = {corners.box_lt_x, corners.box_rt_x, corners.box_lb_x,
                        corners.box_rb_x};
  const double ys[4] = {corners.box_lt_y, corners.box_rt_y, corners.box_lb_y,
                        corners.box_rb_y};
  bool any_nonzero = false;
  double min_x = xs[0];
  double max_x = xs[0];
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(xs[i]) || !std::isfinite(ys[i])) {
      return false;
    }
    min_x = std::min(min_x, xs[i]);
    max_x = std::max(max_x, xs[i]);
    if (std::fabs(xs[i]) > kEps || std::fabs(ys[i]) > kEps) {
      any_nonzero = true;
    }
  }
  return any_nonzero || (max_x - min_x > kEps);
}

double ObstacleLonHalfExtent(double heading_rel_rad, double length,
                             double width) {
  const double half_l = std::max(0.0, length) * 0.5;
  const double half_w = std::max(0.0, width) * 0.5;
  return std::fabs(half_l * std::cos(heading_rel_rad)) +
         std::fabs(half_w * std::sin(heading_rel_rad));
}

bool ObstacleLonExtent(const WorldModelObstacle& obstacle, const EgoState& ego,
                       double* rear_x, double* front_x) {
  if (rear_x == nullptr || front_x == nullptr) {
    return false;
  }
  if (HasBoxCorners(obstacle.box_corners)) {
    const WorldModelObstacle::BoxCorners& c = obstacle.box_corners;
    const double xs[4] = {c.box_lt_x, c.box_rt_x, c.box_lb_x, c.box_rb_x};
    const double ys[4] = {c.box_lt_y, c.box_rt_y, c.box_lb_y, c.box_rb_y};
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < 4; ++i) {
      double ego_x = 0.0;
      PointToEgoX(xs[i], ys[i], ego, &ego_x);
      ExpandX(ego_x, &min_x, &max_x);
    }
    if (!std::isfinite(min_x) || !std::isfinite(max_x)) {
      return false;
    }
    *rear_x = min_x;
    *front_x = max_x;
    return max_x >= min_x;
  }
  if (!std::isfinite(obstacle.x) || !std::isfinite(obstacle.y)) {
    return false;
  }
  double center_x = 0.0;
  PointToEgoX(obstacle.x, obstacle.y, ego, &center_x);
  const double heading_rel =
      ego.valid && std::isfinite(obstacle.heading) &&
              std::isfinite(ego.loc_heading)
          ? geometry::NormalizeAngle(obstacle.heading - ego.loc_heading)
          : 0.0;
  const double half = ObstacleLonHalfExtent(heading_rel, obstacle.length,
                                            obstacle.width);
  *rear_x = center_x - half;
  *front_x = center_x + half;
  return std::isfinite(*rear_x) && std::isfinite(*front_x);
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

// true when the bumper-to-bumper gap along ego-x is opening.
bool IsLongitudinallyDeparting(const WorldModelObstacle& obstacle,
                               const EgoState& ego, double ego_rear_x,
                               double ego_front_x, double min_departing_mps,
                               double* gap_rate_out) {
  if (gap_rate_out != nullptr) {
    *gap_rate_out = 0.0;
  }
  if (!std::isfinite(obstacle.vel_x_rel) || !std::isfinite(min_departing_mps) ||
      min_departing_mps < 0.0) {
    return false;
  }
  double obs_rear = 0.0;
  double obs_front = 0.0;
  if (!ObstacleLonExtent(obstacle, ego, &obs_rear, &obs_front)) {
    return false;
  }
  double gap_rate = 0.0;
  if (obs_rear > ego_front_x + kEps) {
    gap_rate = obstacle.vel_x_rel;
  } else if (obs_front < ego_rear_x - kEps) {
    gap_rate = -obstacle.vel_x_rel;
  } else {
    if (gap_rate_out != nullptr) {
      *gap_rate_out = 0.0;
    }
    return false;
  }
  if (gap_rate_out != nullptr) {
    *gap_rate_out = gap_rate;
  }
  return gap_rate > min_departing_mps;
}

// Compare body edges at the same longitudinal station, not independent AABBs.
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

  const double collision_ttc_limit = past_ego_front
      ? config.imminent_ttc_coll_sec
      : std::min(0.1, config.imminent_ttc_coll_sec);
  const bool close_side_collision = side_coll && past_ego_rear &&
                                    std::isfinite(gap_m) &&
                                    gap_m < config.side_coll_max_gap_m &&
                                    std::isfinite(ttc_coll) &&
                                    ttc_coll < collision_ttc_limit;
  if (close_side_collision &&
      ttc_coll < config.critical_ttc_coll_sec) {
    return RiskSeverity::CRITICAL;
  }
  if (OccupancyGapEligible(occupancy_gap_m, config.critical_gap_m)) {
    if (gap_m_out != nullptr) *gap_m_out = occupancy_gap_m;
    return RiskSeverity::CRITICAL;
  }
  if (close_side_collision) {
    return RiskSeverity::IMMINENT;
  }
  if (OccupancyGapEligible(occupancy_gap_m, config.imminent_gap_m)) {
    if (gap_m_out != nullptr) *gap_m_out = occupancy_gap_m;
    return RiskSeverity::IMMINENT;
  }

  const bool soft_ttc = classified_alarm::PassesLatTtc(
      v_close, ttc_lat, config.min_lat_closing_mps, config.warning_ttc_lat_sec);
  // WARNING occupancy: still fire when stationary / slowly leaving. Suppress
  // negative overlap (SL model already inside the body) and suppress only
  // when the target is departing too fast to be a squeeze.
  const bool warning_gap =
      OccupancyGapEligible(gap_m, config.warning_gap_m) &&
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
    // Soft TTC / side-collision need ego_left/right_area. Occupancy (when
    // occupancy_require_high_risk_area) needs only the 2 m high-risk hug band.
    const bool left_area = classified_alarm::InSideArea(obstacle, true);
    const bool right_area = classified_alarm::InSideArea(obstacle, false);
    const bool left_high_risk =
        classified_alarm::InHighRiskSideArea(obstacle, true);
    const bool right_high_risk =
        classified_alarm::InHighRiskSideArea(obstacle, false);
    if (!left_area && !right_area && !left_high_risk && !right_high_risk) {
      continue;
    }

    const bool crossing = IsCrossingHeading(obstacle, ego, config);
    double lon_gap_rate = 0.0;
    const bool lon_departing = IsLongitudinallyDeparting(
        obstacle, ego, ego_rear_x, ego_front_x, config.min_lon_departing_mps,
        &lon_gap_rate);
    if (crossing || lon_departing) {
      ADEBUG << "side squeeze skip id=" << obstacle.id
             << (crossing ? " crossing" : "")
             << (lon_departing ? " lon_depart" : "")
             << " hd="
             << MetricStr(classified_alarm::HeadingAbsDiffDeg(obstacle, ego))
             << " vxr=" << MetricStr(obstacle.vel_x_rel)
             << " gap_rate=" << MetricStr(lon_gap_rate);
      continue;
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
    RiskSeverity severity = GradeSideSqueeze(
        obstacle, grade_left, grade_right, config, ego_half_width_m,
        past_ego_front, past_ego_rear,
        CurrentOverlapGap(obstacle, ego, frame->world_model().QueryEgoRegionMap(),
                          ego_rear_x, ego_front_x, ego_half_width_m), &gap_m,
        &v_close, &ttc_lat);

    const double vel_y_rel = EffectiveVelYRel(obstacle);
    const double ttc_rate = EffectiveLatTtcRate(obstacle, config);
    const bool soft_ttc = classified_alarm::PassesLatTtc(
        v_close, ttc_lat, config.min_lat_closing_mps, config.warning_ttc_lat_sec);
    const bool gap_ok = OccupancyGapEligible(gap_m, config.warning_gap_m);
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
        soft_ttc && left_area && inward_L &&
        LateralClosingTowardEgo(true, ttc_rate) >=
            config.min_lat_closing_mps;
    const bool right_soft =
        soft_ttc && right_area && inward_R &&
        LateralClosingTowardEgo(false, ttc_rate) >=
            config.min_lat_closing_mps;
    const bool gap_hit =
        severity != RiskSeverity::NONE &&
        OccupancyGapEligible(gap_m, config.warning_gap_m);
    // Occupancy region: high-risk only when required; else wide side band.
    const bool left_occupancy_area =
        config.occupancy_require_high_risk_area ? left_high_risk : left_area;
    const bool right_occupancy_area =
        config.occupancy_require_high_risk_area ? right_high_risk : right_area;
    const bool left_gap =
        gap_hit && left_occupancy_area && on_left &&
        LateralDepartingFromEgo(true, vel_y_rel) <=
            config.warning_max_lat_departing_mps;
    const bool right_gap =
        gap_hit && right_occupancy_area && on_right &&
        LateralDepartingFromEgo(false, vel_y_rel) <=
            config.warning_max_lat_departing_mps;
    const double collision_ttc_limit = past_ego_front
        ? config.imminent_ttc_coll_sec
        : std::min(0.5, config.imminent_ttc_coll_sec);
    const bool left_coll =
        past_ego_rear && std::isfinite(gap_m) &&
        gap_m < config.side_coll_max_gap_m &&
        HasLeftBodyCollision(obstacle) &&
        PassesSideCollisionTtc(obstacle, collision_ttc_limit);
    const bool right_coll =
        past_ego_rear && std::isfinite(gap_m) &&
        gap_m < config.side_coll_max_gap_m &&
        HasRightBodyCollision(obstacle) &&
        PassesSideCollisionTtc(obstacle, collision_ttc_limit);
    // A/C still require wide side area; B (left_gap/right_gap) does not.
    const bool left_hit = (left_area && (left_soft || left_coll)) || left_gap;
    const bool right_hit =
        (right_area && (right_soft || right_coll)) || right_gap;

    if (!(left_hit || right_hit) || severity == RiskSeverity::NONE) {
      continue;
    }

    const char* gate = "none";
    if ((left_coll || right_coll) &&
        HasSideCollisionTtc(obstacle, left_area, right_area,
                            config.critical_ttc_coll_sec)) {
      gate = "critical_coll";
    } else if (OccupancyGapEligible(gap_m, config.critical_gap_m)) {
      gate = "critical_gap";
    } else if ((left_coll || right_coll) &&
               HasSideCollisionTtc(obstacle, left_area, right_area,
                                   config.imminent_ttc_coll_sec)) {
      gate = "imminent_coll";
    } else if (OccupancyGapEligible(gap_m, config.imminent_gap_m)) {
      gate = "imminent_gap";
    } else if (soft_ttc) {
      gate = "ttc_lat";
    } else if (gap_hit) {
      gate = "warning_gap";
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
    const bool critical =
        HasSideCollisionContact(obstacle, left_area, right_area) &&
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
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = best_severity != RiskSeverity::NONE;
  if (alarm->active) {
    // Suppress the duplicate class lamp only; always retain the risk evidence.
    if (config.suppress_when_potential_cut_in &&
        classified_alarm::HasEqualOrHigherLedgerTypeForTarget(
            frame->safety_codriver_model().risk_ledger,
            RiskType::POTENTIAL_CUT_IN, hit_id, best_severity)) {
      alarm->active = false;
    }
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
