/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "tasks/action/strong_brake_gate.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/frame/frame.h"
#include "common/geometry/geometry2d.h"
#include "vehicle_signal.pb.h"

namespace deepway {
namespace safety_guardian {
namespace {
namespace geom = geometry;

bool ArcAndOrigin(const std::vector<WorldModelTrajectoryPoint>& path,
                  std::vector<double>* arc, double* origin) {
  if (path.size() < 2) return false;
  arc->assign(path.size(), 0.0);
  double closest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (!std::isfinite(path[i].x) || !std::isfinite(path[i].y) ||
        !std::isfinite(path[i].kappa)) return false;
    if (i == 0) continue;
    const auto& a = path[i - 1];
    const auto& b = path[i];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double ds = std::hypot(dx, dy);
    if (!std::isfinite(ds) || ds <= geom::kEpsilon) return false;
    (*arc)[i] = (*arc)[i - 1] + ds;
    const double t = std::clamp((-a.x * dx - a.y * dy) / (ds * ds), 0.0, 1.0);
    const double distance = std::hypot(a.x + t * dx, a.y + t * dy);
    if (distance < closest) {
      closest = distance;
      *origin = (*arc)[i - 1] + t * ds;
    }
  }
  return std::isfinite(closest);
}

// Exact polygon intersection with the unbuffered forward swept corridor,
// followed by the same lateral-box projection as LateralOverlapAtEgoPoseM.
double CurrentOverlap(const std::vector<WorldModelTrajectoryPoint>& path,
                      const WorldModelObstacle& obs, double half_width,
                      double front_offset) {
  std::vector<double> arc;
  double origin = 0.0;
  if (!ArcAndOrigin(path, &arc, &origin) || !std::isfinite(half_width) ||
      half_width <= 0.0 || !std::isfinite(front_offset) ||
      !std::isfinite(obs.x) || !std::isfinite(obs.y) ||
      !std::isfinite(obs.heading) || !std::isfinite(obs.length) ||
      !std::isfinite(obs.width) || obs.length <= 0.0 || obs.width <= 0.0)
    return 0.0;
  const auto box = geom::BuildOrientedBox({obs.x, obs.y}, obs.heading,
                                         0.5 * obs.length, 0.5 * obs.width);
  double overlap = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double start_s = std::max(arc[i - 1], origin + front_offset);
    if (start_s >= arc[i]) continue;
    const auto& a = path[i - 1];
    const auto& b = path[i];
    const double ds = arc[i] - arc[i - 1];
    const geom::Point2D direction{(b.x - a.x) / ds, (b.y - a.y) / ds};
    const geom::Point2D start{a.x + direction.x * (start_s - arc[i - 1]),
                              a.y + direction.y * (start_s - arc[i - 1])};
    const auto corridor = geom::BuildSweptBox(start, {b.x, b.y}, direction,
                                              0.0, 0.0, half_width);
    if (geom::DistancePolygonToPolygonWithBroadPhase(box, corridor) >
        geom::kEpsilon) continue;
    const double center_y = -(obs.x - a.x) * direction.y +
                             (obs.y - a.y) * direction.x;
    const double heading = obs.heading - std::atan2(direction.y, direction.x);
    const double half_y = 0.5 * (std::abs(obs.length * std::sin(heading)) +
                                 std::abs(obs.width * std::cos(heading)));
    overlap = std::max(overlap, std::min(half_width, center_y + half_y) -
                                std::max(-half_width, center_y - half_y));
  }
  return overlap;
}
}  // namespace

bool AverageForwardRadius(const std::vector<WorldModelTrajectoryPoint>& path,
                          double lookahead_m, double* radius_m) {
  if (!radius_m || !std::isfinite(lookahead_m) || lookahead_m <= 0.0) return false;
  std::vector<double> arc;
  double origin = 0.0;
  if (!ArcAndOrigin(path, &arc, &origin) ||
      arc.back() + geom::kEpsilon < origin + lookahead_m) return false;
  double integral = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double begin = std::max(origin, arc[i - 1]);
    const double end = std::min(origin + lookahead_m, arc[i]);
    if (end <= begin) continue;
    const double ds = arc[i] - arc[i - 1];
    const double a = path[i - 1].kappa;
    const double b = path[i].kappa;
    const double ka = a + (b - a) * (begin - arc[i - 1]) / ds;
    const double kb = a + (b - a) * (end - arc[i - 1]) / ds;
    // Integrate |linear kappa| exactly, including a sign change inside segment.
    const double sum = std::abs(ka) + std::abs(kb);
    integral += (end - begin) * 0.5 *
        (ka * kb < 0.0 ? (ka * ka + kb * kb) / sum : sum);
  }
  if (!std::isfinite(integral)) return false;
  *radius_m = integral == 0.0 ? std::numeric_limits<double>::infinity()
                            : lookahead_m / integral;
  return true;
}

bool IsStrongBrakeRainWiper(uint32_t wiper) {
  switch (wiper) {
    case pnc::WIPER_OFF_MOVING:
    case pnc::WIPER_MANUAL_ON:
    case pnc::WIPER_MANUAL_LOW:
    case pnc::WIPER_MANUAL_HIGH:
    case pnc::WIPER_MIST_FLICK:
    case pnc::WIPER_WASH:
    case pnc::WIPER_AUTO_LOW:
    case pnc::WIPER_AUTO_HIGH:
    case pnc::WIPER_COURTESY_WIPE:
    case pnc::WIPER_AUTO_ADJUST:
      return true;
    default:
      return false;
  }
}

bool CheckStrongBrakeGeometry(const Frame& frame,
                               const WorldModelObstacle& obstacle,
                               const SafetyGuardianConfig& config,
                               double deceleration_mps2,
                               StrongBrakeDebug* debug) {
  const auto& options = config.lon_brake.strong_brake;
  const auto& ego = frame.ego_model();
  const auto& active = ego.PredictedTrajectory();
  const auto& primary = active.source != EgoPredictedTrajectorySource::SAFETY_GUARDIAN
      && active.HasPathGeometry() ? active : ego.PlanningEgoPredictedTrajectory();
  debug->reason = "outside_real_corridor_overlap";
  debug->overlap_m = CurrentOverlap(primary.PathPointsAsTrajectory(), obstacle,
      config.ego_geometry.ego_half_width_m, config.ego_geometry.ego_front_offset_m);
  if (!(debug->overlap_m > options.min_overlap_m)) return false;

  // Match the rear rollout: keep positive acceleration during the response
  // delay, but never assume measured braking persists before the command acts.
  debug->reason = "invalid_braking_lookahead";
  const double speed = ego.SpeedMpsOr(std::numeric_limits<double>::quiet_NaN());
  const double reaction = ego.HasCapabilityLimits()
      ? ego.CapabilityLimits().brake_reaction_time_sec
      : config.ego_capability_limits.brake_reaction_time_sec;
  const double delay = config.lon_brake.response_time_sec;
  if (!ego.HasState() || !std::isfinite(speed) || speed < 0.0 ||
      !std::isfinite(ego.State().acceleration_mps2) ||
      !std::isfinite(reaction) || reaction < 0.0 ||
      !std::isfinite(delay) || delay < 0.0 ||
      !std::isfinite(deceleration_mps2) || deceleration_mps2 <= 0.0)
    return false;
  const double response = std::max(delay, reaction);
  const double acceleration = std::max(0.0, ego.State().acceleration_mps2);
  const double brake_speed = speed + acceleration * response;
  const double stop_distance = speed * response +
      0.5 * acceleration * response * response +
      brake_speed * brake_speed / (2.0 * deceleration_mps2);
  if (!std::isfinite(stop_distance) || stop_distance <= 0.0) return false;
  const double lookahead = std::min(options.curvature_lookahead_m, stop_distance);
  debug->curvature_check_distance_m = lookahead;

  debug->reason = "road_curvature_or_coverage";
  if (!ego.HasEgoLaneCenterlineTrajectory() ||
      !AverageForwardRadius(ego.EgoLaneCenterlineTrajectory(),
          lookahead, &debug->average_radius_m[0]) ||
      !(debug->average_radius_m[0] > options.min_average_radius_m)) return false;

  debug->reason = "lead_history_curvature_or_coverage";
  if (!ego.HasState() || !frame.world_model().HasLeadHistoryPath()) return false;
  const auto& state = ego.State();
  if (!std::isfinite(state.world_x) || !std::isfinite(state.world_y) ||
      !std::isfinite(state.world_heading)) return false;
  std::vector<WorldModelTrajectoryPoint> lead;
  const double c = std::cos(state.world_heading), s = std::sin(state.world_heading);
  for (const auto& point : frame.world_model().QueryLeadHistoryPath().points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.theta)) return false;
    WorldModelTrajectoryPoint p;
    const double dx = point.x - state.world_x, dy = point.y - state.world_y;
    p.x = c * dx + s * dy;
    p.y = -s * dx + c * dy;
    p.theta = geom::NormalizeAngle(point.theta - state.world_heading);
    lead.push_back(p);
  }
  lead = BuildKappaPathFromXyPoints(lead);
  if (!AverageForwardRadius(lead, lookahead,
          &debug->average_radius_m[1]) ||
      !(debug->average_radius_m[1] > options.min_average_radius_m)) return false;

  debug->reason = "planning_curvature_or_coverage";
  if (!ego.PlanningEgoPredictedTrajectory().HasPathGeometry() ||
      !AverageForwardRadius(ego.PlanningEgoPredictedTrajectory().PathPointsAsTrajectory(),
          lookahead, &debug->average_radius_m[2]) ||
      !(debug->average_radius_m[2] > options.min_average_radius_m)) return false;

  debug->reason = "rain_wiper";
  if (ego.HasChassis() && ego.Chassis().wiper_valid &&
      IsStrongBrakeRainWiper(ego.Chassis().wiper)) return false;
  debug->reason = "cheap_gates_passed";
  return true;
}
}  // namespace safety_guardian
}  // namespace deepway
