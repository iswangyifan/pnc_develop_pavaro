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
  (void)obstacle;
  const auto& options = config.lon_brake.strong_brake;
  const auto& ego = frame.ego_model();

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

  int passed_curvature_paths = 0;

  // Check each available path that covers `lookahead`: any path with sharp
  // curvature rejects strong braking, and at least one path must pass.
  if (ego.HasEgoLaneCenterlineTrajectory() &&
      AverageForwardRadius(ego.EgoLaneCenterlineTrajectory(),
                           lookahead, &debug->average_radius_m[0])) {
    if (!(debug->average_radius_m[0] > options.min_average_radius_m)) {
      debug->reason = "road_curvature_or_coverage";
      return false;
    }
    ++passed_curvature_paths;
  }

  if (ego.HasState() && frame.world_model().HasLeadHistoryPath()) {
    const auto& state = ego.State();
    bool lead_valid = std::isfinite(state.world_x) &&
                      std::isfinite(state.world_y) &&
                      std::isfinite(state.world_heading);
    std::vector<WorldModelTrajectoryPoint> lead;
    if (lead_valid) {
      const double c = std::cos(state.world_heading);
      const double s = std::sin(state.world_heading);
      for (const auto& point : frame.world_model().QueryLeadHistoryPath().points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.theta)) {
          lead_valid = false;
          break;
        }
        WorldModelTrajectoryPoint p;
        const double dx = point.x - state.world_x;
        const double dy = point.y - state.world_y;
        p.x = c * dx + s * dy;
        p.y = -s * dx + c * dy;
        p.theta = geom::NormalizeAngle(point.theta - state.world_heading);
        lead.push_back(p);
      }
    }
    if (lead_valid) {
      lead = BuildKappaPathFromXyPoints(lead);
      if (AverageForwardRadius(lead, lookahead, &debug->average_radius_m[1])) {
        if (!(debug->average_radius_m[1] > options.min_average_radius_m)) {
          debug->reason = "lead_history_curvature_or_coverage";
          return false;
        }
        ++passed_curvature_paths;
      }
    }
  }

  if (ego.PlanningEgoPredictedTrajectory().HasPathGeometry() &&
      AverageForwardRadius(
          ego.PlanningEgoPredictedTrajectory().PathPointsAsTrajectory(),
          lookahead, &debug->average_radius_m[2])) {
    if (!(debug->average_radius_m[2] > options.min_average_radius_m)) {
      debug->reason = "planning_curvature_or_coverage";
      return false;
    }
    ++passed_curvature_paths;
  }

  if (passed_curvature_paths == 0) {
    debug->reason = "road_curvature_or_coverage";
    return false;
  }

  debug->reason = "rain_wiper";
  if (ego.HasChassis() && ego.Chassis().wiper_valid &&
      IsStrongBrakeRainWiper(ego.Chassis().wiper)) return false;
  debug->reason = "cheap_gates_passed";
  return true;
}
}  // namespace safety_guardian
}  // namespace deepway
