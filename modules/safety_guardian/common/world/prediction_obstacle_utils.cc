/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/prediction_obstacle_utils.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/risk/lon_brake_decel.h"

namespace deepway {
namespace safety_guardian {
void AlignPredictionObstacleToEgo(const EgoState& source, const EgoState& ego,
                                  WorldModelObstacle* obstacle) {
  if (obstacle == nullptr || obstacle->geometry_in_current_ego_frame) return;
  const double delta = source.world_heading - ego.world_heading;
  const double c = std::cos(delta), s = std::sin(delta);
  const double ce = std::cos(ego.world_heading);
  const double se = std::sin(ego.world_heading);
  const double dx = source.world_x - ego.world_x;
  const double dy = source.world_y - ego.world_y;
  const double tx = ce * dx + se * dy;
  const double ty = -se * dx + ce * dy;
  const auto rotate = [c, s](double* x, double* y) {
    const double old_x = *x, old_y = *y;
    *x = c * old_x - s * old_y;
    *y = s * old_x + c * old_y;
  };
  const auto transform = [&](double* x, double* y) {
    rotate(x, y);
    *x += tx;
    *y += ty;
  };
  transform(&obstacle->x, &obstacle->y);
  obstacle->heading = geometry::NormalizeAngle(obstacle->heading + delta);
  rotate(&obstacle->vx, &obstacle->vy);
  rotate(&obstacle->ax, &obstacle->ay);
  for (auto& point : obstacle->polygon_points) {
    transform(&point.x, &point.y);
  }
  for (auto& trajectory : obstacle->prediction_trajectories) {
    for (auto& point : trajectory.points) {
      transform(&point.x, &point.y);
      point.theta = geometry::NormalizeAngle(point.theta + delta);
    }
  }
  obstacle->geometry_in_current_ego_frame = true;
}

constexpr double kTimeAlignEps = 1.0e-9;

bool AdvancePredictionObstacleTime(double dt_sec,
                                   WorldModelObstacle* obstacle) {
  return AdvancePredictionObstacleTime(dt_sec, obstacle, true);
}

bool AdvancePredictionObstacleTime(double dt_sec,
                                   WorldModelObstacle* obstacle,
                                   bool advance_current_pose) {
  if (obstacle == nullptr || !std::isfinite(dt_sec) || dt_sec == 0.0 ||
      (advance_current_pose && (dt_sec < 0.0 ||
       !std::isfinite(obstacle->vx) || !std::isfinite(obstacle->vy)))) {
    return false;
  }
  double dx = obstacle->vx * dt_sec;
  double dy = obstacle->vy * dt_sec;
  double best_probability = -std::numeric_limits<double>::infinity();
  for (auto& trajectory : obstacle->prediction_trajectories) {
    auto& points = trajectory.points;
    if (points.empty()) continue;
    for (auto& point : points) point.relative_time -= dt_sec;
    // Insert the current-time point before dropping the past ones, so t=0
    // does not snap to the next prediction sample.
    WorldModelObstacle::TrajectoryPoint now;
    const bool has_now = points.front().relative_time <= 0.0 &&
                         points.back().relative_time >= 0.0 &&
                         SampleSelectedPredictionTrajectory(trajectory, 0.0,
                                                            &now);
    if (has_now && trajectory.probability >= best_probability) {
      dx = now.x - obstacle->x;
      dy = now.y - obstacle->y;
      best_probability = trajectory.probability;
    }
    points.erase(std::remove_if(points.begin(), points.end(),
                                [](const WorldModelObstacle::TrajectoryPoint& p) {
                                  return p.relative_time < 0.0;
                                }),
                 points.end());
    if (has_now &&
        (points.empty() || points.front().relative_time > kTimeAlignEps)) {
      points.insert(points.begin(), now);
    }
  }
  if (!advance_current_pose) return true;
  // Match planning: use the interpolated current prediction when available.
  // A bounded constant-velocity advance is only a fallback without t=0 data.
  obstacle->x += dx;
  obstacle->y += dy;
  for (auto& point : obstacle->polygon_points) {
    point.x += dx;
    point.y += dy;
  }
  obstacle->time_alignment_dt_sec = dt_sec;
  obstacle->time_alignment_dx_m = dx;
  obstacle->time_alignment_dy_m = dy;
  return true;
}

bool SampleSelectedPredictionTrajectory(
    const WorldModelObstacle::PredictionTrajectory& trajectory, double time_sec,
    WorldModelObstacle::TrajectoryPoint* point) {
  if (point == nullptr || trajectory.points.empty() || !std::isfinite(time_sec))
    return false;
  const auto& points = trajectory.points;
  auto next = std::lower_bound(points.begin(), points.end(), time_sec,
      [](const WorldModelObstacle::TrajectoryPoint& p, double t) {
        return p.relative_time < t;
      });
  if (next == points.begin()) *point = points.front();
  else if (next == points.end()) *point = points.back();
  else {
    const auto& a = *(next - 1);
    const auto& b = *next;
    const double dt = b.relative_time - a.relative_time;
    if (!(dt > 0.0)) return false;
    const double r = (time_sec - a.relative_time) / dt;
    *point = a;
    point->x = a.x + r * (b.x - a.x);
    point->y = a.y + r * (b.y - a.y);
    const double angle = b.theta - a.theta;
    point->theta = a.theta + r * std::atan2(std::sin(angle), std::cos(angle));
    point->v = a.v + r * (b.v - a.v);
    point->a = a.a + r * (b.a - a.a);
  }
  point->relative_time = time_sec;
  return std::isfinite(point->x) && std::isfinite(point->y) &&
      std::isfinite(point->theta);
}
namespace {

constexpr double kEps = 1.0e-6;
constexpr uint32_t kManeuverUnknown = 0;
constexpr uint32_t kManeuverStationary = 1;
// Exact fusion_state values consumed as OCC polygons from prediction.
constexpr int32_t kOccOnlyFusionState = 8;
constexpr int32_t kOccRadarFusionState = 8 | 2;  // 10
constexpr uint32_t kLeadV2vOrHoldMessageSource = 1;
constexpr uint32_t kLeadBothMessageSource = 2;

}  // namespace

bool IsPredictionOccConsumedFusionState(int32_t fusion_state) {
  return fusion_state == kOccOnlyFusionState ||
         fusion_state == kOccRadarFusionState;
}

bool IsLeadVehicleMessageSource(uint32_t message_source) {
  return message_source == kLeadV2vOrHoldMessageSource ||
         message_source == kLeadBothMessageSource;
}

bool IsStaticPredictionObstacle(const WorldModelObstacle& obstacle,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m) {
  if (obstacle.is_static) {
    return true;
  }
  double max_prediction_displacement_m = 0.0;
  for (const auto& trajectory : obstacle.prediction_trajectories) {
    for (const auto& point : trajectory.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        continue;
      }
      max_prediction_displacement_m = std::max(
          max_prediction_displacement_m,
          std::hypot(point.x - obstacle.x, point.y - obstacle.y));
    }
  }
  return std::hypot(obstacle.vx, obstacle.vy) <=
             std::max(0.0, static_speed_threshold_mps) &&
         max_prediction_displacement_m <=
             std::max(0.0, static_displacement_threshold_m);
}

bool UsePredictionTrajectoryByManeuver(uint32_t maneuver_type) {
  // Keep original prediction only for non-UNKNOWN / non-STATIONARY.
  return maneuver_type != kManeuverUnknown &&
         maneuver_type != kManeuverStationary;
}

WorldModelObstacle::PredictionTrajectory BuildKinematicTrajectory(
    const WorldModelObstacle& obstacle, double horizon_sec,
    uint32_t maneuver_type, double sample_dt_sec) {
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.maneuver_type = maneuver_type;
  trajectory.probability = 1.0;

  const double horizon = std::max(0.0, horizon_sec);
  const double dt = sample_dt_sec > kEps ? sample_dt_sec : horizon;
  // Prefer direction-selected vx/vy (native magnitude + chosen heading /
  // velocity / fitted / kalman). Fall back to raw native only if unset.
  const double vx = std::isfinite(obstacle.vx) ? obstacle.vx
                    : std::isfinite(obstacle.native_vx) ? obstacle.native_vx
                                                        : 0.0;
  const double vy = std::isfinite(obstacle.vy) ? obstacle.vy
                    : std::isfinite(obstacle.native_vy) ? obstacle.native_vy
                                                        : 0.0;
  const double speed0 = std::hypot(vx, vy);
  // Like history XY, translate the center without rotating the body.
  const double theta0 = obstacle.heading;

  const int sample_count =
      horizon <= kEps ? 1
                      : static_cast<int>(std::floor(horizon / dt + kEps)) + 1;
  trajectory.points.reserve(static_cast<std::size_t>(std::max(1, sample_count)));
  for (int i = 0; i < sample_count; ++i) {
    const double t =
        (i + 1 >= sample_count) ? horizon : static_cast<double>(i) * dt;
    WorldModelObstacle::TrajectoryPoint point;
    point.x = obstacle.x + vx * t;
    point.y = obstacle.y + vy * t;
    point.v = speed0;
    point.a = 0.0;
    point.theta = theta0;
    point.relative_time = t;
    trajectory.points.emplace_back(point);
    if (t >= horizon - kEps) {
      break;
    }
  }
  if (trajectory.points.empty()) {
    WorldModelObstacle::TrajectoryPoint point;
    point.x = obstacle.x;
    point.y = obstacle.y;
    point.theta = theta0;
    point.v = speed0;
    point.a = 0.0;
    point.relative_time = 0.0;
    trajectory.points.emplace_back(point);
  }
  return trajectory;
}

WorldModelObstacle::PredictionTrajectory BuildLongitudinalCATrajectory(
    const WorldModelObstacle& obstacle, double horizon_sec,
    double sample_dt_sec) {
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  const double horizon = std::max(0.0, horizon_sec);
  const double dt = sample_dt_sec > kEps ? sample_dt_sec : 0.2;
  const double v0 = std::max(0.0, obstacle.lon_ca_v0_mps);
  const double a = obstacle.lon_ca_a_mps2;
  const double heading =
      std::isfinite(obstacle.lon_ca_heading) ? obstacle.lon_ca_heading
                                            : obstacle.heading;
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  const double t_stop =
      (a < -kEps && v0 > kEps) ? (v0 / -a) : std::numeric_limits<double>::infinity();
  const double s_stop =
      std::isfinite(t_stop) ? (v0 * t_stop + 0.5 * a * t_stop * t_stop) : 0.0;

  const int sample_count =
      horizon <= kEps ? 1
                      : static_cast<int>(std::floor(horizon / dt + kEps)) + 1;
  trajectory.points.reserve(static_cast<std::size_t>(std::max(1, sample_count)));
  for (int i = 0; i < sample_count; ++i) {
    const double t =
        (i + 1 >= sample_count) ? horizon : static_cast<double>(i) * dt;
    double travel = 0.0;
    double speed = v0;
    double accel = a;
    if (!(a < -kEps)) {
      travel = v0 * t;
      speed = v0;
      accel = 0.0;
    } else if (t >= t_stop - kEps) {
      travel = s_stop;
      speed = 0.0;
      accel = 0.0;
    } else {
      travel = v0 * t + 0.5 * a * t * t;
      speed = std::max(0.0, v0 + a * t);
      accel = a;
    }
    WorldModelObstacle::TrajectoryPoint point;
    point.x = obstacle.x + c * travel;
    point.y = obstacle.y + s * travel;
    point.theta = heading;
    point.v = speed;
    point.a = accel;
    point.relative_time = t;
    trajectory.points.emplace_back(point);
    if (t >= horizon - kEps) {
      break;
    }
  }
  if (trajectory.points.empty()) {
    WorldModelObstacle::TrajectoryPoint point;
    point.x = obstacle.x;
    point.y = obstacle.y;
    point.theta = heading;
    point.v = v0;
    point.a = 0.0;
    point.relative_time = 0.0;
    trajectory.points.emplace_back(point);
  }
  return trajectory;
}

bool EvaluateLonCaCorridorCandidate(
    const WorldModelObstacle& obstacle, double ego_front_offset_m,
    double ego_half_width_m, const PredictionObstacleCollisionConfig& config,
    double* a_lon_mps2, double* v_lon_mps) {
  if (a_lon_mps2 != nullptr) {
    *a_lon_mps2 = 0.0;
  }
  if (v_lon_mps != nullptr) {
    *v_lon_mps = 0.0;
  }
  if (!config.lon_ca_enabled || !obstacle.speed_accel_filter.valid) {
    return false;
  }
  if (config.lon_ca_require_ego_lane && !obstacle.is_in_ego_lane) {
    return false;
  }
  const auto& sl = obstacle.sl_coordinate;
  if (!std::isfinite(sl.SL_s) || !std::isfinite(sl.SL_l) ||
      !std::isfinite(sl.path_heading)) {
    return false;
  }
  const double path_heading = sl.path_heading;
  const double gap_m = FrontHardBrakeGapM(obstacle, ego_front_offset_m);
  const double lat_gate =
      std::max(std::max(0.0, ego_half_width_m),
               std::max(0.0, config.lon_ca_lat_gate_m));
  if (!(gap_m > kEps) || std::fabs(sl.SL_l) > lat_gate + kEps) {
    return false;
  }
  const double c = std::cos(path_heading);
  const double s = std::sin(path_heading);
  // Match the native-speed contract of history and kinematic predictions.
  // Kalman supplies deceleration only, not the initial speed magnitude.
  const double vx =
      std::isfinite(obstacle.native_vx) ? obstacle.native_vx : 0.0;
  const double vy =
      std::isfinite(obstacle.native_vy) ? obstacle.native_vy : 0.0;
  const double v_lon = vx * c + vy * s;
  const double speed = std::hypot(obstacle.vx, obstacle.vy);
  const double direction_projection = speed > kEps
      ? (obstacle.vx * c + obstacle.vy * s) / speed : 0.0;
  const double a_lon = obstacle.speed_accel_filter.accel_mps2 * direction_projection;
  if (a_lon_mps2 != nullptr) {
    *a_lon_mps2 = a_lon;
  }
  if (v_lon_mps != nullptr) {
    *v_lon_mps = v_lon;
  }
  // Oncoming / reverse along path: not a front-brake CA target.
  return v_lon > kEps;
}

void UpdateLonCaGate(const PredictionObstacleCollisionConfig& config,
                     bool corridor_ok, double a_lon_mps2, double v_lon_mps,
                     double path_heading, bool* gate_active,
                     std::size_t* enter_streak, std::size_t* exit_streak,
                     WorldModelObstacle* obstacle, bool new_sample) {
  if (obstacle == nullptr || gate_active == nullptr || enter_streak == nullptr ||
      exit_streak == nullptr) {
    return;
  }
  obstacle->lon_ca_active = false;
  obstacle->lon_ca_v0_mps = 0.0;
  obstacle->lon_ca_a_mps2 = 0.0;
  obstacle->lon_ca_heading = path_heading;
  if (!config.lon_ca_enabled) {
    *gate_active = false;
    *enter_streak = 0;
    *exit_streak = 0;
    return;
  }
  const double a_enter = std::max(0.0, config.lon_ca_a_enter_mps2);
  const double a_exit = std::max(0.0, config.lon_ca_a_exit_mps2);
  const std::size_t n_enter =
      std::max<std::size_t>(1, config.lon_ca_enter_confirm_frames);
  const std::size_t n_exit =
      std::max<std::size_t>(1, config.lon_ca_exit_confirm_frames);
  const bool braking_hard = corridor_ok && a_lon_mps2 < -a_enter;
  const bool still_braking = corridor_ok && a_lon_mps2 <= -a_exit;

  if (!new_sample) {
    // Repeated processing of one prediction message cannot confirm a gate.
  } else if (!*gate_active) {
    *exit_streak = 0;
    if (braking_hard) {
      ++(*enter_streak);
    } else {
      *enter_streak = 0;
    }
    if (*enter_streak >= n_enter) {
      *gate_active = true;
      *enter_streak = 0;
      *exit_streak = 0;
    }
  } else {
    *enter_streak = 0;
    if (still_braking) {
      *exit_streak = 0;
    } else {
      ++(*exit_streak);
    }
    if (*exit_streak >= n_exit) {
      *gate_active = false;
      *exit_streak = 0;
    }
  }

  if (*gate_active) {
    obstacle->lon_ca_active = true;
    obstacle->lon_ca_v0_mps = std::max(0.0, v_lon_mps);
    // Keep a negative while active; if momentarily above exit but still in
    // hysteresis, hold last braking magnitude via min(a, -a_exit).
    obstacle->lon_ca_a_mps2 =
        still_braking ? a_lon_mps2 : std::min(a_lon_mps2, -a_exit);
    if (!(obstacle->lon_ca_a_mps2 < -kEps)) {
      obstacle->lon_ca_a_mps2 = -a_exit;
    }
    obstacle->lon_ca_heading =
        std::isfinite(path_heading) ? path_heading : obstacle->heading;
  }
}

namespace {
// A Frenet fit stops where the perception reference ends. Keep the covered
// curve and continue along its last segment to the horizon, rather than
// discarding it for a straight body-heading extrapolation.
std::vector<HistoryFitPoint> HistoryFitPath(const HistoryFitPrediction& fit,
                                            double horizon) {
  auto path = fit.prediction;
  if (!fit.truncated || !fit.valid || fit.mode != "FRENET" ||
      path.size() < 2 || !std::isfinite(horizon)) return path;
  const HistoryFitPoint a = path[path.size() - 2];
  const HistoryFitPoint b = path.back();
  const double span = b.t - a.t;
  if (!(span > kEps) || !std::isfinite(b.t)) return path;
  for (int i = 1; path.back().t < horizon; ++i) {
    HistoryFitPoint p;
    p.t = b.t + i * span;
    if (p.t + kEps >= horizon) p.t = horizon;
    const double ratio = (p.t - b.t) / span;
    p.x = b.x + ratio * (b.x - a.x);
    p.y = b.y + ratio * (b.y - a.y);
    p.s = b.s + ratio * (b.s - a.s);
    p.l = b.l + ratio * (b.l - a.l);
    path.push_back(p);
  }
  return path;
}

WorldModelObstacle::PredictionTrajectory BuildDeceleratingHistoryTrajectory(
    const WorldModelObstacle& obstacle, double horizon, double dt) {
  WorldModelObstacle::PredictionTrajectory trajectory;
  const auto& fit = obstacle.frenet_fit;
  const auto path = HistoryFitPath(fit, horizon);
  if (path.size() < 2 ||
      !((fit.valid && fit.mode == "FRENET") ||
        (fit.mode == "XY" && obstacle.has_fitted_direction)) ||
      path.back().t + kEps < horizon || std::abs(path.front().t) > kEps ||
      std::hypot(path.front().x - obstacle.x, path.front().y - obstacle.y) > 0.1) return trajectory;
  std::vector<double> arc(path.size(), 0.0);
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (!std::isfinite(path[i].x) || !std::isfinite(path[i].y) ||
        !std::isfinite(path[i].t)) return trajectory;
    if (i > 0 && path[i].t <= path[i - 1].t) return trajectory;
    if (i > 0) arc[i] = arc[i - 1] +
        std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  const double v0 = std::hypot(obstacle.native_vx, obstacle.native_vy);
  // lon_ca_a is the gate's signed projected acceleration. Convert it back to
  // motion-tangent magnitude for arc-length timing; retain gate exit hysteresis.
  const double speed = std::hypot(obstacle.vx, obstacle.vy);
  const double projection = speed > kEps
      ? (obstacle.vx * std::cos(obstacle.lon_ca_heading) +
         obstacle.vy * std::sin(obstacle.lon_ca_heading)) / speed : 1.0;
  const double a = projection > kEps
      ? obstacle.lon_ca_a_mps2 / projection : obstacle.lon_ca_a_mps2;
  if (!(a < -kEps) || !std::isfinite(v0)) return trajectory;
  const double stop_time = v0 / -a;
  const double end_time = std::min(horizon, stop_time);
  const double end_arc = v0 * end_time + 0.5 * a * end_time * end_time;
  if (end_arc > arc.back() + kEps) return trajectory;
  double initial_direction = obstacle.heading;
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (arc[i] > kEps) {
      initial_direction = std::atan2(path[i].y - path[0].y, path[i].x - path[0].x);
      break;
    }
  }
  trajectory.probability = 1.0;
  std::size_t next = 1;
  for (int step = 0; step <= static_cast<int>(std::ceil(horizon / dt)); ++step) {
    const double t = std::min(horizon, step * dt);
    const double motion_time = std::min(t, stop_time);
    const double distance = v0 * motion_time + 0.5 * a * motion_time * motion_time;
    while (next + 1 < arc.size() && arc[next] < distance + kEps) ++next;
    const double length = arc[next] - arc[next - 1];
    const double ratio = length > kEps
        ? std::clamp((distance - arc[next - 1]) / length, 0.0, 1.0) : 0.0;
    const auto& left = path[next - 1];
    const auto& right = path[next];
    WorldModelObstacle::TrajectoryPoint point;
    point.x = left.x + ratio * (right.x - left.x);
    point.y = left.y + ratio * (right.y - left.y);
    point.v = std::max(0.0, v0 + a * t);
    point.a = t < stop_time ? a : 0.0;
    point.relative_time = t;
    const double delta = std::atan2(right.y - left.y, right.x - left.x) - initial_direction;
    point.theta = fit.mode == "FRENET"
        ? obstacle.heading + std::atan2(std::sin(delta), std::cos(delta)) : obstacle.heading;
    trajectory.points.push_back(point);
  }
  return trajectory;
}
}  // namespace

std::vector<WorldModelObstacle::PredictionTrajectory> SelectCollisionTrajectories(
    const WorldModelObstacle& obstacle, const PredictionObstacleCollisionConfig& config,
    std::string* source, std::string* reason) {
  *source = "kinematic";
  *reason = "configured";
  // Strategy A: active front lon-CA overrides History Fit / kinematic CV.
  if (obstacle.lon_ca_active) {
    auto history_ca = BuildDeceleratingHistoryTrajectory(obstacle,
        config.future_trajectory_horizon_sec, config.lon_ca_sample_dt_sec);
    if (!history_ca.points.empty()) {
      *source = obstacle.frenet_fit.mode == "FRENET" ? "history_frenet_ca" : "history_xy_ca";
      *reason = "native_speed_decel_gate";
      return {history_ca};
    }
    *source = "kinematic_ca_lon";
    *reason = "front_decel_gate";
    return {BuildLongitudinalCATrajectory(
        obstacle, config.future_trajectory_horizon_sec,
        config.lon_ca_sample_dt_sec)};
  }
  if (obstacle.history_fit_skipped) {
    *reason = "ahead_of_lead_20m_same_direction";
    return {BuildKinematicTrajectory(obstacle, config.future_trajectory_horizon_sec, 0)};
  }
  if (config.obstacle_trajectory_source == "history_fit") {
    const auto& fit = obstacle.frenet_fit;
    const bool frenet = fit.valid && fit.mode == "FRENET";
    const auto path = HistoryFitPath(fit, config.future_trajectory_horizon_sec);
    bool usable = (frenet || (fit.mode == "XY" && obstacle.has_fitted_direction)) &&
        path.size() >= 2 && std::abs(path.front().t) < 1e-6 &&
        path.back().t + 1e-6 >= config.future_trajectory_horizon_sec;
    for (std::size_t i = 0; i < path.size(); ++i) {
      const auto& p = path[i];
      usable = usable && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.t);
      if (i > 0) usable = usable && p.t > path[i - 1].t;
    }
    if (usable) {
      WorldModelObstacle::PredictionTrajectory trajectory;
      trajectory.probability = 1.0;
      double initial_direction = obstacle.heading;
      for (std::size_t i = 1; i < path.size(); ++i) {
        const auto& a = path[i - 1];
        const auto& b = path[i];
        if (std::hypot(b.x - a.x, b.y - a.y) > 1e-5) {
          initial_direction = std::atan2(b.y - a.y, b.x - a.x);
          break;
        }
      }
      for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& p = path[i];
        const auto& a = path[i == 0 ? 0 : i - 1];
        const auto& b = path[i == 0 ? 1 : i];
        WorldModelObstacle::TrajectoryPoint point;
        point.x = p.x; point.y = p.y; point.relative_time = p.t;
        point.v = std::hypot(obstacle.native_vx, obstacle.native_vy);
        point.theta = obstacle.heading;
        if (frenet && i > 0 && point.v > 1e-5) {
          const double delta = std::atan2(b.y - a.y, b.x - a.x) - initial_direction;
          point.theta += std::atan2(std::sin(delta), std::cos(delta));
        }
        trajectory.points.push_back(point);
      }
      *source = frenet ? "history_frenet" : "history_xy";
      *reason = fit.reason;
      return {trajectory};
    }
    *reason = fit.truncated ? "history_reference_end" :
        "history_unavailable_or_incomplete:" + fit.reason;
  } else if (!config.use_kinematic_trajectory && !obstacle.prediction_trajectories.empty()) {
    *source = "prediction";
    auto trajectories = obstacle.prediction_trajectories;
    for (auto& trajectory : trajectories) {
      if (trajectory.points.empty() || trajectory.points.front().relative_time <= 1e-6) continue;
      WorldModelObstacle::TrajectoryPoint current;
      current.x = obstacle.x; current.y = obstacle.y; current.theta = obstacle.heading;
      current.v = std::hypot(obstacle.vx, obstacle.vy);
      trajectory.points.insert(trajectory.points.begin(), current);
    }
    return trajectories;
  }
  return {BuildKinematicTrajectory(obstacle, config.future_trajectory_horizon_sec, 0)};
}

namespace {

// Vehicle-frame ego path segment nearest to (x, y). The first call scans the
// whole path; later calls walk from the previous segment toward closer
// neighbours (either way: a target may travel against the path), since the
// predicted target moves only a few segments per integration step.
struct PathSegmentMatch {
  bool valid = false;
  std::size_t segment = 0;
  double heading = 0.0;
};

double SegmentHeading(const std::vector<WorldModelTrajectoryPoint>& path,
                      std::size_t i) {
  return std::atan2(path[i + 1].y - path[i].y, path[i + 1].x - path[i].x);
}

double SegmentDistance(const std::vector<WorldModelTrajectoryPoint>& path,
                       std::size_t i, double x, double y) {
  const double dx = path[i + 1].x - path[i].x;
  const double dy = path[i + 1].y - path[i].y;
  const double length_sq = dx * dx + dy * dy;
  if (!(length_sq > kEps * kEps)) {
    return std::hypot(path[i].x - x, path[i].y - y);
  }
  const double u = std::clamp(
      ((x - path[i].x) * dx + (y - path[i].y) * dy) / length_sq, 0.0, 1.0);
  return std::hypot(path[i].x + u * dx - x, path[i].y + u * dy - y);
}

PathSegmentMatch MatchPathSegment(
    const std::vector<WorldModelTrajectoryPoint>& path, double x, double y,
    const PathSegmentMatch* previous) {
  PathSegmentMatch match;
  if (path.size() < 2U) return match;
  const std::size_t last = path.size() - 2U;
  if (previous != nullptr && previous->valid) {
    std::size_t i = std::min(previous->segment, last);
    double best = SegmentDistance(path, i, x, y);
    for (;;) {
      const double ahead =
          i < last ? SegmentDistance(path, i + 1, x, y)
                   : std::numeric_limits<double>::infinity();
      const double behind =
          i > 0 ? SegmentDistance(path, i - 1, x, y)
                : std::numeric_limits<double>::infinity();
      if (ahead < best && ahead <= behind) {
        best = ahead;
        ++i;
      } else if (behind < best) {
        best = behind;
        --i;
      } else {
        break;
      }
    }
    match.valid = true;
    match.segment = i;
  } else {
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i <= last; ++i) {
      const double distance = SegmentDistance(path, i, x, y);
      if (distance < best) {
        best = distance;
        match.valid = true;
        match.segment = i;
      }
    }
  }
  if (match.valid) match.heading = SegmentHeading(path, match.segment);
  return match;
}

// Path heading rate per metre around a segment (signed curvature).
double PathCurvatureAt(const std::vector<WorldModelTrajectoryPoint>& path,
                       std::size_t segment) {
  constexpr double kHalfSpanM = 2.0;
  std::size_t behind = segment, ahead = segment;
  while (behind > 0 && path[segment].s - path[behind].s < kHalfSpanM) --behind;
  while (ahead + 2 < path.size() && path[ahead + 1].s - path[segment + 1].s <
                                        kHalfSpanM) {
    ++ahead;
  }
  const double ds = path[ahead + 1].s - path[behind].s;
  if (ahead == behind || !(ds > kEps)) return 0.0;
  return std::remainder(SegmentHeading(path, ahead) -
                            SegmentHeading(path, behind),
                        2.0 * M_PI) /
         (0.5 * (path[ahead + 1].s + path[ahead].s) -
          0.5 * (path[behind + 1].s + path[behind].s));
}

}  // namespace

bool BuildYawRateHistoryFit(
    const WorldModelObstacle& obstacle,
    const std::vector<WorldModelTrajectoryPoint>& ego_path, double horizon_sec,
    double min_abs_yaw_rate_radps, double min_relative_heading_rad,
    HistoryFitPrediction* out) {
  if (out == nullptr) return false;
  *out = HistoryFitPrediction{};
  const auto& fit = obstacle.frenet_fit;
  if (!obstacle.has_history_yaw_rate) {
    out->reason = "no_yaw_rate";
    return false;
  }
  out->yaw_rate_radps = obstacle.history_yaw_rate_radps;
  if (obstacle.is_static || fit.prediction.size() < 2 ||
      !((fit.valid && fit.mode == "FRENET") ||
        (fit.mode == "XY" && obstacle.has_fitted_direction)) ||
      !std::isfinite(horizon_sec) || horizon_sec <= 0.0) {
    out->reason = "no_history_prediction";
    return false;
  }
  const double speed = std::hypot(obstacle.native_vx, obstacle.native_vy);
  const double heading = obstacle.history_heading;
  if (!std::isfinite(obstacle.history_yaw_rate_radps) ||
      !std::isfinite(speed) || !std::isfinite(heading) ||
      !std::isfinite(obstacle.history_reference_heading)) {
    out->reason = "invalid_state";
    return false;
  }
  // "Parallel" follows the ego path tangent at each predicted point; without
  // a path it is the fixed tangent at the target's current projection.
  PathSegmentMatch match =
      MatchPathSegment(ego_path, obstacle.x, obstacle.y, nullptr);
  out->reference_type = match.valid ? "EGO_PATH" : "FIXED_TANGENT";
  const double reference0 =
      match.valid ? match.heading : obstacle.history_reference_heading;
  // Along the path or against it, whichever is nearer.
  const double flip = std::cos(heading - reference0) >= 0.0 ? 0.0 : M_PI;
  double relative = std::remainder(heading - reference0 - flip, 2.0 * M_PI);
  // The observed yaw rate includes the turn needed just to follow the path;
  // only the remainder changes the angle to it.
  const double path_turn_rate =
      match.valid ? PathCurvatureAt(ego_path, match.segment) * speed *
                        std::cos(relative) * (flip == 0.0 ? 1.0 : -1.0)
                  : 0.0;
  double rate = obstacle.history_yaw_rate_radps - path_turn_rate;
  out->relative_heading_deg = relative * 180.0 / M_PI;
  if (std::abs(rate) < min_abs_yaw_rate_radps) {
    out->reason = "yaw_rate_below_min";
    return false;
  }
  if (std::abs(relative) < min_relative_heading_rad) {
    out->reason = "aligned_with_path";
    return false;
  }

  constexpr double kOutputDt = 0.2;
  constexpr int kSubsteps = 4;
  constexpr double kDt = kOutputDt / kSubsteps;
  double x = obstacle.x, y = obstacle.y;
  const int steps = static_cast<int>(std::ceil(horizon_sec / kOutputDt));
  out->prediction.reserve(steps + 1);
  const auto push = [out, &x, &y](double t) {
    HistoryFitPoint p;
    p.x = x;
    p.y = y;
    p.t = t;
    p.s = std::numeric_limits<double>::quiet_NaN();
    p.l = std::numeric_limits<double>::quiet_NaN();
    out->prediction.push_back(p);
  };
  push(0.0);
  double t = 0.0;
  for (int step = 1; step <= steps; ++step) {
    const double t_end = std::min(horizon_sec, step * kOutputDt);
    while (t + kEps < t_end) {
      const double dt = std::min(kDt, t_end - t);
      double next = relative + rate * dt;
      if (relative * rate < 0.0 && relative * next <= 0.0) {
        next = 0.0;  // Reached parallel: hold, never credit turning past it.
        rate = 0.0;
      } else if (std::abs(next) >= 0.5 * M_PI) {
        next = std::copysign(0.5 * M_PI, next);
        rate = 0.0;
      }
      if (match.valid) match = MatchPathSegment(ego_path, x, y, &match);
      const double reference =
          (match.valid ? match.heading : reference0) + flip;
      const double mid = reference + 0.5 * (relative + next);
      x += speed * std::cos(mid) * dt;
      y += speed * std::sin(mid) * dt;
      relative = next;
      t += dt;
    }
    push(t_end);
  }
  out->valid = true;
  out->mode = "YAW_RATE";
  out->motion_model = "YAW_RATE";
  out->reason = "ok";
  out->span_sec = fit.span_sec;
  return true;
}

std::vector<WorldModelObstacle::PredictionTrajectory>
SelectYawRateReliefTrajectories(
    const WorldModelObstacle& obstacle,
    const PredictionObstacleCollisionConfig& config) {
  using Type = WorldModelObstacle::ObstacleType;
  using SubType = WorldModelObstacle::ObstacleSubType;
  // Path-parallel turn relief is a motor-vehicle assumption. A VRU subtype
  // must not inherit it from a conflicting VEHICLE primary classification.
  const bool vru_subtype = obstacle.sub_type == SubType::ST_PEDESTRIAN ||
                           obstacle.sub_type == SubType::ST_CART ||
                           obstacle.sub_type == SubType::ST_MOTORCYCLE ||
                           obstacle.sub_type == SubType::ST_TRICYCLE;
  const auto& fit = obstacle.yaw_rate_fit;
  if (obstacle.type != Type::VEHICLE || vru_subtype || obstacle.is_static ||
      obstacle.history_fit_skipped || !fit.valid ||
      fit.motion_model != "YAW_RATE") {
    return {};
  }
  // Reuse the unchanged primary selector on a copy whose history geometry is
  // the yaw-rate path, so relief differs from the primary only in turning
  // (same lon-CA timing, native speed and body heading along the path).
  WorldModelObstacle proxy = obstacle;
  proxy.frenet_fit = fit;
  proxy.frenet_fit.valid = true;
  proxy.frenet_fit.mode = "FRENET";
  proxy.frenet_fit.truncated = false;
  auto relief_config = config;
  relief_config.obstacle_trajectory_source = "history_fit";
  std::string source, reason;
  auto trajectories =
      SelectCollisionTrajectories(proxy, relief_config, &source, &reason);
  if (source != "history_frenet" && source != "history_frenet_ca") return {};
  return trajectories;
}

void ApplyPredictionTrajectorySourcePolicy(WorldModelObstacle* obstacle,
                                           double horizon_sec) {
  if (obstacle == nullptr) {
    return;
  }
  if (obstacle->prediction_trajectories.empty()) {
    return;
  }

  std::vector<WorldModelObstacle::PredictionTrajectory> rewritten;
  rewritten.reserve(obstacle->prediction_trajectories.size());
  for (const auto& trajectory : obstacle->prediction_trajectories) {
    if (UsePredictionTrajectoryByManeuver(trajectory.maneuver_type)) {
      rewritten.push_back(trajectory);
    } else {
      rewritten.push_back(BuildKinematicTrajectory(
          *obstacle, horizon_sec, trajectory.maneuver_type));
    }
  }
  obstacle->prediction_trajectories = std::move(rewritten);
}

}  // namespace safety_guardian
}  // namespace deepway
