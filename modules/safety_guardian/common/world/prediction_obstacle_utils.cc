/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/prediction_obstacle_utils.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace deepway {
namespace safety_guardian {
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
  const double vx =
      std::isfinite(obstacle.native_vx) ? obstacle.native_vx : 0.0;
  const double vy =
      std::isfinite(obstacle.native_vy) ? obstacle.native_vy : 0.0;
  const double speed0 = std::hypot(vx, vy);
  const double theta0 =
      speed0 > kEps ? std::atan2(vy, vx) : obstacle.heading;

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

std::vector<WorldModelObstacle::PredictionTrajectory> SelectCollisionTrajectories(
    const WorldModelObstacle& obstacle, const PredictionObstacleCollisionConfig& config,
    std::string* source, std::string* reason) {
  *source = "kinematic";
  *reason = "configured";
  if (obstacle.history_fit_skipped) {
    *reason = "ahead_of_lead_20m_same_direction";
    return {BuildKinematicTrajectory(obstacle, config.future_trajectory_horizon_sec, 0)};
  }
  if (config.obstacle_trajectory_source == "history_fit") {
    const auto& fit = obstacle.frenet_fit;
    const bool frenet = fit.valid && fit.mode == "FRENET";
    bool usable = (frenet || (fit.mode == "XY" && obstacle.has_fitted_velocity)) &&
        !fit.truncated && fit.prediction.size() >= 2 &&
        std::abs(fit.prediction.front().t) < 1e-6 &&
        fit.prediction.back().t + 1e-6 >= config.future_trajectory_horizon_sec;
    for (std::size_t i = 0; i < fit.prediction.size(); ++i) {
      const auto& p = fit.prediction[i];
      usable = usable && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.t);
      if (i > 0) usable = usable && p.t > fit.prediction[i - 1].t;
    }
    if (usable) {
      WorldModelObstacle::PredictionTrajectory trajectory;
      trajectory.probability = 1.0;
      double initial_direction = obstacle.heading;
      for (std::size_t i = 1; i < fit.prediction.size(); ++i) {
        const auto& a = fit.prediction[i - 1];
        const auto& b = fit.prediction[i];
        if (std::hypot(b.x - a.x, b.y - a.y) > 1e-5) {
          initial_direction = std::atan2(b.y - a.y, b.x - a.x);
          break;
        }
      }
      for (std::size_t i = 0; i < fit.prediction.size(); ++i) {
        const auto& p = fit.prediction[i];
        const auto& a = fit.prediction[i == 0 ? 0 : i - 1];
        const auto& b = fit.prediction[i == 0 ? 1 : i];
        WorldModelObstacle::TrajectoryPoint point;
        point.x = p.x; point.y = p.y; point.relative_time = p.t;
        point.v = std::hypot(b.x - a.x, b.y - a.y) / (b.t - a.t);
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
