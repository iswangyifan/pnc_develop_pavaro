/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/prediction_obstacle_utils.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kEps = 1.0e-6;
constexpr uint32_t kManeuverUnknown = 0;
constexpr uint32_t kManeuverStationary = 1;

}  // namespace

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

WorldModelObstacle::PredictionTrajectory BuildConstantVelocityTrajectory(
    const WorldModelObstacle& obstacle, double horizon_sec,
    uint32_t maneuver_type, double sample_dt_sec) {
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.maneuver_type = maneuver_type;
  trajectory.probability = 1.0;

  const double horizon = std::max(0.0, horizon_sec);
  const double dt = sample_dt_sec > kEps ? sample_dt_sec : horizon;
  const double speed = std::hypot(obstacle.vx, obstacle.vy);
  const double theta =
      speed > kEps ? std::atan2(obstacle.vy, obstacle.vx) : obstacle.heading;

  const int sample_count =
      horizon <= kEps ? 1
                      : static_cast<int>(std::floor(horizon / dt + kEps)) + 1;
  trajectory.points.reserve(static_cast<std::size_t>(std::max(1, sample_count)));
  for (int i = 0; i < sample_count; ++i) {
    const double t =
        (i + 1 >= sample_count) ? horizon : static_cast<double>(i) * dt;
    WorldModelObstacle::TrajectoryPoint point;
    point.x = obstacle.x + obstacle.vx * t;
    point.y = obstacle.y + obstacle.vy * t;
    point.theta = theta;
    point.v = speed;
    point.a = 0.0;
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
    point.theta = theta;
    point.v = speed;
    point.relative_time = 0.0;
    trajectory.points.emplace_back(point);
  }
  return trajectory;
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
      rewritten.push_back(BuildConstantVelocityTrajectory(
          *obstacle, horizon_sec, trajectory.maneuver_type));
    }
  }
  obstacle->prediction_trajectories = std::move(rewritten);
}

}  // namespace safety_guardian
}  // namespace deepway
