/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <limits>
#include "common/world/prediction_obstacle_utils.h"
#include "common/geometry/prediction_obstacle_path_collision.h"

namespace sg = deepway::safety_guardian;
int main() {
  int failures = 0;
  auto check = [&](bool condition, const char* message) {
    if (!condition) { ++failures; std::cerr << message << '\n'; }
  };
  sg::WorldModelObstacle obstacle;
  obstacle.x = 10.0;
  obstacle.vx = 2.0;
  obstacle.heading = 0.3;
  obstacle.has_fitted_velocity = true;
  obstacle.frenet_fit.valid = true;
  obstacle.frenet_fit.mode = "FRENET";
  obstacle.frenet_fit.reason = "ok";
  for (int i = 0; i <= 20; ++i) {
    sg::HistoryFitPoint p;
    p.t = i * 0.2;
    p.x = 10.0 + 2.0 * p.t;
    p.y = 0.25 * p.t * p.t;
    obstacle.frenet_fit.prediction.push_back(p);
  }
  sg::PredictionObstacleCollisionConfig config;
  config.future_trajectory_horizon_sec = 4.0;
  config.warning_ttc_sec = 4.1;
  std::string source, reason;
  auto select = [&]() {
    return sg::SelectCollisionTrajectories(obstacle, config, &source, &reason);
  };
  auto result = select();
  check(source == "kinematic" && result[0].points.back().y == 0.0,
        "legacy must ignore shadow fit");
  config.obstacle_trajectory_source = "history_fit";
  result = select();
  check(source == "history_frenet" && result[0].points.back().y == 4.0,
        "curved history must select full Frenet trajectory");
  check(result[0].points.back().theta > obstacle.heading,
        "Frenet body heading must follow curvature");
  // A small ego body at the end of the curved prediction is missed by the
  // straight legacy extrapolation, but must be hit by History Fit.
  obstacle.length = 1.0;
  obstacle.width = 1.0;
  sg::EgoPredictedTrajectory ego;
  ego.trajectory_valid = true;
  sg::EgoPredictedTrajectorySample sample;
  sample.relative_time = 4.0;
  sample.x = 18.0;
  sample.y = 4.0;
  sample.tractor_polygon = {{17.5, 3.5}, {18.5, 3.5}, {18.5, 4.5}, {17.5, 4.5}};
  ego.trajectory_samples.push_back(sample);
  sg::EgoGeometryConfig geometry;
  sg::TrailerCollisionConfig trailer;
  auto collision = sg::EvaluatePredictionObstacleFutureCollision(
      obstacle, ego, geometry, config, trailer, false, nullptr);
  check(collision.valid && collision.severity != sg::RiskSeverity::NONE,
        "History Fit must reach polygon collision detection");
  obstacle.collision_prediction_cached = true;
  obstacle.collision_prediction_config_source = "history_fit";
  obstacle.collision_prediction_config_kinematic = config.use_kinematic_trajectory;
  obstacle.collision_prediction_horizon_sec = config.future_trajectory_horizon_sec;
  obstacle.collision_prediction_trajectories = result;
  const auto saved_fit = obstacle.frenet_fit;
  obstacle.frenet_fit.prediction.clear();
  const auto cached_collision = sg::EvaluatePredictionObstacleFutureCollision(
      obstacle, ego, geometry, config, trailer, false, nullptr);
  check(cached_collision.severity == collision.severity &&
        cached_collision.time_sec == collision.time_sec,
        "collision detection reuses cached trajectory without regenerating fit");
  obstacle.frenet_fit = saved_fit;
  config.obstacle_trajectory_source = "legacy";
  collision = sg::EvaluatePredictionObstacleFutureCollision(
      obstacle, ego, geometry, config, trailer, false, nullptr);
  check(collision.severity == sg::RiskSeverity::NONE,
        "changed source bypasses incompatible cached trajectory");
  obstacle.collision_prediction_cached = false;
  config.obstacle_trajectory_source = "history_fit";
  for (auto& p : obstacle.frenet_fit.prediction) p.y = -p.y;
  result = select();
  check(result[0].points.back().theta < obstacle.heading,
        "right curve must rotate body in opposite direction");
  for (auto& p : obstacle.frenet_fit.prediction) p.y = -p.y;
  obstacle.heading += 3.141592653589793;
  result = select();
  check(result[0].points.front().theta == obstacle.heading &&
        result[0].points.back().theta > obstacle.heading,
        "reverse motion must preserve initial body offset");
  obstacle.frenet_fit.truncated = true;
  result = select();
  check(source == "kinematic" && reason == "history_reference_end" &&
        result[0].points.back().y == 0.0, "truncation must fall back whole trajectory");
  obstacle.frenet_fit.truncated = false;
  obstacle.frenet_fit.valid = false;
  obstacle.frenet_fit.mode = "XY";
  result = select();
  check(source == "history_xy" && result[0].points.back().theta == obstacle.heading,
        "XY fit must preserve body heading");
  obstacle.frenet_fit.prediction.back().x = std::numeric_limits<double>::quiet_NaN();
  result = select();
  check(source == "kinematic", "invalid fit point must fall back");
  obstacle.frenet_fit.prediction.clear();
  result = select();
  check(source == "kinematic", "missing history must fall back");
  return failures ? 1 : 0;
}
