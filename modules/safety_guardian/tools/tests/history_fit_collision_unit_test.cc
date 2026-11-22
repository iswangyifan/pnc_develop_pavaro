/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <limits>
#include "common/world/prediction_obstacle_utils.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "gtest/gtest.h"

namespace sg = deepway::safety_guardian;
static int RunLegacyMain() {
  int failures = 0;
  auto check = [&](bool condition, const char* message) {
    if (!condition) { ++failures; std::cerr << message << '\n'; }
  };
  sg::WorldModelObstacle obstacle;
  obstacle.x = 10.0;
  obstacle.vx = 2.0;
  obstacle.native_vx = 2.0;
  obstacle.heading = 0.3;
  obstacle.has_fitted_direction = true;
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
  sg::WorldModel static_world;
  sg::WorldModelObstacle static_obstacle;
  static_obstacle.is_static = true;
  static_obstacle.x = 10.0;
  static_obstacle.length = 4.0;
  static_obstacle.width = 2.0;
  static_obstacle.vx = 10.0;
  static_obstacle.has_acceleration = true;
  static_obstacle.ax = 3.0;
  static_world.processed_prediction_obstacles.push_back(static_obstacle);
  const auto static_polygons = sg::CollectLateralEscapeObstaclePolygons(
      static_world, sg::SafetyGuardianConfig{});
  check(static_polygons.size() == 1 && !static_polygons.front().has_velocity &&
        !static_polygons.front().has_acceleration,
        "classified static obstacle keeps current pose despite residual motion");
  sg::WorldModelObstacle::PredictionTrajectory chosen;
  sg::WorldModelObstacle::TrajectoryPoint p0, p1;
  p1.y = 3.0;
  p1.theta = 1.5707963267948966;
  p1.relative_time = 1.0;
  chosen.points = {p0, p1};
  sg::WorldModelObstacle::TrajectoryPoint sampled;
  check(sg::SampleSelectedPredictionTrajectory(chosen, 0.5, &sampled) &&
        sampled.x == 0.0 && sampled.y == 1.5 &&
        std::fabs(sampled.theta - 0.7853981633974483) < 1e-9,
        "selected trajectory interpolation retains curved position and body heading");
  sg::CollisionQueryObject query_object;
  query_object.selected_trajectory = &chosen;
  query_object.prediction_half_length_m = 2.0;
  query_object.prediction_half_width_m = 0.5;
  query_object.has_velocity = true;
  query_object.vx = 100.0;
  const auto polygon = sg::ProjectCollisionObjectPolygon(query_object, 0.5);
  double center_x = 0.0, center_y = 0.0;
  for (const auto& p : polygon) { center_x += p.x; center_y += p.y; }
  check(polygon.size() == 4 && std::fabs(center_x) < 1e-9 &&
        std::fabs(center_y / 4.0 - 1.5) < 1e-9,
        "search collision ignores conflicting velocity and uses selected pose");
  check(sg::EgoGeometryConfig{}.collision_buffer_m == 0.2,
        "ego collision buffer defaults to 0.2m");
  obstacle.type = sg::WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.sub_type = sg::WorldModelObstacle::ObstacleSubType::ST_CAR;
  check(sg::PredictionObstacleBufferM(config, obstacle) == 0.2,
        "car collision buffer is 0.2m");
  obstacle.sub_type = sg::WorldModelObstacle::ObstacleSubType::ST_FREIGHT_HAULER;
  check(sg::PredictionObstacleBufferM(config, obstacle) == 0.3,
        "truck collision buffer is 0.3m");
  obstacle.type = sg::WorldModelObstacle::ObstacleType::PEDESTRIAN;
  check(sg::PredictionObstacleBufferM(config, obstacle) == 0.3,
        "VRU collision buffer is 0.3m");
  obstacle.type = sg::WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.sub_type = sg::WorldModelObstacle::ObstacleSubType::ST_CAR;
  config.future_trajectory_horizon_sec = 4.0;
  config.warning_ttc_sec = 4.1;
  std::string source, reason;
  auto select = [&]() {
    auto trajectories = sg::SelectCollisionTrajectories(obstacle, config, &source, &reason);
    obstacle.collision_prediction_cached = true;
    obstacle.collision_prediction_trajectories = trajectories;
    return trajectories;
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
  check(collision.severity == cached_collision.severity,
        "downstream config changes do not reselect the cached obstacle prediction");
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
  check(source == "history_frenet" && result[0].points.back().y == 4.0,
        "truncated fit already covering the horizon is used as is");
  const auto full_prediction = obstacle.frenet_fit.prediction;
  obstacle.frenet_fit.prediction.resize(11);  // Reference ends at t=2.0.
  result = select();
  const auto& extended_end = result[0].points.back();
  check(source == "history_frenet" && result[0].points.size() == 21 &&
        extended_end.relative_time == 4.0 &&
        std::fabs(extended_end.x - 18.0) < 1e-9 &&
        std::fabs(extended_end.y - 2.9) < 1e-9,
        "reference end keeps covered curve and extends its last segment");
  obstacle.lon_ca_active = true;
  obstacle.lon_ca_a_mps2 = -1.0;
  obstacle.lon_ca_heading = 0.0;
  result = select();
  check(source == "history_frenet_ca",
        "decelerating target keeps truncated Frenet curve");
  obstacle.lon_ca_active = false;
  obstacle.frenet_fit.prediction = full_prediction;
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

TEST(history_fit_collision_unit_test, RunAll) {
  EXPECT_EQ(RunLegacyMain(), 0);
}

