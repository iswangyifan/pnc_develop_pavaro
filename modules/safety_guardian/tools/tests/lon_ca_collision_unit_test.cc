/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <memory>

#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "gtest/gtest.h"

namespace sg = deepway::safety_guardian;

namespace {

sg::WorldModelObstacle MakeFrontObstacle() {
  sg::WorldModelObstacle obstacle;
  obstacle.x = 20.0;
  obstacle.y = 0.0;
  obstacle.length = 5.0;
  obstacle.width = 2.0;
  obstacle.heading = 0.0;
  obstacle.has_acceleration = true;
  obstacle.speed_accel_filter.valid = true;
  obstacle.speed_accel_filter.accel_mps2 = -3.0;
  obstacle.kalman_vx = 7.5;
  obstacle.kalman_vy = 0.0;
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
  obstacle.native_vx = 10.0;
  obstacle.native_vy = 0.0;
  obstacle.ax = -3.0;
  obstacle.ay = 5.0;  // must not affect lon-CA polyline lateral motion
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 0.2;
  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.frenet_fit.valid = true;
  obstacle.frenet_fit.mode = "FRENET";
  obstacle.frenet_fit.reason = "ok";
  for (int i = 0; i <= 25; ++i) {
    sg::HistoryFitPoint p;
    p.t = i * 0.2;
    p.x = 20.0 + 10.0 * p.t;
    p.y = 0.0;
    obstacle.frenet_fit.prediction.push_back(p);
  }
  obstacle.has_fitted_direction = true;
  return obstacle;
}

}  // namespace

static int RunLegacyMain() {
  int failures = 0;
  auto check = [&](bool ok, const char* message) {
    if (!ok) {
      ++failures;
      std::cerr << message << '\n';
    }
  };

  sg::PredictionObstacleCollisionConfig config;
  config.lon_ca_enabled = true;
  config.lon_ca_a_enter_mps2 = 1.0;
  config.lon_ca_a_exit_mps2 = 0.5;
  config.lon_ca_enter_confirm_frames = 2;
  config.lon_ca_exit_confirm_frames = 3;
  config.lon_ca_sample_dt_sec = 0.5;
  config.future_trajectory_horizon_sec = 5.0;
  config.obstacle_trajectory_source = "history_fit";

  auto obstacle = MakeFrontObstacle();
  double a_lon = 0.0;
  double v_lon = 0.0;
  check(sg::EvaluateLonCaCorridorCandidate(obstacle, 6.5, 1.3, config, &a_lon,
                                           &v_lon),
        "front corridor candidate");
  check(std::fabs(a_lon - (-3.0)) < 1e-9, "a_lon uses path projection of ax");
  check(std::fabs(v_lon - 10.0) < 1e-9,
        "v_lon uses native speed even when Kalman speed differs");

  bool active = false;
  std::size_t enter = 0;
  std::size_t exit = 0;
  sg::UpdateLonCaGate(config, true, a_lon, v_lon, 0.0, &active, &enter, &exit,
                      &obstacle);
  check(!obstacle.lon_ca_active && enter == 1, "first brake frame stays idle");
  for (int i = 0; i < 5; ++i) {
    sg::UpdateLonCaGate(config, true, a_lon, v_lon, 0.0, &active, &enter, &exit,
                        &obstacle, false);
  }
  check(!active && enter == 1, "duplicate messages cannot confirm braking gate");
  sg::UpdateLonCaGate(config, true, a_lon, v_lon, 0.0, &active, &enter, &exit,
                      &obstacle);
  check(obstacle.lon_ca_active && active, "second consecutive frame activates");

  std::string source;
  std::string reason;
  auto trajectories =
      sg::SelectCollisionTrajectories(obstacle, config, &source, &reason);
  check(source == "history_frenet_ca" && reason == "native_speed_decel_gate",
        "active gate overrides History Fit");
  check(!trajectories.empty() && trajectories[0].points.size() >= 2,
        "CA trajectory has samples");

  // t_stop = 10/3 ≈ 3.333s; at t=5s must be stopped, no reverse.
  const auto& back = trajectories[0].points.back();
  check(std::fabs(back.relative_time - 5.0) < 1e-9, "horizon endpoint");
  check(back.v == 0.0, "stopped after t_stop");
  const double s_stop = 10.0 * 10.0 / (2.0 * 3.0);
  check(std::fabs(back.x - (20.0 + s_stop)) < 1e-6, "park at stop distance");
  check(std::fabs(back.y - 0.0) < 1e-9, "ay must not move laterally");

  // Mid sample before stop still decelerating.
  sg::WorldModelObstacle::TrajectoryPoint mid;
  check(sg::SampleSelectedPredictionTrajectory(trajectories[0], 1.0, &mid) &&
            mid.v > 0.0 && mid.v < 10.0 && mid.a < 0.0,
        "pre-stop sample decelerates");

  auto curved = obstacle;
  curved.frenet_fit.prediction.clear();
  for (int i = 0; i <= 25; ++i) {
    sg::HistoryFitPoint p;
    p.t = 0.2 * i;
    const double angle = 10 * p.t / 50;
    p.x = 20 + 50 * std::sin(angle);
    p.y = 50 * (1 - std::cos(angle));
    curved.frenet_fit.prediction.push_back(p);
  }
  auto curved_trajectories = sg::SelectCollisionTrajectories(curved, config, &source, &reason);
  const auto& curve_end = curved_trajectories.front().points.back();
  check(source == "history_frenet_ca" && curve_end.v == 0 &&
        std::hypot(curve_end.x - (20 + 50 * std::sin(s_stop / 50)),
                   curve_end.y - 50 * (1 - std::cos(s_stop / 50))) < 0.03,
        "decelerating target follows fitted curve to stop");
  const auto& curve_before_end = curved_trajectories.front().points[
      curved_trajectories.front().points.size() - 2];
  check(curve_end.x == curve_before_end.x && curve_end.y == curve_before_end.y,
        "curve prediction freezes after stopping without reversing");

  // Outside corridor: clear gate after exit confirms.
  obstacle.sl_coordinate.SL_l = 10.0;
  for (int i = 0; i < 3; ++i) {
    check(!sg::EvaluateLonCaCorridorCandidate(obstacle, 6.5, 1.3, config,
                                              &a_lon, &v_lon),
          "large |SL_l| leaves corridor");
    sg::UpdateLonCaGate(config, false, a_lon, v_lon, 0.0, &active, &enter,
                        &exit, &obstacle);
  }
  check(!obstacle.lon_ca_active, "exit confirm clears gate");
  trajectories =
      sg::SelectCollisionTrajectories(obstacle, config, &source, &reason);
  check(source == "history_frenet",
        "after exit, History Fit selection returns");

  // Disabled config never activates.
  config.lon_ca_enabled = false;
  obstacle = MakeFrontObstacle();
  active = false;
  enter = exit = 0;
  check(sg::EvaluateLonCaCorridorCandidate(obstacle, 6.5, 1.3, config, &a_lon,
                                           &v_lon) == false,
        "disabled config rejects candidate");
  sg::UpdateLonCaGate(config, true, -3.0, 10.0, 0.0, &active, &enter, &exit,
                      &obstacle);
  check(!obstacle.lon_ca_active, "disabled gate stays inactive");

  // Integration: active CA must not replace the configured native velocity
  // with Kalman velocity after enrichment. Biased native speed makes the two
  // estimates differ while the position history clearly shows braking.
  sg::SafetyGuardianConfig processing_config;
  processing_config.prediction_obstacle_processing.drop_radar_only = false;
  processing_config.prediction_obstacle_collision.lon_ca_enabled = true;
  processing_config.prediction_obstacle_collision.lon_ca_enter_confirm_frames = 1;
  processing_config.prediction_obstacle_collision.obstacle_direction_source =
      sg::ObstacleDirectionSource::kNative;
  auto injector = std::make_shared<sg::DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(processing_config);
  sg::PredictionObstacleProcessTask process(injector);
  bool saw_active_ca = false;
  for (int i = 0; i <= 20; ++i) {
    const double t = 0.1 * i;
    sg::Frame frame;
    frame.Init(i + 1, 10.0 + t, sg::InputSnapshot{});
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.world_x = 10.0 * t;
    ego->state.speed_mps = 10.0;
    for (int x = 0; x <= 100; ++x) {
      sg::EgoPredictedPathPoint p;
      p.x = p.s = x;
      ego->ego_predicted_trajectory.path_points.push_back(p);
    }
    auto input_obstacle = MakeFrontObstacle();
    input_obstacle.id = 1;
    input_obstacle.x = 40.0 + 4.0 * t - 1.5 * t * t;
    input_obstacle.vx = 17.0 - 3.0 * t;
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = true;
    world->prediction_obstacles.push_back(input_obstacle);
    sg::GuardianOutput output;
    check(process.Execute(&frame, &output), "CA processing executes");
    check(world->processed_prediction_obstacles.size() == 1, "CA target processed");
    if (world->processed_prediction_obstacles.empty()) continue;
    const auto& processed = world->processed_prediction_obstacles.front();
    if (!processed.lon_ca_active) continue;
    saw_active_ca = true;
    check(std::fabs(processed.vx - input_obstacle.vx) < 1e-9 &&
              processed.direction_source == "native",
          "active CA preserves native velocity and selected direction source");
    check(std::fabs(processed.lon_ca_v0_mps - input_obstacle.vx) < 1e-9,
          "active CA starts at native longitudinal speed");
  }
  check(saw_active_ca, "integration scenario activates CA gate");

  return failures ? 1 : 0;
}

TEST(lon_ca_collision_unit_test, RunAll) {
  EXPECT_EQ(RunLegacyMain(), 0);
}

