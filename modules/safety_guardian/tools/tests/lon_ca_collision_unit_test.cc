/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>

#include "common/world/prediction_obstacle_utils.h"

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
  obstacle.kalman_vx = 10.0;
  obstacle.kalman_vy = 0.0;
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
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
  obstacle.has_fitted_velocity = true;
  return obstacle;
}

}  // namespace

int main() {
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
  check(std::fabs(v_lon - 10.0) < 1e-9, "v_lon uses kalman along path");

  bool active = false;
  std::size_t enter = 0;
  std::size_t exit = 0;
  sg::UpdateLonCaGate(config, true, a_lon, v_lon, 0.0, &active, &enter, &exit,
                      &obstacle);
  check(!obstacle.lon_ca_active && enter == 1, "first brake frame stays idle");
  sg::UpdateLonCaGate(config, true, a_lon, v_lon, 0.0, &active, &enter, &exit,
                      &obstacle);
  check(obstacle.lon_ca_active && active, "second consecutive frame activates");

  std::string source;
  std::string reason;
  auto trajectories =
      sg::SelectCollisionTrajectories(obstacle, config, &source, &reason);
  check(source == "kinematic_ca_lon" && reason == "front_decel_gate",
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

  return failures ? 1 : 0;
}
