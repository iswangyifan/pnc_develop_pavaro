/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>

#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/debug/debug_frame_builder.h"
#include "common/risk/lon_brake_decel.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"
#include "tasks/builders/processing/frenet_fit_shadow.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "gtest/gtest.h"

namespace sg = deepway::safety_guardian;
namespace {
int failures = 0;
void Check(bool condition, const char* message) {
  if (!condition) {
    ++failures;
    std::cerr << "[FAILED] " << message << '\n';
  }
}
void Near(double value, double expected, double tolerance, const char* message) {
  Check(std::abs(value - expected) <= tolerance, message);
}
sg::FrenetFitReference Line() {
  sg::FrenetFitReference line;
  line.id = "lane";
  line.type = "REFERENCE_LINE_LANE";
  line.timestamp_sec = 10;
  for (int x = -100; x <= 200; ++x) {
    sg::FrenetFitPoint p;
    p.x = x;
    line.points.push_back(p);
  }
  return line;
}
void TestFrenetNativeSpeed() {
  sg::FrenetFitShadow shadow;
  shadow.SelectReference({Line()}, sg::EgoState{}, 10, 1, 3.75);
  for (const double lon_rate : {8.0, -8.0, 0.0}) {
    const double lat_rate = lon_rate == 0 ? -2.0 : 0.4;
    std::vector<sg::FrenetFitPoint> history;
    for (int i = -10; i <= 0; ++i) {
      sg::FrenetFitPoint p;
      p.t = i * 0.1;
      p.x = 20 + lon_rate * p.t;
      p.y = 1 + lat_rate * p.t;
      history.push_back(p);
    }
    for (const double speed : {10.63, 0.0}) {
      const auto result = shadow.Calculate(1, 20, 1, 0, 4, 2, history,
          20, 80, 3.75, 2, 4, 0.3, 0.5, 0.5, 10, speed);
      Check(result.valid && !result.truncated, "Frenet native-speed fit valid");
      Near(result.s_dot, lon_rate, 1e-8, "historical longitudinal rate retained");
      Near(result.l_dot, lat_rate, 1e-8, "historical lateral rate retained");
      const double fitted_speed = std::hypot(lon_rate, lat_rate);
      Near(result.prediction.back().x, 20 + speed * 2 * lon_rate / fitted_speed,
           1e-8, "native speed retains forward/reverse/lateral direction");
      Near(result.prediction.back().y, 1 + speed * 2 * lat_rate / fitted_speed,
           1e-8, "native speed retains fitted lateral slope");
      for (std::size_t i = 1; i < result.prediction.size(); ++i) {
        const auto& a = result.prediction[i - 1];
        const auto& b = result.prediction[i];
        Near(std::hypot(b.x - a.x, b.y - a.y) / (b.t - a.t), speed, 1e-8,
             "straight Frenet interval uses native speed");
      }
    }
  }
}
void TestSelectedDirection() {
  for (const auto source : {sg::ObstacleDirectionSource::kFitted,
                           sg::ObstacleDirectionSource::kKalman,
                           sg::ObstacleDirectionSource::kNative}) {
    sg::PredictionObstacleEnrichmentOptions options;
    options.direction_source = source;
    sg::ObstacleHistoryBuffer history;
    sg::ObstacleAccelFilterState filter;
    sg::EgoState ego;
    ego.valid = true;
    sg::WorldModelObstacle obstacle;
    obstacle.id = 1;
    obstacle.length = 4;
    obstacle.width = 2;
    for (int i = 0; i <= 10; ++i) {
      const double t = 0.1 * i;
      obstacle.x = 20 + 4.8 * t;
      obstacle.y = 2 + 6.4 * t;
      obstacle.vx = 10.63;
      obstacle.vy = 0;
      sg::EnrichPredictionObstacle(ego, 0, t, {}, nullptr, options, &filter,
                                  nullptr, &obstacle, nullptr, &history);
      Near(std::hypot(obstacle.vx, obstacle.vy), 10.63, 1e-8,
           "all direction sources preserve native speed");
    }
    if (source == sg::ObstacleDirectionSource::kFitted) {
      Check(obstacle.has_fitted_direction, "fitted direction available");
      Near(obstacle.vx, 10.63 * 0.6, 1e-8, "fitted direction normalized vx");
      Near(obstacle.vy, 10.63 * 0.8, 1e-8, "fitted direction normalized vy");
      Near(std::hypot(history.trend_world_vx, history.trend_world_vy),
           10.63, 1e-8, "jump correction trend uses native magnitude");
      Near(std::atan2(history.trend_world_vy, history.trend_world_vx),
           obstacle.fitted_heading, 1e-8, "jump correction retains fitted direction");
      obstacle.vx = obstacle.vy = 0;
      sg::EnrichPredictionObstacle(ego, 0, 1, {}, nullptr, options, &filter,
                                  nullptr, &obstacle, nullptr, &history);
      Near(std::hypot(obstacle.vx, obstacle.vy), 0, 1e-8,
           "native stop overrides nonzero historical speed");
      Near(std::hypot(history.trend_world_vx, history.trend_world_vy),
           0, 1e-8, "native stop clears jump correction trend speed");
    }
  }
}
void TestOffsetCurveNativeSpeed() {
  constexpr double kRadius = 50;
  constexpr double kOffset = 3.75;
  constexpr double kSpeed = 10.63;
  for (const double sign : {-1.0, 1.0}) {
    auto point = [sign](double s, double l) {
      const double angle = s / kRadius;
      sg::FrenetFitPoint p;
      p.x = (kRadius - sign * l) * std::sin(angle);
      p.y = sign * kRadius * (1 - std::cos(angle)) + l * std::cos(angle);
      return p;
    };
    auto line = Line();
    line.points.clear();
    for (double s = -25; s <= 150; s += 0.5) {
      line.points.push_back(point(s, 0));
    }
    std::vector<sg::FrenetFitPoint> history;
    for (int i = -10; i <= 0; ++i) {
      auto p = point(20 + i * 0.8, kOffset);
      p.t = i * 0.1;
      history.push_back(p);
    }
    sg::FrenetFitShadow shadow;
    shadow.SelectReference({line}, sg::EgoState{}, 10, 1, 3.75);
    const auto current = point(20, kOffset);
    const auto result = shadow.Calculate(1, current.x, current.y, 0, 4, 2,
        history, 20, 80, 3.75, 5, 4, 0.3, 0.5, 0.5, 10, kSpeed);
    Check(result.valid && !result.truncated, "offset curve fit valid");
    const auto expected = point(
        20 + kSpeed * 5 / (1 - sign * kOffset / kRadius), kOffset);
    Near(std::hypot(result.prediction.back().x - expected.x,
                    result.prediction.back().y - expected.y), 0, 0.15,
         "offset curve advances at native speed along obstacle arc");
    for (std::size_t i = 1; i < result.prediction.size(); ++i) {
      const auto& a = result.prediction[i - 1];
      const auto& b = result.prediction[i];
      Near(std::hypot(b.x - a.x, b.y - a.y) / (b.t - a.t), kSpeed, 0.02,
           "left/right curve speed stays near native despite offset");
    }
  }
}
void TestLongitudinalPathMotion() {
  constexpr double heading = M_PI / 3;
  sg::EgoState ego;
  ego.valid = true;
  ego.speed_mps = 17;
  sg::WorldModelObstacle obstacle;
  obstacle.vx = 10 * std::cos(heading);
  obstacle.vy = 10 * std::sin(heading);
  obstacle.has_acceleration = true;
  obstacle.ax = 99;  // Legacy normal acceleration must not enter braking.
  obstacle.ay = 99;
  obstacle.speed_accel_filter.valid = true;
  obstacle.speed_accel_filter.accel_mps2 = -3;
  obstacle.sl_coordinate.valid = true;
  obstacle.sl_coordinate.SL_s_dot = 10;
  obstacle.sl_coordinate.path_heading = heading;
  const auto kin = sg::ComputeObstacleLonBrakeKinematics(
      ego, 17, obstacle, 20, {}, {}, 1.2, 0.5);
  Check(kin.valid, "path longitudinal braking valid");
  Near(kin.v_lead_mps, 10, 1e-9, "braking reads absolute s_dot on curve");
  Near(kin.v_rel_mps, 7, 1e-9, "ego uses its own reference tangent");
  Near(kin.a_lead_mps2, -3, 1e-9, "acceleration uses obstacle path tangent");
  // The lead stops (3.33s) before the relative closest approach, so the
  // stopping-distance bound governs: 20 + 10^2/6 - d_s(2) - 17*0.5.
  Check(kin.lead_stop_bound, "lead stopping first selects the stop bound");
  Near(kin.s_stop_m, 20 + 100.0 / 6 - 2 - 8.5, 1e-9,
       "stop bound uses absolute ego response travel");
  Near(kin.a_req_mps2, 289 / (2 * kin.s_stop_m) * 1.2, 1e-9,
       "required braking shares s-direction speed and acceleration");
  obstacle.length = 4;
  obstacle.width = 2;
  obstacle.heading = heading;
  obstacle.sl_coordinate.SL_s = 20 + 6.521 + 2;
  double req = 0;
  Check(sg::ComputeForwardRequiredDecelMps2(obstacle, ego, 6.521, &req),
        "forward required deceleration available before evidence confirmation");
  sg::Frame debug_source;
  debug_source.Init(1, 1, sg::InputSnapshot{});
  debug_source.mutable_ego_model()->has_state = true;
  debug_source.mutable_ego_model()->state = ego;
  debug_source.mutable_world_model()->prediction_obstacles.push_back(obstacle);
  debug_source.mutable_world_model()->processed_prediction_obstacles.push_back(obstacle);
  debug_source.mutable_world_model()->has_processed_prediction_obstacles = true;
  sg::SafetyGuardianConfig debug_config;
  sg::GuardianOutput output;
  const auto debug_frame = sg::BuildSafetyGuardianDebugFrame(
      1, debug_source, debug_config, output);
  Check(debug_source.safety_codriver_model().risk_ledger.evidences().empty(),
        "display fixture has no confirmed evidence");
  double expected_debug_req = 0;
  Check(sg::ComputeForwardRequiredDecelMps2(obstacle, ego,
      debug_config.ego_geometry.ego_front_offset_m, &expected_debug_req,
      &debug_config.lon_brake.safety_dist_speed_kph,
      &debug_config.lon_brake.safety_dist_m, debug_config.lon_brake.decel_gain,
      debug_config.lon_brake.response_time_sec), "debug uses configured forward calculation");
  Check(debug_frame.prediction_obstacles.size() == 1, "debug target present");
  if (!debug_frame.prediction_obstacles.empty()) {
    Near(debug_frame.prediction_obstacles[0].req_decel_mps2, expected_debug_req, 1e-9,
         "debug shows required deceleration before evidence confirmation");
  }
  auto invalid_ego = ego;
  invalid_ego.valid = false;
  Check(!sg::ComputeForwardRequiredDecelMps2(obstacle, invalid_ego, 6.521, &req),
        "invalid ego state has no displayed required deceleration");
  auto invalid_gap = obstacle;
  invalid_gap.sl_coordinate.SL_s = 0;
  Check(!sg::ComputeForwardRequiredDecelMps2(invalid_gap, ego, 6.521, &req),
        "negative bumper gap has no following deceleration result");
  auto oncoming = obstacle;
  oncoming.vx = -10;
  oncoming.vy = 0;
  oncoming.heading = M_PI;
  Check(!sg::ComputeForwardRequiredDecelMps2(oncoming, ego, 6.521, &req),
        "oncoming target does not use following required deceleration");
  auto no_braking = obstacle;
  no_braking.sl_coordinate.SL_s_dot = 20;
  no_braking.speed_accel_filter.valid = false;
  no_braking.has_acceleration = false;
  Check(!sg::ComputeForwardRequiredDecelMps2(no_braking, ego, 6.521, &req),
        "non-positive required deceleration is unavailable for forward grade");

  obstacle.sl_coordinate.ego_path_heading = 0.2;
  Near(sg::EgoLongitudinalSpeedMps(ego, 17, obstacle.sl_coordinate),
       17 * std::cos(0.2), 1e-9, "ego speed projects onto ego reference tangent");
  obstacle.sl_coordinate.valid = false;
  Near(sg::ObstacleLongitudinalSpeedMps(obstacle, 0), 5, 1e-9,
       "missing reference uses body projection rather than stale s_dot");
  Near(sg::ObstacleLongitudinalAccelMps2(obstacle, 0), -1.5, 1e-9,
       "missing reference has consistent acceleration fallback");

  std::vector<sg::WorldModelTrajectoryPoint> path(3);
  path[1].x = 10;
  path[1].s = 10;
  path[2].x = 30;
  path[2].s = 50;
  path[2].y = 20 * std::sqrt(3.0);
  for (auto& point : path) point.v = 100;  // Geometry speed is irrelevant.
  sg::PredictionObstacleEnrichmentOptions options;
  options.direction_source = sg::ObstacleDirectionSource::kNative;
  sg::WorldModelObstacle front;
  front.x = 20;
  front.y = 10 * std::sqrt(3.0);
  front.length = 4;
  front.width = 2;
  front.heading = heading;
  front.vx = obstacle.vx;
  front.vy = obstacle.vy;
  sg::EnrichPredictionObstacle(ego, 17, 1, path, nullptr, options,
                              nullptr, nullptr, &front);
  Check(front.sl_coordinate.valid, "front path projection available");
  Near(front.sl_coordinate.SL_s_dot, 10, 1e-9,
       "absolute s_dot does not subtract arbitrary path-point speed");
  const double gap = sg::FrontHardBrakeGapM(front, options.ego_front_offset_m);
  Near(front.ttc_sec, (gap - options.ttc_safety_margin_m) / 7, 1e-9,
       "soft TTC uses 17 minus 10 rather than negative absolute speed");
  front.vx = 17 * std::cos(heading);
  front.vy = 17 * std::sin(heading);
  sg::EnrichPredictionObstacle(ego, 17, 2, path, nullptr, options,
                              nullptr, nullptr, &front);
  Near(front.ttc_sec, options.no_risk_time_sec, 1e-9,
       "equal absolute longitudinal speeds do not close the gap");
}

void TestProcessingAndCollision(bool frenet) {
  sg::SafetyGuardianConfig config;
  config.prediction_obstacle_processing.drop_radar_only = false;
  config.prediction_obstacle_collision.obstacle_direction_source =
      sg::ObstacleDirectionSource::kFitted;
  config.prediction_obstacle_collision.obstacle_trajectory_source = "history_fit";
  auto injector = std::make_shared<sg::DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  sg::PredictionObstacleProcessTask task(injector);
  const double ego_speed = frenet ? 10 : 2;
  for (int i = 0; i <= 10; ++i) {
    const double t = 10 + 0.1 * i;
    sg::InputSnapshot input;
    input.reference_line_snapshot.has_message = frenet;
    input.reference_line_snapshot.timestamp_sec = t;
    sg::LaneLineSnapshot line;
    line.id = "lane";
    line.type = "REFERENCE_LINE_LANE";
    for (int x = -30; x <= 200; ++x) {
      sg::LanePointSnapshot p;
      p.x = x;
      line.points.push_back(p);
    }
    input.reference_line_snapshot.lines.push_back(line);
    sg::Frame frame;
    frame.Init(i + 1, t, input);
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.world_x = ego_speed * (t - 10);
    ego->state.speed_mps = ego_speed;
    sg::WorldModelObstacle obstacle;
    obstacle.id = 1;
    obstacle.type = sg::WorldModelObstacle::ObstacleType::VEHICLE;
    obstacle.length = 4;
    obstacle.width = 2;
    obstacle.x = 20 + (8 - ego_speed) * (t - 10);
    obstacle.y = 1;
    obstacle.vx = 0;
    obstacle.vy = 10.63;
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = true;
    world->prediction_obstacles.push_back(obstacle);
    sg::GuardianOutput output;
    Check(task.Execute(&frame, &output), "processing executes");
    Check(world->processed_prediction_obstacles.size() == 1, "target processed");
    if (world->processed_prediction_obstacles.empty() || i < 7) continue;
    const auto& processed = world->processed_prediction_obstacles.front();
    Near(processed.history_speed_mps, 8, 1e-8, "motion evidence differs from native speed");
    Near(processed.fitted_heading, 0, 1e-8, "historical direction stays forward");
    Near(processed.vx, 10.63, 1e-8, "processed speed magnitude remains native");
    Check((processed.frenet_fit.mode == "FRENET") == frenet,
          "Frenet/XY prediction branch selected");
    std::string source, reason;
    const auto trajectories = sg::SelectCollisionTrajectories(
        processed, config.prediction_obstacle_collision, &source, &reason);
    Check(source == (frenet ? "history_frenet" : "history_xy"),
          "collision uses generated history path");
    Check(!trajectories.empty(), "collision trajectory available");
    if (trajectories.empty()) continue;
    for (const auto& p : trajectories.front().points) {
      Near(p.v, 10.63, 1e-8, "collision velocity field uses native speed");
      Near(p.x, processed.x + 10.63 * p.relative_time, 1e-8,
           "collision position uses native speed");
      Near(p.y, processed.y, 1e-8, "collision preserves historical direction");
    }
  }
}
sg::WorldModelObstacle ProcessHistorySamples(
    const std::vector<std::array<double, 3>>& samples, bool frenet,
    double threshold = 1.0, double native_vx = 0.0, double native_vy = 0.8) {
  sg::SafetyGuardianConfig config;
  config.prediction_obstacle_processing.drop_radar_only = false;
  config.prediction_obstacle_processing.fitted_min_dt_sec = 0.6;
  config.prediction_obstacle_processing.fitted_min_speed_mps = threshold;
  config.prediction_obstacle_collision.obstacle_direction_source =
      sg::ObstacleDirectionSource::kFitted;
  config.prediction_obstacle_collision.obstacle_trajectory_source = "history_fit";
  auto injector = std::make_shared<sg::DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  sg::PredictionObstacleProcessTask task(injector);
  const double ego_speed = frenet ? 10.0 : 2.0;
  sg::WorldModelObstacle result;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const auto& sample = samples[i];
    const double t = 10.0 + sample[0];
    sg::InputSnapshot input;
    input.reference_line_snapshot.has_message = frenet;
    input.reference_line_snapshot.timestamp_sec = t;
    sg::LaneLineSnapshot line;
    line.id = "reference_line_55";
    line.type = "REFERENCE_LINE_LANE";
    for (int x = -100; x <= 200; ++x) {
      sg::LanePointSnapshot p;
      p.x = x;
      line.points.push_back(p);
    }
    input.reference_line_snapshot.lines.push_back(line);
    sg::Frame frame;
    frame.Init(i + 1, t, input);
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.world_x = ego_speed * sample[0];
    ego->state.speed_mps = ego_speed;
    sg::WorldModelObstacle obstacle;
    obstacle.id = 57243;
    obstacle.type = sg::WorldModelObstacle::ObstacleType::PEDESTRIAN;
    obstacle.length = 1.0;
    obstacle.width = 0.7;
    obstacle.x = sample[1] - ego->state.world_x;
    obstacle.y = sample[2];
    obstacle.vx = native_vx;
    obstacle.vy = native_vy;
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = true;
    world->prediction_obstacles.push_back(obstacle);
    sg::GuardianOutput output;
    Check(task.Execute(&frame, &output), "history speed gate processing executes");
    Check(world->processed_prediction_obstacles.size() == 1,
          "slow traffic participant remains a collision target");
    if (!world->processed_prediction_obstacles.empty()) {
      result = world->processed_prediction_obstacles.front();
    }
  }
  return result;
}

void TestHistorySpeedGate(bool frenet, double history_speed,
                          double threshold = 1.0) {
  std::vector<std::array<double, 3>> samples;
  for (int i = 0; i <= 8; ++i) {
    // Binary-exact times and positions exercise strict equality at 1 m/s.
    const double t = i * 0.125;
    samples.push_back({t, 20.0 + history_speed * t, -2.5});
  }
  const auto processed = ProcessHistorySamples(samples, frenet, threshold);
  const bool allowed = history_speed > threshold;
  Near(processed.history_speed_mps, history_speed, 1e-9,
       "gate uses unscaled historical regression speed");
  Check(processed.has_fitted_direction == allowed,
        "XY direction obeys strict configured speed gate");
  Near(processed.vx, allowed ? 0.8 : 0.0, 1e-9,
       "direction is fitted above threshold and native otherwise");
  Near(processed.vy, allowed ? 0.0 : 0.8, 1e-9,
       "fallback restores native lateral velocity as well as magnitude");
  if (!allowed) {
    Check(!processed.frenet_fit.valid &&
              processed.frenet_fit.prediction.empty() &&
              processed.frenet_fit.reason == "history_speed_below_threshold",
          "slow history cannot leave a usable Frenet or XY path");
  }
  sg::PredictionObstacleCollisionConfig config;
  config.obstacle_trajectory_source = "history_fit";
  std::string source, reason;
  const auto trajectories =
      sg::SelectCollisionTrajectories(processed, config, &source, &reason);
  Check(source == (allowed ? (frenet ? "history_frenet" : "history_xy")
                           : "kinematic"),
        "collision selection enforces the gate on both history branches");
  Check(!trajectories.empty(), "slow target still has a collision prediction");
  if (trajectories.empty()) return;
  for (const auto& p : trajectories.front().points) {
    Near(p.v, 0.8, 1e-8, "historical speed never replaces native magnitude");
    Near(p.x, processed.x + (allowed ? 0.8 : 0.0) * p.relative_time,
         1e-8, "prediction x follows the selected velocity");
    Near(p.y, processed.y + (allowed ? 0.0 : 0.8) * p.relative_time,
         1e-8, "prediction y follows the selected velocity");
  }
  if (!allowed) {
    // The priority CA branch must not resurrect a rejected history path.
    auto decelerating = processed;
    decelerating.lon_ca_active = true;
    decelerating.lon_ca_a_mps2 = -0.2;
    decelerating.lon_ca_heading = M_PI / 2.0;
    const auto ca = sg::SelectCollisionTrajectories(
        decelerating, config, &source, &reason);
    Check(!ca.empty() && source == "kinematic_ca_lon",
          "history CA also falls back when fitted speed is too low");
  }
}

void TestFrame145HistorySpeedFallback() {
  // Target 57243's compensated positions used to yield a Frenet prediction
  // moving toward ego at about 1.11 m/s, despite native vy of 0.037 m/s.
  const std::vector<std::array<double, 3>> samples = {
      {-0.646250, 36.053472, -4.038812},
      {-0.543096, 36.274970, -4.007453},
      {-0.440967, 36.183157, -3.954824},
      {-0.346709, 35.821707, -3.916483},
      {-0.237036, 36.172176, -3.929082},
      {-0.133506, 36.426717, -3.949644},
      {-0.045164, 35.857149, -3.939763},
      {0.060961, 35.969294, -3.921053}};
  const auto processed =
      ProcessHistorySamples(samples, true, 1.0, -1.800182, 0.036655);
  Near(processed.history_speed_mps, 0.2046799583166983, 1e-8,
       "frame 145 endpoint speed is retained for diagnostics");
  Check(processed.history_motion_valid &&
            processed.frenet_fit.history.size() == 8 &&
            !processed.frenet_fit.valid &&
            processed.frenet_fit.reason == "history_speed_below_threshold",
        "frame 145 retains history statistics but rejects its fitted path");
  sg::PredictionObstacleCollisionConfig config;
  config.obstacle_trajectory_source = "history_fit";
  std::string source, reason;
  const auto trajectories =
      sg::SelectCollisionTrajectories(processed, config, &source, &reason);
  Check(source == "kinematic" && !trajectories.empty(),
        "frame 145 selects native kinematics rather than history Frenet");
  if (trajectories.empty()) return;
  const auto& end = trajectories.front().points.back();
  Near(end.y - processed.y, 0.036655 * end.relative_time, 1e-8,
       "frame 145 does not fabricate a 5.56 meter lateral crossing");
  Near(end.x - processed.x, -1.800182 * end.relative_time, 1e-8,
       "frame 145 retains native reverse motion");
}
void TestLeadStopBound() {
  const std::vector<double> kSpeedKph = {0.0, 10.0, 20.0, 40.0, 60.0, 80.0};
  const std::vector<double> kDistM = {3.0, 3.0, 3.0, 3.0, 4.0, 4.5};
  // Frame 603: slower ego, faster lead braking -2.9, gap 46.8m. a_kin - a_lead
  // gave 2.9 * 1.2 = 3.48 regardless of the gap.
  auto kin = sg::ComputeLonBrakeKinematics(12.28, 15.12, -2.9, true, 46.8,
                                           kSpeedKph, kDistM, 1.2, 0.5, true);
  Check(kin.valid && kin.lead_stop_bound, "frame 603 uses the lead-stop bound");
  const double s_603 = 46.8 + 15.12 * 15.12 / 5.8 - 2.5 - 12.28 * 0.5;
  Near(kin.s_stop_m, s_603, 1e-9, "frame 603 stop room includes lead stop distance");
  Near(kin.a_req_mps2, 12.28 * 12.28 / (2 * s_603) * 1.2, 1e-9,
       "frame 603 required decel follows the stop bound");
  Check(kin.a_req_mps2 < 1.3, "frame 603 is far below the 3.0 hard-brake gate");

  // Equal speeds but close: the lead keeps braking during the ego response,
  // so the closest approach happens before it stops (relative branch).
  kin = sg::ComputeLonBrakeKinematics(20, 20, -3, true, 6, kSpeedKph, kDistM,
                                      1.0, 0.5);
  Check(kin.valid && !kin.lead_stop_bound,
        "close braking lead keeps the relative-motion requirement");
  // Post-response: v_rel = 3 * 0.5, room = 6 - 3 - 0.5 * 3 * 0.25.
  Near(kin.s_brake_m, 2.625, 1e-9, "relative room includes lead response braking");
  Near(kin.a_req_mps2, 3 + 2.25 / 5.25, 1e-9,
       "relative branch closes the post-response relative speed");

  // Same speeds, harder lead braking: the lead stops first, and the stop
  // bound exceeds the relative result because the ego still coasts 0.5s.
  kin = sg::ComputeLonBrakeKinematics(15, 15, -6, true, 8, kSpeedKph, kDistM,
                                      1.0, 0.5);
  Check(kin.valid && kin.lead_stop_bound, "hard-braking close lead stops first");
  Near(kin.a_req_mps2, 225 / (2 * (8 + 18.75 - 3 - 7.5)), 1e-9,
       "stop bound includes ego response travel");
  Check(kin.a_req_mps2 > 6, "stop bound is stricter than matching lead decel");

  // Lead stops within the response time: only the stop bound applies.
  kin = sg::ComputeLonBrakeKinematics(10, 1, -5, true, 20, kSpeedKph, kDistM,
                                      1.0, 0.5);
  Check(kin.valid && kin.lead_stop_bound, "lead stopped during response");
  Near(kin.s_stop_m, 20 + 0.1 - 3 - 5, 1e-9, "stop room after lead stops early");

  // Both branches solve the same post-response problem, so sweeping the lead
  // braking across the switch must not jump.
  double previous = std::numeric_limits<double>::quiet_NaN();
  double max_step = 0;
  bool saw_relative = false;
  bool saw_stop = false;
  for (double decel = 0.31; decel <= 7.0; decel += 0.001) {
    kin = sg::ComputeLonBrakeKinematics(20, 17, -decel, true, 15, kSpeedKph,
                                        kDistM, 1.2, 0.5);
    (kin.lead_stop_bound ? saw_stop : saw_relative) = true;
    if (std::isfinite(previous)) {
      max_step = std::max(max_step, std::abs(kin.a_req_mps2 - previous));
    }
    previous = kin.a_req_mps2;
  }
  Check(saw_relative && saw_stop, "sweep crosses the branch switch");
  Check(max_step < 0.01, "required decel is continuous across the branch switch");

  // Non-braking lead never stops; the relative branch is unchanged.
  kin = sg::ComputeLonBrakeKinematics(20, 10, 0, true, 30, kSpeedKph, kDistM,
                                      1.0, 0.5);
  Check(kin.valid && !kin.lead_stop_bound, "constant-speed lead has no stop bound");
}
}  // namespace
static int RunLegacyMain() {
  TestLeadStopBound();
  TestLongitudinalPathMotion();
  TestFrenetNativeSpeed();
  TestSelectedDirection();
  TestOffsetCurveNativeSpeed();
  TestProcessingAndCollision(true);
  TestProcessingAndCollision(false);
  for (bool frenet : {false, true}) {
    TestHistorySpeedGate(frenet, 0.5);
    TestHistorySpeedGate(frenet, 1.0);
    TestHistorySpeedGate(frenet, 1.25);
    TestHistorySpeedGate(frenet, 1.25, 1.5);
  }
  TestFrame145HistorySpeedFallback();
  sg::SafetyGuardianDebugFrame frame;
  sg::DebugObstacle obstacle;
  obstacle.native_vx = 10.63;
  obstacle.has_fitted_direction = true;
  obstacle.direction_source = "fitted";
  obstacle.tangential_accel_mps2 = -3.125;
  obstacle.req_decel_mps2 = 6.25;
  frame.prediction_obstacles.push_back(obstacle);
  const auto json = sg::DebugFrameToJson(frame);
  Check(json.find("\"fitted_v") == std::string::npos,
        "JSONL omits fitted velocity fields");
  Check(json.find("\"direction_source\":\"fitted\"") != std::string::npos &&
        json.find("\"has_fitted_direction\":true") != std::string::npos,
        "JSONL carries fitted direction markers");
  Check(json.find("\"req_decel_mps2\":6.25") != std::string::npos,
        "JSONL exposes unclamped required deceleration beside obstacle diagnostics");
  Check(json.find("\"tangential_accel_mps2\":-3.125") != std::string::npos &&
        json.find("\"speed_accel_filter\"") == std::string::npos &&
        json.find("\"lon_ca_active\"") == std::string::npos,
        "JSONL records only calculated scalar acceleration");
  frame.prediction_obstacles[0].tangential_accel_mps2 =
      std::numeric_limits<double>::quiet_NaN();
  Check(sg::DebugFrameToJson(frame).find("\"tangential_accel_mps2\":null") !=
            std::string::npos,
        "unavailable acceleration is null rather than zero");
  frame.prediction_obstacles[0].req_decel_mps2 =
      std::numeric_limits<double>::quiet_NaN();
  Check(sg::DebugFrameToJson(frame).find("\"req_decel_mps2\":null") != std::string::npos,
        "unavailable required deceleration serializes as null");
  if (failures == 0) std::cout << "native-speed prediction tests passed\n";
  return failures == 0 ? 0 : 1;
}

TEST(native_speed_prediction_unit_test, RunAll) {
  failures = 0;
  EXPECT_EQ(RunLegacyMain(), 0);
}

TEST(native_speed_prediction_unit_test, LeadStopBoundOnly) {
  failures = 0;
  TestLeadStopBound();
  EXPECT_EQ(failures, 0);
}
