/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>

#include "common/debug/debug_frame_builder.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/ego/braking_path_collision.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/gflags/global_gflags.h"
#include "common/risk/lon_brake_decel.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "tasks/action/strong_brake_gate.h"
#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int failures = 0;
void Check(bool condition, const char* message) {
  if (!condition) {
    ++failures;
    std::cerr << "[FAILED] " << message << '\n';
  }
}

SafetyGuardianConfig TestConfig() {
  SafetyGuardianConfig config;
  // Isolate admission from the existing independent brake-only gates.
  config.lateral_escape.front_critical_overlap_brake_m = -1.0;
  config.lateral_escape.future_front_overlap_brake_m = -1.0;
  config.elka.enabled = false;
  config.lon_brake.response_time_sec = 0.5;
  return config;
}

void InitFrame(Frame* frame, const SafetyGuardianConfig& config,
               double speed = 10.0, double timestamp_sec = 10.0,
               bool fresh_prediction = true) {
  InputSnapshot input;
  input.prediction.received = fresh_prediction;
  input.prediction.last_receive_time_sec = timestamp_sec;
  frame->Init(381, timestamp_sec, input);
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = speed;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.max_brake_deceleration_mps2 = -5.0;
  ego->capability_limits.min_allowed_decelerate_mps2 = -5.0;
  ego->capability_limits.max_lateral_acceleration_mps2 = 3.0;
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = 0; i <= 100; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = point.s = i;
    path.push_back(point);
  }
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = speed;
  BuildEgoPredictedTrajectory(
      *ego, path, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, &ego->ego_predicted_trajectory);
  ego->planning_ego_predicted_trajectory = ego->ego_predicted_trajectory;
  frame->mutable_world_model()->valid = true;
  frame->mutable_world_model()->has_processed_prediction_obstacles = true;
  auto* free_l = &frame->mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->valid = true;
  free_l->ego_half_width_m = 1.275;
  free_l->lat_search_space = {{-1.8, -0.52}};
}

WorldModelObstacle Box(double x, double y, bool is_static = true) {
  WorldModelObstacle obstacle;
  obstacle.id = 31528;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.length = 4.514946;
  obstacle.width = 1.863852;
  obstacle.is_static = is_static;
  obstacle.is_debug_obstacle = 1;
  obstacle.sl_coordinate.SL_s = x;
  obstacle.sl_coordinate.SL_l = y;
  return obstacle;
}

void AddFrontEvidence(Frame* frame, double ttc = 4.0) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = RiskSeverity::IMMINENT;
  ObstacleCollisionDetails details;
  details.obstacle_id = 31528;
  details.direction = RiskDirection::FRONT;
  details.ttc_sec = ttc;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

std::shared_ptr<DependencyInjector> Injector(
    const SafetyGuardianConfig& config) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

void TestDelayAndCommandMagnitude() {
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  const auto strong = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(strong.valid && !strong.has_collision,
        "empty road permits a brake check");
  Check(strong.horizon_sec >= 4.0,
        "checks past two seconds through risk horizon");
  const auto& end = strong.trajectory.trajectory_samples.back();
  Check(std::abs(end.x - 15.0) < 1e-6 && end.v == 0.0,
        "5 m/s2 uses 0.5s delay then stops at 15m");
  const auto mild = EvaluateBrakingPathCollision(frame, config, 2.5);
  Check(mild.valid &&
            std::abs(mild.trajectory.trajectory_samples.back().x - 25.0) < 1e-6,
        "uses supplied command instead of hardcoded maximum brake");
  auto delayed = config;
  delayed.lon_brake.response_time_sec = 1.0;
  const auto slower = EvaluateBrakingPathCollision(frame, delayed, 5.0);
  Check(slower.valid && std::abs(slower.trajectory.trajectory_samples.back().x -
                                 20.0) < 1e-6,
        "longer reaction adds coast distance");
  frame.mutable_ego_model()->state.acceleration_mps2 = 1.0;
  const auto accelerating = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(accelerating.valid &&
            accelerating.trajectory.trajectory_samples.back().x > 16.0,
        "includes positive acceleration during response delay");
}

void TestBrakeCollisionAndLateCollision() {
  const auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  auto* world = frame.mutable_world_model();
  world->processed_prediction_obstacles = {Box(30.0, 0.0)};
  auto clear = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(clear.valid && !clear.has_collision,
        "braking avoids a distant front obstacle");
  world->processed_prediction_obstacles = {Box(15.0, 0.0)};
  auto hit = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(hit.valid && hit.has_collision &&
            hit.targets.front().obstacle_id == 31528,
        "braking still hits a close obstacle and records identity");

  auto crossing = Box(18.0, 8.0, false);
  crossing.collision_prediction_cached = true;
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  for (int i = 0; i <= 50; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i * 0.1;
    point.x = 18.0;
    point.y = 8.0 - 2.0 * point.relative_time;
    trajectory.points.push_back(point);
  }
  crossing.collision_prediction_trajectories = {trajectory};
  world->processed_prediction_obstacles = {crossing};
  auto late = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(late.valid && late.has_collision && late.targets.front().time_sec > 2.0,
        "detects a crossing collision after ego stops and after the old 2s "
        "horizon");
  world->processed_prediction_obstacles.front()
      .collision_prediction_trajectories.front()
      .points.resize(21);
  auto short_prediction = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(!short_prediction.valid && !short_prediction.has_collision,
        "truncated obstacle prediction is unknown, not brake failure");
}

void TestPrimaryPathAndMissingCoverage() {
  const auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  frame.mutable_world_model()->processed_prediction_obstacles = {
      Box(15.0, 0.0)};
  auto* ego = frame.mutable_ego_model();
  ego->ego_predicted_trajectory.source =
      EgoPredictedTrajectorySource::SAFETY_GUARDIAN;
  for (auto& point : ego->ego_predicted_trajectory.path_points) point.y += 5.0;
  const auto result = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(result.valid && result.has_collision,
        "uses primary path instead of already shifted SG escape");
  ego->planning_ego_predicted_trajectory.Clear();
  Check(!EvaluateBrakingPathCollision(frame, config, 5.0).valid,
        "missing primary path is unknown");
  InitFrame(&frame, config);
  Check(!EvaluateBrakingPathCollision(frame, config, 1.0).valid,
        "stop time beyond configured valid prediction horizon is unknown");
  ego->ego_predicted_trajectory.path_points.resize(3);
  Check(!EvaluateBrakingPathCollision(frame, config, 5.0).valid,
        "does not extrapolate a short path to invent stopping coverage");
}

void TestFrame381AdmissionAndOutput() {
  auto config = SafetyGuardianConfig{};
  config.lon_brake.response_time_sec = 0.5;
  config.lon_brake.safety_dist_m = {3.0, 3.0, 3.0, 3.0, 4.0, 4.5};
  Frame frame;
  InitFrame(&frame, config, 11.24783);
  auto obstacle = Box(11.11578, 3.149334, false);
  obstacle.sl_coordinate.SL_s = 11.122081;
  obstacle.sl_coordinate.SL_l = 3.126331;
  obstacle.vx = 12.873481;
  obstacle.vy = -0.303899;
  obstacle.has_acceleration = true;
  obstacle.ax = -1.219143;
  obstacle.collision_prediction_cached = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT;
  obstacle.collision_info.contact_body = "TRACTOR";
  obstacle.collision_info.future_overlap_valid = true;
  obstacle.collision_info.future_lateral_overlap_m = 0.262441;
  obstacle.collision_info.ttc_sec = 4.0;
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  // Reproduce the history-CA motion that generated the pasted FRONT evidence.
  for (int i = 0; i <= 25; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i * 0.2;
    point.x = obstacle.x + 12.875406 * point.relative_time -
              0.5 * 1.219143 * point.relative_time * point.relative_time;
    point.y = obstacle.y - 0.303899 * point.relative_time;
    point.v = 12.875406 - 1.219143 * point.relative_time;
    trajectory.points.push_back(point);
  }
  obstacle.collision_prediction_trajectories = {trajectory};
  frame.mutable_world_model()->processed_prediction_obstacles = {obstacle};
  AddFrontEvidence(&frame);
  auto injector = Injector(config);
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  Check(search.Execute(&frame, &output), "frame381 search executes");
  const auto& model = frame.safety_codriver_model();
  const auto& selected = model.action_workspace.selected_trajectory();
  Check(model.risk_ledger.MaxSeverity() == RiskSeverity::IMMINENT &&
            model.risk_ledger.evidences().size() == 1,
        "does not change original FRONT/IMMINENT evidence");
  Check(selected.valid && selected.type == ResponseTrajectoryType::BRAKE &&
            std::abs(selected.deceleration_mps2 - 3.0) < 1e-6,
        "frame381 uses the near-distance floor instead of forced maximum");
  Check(model.lateral_escape_debug.admission.brake_check_valid &&
            !model.lateral_escape_debug.admission.allowed &&
            model.lateral_escape_debug.candidates.empty(),
        "frame381 denies new lateral search after a clear brake trajectory");
  TrajectoryTrackingTask tracking(injector);
  Check(tracking.Init() && tracking.Execute(&frame, &output),
        "brake tracking executes");
  Check(output.decelerate_isvalid && std::abs(output.decelerate + 3.0) < 1e-6 &&
            !output.steering_isvalid,
        "frame381 publishes brake only and no steering");
  const auto debug = BuildSafetyGuardianDebugFrame(381, frame, config, output);
  const auto json = DebugFrameToJson(debug);
  Check(json.find("\"brake_check_valid\":true") != std::string::npos &&
            json.find("braking path front/side collision free") !=
                std::string::npos,
        "debug export carries admission decision and brake check");
}

void TestAdmissionFailureAndReentry() {
  const auto config = TestConfig();
  auto injector = Injector(config);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  Frame frame;
  InitFrame(&frame, config);
  frame.mutable_world_model()->processed_prediction_obstacles = {
      Box(30.0, 0.0)};
  AddFrontEvidence(&frame);
  Check(task.Execute(&frame, &output), "front safe brake executes");
  Check(!frame.safety_codriver_model().lateral_escape_debug.admission.allowed,
        "initially front braking suffices");
  Frame next;
  InitFrame(&next, config);
  next.set_sequence_num(382);
  next.mutable_world_model()->processed_prediction_obstacles = {Box(15.0, 0.0)};
  AddFrontEvidence(&next);
  Check(task.Execute(&next, &output), "front brake failure is reevaluated");
  const auto& debug = next.safety_codriver_model().lateral_escape_debug;
  Check(debug.admission.brake_check_valid &&
            debug.admission.brake_has_collision && debug.admission.allowed &&
            !debug.candidates.empty(),
        "BRAKE_ONLY can enter search when pure braking becomes insufficient");
  const auto& selected =
      next.safety_codriver_model().action_workspace.selected_trajectory();
  if (IsLateralEscapeType(selected.type)) {
    Check(std::abs(selected.deceleration_mps2 -
                   debug.admission.brake_deceleration_mps2) < 1e-6,
          "lateral candidate uses exactly the brake command tested for "
          "admission");
  }

  Frame unknown;
  InitFrame(&unknown, config);
  auto obstacle = Box(11.0, 3.0, false);
  unknown.mutable_world_model()->processed_prediction_obstacles = {obstacle};
  AddFrontEvidence(&unknown);
  auto fresh = Injector(config);
  TrajectorySearchTask fresh_task(fresh);
  Check(fresh_task.Execute(&unknown, &output), "missing prediction handled");
  const auto& missing = unknown.safety_codriver_model().lateral_escape_debug;
  Check(!missing.admission.brake_check_valid && !missing.admission.allowed &&
            missing.candidates.empty(),
        "unknown brake result cannot admit new steering");
}

void TestRearTargetsCannotAdmitSteering() {
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  auto rear = Box(-10.0, 0.0, false);
  // Even absent rear prediction must not make the front check "unknown".
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  RiskEvidence rear_evidence;
  rear_evidence.type = RiskType::REAR_FAST_APPROACH;
  rear_evidence.severity = RiskSeverity::IMMINENT;
  ObstacleCollisionDetails rear_details;
  rear_details.direction = RiskDirection::REAR;
  rear_details.obstacle_id = rear.id;
  rear_details.ttc_sec = 9.0;
  rear_evidence.details = rear_details;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(rear_evidence);
  auto clear = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(clear.valid && !clear.has_collision && clear.targets.empty(),
        "entirely rear targets are excluded from brake admission");

  // A side-origin vehicle can hit the rear bumper while the ego waits stopped.
  // It is not entirely behind now, so exercise the contact-result filter too.
  rear = Box(0.0, 6.0, false);
  rear.collision_prediction_cached = true;
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  for (int i = 0; i <= 50; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i * 0.1;
    point.x = i <= 20 ? 0.0 : (point.relative_time - 2.0) * 10.0;
    point.y = i <= 20 ? 6.0 * (1.0 - point.relative_time / 2.0) : 0.0;
    trajectory.points.push_back(point);
  }
  rear.collision_prediction_trajectories = {trajectory};
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  const auto raw = [&]() {
    auto empty = frame.mutable_world_model()->processed_prediction_obstacles;
    frame.mutable_world_model()->processed_prediction_obstacles.clear();
    auto brake = EvaluateBrakingPathCollision(frame, config, 5.0);
    frame.mutable_world_model()->processed_prediction_obstacles = empty;
    std::vector<PathCollisionTarget> targets;
    QueryResponsePathCollision(brake.trajectory, frame, config, 4.0, &targets);
    return targets;
  }();
  Check(!raw.empty() &&
            raw.front().contact_detail.region == CollisionContactRegion::REAR,
        "fixture contains an actual rear contact after braking");
  clear = EvaluateBrakingPathCollision(frame, config, 5.0);
  Check(clear.valid && !clear.has_collision && clear.targets.empty(),
        "rear contact cannot be used as front brake failure");
  const auto rear_check = EvaluateBrakingRearCollision(frame, config, 5.0);
  Check(rear_check.valid && !rear_check.has_collision &&
            std::abs(rear_check.horizon_sec - 3.0) < 1e-6 &&
            !raw.empty() && raw.front().time_sec > 3.0,
        "rear contact beyond 3 seconds does not veto the side fallback");
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  const auto rear_clear = EvaluateBrakingRearCollision(frame, config, 5.0);
  Check(rear_clear.valid && !rear_clear.has_collision,
        "side fallback has no rear veto when the path is clear");
  InitFrame(&frame, config, 20.0);
  const auto long_stop = EvaluateBrakingRearCollision(frame, config, 3.0);
  Check(long_stop.valid && std::abs(long_stop.horizon_sec - 3.0) < 1e-6 &&
            std::abs(long_stop.trajectory.trajectory_samples.back().relative_time -
                     3.0) < 1e-6,
        "long stopping time does not extend the rear check past 3 seconds");
}

void TestSideFallbackBrakeRearVeto() {
  const auto config = TestConfig();
  struct Scenario {
    bool closing_rear;
    bool front_demand;
  };
  for (const auto& scenario : {Scenario{false, false}, Scenario{true, false},
                                Scenario{true, true}}) {
    Frame frame;
    InitFrame(&frame, config);
    auto* model = frame.mutable_safety_codriver_model();
    model->action_workspace.mutable_search_space()->lateral_free_l.valid = false;
    RiskEvidence squeeze;
    squeeze.type = RiskType::SIDE_SQUEEZE;
    squeeze.severity = RiskSeverity::IMMINENT;
    ObstacleNearDetails details;
    details.hit_left = true;
    squeeze.details = details;
    model->risk_ledger.AddEvidence(squeeze);

    if (scenario.closing_rear) {
      auto rear = Box(-12.0, 0.0, false);
      rear.id += 1;
      rear.collision_prediction_cached = true;
      WorldModelObstacle::PredictionTrajectory prediction;
      prediction.probability = 1.0;
      for (int i = 0; i <= 50; ++i) {
        WorldModelObstacle::TrajectoryPoint point;
        point.relative_time = i * 0.1;
        point.x = rear.x + 12.0 * point.relative_time;
        prediction.points.push_back(point);
      }
      rear.collision_prediction_trajectories = {prediction};
      frame.mutable_world_model()->processed_prediction_obstacles = {rear};
    }

    if (scenario.front_demand) {
      frame.mutable_world_model()->processed_prediction_obstacles.push_back(
          Box(10.0, 0.0));
      AddFrontEvidence(&frame, 0.5);
    }
    const bool expect_veto = scenario.closing_rear && !scenario.front_demand;
    const auto injector = Injector(config);
    TrajectorySearchTask search(injector);
    GuardianOutput output;
    Check(search.Execute(&frame, &output), "side fallback search executes");
    const auto& selected = model->action_workspace.selected_trajectory();
    Check(selected.rear_collision_vetoed_brake == expect_veto &&
              selected.valid != expect_veto,
          "side-only fallback brakes only when no rear collision is found");
    auto& published = injector->internal()->published_brake;
    published.valid = true;
    published.decel_mps2 = 3.0;
    published.time_sec = frame.timestamp_sec() - 0.1;
    TrajectoryTrackingTask tracking(injector);
    Check(tracking.Init() && tracking.Execute(&frame, &output) &&
              output.decelerate_isvalid != expect_veto,
          "a rear veto also cancels the published-brake hold");
  }
}

void TestSideAdmissionAndTrackedContinuation() {
  const auto config = TestConfig();
  for (const auto type : {RiskType::SIDE_SQUEEZE, RiskType::SIDE_VRU,
                          RiskType::FRONT_VEHICLE}) {
    Frame frame;
    InitFrame(&frame, config);
    RiskEvidence evidence;
    evidence.type = type;
    evidence.severity = RiskSeverity::IMMINENT;
    if (type == RiskType::FRONT_VEHICLE) {
      ObstacleCollisionDetails details;
      details.direction = RiskDirection::LEFT;
      evidence.details = details;
    } else {
      ObstacleNearDetails details;
      details.hit_left = true;
      details.gap_m = 0.1;
      evidence.details = details;
    }
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    auto injector = Injector(config);
    TrajectorySearchTask search(injector);
    GuardianOutput output;
    Check(search.Execute(&frame, &output), "side risk search executes");
    const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
    Check(debug.admission.allowed && !debug.admission.brake_check_valid &&
              !debug.candidates.empty(),
          "explicit side risk admits search without a front brake check");
    const auto& selected =
        frame.safety_codriver_model().action_workspace.selected_trajectory();
    Check(selected.valid && IsLateralEscapeType(selected.type),
          "explicit side risk still produces a feasible lateral response");
    if (type != RiskType::SIDE_VRU || !selected.valid) continue;
    TrajectoryTrackingTask tracking(injector);
    Check(tracking.Init() && tracking.Execute(&frame, &output) &&
              output.steering_isvalid,
          "admitted lateral path is actually tracked");
    Frame next;
    InitFrame(&next, config);
    next.set_sequence_num(382);
    Check(search.Execute(&next, &output),
          "tracked response continues during handback");
    const auto& continuation =
        next.safety_codriver_model().lateral_escape_debug;
    Check(continuation.admission.allowed &&
              continuation.admission.reason ==
                  "continue admitted lateral response" &&
              IsLateralEscapeType(next.safety_codriver_model()
                                      .action_workspace.selected_trajectory()
                                      .type),
          "one frame without risk does not revoke an already tracked maneuver");
  }
}

void TestForwardDemandDoesNotBecomeFallbackOrSideFloor() {
  struct Sample {
    double target_accel;
    double target_x;
    double expected_decel;
  };
  // Relative closing speed is zero. Negative target acceleration generates
  // -a_lead * 1.2; positive acceleration gives a valid zero brake demand.
  // Positive demand is floored at the 2 m/s^2 minimum command, never the
  // lateral fallback or the maximum.
  const Sample samples[] = {
      {-1.105, 16.0, 2.0},     // Frame 388-like demand 1.326 -> command floor.
      {-0.841, 16.0, 2.0},     // Frame 389-like demand 1.0092 -> command floor.
      {0.471554, 16.0, 0.0},   // Frame 390-like zero demand must not become 5.
      {-0.5, 16.0, 2.0},  // Preserve the existing floor for positive requests.
      {0.471554, 11.0, 3.0},  // Exhausted distance uses the configured floor.
      {0.471554, 7.0, 5.0},   // Preserve invalid-kinematics maximum fallback.
  };
  for (const auto type : {RiskType::FRONT_VEHICLE}) {
    for (const auto severity :
         {RiskSeverity::WARNING, RiskSeverity::IMMINENT}) {
      for (const auto& sample : samples) {
        auto config = TestConfig();
        config.lon_brake.safety_dist_m = {3.0, 3.0, 3.0, 3.0, 4.0, 4.5};
        Frame frame;
        InitFrame(&frame, config);
        auto obstacle = Box(sample.target_x, 3.0, false);
        obstacle.sl_coordinate.valid = true;
        obstacle.sl_coordinate.SL_s_dot = 12.0;
        obstacle.has_acceleration = true;
        obstacle.ax = sample.target_accel;
        obstacle.vx = 12.0;
        frame.mutable_world_model()->processed_prediction_obstacles = {
            obstacle};
        RiskEvidence evidence;
        evidence.type = type;
        evidence.severity = severity;
        ObstacleCollisionDetails details;
        details.obstacle_id = obstacle.id;
        details.direction = RiskDirection::FRONT;
        evidence.details = details;
        frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
            evidence);
        auto injector = Injector(config);
        injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
        injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
        TrajectorySearchTask search(injector);
        GuardianOutput output;
        Check(search.Execute(&frame, &output),
              "forward demand search executes");
        const auto& selected = frame.safety_codriver_model()
                                   .action_workspace.selected_trajectory();
        Check(
            std::abs(selected.deceleration_mps2 - sample.expected_decel) < 1e-6,
            "forward WARNING/IMMINENT preserves zero and motion demand, not "
            "side floor");
        Check(
            frame.safety_codriver_model().risk_ledger.MaxSeverity() == severity,
            "brake demand correction does not alter risk severity");
        TrajectoryTrackingTask tracking(injector);
        Check(tracking.Init() && tracking.Execute(&frame, &output),
              "forward demand tracking executes");
        Check(!output.steering_isvalid &&
                  output.decelerate_isvalid == (sample.expected_decel > 0.0) &&
                  std::abs(output.decelerate + sample.expected_decel) < 1e-6,
              "zero releases brake validity; positive demand is published "
              "without slew");
      }
    }
  }
}

void TestFasterVehicleBrakeCap() {
  struct Sample {
    double speed;
    double accel;
    bool has_acceleration;
    double expected;
    double x = 10.0;
  };
  const Sample samples[] = {
      {11.6, 0.0, true, 3.0},
      {11.5, 0.0, true, 3.0},  // No-room floor, not a forced maximum.
      {14.0, -1.25, true, 3.0},
      {14.0, -1.2, true, 3.0},
      {14.0, -3.0, true, 3.0},
      {14.0, -7.0, true, 5.0},  // Strong target braking still demands maximum.
      {11.621, -2.239, true, 3.0},
      {12.0, -0.29, true, 3.0},
      {22.0, -4.0, true, 3.0},  // Opening target remains at the distance floor.
      {14.0, 1.0, true, 3.0},
      {14.0, 0.0, false, 3.0},
      {14.0, std::numeric_limits<double>::quiet_NaN(), true, 3.0},
      {14.0, 0.5, true, 0.0, 16.0},  // Do not create/increase weak requests.
      {14.0, -0.5, true, 2.0, 16.0},  // Weak request hits the command floor.
  };
  for (const bool platoon_lead : {false, true}) {
    for (const auto& sample : samples) {
      const auto config = TestConfig();
      Frame frame;
      InitFrame(&frame, config);
      auto obstacle = Box(sample.x, 3.0, false);
      obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
      obstacle.is_platoon_lead = platoon_lead;
      obstacle.sl_coordinate.valid = true;
      obstacle.sl_coordinate.SL_s_dot = sample.speed;
      obstacle.vx = sample.speed;
      obstacle.ax = sample.accel;
      obstacle.has_acceleration = sample.has_acceleration;
      frame.mutable_world_model()->processed_prediction_obstacles = {obstacle};
      AddFrontEvidence(&frame, 1.0);
      auto injector = Injector(config);
      TrajectorySearchTask search(injector);
      GuardianOutput output;
      Check(search.Execute(&frame, &output), "faster vehicle search executes");
      const auto& selected = frame.safety_codriver_model()
                                 .action_workspace.selected_trajectory();
      if (std::abs(selected.deceleration_mps2 - sample.expected) >= 1e-6) {
        std::cerr << "faster vehicle: speed=" << sample.speed
                  << " accel=" << sample.accel << " lead=" << platoon_lead
                  << " expected=" << sample.expected
                  << " actual=" << selected.deceleration_mps2 << '\n';
      }
      Check(std::abs(selected.deceleration_mps2 - sample.expected) < 1e-6,
            "faster vehicle cap respects acceleration, validity and thresholds");
      TrajectoryTrackingTask tracking(injector);
      Check(tracking.Init() && tracking.Execute(&frame, &output) &&
                output.decelerate_isvalid == (sample.expected > 0.0) &&
                std::abs(output.decelerate + sample.expected) < 1e-6,
            "tracking publishes the selected cap without restoring a_req");
    }
  }
}

void TestAllConfirmedVehiclesContributeBrake() {
  for (const bool reverse_order : {false, true}) {
    auto config = TestConfig();
    config.classified_risk.front_vehicle_collision.consecutive_frames = 1;
    Frame frame;
    InitFrame(&frame, config);
    auto faster = Box(10.0, 0.0, false);
    faster.type = WorldModelObstacle::ObstacleType::VEHICLE;
    faster.vx = 14.0;
    faster.has_acceleration = true;
    faster.region.front_driving_area = true;
    faster.collision_info.evaluated = true;
    faster.collision_info.has_collision = true;
    faster.collision_info.contact_region = CollisionContactRegion::FRONT;
    faster.collision_info.ttc_sec = 0.5;
    auto dangerous = faster;
    dangerous.id += 1;
    dangerous.vx = 0.0;
    dangerous.collision_info.ttc_sec = 1.0;
    auto* world = frame.mutable_world_model();
    world->processed_prediction_obstacles = reverse_order
        ? std::vector<WorldModelObstacle>{dangerous, faster}
        : std::vector<WorldModelObstacle>{faster, dangerous};
    auto injector = Injector(config);
    FrontVehicleCollisionAlarmTask alarm(injector);
    GuardianOutput output;
    Check(alarm.Init() && alarm.Execute(&frame, &output),
          "both confirmed vehicle risks execute");
    const auto& ledger = frame.safety_codriver_model().risk_ledger;
    Check(ledger.evidences().size() == 2,
          "both confirmed vehicles reach response aggregation");
    const auto* representative = ledger.HighestSeverityEvidence();
    Check(representative != nullptr &&
              std::get<ObstacleCollisionDetails>(representative->details)
                      .obstacle_id == faster.id,
          "shorter TTC remains the representative alarm");
    TrajectorySearchTask search(injector);
    Check(search.Execute(&frame, &output), "multi-vehicle brake executes");
    Check(std::abs(frame.safety_codriver_model().action_workspace
                       .selected_trajectory().deceleration_mps2 - 5.0) < 1e-6,
          "other dangerous vehicle keeps 5 despite representative capped at 3");
    Check(frame.safety_codriver_model().action_workspace.selected_trajectory()
                  .target_id == std::to_string(dangerous.id),
          "selected brake identifies the vehicle requiring stronger braking");
  }
}

// Release hold/slew: a vanished demand holds the last published brake for
// release_hold_frames ACTIVE frames, then weaker demand falls 10 m/s^3.
// Stronger demand, IDLE, stale or disabled paths pass through.
void TestBrakeReleaseSlew() {
  constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();
  struct Sample {
    double last_decel;
    double last_age_sec;
    std::size_t frames_since_demand;  // Before this frame.
    double demand;  // 0 leaves the selected trajectory invalid.
    bool active;
    double jerk;
    std::size_t hold_frames;
    double expected;
    const char* message;
  };
  const Sample samples[] = {
      {5.0, 0.1, 0, 0.0, true, 10.0, 2, 5.0, "first lost frame holds"},
      {5.0, 0.1, 1, 0.0, true, 10.0, 2, 5.0, "second lost frame holds"},
      {5.0, 0.1, 2, 0.0, true, 10.0, 2, 4.0, "third lost frame ramps"},
      {1.0, 0.1, 1, 0.0, true, 10.0, 2, 1.0, "small brake also holds"},
      {5.0, 0.1, 0, 3.0, true, 10.0, 2, 4.0, "weaker demand ramps, no hold"},
      {5.0, 0.1, 0, 4.5, true, 10.0, 2, 4.5, "demand above the ramp passes"},
      {3.0, 0.1, 0, 5.0, true, 10.0, 2, 5.0, "stronger demand is not slewed"},
      {0.5, 0.1, 2, 0.0, true, 10.0, 2, 0.0, "ramp reaching zero releases"},
      {5.0, 0.1, 0, 0.0, true, 10.0, 0, 4.0, "zero hold frames ramps"},
      {5.0, 0.1, 0, 0.0, true, 0.0, 2, 5.0, "hold works without slew"},
      {5.0, 0.1, 2, 0.0, true, 0.0, 2, 0.0, "disabled slew releases after hold"},
      {5.0, 0.1, kNone, 0.0, true, 10.0, 2, 4.0, "no demand this episode, no hold"},
      {5.0, 0.1, 0, 0.0, false, 10.0, 2, 0.0, "leaving ACTIVE releases at once"},
      {5.0, 0.6, 0, 0.0, true, 10.0, 2, 0.0, "stale published brake is ignored"},
  };
  for (const auto& sample : samples) {
    auto config = TestConfig();
    config.lon_brake.release_jerk_mps3 = sample.jerk;
    config.lon_brake.release_hold_frames = sample.hold_frames;
    Frame frame;
    InitFrame(&frame, config);
    if (sample.active) {
      AddFrontEvidence(&frame, 1.0);
    }
    if (sample.demand > 0.0) {
      auto* selected = frame.mutable_safety_codriver_model()
                           ->action_workspace.mutable_selected_trajectory();
      selected->valid = true;
      selected->type = ResponseTrajectoryType::BRAKE;
      selected->deceleration_mps2 = sample.demand;
    }
    auto injector = Injector(config);
    auto& published = injector->internal()->published_brake;
    published.valid = true;
    published.decel_mps2 = sample.last_decel;
    published.time_sec = frame.timestamp_sec() - sample.last_age_sec;
    published.frames_since_demand = sample.frames_since_demand;
    TrajectoryTrackingTask tracking(injector);
    GuardianOutput output;
    Check(tracking.Init() && tracking.Execute(&frame, &output),
          "release slew tracking executes");
    const double decel =
        output.decelerate_isvalid ? -output.decelerate : 0.0;
    if (std::abs(decel - sample.expected) >= 1e-6 ||
        output.emergency_brake_required != (sample.expected > 0.0)) {
      std::cerr << "release slew: " << sample.message << " got " << decel
                << '\n';
    }
    Check(std::abs(decel - sample.expected) < 1e-6 &&
              output.decelerate_isvalid == (sample.expected > 0.0) &&
              output.emergency_brake_required == (sample.expected > 0.0),
          sample.message);
  }
}

void InitAccelerationLimitedScene(Frame* frame,
                                  const SafetyGuardianConfig& config,
                                  double obstacle_x = 36.3,
                                  double obstacle_y = -1.4,
                                  double ay_limit = 1.5,
                                  double timestamp_sec = 10.0) {
  InitFrame(frame, config, 15.37, timestamp_sec);
  auto* ego = frame->mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 15.37;
  ego->capability_limits.max_lateral_acceleration_mps2 = ay_limit;
  auto obstacle = Box(obstacle_x, obstacle_y);
  obstacle.length = 0.8;
  obstacle.width = 0.8;
  frame->mutable_world_model()->processed_prediction_obstacles = {obstacle};
  auto* free_l = &frame->mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->lat_search_space = {{1.2, 1.4}};
  AddFrontEvidence(frame, 1.9);
}

bool HasAccelerationLimitedCandidate(const Frame& frame) {
  for (const auto& candidate :
       frame.safety_codriver_model().lateral_escape_debug.candidates) {
    if (candidate.candidate_id.find("AY_LIMITED:") == 0) return true;
  }
  return false;
}

void TestAccelerationLimitedGenerator() {
  const auto config = TestConfig();
  Frame frame;
  InitAccelerationLimitedScene(&frame, config);
  const auto& ego = frame.ego_model();
  const auto geometry = ego.PredictedTrajectory().PathPointsAsTrajectory();
  const auto original = PlanLateralEscapePathToTargetL(
      frame.world_model(), ego, geometry, 1.2, config.lateral_escape, {}, 1.5);
  const auto limited = PlanAccelerationLimitedEscapePathToTargetL(
      frame.world_model(), ego, geometry, 1.2, config.lateral_escape, {}, 1.5);
  Check(!original.reject_reason.empty() && original.max_frenet_ay_mps2 > 1.5,
        "original fixed-duration path still rejects excessive ay");
  Check(limited.reject_reason.empty() && limited.points.size() >= 2 &&
            limited.stitch.acceleration_limited &&
            limited.stitch.total_s_m > original.stitch.total_s_m &&
            limited.max_frenet_ay_mps2 <= 1.5,
        "fallback lengthens the maneuver without increasing the ay cap");
  Check(std::abs(limited.target_l_m - 1.2) < 1e-9 &&
            std::abs(limited.points.front().theta) < 1e-6,
        "fallback preserves the terminal offset and initial heading");
  auto short_config = config.lateral_escape;
  short_config.max_consider_path_s_m = 25.0;
  const auto impossible = PlanAccelerationLimitedEscapePathToTargetL(
      frame.world_model(), ego, geometry, 1.2, short_config, {}, 1.5);
  Check(!impossible.reject_reason.empty(),
        "insufficient forward geometry cannot relax the acceleration cap");
  for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
    Check(!PlanAccelerationLimitedEscapePathToTargetL(
               frame.world_model(), ego, geometry, 1.2, config.lateral_escape,
               {}, invalid)
               .reject_reason.empty(),
          "fallback requires a finite positive cap");
  }
}

void TestAccelerationLimitedFallbackAndContinuation() {
  const auto config = TestConfig();
  Frame frame;
  InitAccelerationLimitedScene(&frame, config);
  auto injector = Injector(config);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  Check(task.Execute(&frame, &output), "acceleration-limited search executes");
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  Check(
      debug.admission.brake_check_valid && debug.admission.brake_has_collision,
      "fallback requires proof that pure braking still collides");
  Check(debug.candidates.size() >= 2 &&
            debug.candidates.front().blocked_reason.find(
                "lateral acceleration") != std::string::npos &&
            HasAccelerationLimitedCandidate(frame),
        "fallback is evaluated only after the original ay rejection");
  if (!IsLateralEscapeType(selected.type)) {
    std::cerr << "Fallback selection: " << selected.reason << '\n';
    for (const auto& candidate : debug.candidates) {
      std::cerr << candidate.candidate_id << ": " << candidate.blocked_reason
                << " ay=" << candidate.max_lateral_acceleration_mps2 << '\n';
    }
  }
  Check(selected.valid && IsLateralEscapeType(selected.type) &&
            selected.stitch.acceleration_limited &&
            selected.check.collision_free && selected.check.dynamics_valid &&
            std::abs(selected.deceleration_mps2 - 5.0) < 1e-9,
        "fallback selects a checked combined lateral/braking response");
  bool has_stop = false;
  for (const auto& point : selected.points) {
    Check(point.v * point.v * std::abs(point.curvature) <= 1.5 + 1e-9,
          "every published point stays below the unchanged ay cap");
    has_stop = has_stop || point.v == 0.0;
    if (point.relative_time < 0.5) {
      Check(std::abs(point.v - 15.37) < 1e-9,
            "published fallback preserves the brake response delay");
    }
  }
  Check(has_stop && selected.horizon_sec >= 4.0,
        "published fallback covers stopping and the full risk horizon");
  CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
  Frame next;
  InitAccelerationLimitedScene(&next, config, 36.3, -1.4, 1.5, 10.1);
  next.set_sequence_num(382);
  Check(task.Execute(&next, &output), "limited fallback continuation executes");
  const auto& continued =
      next.safety_codriver_model().action_workspace.selected_trajectory();
  Check(IsLateralEscapeType(continued.type) &&
            continued.stitch.acceleration_limited &&
            continued.deceleration_mps2 >= 5.0 &&
            HasAccelerationLimitedCandidate(next),
        "continuation regenerates and revalidates the limited braking path");
}

void TestAccelerationLimitedResearchAfterSpaceChange() {
  const auto config = TestConfig();
  for (int scenario = 0; scenario < 6; ++scenario) {
    auto injector = Injector(config);
    TrajectorySearchTask task(injector);
    GuardianOutput output;
    Frame first;
    InitAccelerationLimitedScene(&first, config);
    Check(task.Execute(&first, &output), "initial limited escape executes");
    const auto& initial =
        first.safety_codriver_model().action_workspace.selected_trajectory();
    Check(initial.stitch.acceleration_limited,
          "space-change test starts from an admitted limited escape");
    CaptureFollowedEscapePath(injector->internal().get(), first, initial);

    Frame next;
    InitAccelerationLimitedScene(&next, config, 36.3, -1.4, 1.5, 10.1);
    next.set_sequence_num(382);
    auto* model = next.mutable_safety_codriver_model();
    auto* free_l =
        &model->action_workspace.mutable_search_space()->lateral_free_l;
    free_l->lat_search_space = {{1.4, 1.6}};
    // Like replay frame 326: continuation is admitted even after the original
    // front evidence drops to WARNING; the old l=1.2 target is out of space.
    model->risk_ledger.mutable_evidences()->front().severity =
        RiskSeverity::WARNING;
    auto& obstacle =
        next.mutable_world_model()->processed_prediction_obstacles.front();
    if (scenario == 1) obstacle.x = 60.0;
    if (scenario == 2) {
      obstacle.is_static = false;
      obstacle.collision_prediction_cached = false;
    }
    if (scenario == 3) {
      next.mutable_ego_model()
          ->capability_limits.max_lateral_acceleration_mps2 = 3.0;
    }
    if (scenario == 4) {
      WorldModelLaneLine edge;
      edge.type = "ROAD_BOUNDARY";
      edge.points = {{10.0, 0.7}, {40.0, 0.7}};
      next.mutable_world_model()->lane_lines = {edge};
      next.mutable_world_model()->has_lane_lines = true;
    }
    if (scenario == 5) {
      obstacle.x = 18.0;
      obstacle.y = 0.0;
      free_l->lat_search_space = {{0.1, 0.3}};
    }
    Check(task.Execute(&next, &output), "space-change continuation executes");
    const auto& debug = next.safety_codriver_model().lateral_escape_debug;
    const auto& selected =
        next.safety_codriver_model().action_workspace.selected_trajectory();
    if (scenario != 3 && scenario != 5) {
      Check(debug.admission.reason.find(
                "continuation fallback brake recheck: ") == 0,
            "continuation obtains fresh braking evidence only after ay "
            "rejection");
    }
    if (scenario == 0) {
      Check(debug.admission.brake_check_valid &&
                debug.admission.brake_has_collision,
            "ay-rejected continuation rechecks pure braking in the current "
            "frame");
      Check(HasAccelerationLimitedCandidate(next) && selected.valid &&
                selected.stitch.acceleration_limited &&
                selected.type == ResponseTrajectoryType::LATERAL_LEFT &&
                selected.current_target_l_m >= 1.4 &&
                selected.current_target_l_m <= 1.6 &&
                selected.deceleration_mps2 > 0.0,
            "continuation re-searches a checked limited escape inside the new "
            "space");
      Check(std::abs(debug.admission.brake_deceleration_mps2 -
                     selected.deceleration_mps2) < 1e-9,
            "rechecked braking uses the same deceleration as the published "
            "escape");
      for (const auto& point : selected.points) {
        Check(point.v * point.v * std::abs(point.curvature) <= 1.5 + 1e-9,
              "space-change re-search keeps the unchanged published ay cap");
      }
    } else if (scenario == 1) {
      Check(debug.admission.brake_check_valid &&
                !debug.admission.brake_has_collision &&
                !HasAccelerationLimitedCandidate(next) &&
                selected.type == ResponseTrajectoryType::BRAKE,
            "safe pure braking does not authorize a continuation fallback");
    } else if (scenario == 2) {
      Check(!debug.admission.brake_check_valid &&
                !HasAccelerationLimitedCandidate(next) &&
                selected.type == ResponseTrajectoryType::BRAKE,
            "unknown pure braking does not authorize a continuation fallback");
    } else if (scenario == 3) {
      Check(!HasAccelerationLimitedCandidate(next) &&
                !debug.admission.brake_check_valid,
            "ordinary continuation success does not add a braking recheck");
    } else if (scenario == 4) {
      Check(debug.admission.brake_check_valid &&
                debug.admission.brake_has_collision &&
                HasAccelerationLimitedCandidate(next) &&
                selected.type == ResponseTrajectoryType::BRAKE,
            "continuation re-search cannot bypass the hard road boundary");
    } else {
      Check(!debug.admission.brake_check_valid &&
                !HasAccelerationLimitedCandidate(next) &&
                selected.type == ResponseTrajectoryType::BRAKE,
            "non-ay continuation rejection does not add a braking recheck");
    }
  }
}

void TestAccelerationLimitedRearCollisionAndRightEscape() {
  const auto config = TestConfig();
  Frame frame;
  InitAccelerationLimitedScene(&frame, config);
  const auto& ego = frame.ego_model();
  const auto plan = PlanAccelerationLimitedEscapePathToTargetL(
      frame.world_model(), ego,
      ego.PredictedTrajectory().PathPointsAsTrajectory(), 1.2,
      config.lateral_escape, {}, 1.5);
  auto rear = Box(-15.0, 1.2, false);
  rear.collision_prediction_cached = true;
  WorldModelObstacle::PredictionTrajectory prediction;
  prediction.probability = 1.0;
  for (int i = 0; i <= 50; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i * 0.1;
    point.x = rear.x + 15.0 * point.relative_time;
    point.y = rear.y;
    prediction.points.push_back(point);
  }
  rear.collision_prediction_trajectories = {prediction};
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  const auto brake = EvaluateBrakingPathCollision(frame, config, 5.0);
  const auto escape = EvaluateBrakingEscapePathCollision(
      frame, config, 5.0, EscapePointsToPath(plan.points));
  Check(brake.valid && !brake.has_collision && escape.valid &&
            escape.has_collision,
        "rear targets excluded from front admission still reject escape paths");
  frame.mutable_world_model()
      ->processed_prediction_obstacles.front()
      .collision_prediction_cached = false;
  Check(!EvaluateBrakingEscapePathCollision(frame, config, 5.0,
                                            EscapePointsToPath(plan.points))
             .valid,
        "unknown rear prediction cannot certify an escape path");

  Frame right;
  InitAccelerationLimitedScene(&right, config, 36.3, 1.4);
  right.mutable_safety_codriver_model()
      ->action_workspace.mutable_search_space()
      ->lateral_free_l.lat_search_space = {{-1.4, -1.2}};
  auto injector = Injector(config);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  Check(task.Execute(&right, &output), "right-side fallback executes");
  const auto& selected =
      right.safety_codriver_model().action_workspace.selected_trajectory();
  Check(selected.type == ResponseTrajectoryType::LATERAL_RIGHT &&
            selected.stitch.acceleration_limited &&
            HasAccelerationLimitedCandidate(right),
        "the same acceleration-limited fallback supports the right side");
}

void TestAccelerationLimitedFallbackGatesAndRejections() {
  const auto config = TestConfig();
  for (int scenario = 0; scenario < 7; ++scenario) {
    Frame frame;
    InitAccelerationLimitedScene(&frame, config);
    auto* world = frame.mutable_world_model();
    auto* ego = frame.mutable_ego_model();
    auto* free_l = &frame.mutable_safety_codriver_model()
                        ->action_workspace.mutable_search_space()
                        ->lateral_free_l;
    if (scenario == 0) world->processed_prediction_obstacles.front().x = 60.0;
    if (scenario == 1)
      ego->capability_limits.max_lateral_acceleration_mps2 = 3.0;
    if (scenario == 2) {
      world->processed_prediction_obstacles.front().x = 18.0;
      world->processed_prediction_obstacles.front().y = 0.0;
      free_l->lat_search_space = {{0.1, 0.3}};
    }
    if (scenario == 3) {
      world->processed_prediction_obstacles.front().x = 18.0;
      world->processed_prediction_obstacles.front().y = 0.0;
    }
    if (scenario == 4) {
      auto& obstacle = world->processed_prediction_obstacles.front();
      obstacle.is_static = false;
      obstacle.collision_prediction_cached = false;
    }
    if (scenario == 5) {
      WorldModelLaneLine edge;
      edge.type = "ROAD_BOUNDARY";
      edge.points = {{10.0, 0.7}, {40.0, 0.7}};
      world->lane_lines = {edge};
      world->has_lane_lines = true;
    }
    if (scenario == 6) {
      free_l->valid = false;
      free_l->invalid_reason = "missing road geometry";
    }
    auto injector = Injector(config);
    TrajectorySearchTask task(injector);
    GuardianOutput output;
    Check(task.Execute(&frame, &output), "fallback gate scenario executes");
    const auto& selected =
        frame.safety_codriver_model().action_workspace.selected_trajectory();
    if (scenario == 0 || scenario == 1 || scenario == 2 || scenario == 4 ||
        scenario == 6) {
      Check(!HasAccelerationLimitedCandidate(frame),
            "safe braking/original success/non-ay/unknown/invalid space skips "
            "fallback");
    } else {
      Check(HasAccelerationLimitedCandidate(frame) &&
                selected.type == ResponseTrajectoryType::BRAKE,
            "a slower lateral path that still collides/crosses an edge stays "
            "brake-only");
    }
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

static int RunLegacyMain(int argc, char** argv) {
  using namespace deepway::safety_guardian;
  const std::string source_path = __FILE__;
  FLAGS_truck_config_file =
      source_path.substr(0, source_path.find_last_of('/')) +
      "/../../../configs/common/truck_config.pb.txt";
  TestAccelerationLimitedGenerator();
  TestAccelerationLimitedFallbackAndContinuation();
  TestAccelerationLimitedResearchAfterSpaceChange();
  TestAccelerationLimitedRearCollisionAndRightEscape();
  TestAccelerationLimitedFallbackGatesAndRejections();
  if (argc > 1 && std::string(argv[1]) == "--acceleration-limited-only") {
    if (failures != 0) return 1;
    std::cout << "acceleration-limited fallback tests passed\n";
    return 0;
  }
  TestDelayAndCommandMagnitude();
  TestBrakeCollisionAndLateCollision();
  TestPrimaryPathAndMissingCoverage();
  TestFrame381AdmissionAndOutput();
  TestAdmissionFailureAndReentry();
  TestRearTargetsCannotAdmitSteering();
  TestSideFallbackBrakeRearVeto();
  TestSideAdmissionAndTrackedContinuation();
  TestForwardDemandDoesNotBecomeFallbackOrSideFloor();
  TestFasterVehicleBrakeCap();
  TestAllConfirmedVehiclesContributeBrake();
  TestBrakeReleaseSlew();
  if (failures != 0) return 1;
  std::cout << "braking_path_collision_unit_test passed\n";
  return 0;
}

TEST(braking_path_collision_unit_test, Default) {
  deepway::safety_guardian::failures = 0;
  char arg0[] = "legacy_test";
  char* args[] = {arg0, nullptr};
  EXPECT_EQ(RunLegacyMain(1, args), 0);
}

TEST(braking_path_collision_unit_test, ModeAccelerationLimitedOnly) {
  deepway::safety_guardian::failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--acceleration-limited-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}



TEST(BrakeDemandTest, ExhaustedDistanceKeepsFormulaAndConfiguredFloor) {
  using namespace deepway::safety_guardian;
  struct Sample {
    double closing_speed;
    double floor;
    double expected;
  };
  for (const auto type : {RiskType::FRONT_VEHICLE, RiskType::FRONT_VRU,
                          RiskType::PLATOON_LEAD_FCW}) {
    for (const auto sample : {Sample{0.0, 3.0, 3.0},
                              Sample{0.4, 3.0, 3.0},
                              Sample{0.4, 3.5, 3.5},
                              Sample{0.8, 3.0, 3.84},
                              Sample{2.0, 3.0, 5.0},
                              Sample{10.0, 3.0, 5.0}}) {
      auto config = TestConfig();
      config.lon_brake.safety_dist_speed_kph = {0.0, 40.0};
      config.lon_brake.safety_dist_m = {3.0, 3.0};
      config.lon_brake.decel_gain = 1.2;
      config.lon_brake.inside_safety_dist_min_decel_mps2 = sample.floor;
      Frame frame;
      InitFrame(&frame, config);
      auto obstacle = Box(10.0, -3.0, false);
      obstacle.type = WorldModelObstacle::ObstacleType::BICYCLE;
      obstacle.vx = 10.0 - sample.closing_speed;
      obstacle.sl_coordinate.valid = true;
      obstacle.sl_coordinate.SL_s_dot = obstacle.vx;
      obstacle.front_gap.evaluated = true;
      obstacle.front_gap.valid = true;
      obstacle.front_gap.gap_m = 1.0;
      const auto kin = ComputeObstacleLonBrakeKinematics(
          frame.ego_model().State(), 10.0, obstacle, 1.0,
          config.lon_brake.safety_dist_speed_kph, config.lon_brake.safety_dist_m,
          config.lon_brake.decel_gain, config.lon_brake.response_time_sec);
      ASSERT_TRUE(kin.valid);
      ASSERT_TRUE(kin.s_brake_at_min);
      frame.mutable_world_model()->processed_prediction_obstacles = {obstacle};
      AddFrontEvidence(&frame, 1.0);
      frame.mutable_safety_codriver_model()->risk_ledger.mutable_evidences()
          ->front().type = type;
      auto injector = Injector(config);
      injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
      injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
      TrajectorySearchTask search(injector);
      GuardianOutput output;
      ASSERT_TRUE(search.Execute(&frame, &output));
      const auto& selected = frame.safety_codriver_model()
                                 .action_workspace.selected_trajectory();
      EXPECT_NEAR(selected.deceleration_mps2, sample.expected, 1e-6);
      TrajectoryTrackingTask tracking(injector);
      ASSERT_TRUE(tracking.Init());
      ASSERT_TRUE(tracking.Execute(&frame, &output));
      EXPECT_TRUE(output.decelerate_isvalid);
      EXPECT_NEAR(output.decelerate, -sample.expected, 1e-6);
    }
  }
}

namespace deepway {
namespace safety_guardian {
namespace {
void AddStrongBrakePaths(Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->ego_lane_centerline_trajectory_valid = true;
  ego->ego_lane_centerline_trajectory =
      ego->PlanningEgoPredictedTrajectory().PathPointsAsTrajectory();
  auto* world = frame->mutable_world_model();
  world->has_lead_history_path = true;
  world->lead_history_path.valid = true;
  for (int i = -20; i <= 80; ++i) {
    WorldModelHistoryPoint p;
    p.x = i;
    world->lead_history_path.points.push_back(p);
  }
}

void AddStrongFrontTarget(Frame* frame) {
  auto obstacle = Box(18.0, 0.0);
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.is_virtual = true;  // Test targets must NOT be excluded.
  obstacle.tracking_times = 0;  // No new maturity/history gate.
  frame->mutable_world_model()->processed_prediction_obstacles = {obstacle};
  AddFrontEvidence(frame, 1.0);
}

WorldModelObstacle StrongRearTarget(double end_time = 5.0) {
  auto rear = Box(-23.0, 0.0, false);
  rear.id = 700;
  rear.type = WorldModelObstacle::ObstacleType::VEHICLE;
  rear.has_measurement_timestamp = true;
  rear.measurement_timestamp_sec = 10.0;
  rear.native_vx = rear.vx = 10.0;
  rear.collision_prediction_cached = true;
  WorldModelObstacle::PredictionTrajectory traj;
  traj.probability = 1.0;
  for (int i = 0; i <= static_cast<int>(end_time * 10); ++i) {
    WorldModelObstacle::TrajectoryPoint p;
    p.relative_time = i * 0.1;
    p.x = rear.x + rear.native_vx * p.relative_time;
    traj.points.push_back(p);
  }
  rear.collision_prediction_trajectories = {traj};
  return rear;
}
}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(StrongBrakeTest, ArcWeightedRadiusAndCoverage) {
  using namespace deepway::safety_guardian;
  std::vector<WorldModelTrajectoryPoint> path;
  for (const double x : {-10.0, 0.0, 1.0, 5.0, 29.0, 30.0, 40.0}) {
    WorldModelTrajectoryPoint p;
    p.x = x;
    path.push_back(p);
  }
  double radius = 0.0;
  ASSERT_TRUE(AverageForwardRadius(path, 30, &radius));
  EXPECT_TRUE(std::isinf(radius));
  for (const double r : {999.0, 1000.0, 1001.0}) {
    for (auto& p : path) p.kappa = 1.0 / r;
    ASSERT_TRUE(AverageForwardRadius(path, 30, &radius));
    EXPECT_NEAR(radius, r, 1e-9);
  }
  for (auto& p : path) p.kappa = p.x <= 5 ? -0.002 : 0.002;
  ASSERT_TRUE(AverageForwardRadius(path, 30, &radius));
  EXPECT_LT(radius, 1000.0);  // S bends cannot cancel their absolute curvature.
  path.resize(5);  // Only 29m ahead.
  EXPECT_FALSE(AverageForwardRadius(path, 30, &radius));
  path.back().x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(AverageForwardRadius(path, 30, &radius));
}

TEST(StrongBrakeTest, UnbufferedOverlapAndThreeIndependentPaths) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  config.lon_brake.strong_brake.enabled = true;
  config.ego_geometry.collision_buffer_m = 3.0;  // MUST NOT expand eligibility.
  Frame frame;
  InitFrame(&frame, config);
  AddStrongBrakePaths(&frame);
  auto obs = Box(18.0, 0.0);
  obs.width = 1.0;
  StrongBrakeDebug debug;
  EXPECT_TRUE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug));
  EXPECT_FALSE(debug.rear_checked);
  for (auto& p : frame.mutable_ego_model()->ego_lane_centerline_trajectory)
    p.kappa = 1.0 / 999;
  EXPECT_FALSE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug));
  EXPECT_EQ(debug.reason, "road_curvature_or_coverage");
  AddStrongBrakePaths(&frame);
  frame.mutable_world_model()->has_lead_history_path = false;
  EXPECT_TRUE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug));
  frame.mutable_world_model()->has_lead_history_path = true;
  for (auto& p : frame.mutable_world_model()->lead_history_path.points)
    p.theta = p.x / 999.0;
  EXPECT_FALSE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug));
  EXPECT_EQ(debug.reason, "lead_history_curvature_or_coverage");
  for (auto& p : frame.mutable_world_model()->lead_history_path.points)
    p.theta = 0.0;
  for (auto& p : frame.mutable_ego_model()->planning_ego_predicted_trajectory.path_points)
    p.kappa = 1.0 / 999;
  EXPECT_FALSE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug));
  EXPECT_EQ(debug.reason, "planning_curvature_or_coverage");
}

TEST(StrongBrakeTest, WiperWorkingAndOffEncodings) {
  using namespace deepway::safety_guardian;
  for (const uint32_t code : {0U, 1U, 3U, 13U, 14U, 15U})
    EXPECT_FALSE(IsStrongBrakeRainWiper(code));
  for (const uint32_t code : {2U, 4U, 5U, 6U, 7U, 8U, 9U, 10U, 11U, 12U})
    EXPECT_TRUE(IsStrongBrakeRainWiper(code));
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  AddStrongBrakePaths(&frame);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = ego->state.speed_mps;
  ego->chassis.wiper_valid = true;
  ego->chassis.wiper = 5;
  StrongBrakeDebug debug;
  EXPECT_FALSE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug));
  EXPECT_EQ(debug.reason, "rain_wiper");
  EXPECT_FALSE(debug.rear_checked);
  ego->chassis.wiper = 3;  // MANUAL_OFF is nonzero, but not rain indication.
  EXPECT_TRUE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug));
  ego->chassis.wiper = 6;
  ego->chassis.wiper_valid = false;
  EXPECT_TRUE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug));
}

TEST(StrongBrakeTest, StrictRearFindsThreeToFourSecondCollisionAndUnknown) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  frame.mutable_world_model()->processed_prediction_obstacles = {StrongRearTarget()};
  const auto old = EvaluateBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(old.valid);
  EXPECT_FALSE(old.has_collision);
  const auto strict = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(strict.valid) << strict.reason;
  EXPECT_TRUE(strict.has_collision);
  ASSERT_FALSE(strict.targets.empty());
  EXPECT_GT(strict.targets.front().time_sec, 3.0);
  EXPECT_LE(strict.targets.front().time_sec, 4.0);
  EXPECT_DOUBLE_EQ(strict.horizon_sec, 4.0);
  EXPECT_DOUBLE_EQ(strict.trajectory.trajectory_samples.back().relative_time, 4.0);
  EXPECT_DOUBLE_EQ(strict.trajectory.trajectory_samples.back().v, 0.0);
  auto* rear = &frame.mutable_world_model()->processed_prediction_obstacles.front();
  auto relief = rear->collision_prediction_trajectories.front();
  for (auto& p : relief.points) p.y = 20.0;
  rear->yaw_rate_relief_trajectories = {relief};
  EXPECT_TRUE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).has_collision);
  rear->collision_prediction_trajectories.front().points.resize(31);
  EXPECT_FALSE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
  frame.mutable_world_model()->processed_prediction_obstacles = {StrongRearTarget()};
  rear = &frame.mutable_world_model()->processed_prediction_obstacles.front();
  rear->measurement_timestamp_sec = 1;
  EXPECT_FALSE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
  InitFrame(&frame, config, 10, 10, false);
  EXPECT_FALSE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
}

TEST(StrongBrakeTest, FinalOutputAndCheapGatesShortCircuitRearCheck) {
  using namespace deepway::safety_guardian;
  for (int scenario = 0; scenario < 8; ++scenario) {
    auto config = TestConfig();
    config.lon_brake.strong_brake.enabled = scenario != 0;
    Frame frame;
    InitFrame(&frame, config, 10, 10, scenario != 6);
    AddStrongBrakePaths(&frame);
    AddStrongFrontTarget(&frame);
    if (scenario == 2) frame.mutable_world_model()->processed_prediction_obstacles.front().y = -4;
    if (scenario == 3) {
      for (auto& p : frame.mutable_ego_model()->ego_lane_centerline_trajectory)
        p.kappa = 1.0 / 500.0;
    }
    if (scenario == 4) {
      auto* ego = frame.mutable_ego_model();
      ego->has_chassis = true;
      ego->chassis.valid = true;
      ego->chassis.speed_mps = 10;
      ego->chassis.wiper_valid = true;
      ego->chassis.wiper = 6;
    }
    if (scenario == 5)
      frame.mutable_world_model()->processed_prediction_obstacles.push_back(StrongRearTarget());
    if (scenario == 7) {
      // Tune valid static-target gap so the ordinary formula asks for 5.2.
      auto& obs = frame.mutable_world_model()->processed_prediction_obstacles.front();
      obs.front_gap.evaluated = obs.front_gap.valid = true;
      const double ds = LonBrakeSafetyDistM(10.0, config.lon_brake.safety_dist_speed_kph,
                                           config.lon_brake.safety_dist_m);
      obs.front_gap.gap_m = ds + 5.0 + 100.0 * config.lon_brake.decel_gain / (2 * 5.2);
    }
    auto injector = Injector(config);
    injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
    injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    // A prior strong command must not survive a failed current-frame gate.
    injector->internal()->published_brake.valid = true;
    injector->internal()->published_brake.decel_mps2 = 5.5;
    injector->internal()->published_brake.time_sec = 9.99;
    TrajectorySearchTask search(injector);
    GuardianOutput output;
    ASSERT_TRUE(search.Execute(&frame, &output));
    const auto& selected = frame.safety_codriver_model().action_workspace.selected_trajectory();
    const bool allowed = scenario == 1 || scenario == 2 || scenario == 7;
    EXPECT_EQ(selected.strong_brake.allowed, allowed) << scenario << ": " << selected.strong_brake.reason;
    EXPECT_EQ(selected.strong_brake.rear_checked,
              scenario == 1 || scenario == 2 || scenario >= 5) << scenario;
    TrajectoryTrackingTask tracking(injector);
    ASSERT_TRUE(tracking.Init());
    ASSERT_TRUE(tracking.Execute(&frame, &output));
    EXPECT_TRUE(output.decelerate_isvalid) << scenario;
    EXPECT_NEAR(output.decelerate, allowed ? (scenario == 7 ? -5.2 : -5.5) : -5.0, 1e-6) << scenario;
    if (allowed) {
      // Reusing the same selected command on another frame is not permission.
      frame.set_sequence_num(frame.sequence_num() + 1);
      GuardianOutput stale;
      ASSERT_TRUE(tracking.Execute(&frame, &stale));
      EXPECT_GE(stale.decelerate, -5.0);
    }
  }
}

TEST(StrongBrakeTest, EveryPathRadiusAndForwardCoverageIsRequired) {
  using namespace deepway::safety_guardian;
  const auto config = TestConfig();
  for (int path_index = 0; path_index < 3; ++path_index) {
    for (const double radius : {999.0, 1000.0, 1001.0}) {
      Frame frame;
      InitFrame(&frame, config, 20.0);
      AddStrongBrakePaths(&frame);
      auto* ego = frame.mutable_ego_model();
      if (path_index == 0) {
        for (auto& p : ego->ego_lane_centerline_trajectory) p.kappa = 1.0 / radius;
      } else if (path_index == 1) {
        // ds=1, delta(theta)=1/R: same finite-difference history definition.
        for (auto& p : frame.mutable_world_model()->lead_history_path.points)
          p.theta = p.x / radius;
      } else {
        for (auto& p : ego->planning_ego_predicted_trajectory.path_points)
          p.kappa = 1.0 / radius;
      }
      StrongBrakeDebug debug;
      EXPECT_EQ(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug), radius > 1000)
          << path_index << ": " << radius << " " << debug.reason;
      EXPECT_FALSE(debug.rear_checked);
    }
    Frame frame;
    InitFrame(&frame, config, 20.0);
    AddStrongBrakePaths(&frame);
    if (path_index == 0) {
      frame.mutable_ego_model()->ego_lane_centerline_trajectory.resize(20);
    } else if (path_index == 1) {
      frame.mutable_world_model()->lead_history_path.points.resize(40);
    } else {
      frame.mutable_ego_model()->planning_ego_predicted_trajectory.path_points.resize(20);
    }
    StrongBrakeDebug debug;
    // Missing/short coverage on one path passes while other paths cover lookahead.
    EXPECT_TRUE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug))
        << path_index;
    EXPECT_FALSE(debug.rear_checked);
  }
  // Reject when no path covers lookahead.
  Frame all_short;
  InitFrame(&all_short, config, 20.0);
  AddStrongBrakePaths(&all_short);
  all_short.mutable_ego_model()->ego_lane_centerline_trajectory.resize(20);
  all_short.mutable_world_model()->lead_history_path.points.resize(40);
  all_short.mutable_ego_model()->planning_ego_predicted_trajectory.path_points.resize(20);
  StrongBrakeDebug debug;
  EXPECT_FALSE(CheckStrongBrakeGeometry(all_short, Box(18, 0), config, 5.5, &debug));
  EXPECT_EQ(debug.reason, "road_curvature_or_coverage");
}

TEST(StrongBrakeTest, RearFourSecondBoundaryAndAttachedTrailer) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  config.prediction_obstacle_collision.ignore_behind_trailer_rear_m = 100;
  Frame frame;
  InitFrame(&frame, config);
  const auto clear = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(clear.valid);
  const double stopped_x = clear.trajectory.trajectory_samples.back().x;
  const double rear_x = stopped_x - config.ego_geometry.ego_rear_offset_m;
  auto target = StrongRearTarget();
  const double buffer = config.prediction_obstacle_collision.obstacle_buffer_m;
  // Initially park far back; jump into rear contact only at t=4.0.
  for (auto& p : target.collision_prediction_trajectories.front().points) {
    p.x = p.relative_time < 4.0 ? -100.0 : rear_x - target.length * 0.5 + 0.1 - buffer;
  }
  frame.mutable_world_model()->processed_prediction_obstacles = {target};
  const auto at_four = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(at_four.valid) << at_four.reason;
  EXPECT_TRUE(at_four.has_collision);
  ASSERT_FALSE(at_four.targets.empty());
  EXPECT_GT(at_four.targets.front().time_sec, 3.8);
  auto& points = frame.mutable_world_model()->processed_prediction_obstacles.front()
                     .collision_prediction_trajectories.front().points;
  for (auto& p : points) if (p.relative_time <= 4.0) p.x = -100.0;
  const auto after_four = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(after_four.valid);
  EXPECT_FALSE(after_four.has_collision);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 10;
  ego->chassis.trailer_jointed = true;
  config.ego_geometry.trailer.enabled = false;
  EXPECT_FALSE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
  config.ego_geometry.trailer.enabled = true;
  config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m = 0.3;
  config.ego_geometry.trailer.hitch_to_trailer_axle_m = 5.0;
  config.ego_geometry.trailer.trailer_rear_offset_m = 1.0;
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  ego->has_trailer_heading = true;
  ego->trailer_heading = 0;
  const auto towing_clear = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(towing_clear.valid) << towing_clear.reason;
  EXPECT_TRUE(towing_clear.trajectory.trajectory_samples.front().trailer_valid);
  auto rear = StrongRearTarget();
  rear.x = -27;
  for (auto& p : rear.collision_prediction_trajectories.front().points)
    p.x = rear.x + 10 * p.relative_time;
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  const auto towing_hit = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(towing_hit.valid) << towing_hit.reason;
  EXPECT_TRUE(towing_hit.has_collision);
}

TEST(StrongBrakeTest, AnotherTargetsOverlapCannotAuthorizeDemand) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  config.lon_brake.strong_brake.enabled = true;
  Frame frame;
  InitFrame(&frame, config);
  AddStrongBrakePaths(&frame);
  auto high_demand = Box(18, -4);  // Outside corridor, but needs >5.
  auto high_overlap = Box(80, 0);  // In corridor, but low demand.
  high_overlap.id = 123;
  frame.mutable_world_model()->processed_prediction_obstacles = {high_demand, high_overlap};
  AddFrontEvidence(&frame);
  auto evidence = frame.safety_codriver_model().risk_ledger.evidences().front();
  std::get<ObstacleCollisionDetails>(evidence.details).obstacle_id = 123;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  auto injector = Injector(config);
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  ASSERT_TRUE(search.Execute(&frame, &output));
  const auto& selected = frame.safety_codriver_model().action_workspace.selected_trajectory();
  EXPECT_TRUE(selected.strong_brake.allowed);
  EXPECT_TRUE(selected.strong_brake.rear_checked);
  EXPECT_DOUBLE_EQ(selected.deceleration_mps2, 5.5);
}

TEST(StrongBrakeTest, LeadHistoryWorldFrameAndCapabilityLoss) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  config.lon_brake.strong_brake.enabled = true;
  Frame frame;
  InitFrame(&frame, config);
  AddStrongBrakePaths(&frame);
  AddStrongFrontTarget(&frame);
  auto* ego = frame.mutable_ego_model();
  ego->state.world_x = 100;
  ego->state.world_y = 200;
  ego->state.world_heading = 0.7;
  for (auto& p : frame.mutable_world_model()->lead_history_path.points) {
    const double x = p.x;
    p.x = 100 + x * std::cos(0.7);
    p.y = 200 + x * std::sin(0.7);
    p.theta = 0.7;
  }
  auto injector = Injector(config);
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  ASSERT_TRUE(search.Execute(&frame, &output));
  EXPECT_TRUE(frame.safety_codriver_model().action_workspace.selected_trajectory()
                  .strong_brake.allowed);
  ego->capability_limits.valid = false;
  TrajectoryTrackingTask tracking(injector);
  ASSERT_TRUE(tracking.Init());
  ASSERT_TRUE(tracking.Execute(&frame, &output));
  EXPECT_TRUE(output.decelerate_isvalid);
  EXPECT_GE(output.decelerate, -5.0);
}

TEST(StrongBrakeTest, OnlyRearVehiclesParticipateInStrictCheck) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  auto front = StrongRearTarget();
  front.id = 99990;
  front.x = 32.6;
  front.is_platoon_lead = true;
  front.has_measurement_timestamp = false;
  front.collision_prediction_trajectories.clear();
  // Even a cached front prediction reaching the rear must not enter this
  // current-position rear-only check.
  auto front_crossing = StrongRearTarget();
  front_crossing.id = 701;
  front_crossing.x = 30.0;
  auto pedestrian = StrongRearTarget();
  pedestrian.id = 702;
  pedestrian.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  pedestrian.has_measurement_timestamp = false;
  auto* world = frame.mutable_world_model();
  world->processed_prediction_obstacles = {front, front_crossing, pedestrian};
  auto result = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(result.valid) << result.reason;
  EXPECT_FALSE(result.has_collision);
  EXPECT_TRUE(result.targets.empty());
  for (double y : {-2.0, 0.0, 2.0}) {
    auto rear = StrongRearTarget();
    rear.y = y;
    rear.has_measurement_timestamp = false;
    world->processed_prediction_obstacles.push_back(rear);
    EXPECT_FALSE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
    world->processed_prediction_obstacles.pop_back();
  }
  world->processed_prediction_obstacles.push_back(StrongRearTarget());
  result = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(result.valid) << result.reason;
  EXPECT_TRUE(result.has_collision);
}

TEST(StrongBrakeTest, RearScopeUsesBodyExtentAndAttachedTrailerTail) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  auto rear = StrongRearTarget();
  rear.has_measurement_timestamp = false;
  const double tail = -config.ego_geometry.ego_rear_offset_m;
  // A vehicle spanning the tail line still belongs to the rear scope even
  // when its center is slightly ahead of that line.
  rear.x = tail + 0.1;
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  EXPECT_FALSE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
  rear.x = tail + rear.length * 0.5 + 0.1;
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  EXPECT_TRUE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.trailer_jointed = true;
  ego->has_trailer_heading = true;
  ego->trailer_heading = 0;
  config.ego_geometry.trailer.enabled = true;
  config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m = 0.3;
  config.ego_geometry.trailer.hitch_to_trailer_axle_m = 5.0;
  config.ego_geometry.trailer.trailer_rear_offset_m = 1.0;
  rear.x = -3.0;  // Beside the trailer but entirely ahead of its rear bumper.
  rear.length = 1.0;
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  auto result = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(result.valid) << result.reason;
  rear.x = -7.0;
  frame.mutable_world_model()->processed_prediction_obstacles = {rear};
  EXPECT_FALSE(EvaluateStrongBrakingRearCollision(frame, config, 5.5).valid);
}

TEST(StrongBrakeTest, FrontLeadWithoutTimestampDoesNotBlockFinalStrongCommand) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  config.lon_brake.strong_brake.enabled = true;
  auto injector = Injector(config);
  Frame frame;
  InitFrame(&frame, config);
  AddStrongBrakePaths(&frame);
  AddStrongFrontTarget(&frame);
  auto lead = StrongRearTarget();
  lead.id = 99990;
  lead.x = 32.6;
  lead.is_platoon_lead = true;
  lead.has_measurement_timestamp = false;
  lead.collision_prediction_trajectories.clear();
  frame.mutable_world_model()->processed_prediction_obstacles.push_back(lead);
  GuardianOutput output;
  TrajectorySearchTask search(injector);
  ASSERT_TRUE(search.Init());
  ASSERT_TRUE(search.Execute(&frame, &output));
  const auto& selected = frame.safety_codriver_model()
                             .action_workspace.selected_trajectory();
  ASSERT_TRUE(selected.strong_brake.allowed) << selected.strong_brake.reason;
  TrajectoryTrackingTask tracking(injector);
  ASSERT_TRUE(tracking.Init());
  ASSERT_TRUE(tracking.Execute(&frame, &output));
  EXPECT_DOUBLE_EQ(output.decelerate, -5.5);
}

TEST(StrongBrakeTest, AdaptiveCurvatureUsesCandidateStopDistanceForEveryPath) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  AddStrongBrakePaths(&frame);
  auto* ego = frame.mutable_ego_model();
  ego->capability_limits.brake_reaction_time_sec = 0.5;
  ego->state.acceleration_mps2 = -5.5;
  StrongBrakeDebug debug;
  auto obs = Box(10.0, 0.0);
  const double expected = 10.0 * 0.5 + 100.0 / 11.0;
  ASSERT_TRUE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug));
  EXPECT_NEAR(debug.curvature_check_distance_m, expected, 1e-9);
  // Enough real geometry for the required distance, but less than 30m.
  ego->ego_lane_centerline_trajectory.resize(16);
  ego->planning_ego_predicted_trajectory.path_points.resize(16);
  frame.mutable_world_model()->lead_history_path.points.resize(36);
  ASSERT_TRUE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug)) << debug.reason;
  for (int path_index = 0; path_index < 3; ++path_index) {
    auto road = ego->ego_lane_centerline_trajectory;
    auto planning = ego->planning_ego_predicted_trajectory.path_points;
    auto lead = frame.world_model().lead_history_path.points;
    if (path_index == 0) ego->ego_lane_centerline_trajectory.resize(15);
    if (path_index == 1) frame.mutable_world_model()->lead_history_path.points.resize(35);
    if (path_index == 2) ego->planning_ego_predicted_trajectory.path_points.resize(15);
    EXPECT_TRUE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug))
        << path_index;
    EXPECT_NEAR(debug.curvature_check_distance_m, expected, 1e-9);
    EXPECT_FALSE(debug.rear_checked);
    ego->ego_lane_centerline_trajectory = road;
    ego->planning_ego_predicted_trajectory.path_points = planning;
    frame.mutable_world_model()->lead_history_path.points = lead;
  }
  // All three paths shorter than lookahead -> reject.
  {
    auto road = ego->ego_lane_centerline_trajectory;
    auto planning = ego->planning_ego_predicted_trajectory.path_points;
    auto lead = frame.world_model().lead_history_path.points;
    ego->ego_lane_centerline_trajectory.resize(15);
    frame.mutable_world_model()->lead_history_path.points.resize(35);
    ego->planning_ego_predicted_trajectory.path_points.resize(15);
    EXPECT_FALSE(CheckStrongBrakeGeometry(frame, obs, config, 5.5, &debug));
    ego->ego_lane_centerline_trajectory = road;
    ego->planning_ego_predicted_trajectory.path_points = planning;
    frame.mutable_world_model()->lead_history_path.points = lead;
  }
  // The requested 5.2 candidate must not reuse the shorter 5.5 check length.
  ASSERT_TRUE(CheckStrongBrakeGeometry(frame, obs, config, 5.2, &debug));
  EXPECT_NEAR(debug.curvature_check_distance_m, 5.0 + 100.0 / 10.4, 1e-9);
}

TEST(StrongBrakeTest, AdaptiveCurvatureReactionAccelerationCapAndInvalidMotion) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  AddStrongBrakePaths(&frame);
  auto* ego = frame.mutable_ego_model();
  ego->capability_limits.brake_reaction_time_sec = 1.0;
  ego->state.acceleration_mps2 = 2.0;
  StrongBrakeDebug debug;
  ASSERT_TRUE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug));
  EXPECT_NEAR(debug.curvature_check_distance_m, 11.0 + 144.0 / 11.0, 1e-9);
  ego->state.speed_mps = 20.0;
  ASSERT_TRUE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug));
  EXPECT_DOUBLE_EQ(debug.curvature_check_distance_m, 30.0);
  ego->state.acceleration_mps2 = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 5.5, &debug));
  EXPECT_EQ(debug.reason, "invalid_braking_lookahead");
  ego->state.acceleration_mps2 = 0;
  EXPECT_FALSE(CheckStrongBrakeGeometry(frame, Box(18, 0), config, 0.0, &debug));
  EXPECT_FALSE(debug.rear_checked);
}

TEST(BrakeDemandTest, CurrentEgoAccelerationUpdatesResponseDistanceAndSpeed) {
  using namespace deepway::safety_guardian;
  const std::vector<double> speed = {0, 100};
  const std::vector<double> margin = {3, 3};
  // Already braking hard enough (a_no_delay = 100/34 ~= 2.94 <= |-4|):
  // no build-up delay applies, returns zero-delay kinematic demand.
  auto kin = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
      speed, margin, 1, 0.5, false, -4);
  ASSERT_TRUE(kin.valid);
  EXPECT_NEAR(kin.s_brake_m, 17.0, 1e-9);
  EXPECT_NEAR(kin.a_req_mps2, 100.0 / 34.0, 1e-9);
  // Braking weaker than needed (a_no_delay = 100/34 ~= 2.94 > |-1|):
  // build-up delay applies with ego_accel = -1 (10 -> 9.5m/s, dist 4.875m).
  kin = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
      speed, margin, 1, 0.5, false, -1);
  ASSERT_TRUE(kin.valid);
  EXPECT_NEAR(kin.s_brake_m, 12.125, 1e-9);
  EXPECT_NEAR(kin.a_req_mps2, 9.5 * 9.5 / (2.0 * 12.125), 1e-9);
  // Continuous at boundary a_no_delay == ego_decel_cur (100/34):
  const double boundary_decel = 100.0 / 34.0;
  const auto at_boundary = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
      speed, margin, 1, 0.5, false, -boundary_decel);
  const auto just_below = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
      speed, margin, 1, 0.5, false, -(boundary_decel - 1e-6));
  EXPECT_NEAR(at_boundary.a_req_mps2, boundary_decel, 1e-9);
  EXPECT_NEAR(just_below.a_req_mps2, boundary_decel, 1e-4);
  // Positive acceleration is capped at zero: retain the coasting assumption.
  kin = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
      speed, margin, 1, 0.5, false, 2);
  EXPECT_NEAR(kin.s_brake_m, 12.0, 1e-9);
  EXPECT_NEAR(kin.a_req_mps2, 100.0 / 24.0, 1e-9);
  const auto coasting = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
      speed, margin, 1, 0.5);
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity()}) {
    kin = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
        speed, margin, 1, 0.5, false, invalid);
    EXPECT_DOUBLE_EQ(kin.a_req_mps2, coasting.a_req_mps2);
  }
}

TEST(BrakeDemandTest, ResponseStopsAtZeroAndRetainsLeadStopBound) {
  using namespace deepway::safety_guardian;
  const std::vector<double> speed = {0, 100};
  const std::vector<double> margin = {3, 3};
  // Already braking stronger than a_no_delay = 1/34: uses zero-delay branch.
  auto kin = ComputeLonBrakeKinematics(1, 0, 0, false, 20,
      speed, margin, 1, 0.5, false, -10);
  ASSERT_TRUE(kin.valid);
  EXPECT_NEAR(kin.s_brake_m, 17.0, 1e-9);
  EXPECT_NEAR(kin.a_req_mps2, 1.0 / 34.0, 1e-9);
  // Ego braking weaker than needed (-1 vs a_no_delay ~= 2.92): build-up delay
  // applies, ego travels 4.875m to 9.5m/s, lead stops after 0.2s (0.1m).
  kin = ComputeLonBrakeKinematics(10, 1, -5, true, 20,
      speed, margin, 1, 0.5, false, -1);
  ASSERT_TRUE(kin.valid);
  EXPECT_TRUE(kin.lead_stop_bound);
  EXPECT_NEAR(kin.s_brake_m, 20 - 3 - 4.875 + 0.1, 1e-9);
  EXPECT_NEAR(kin.s_stop_m, 20 + 0.1 - 3 - 4.875, 1e-9);
  EXPECT_NEAR(kin.a_req_mps2, 9.5 * 9.5 / (2 * kin.s_stop_m), 1e-9);
  // Both slow and braking hard: zero-delay branch keeps lead_stop_bound.
  kin = ComputeLonBrakeKinematics(1, 1, -5, true, 20,
      speed, margin, 1, 0.5, false, -10);
  ASSERT_TRUE(kin.valid);
  EXPECT_TRUE(kin.lead_stop_bound);
  EXPECT_NEAR(kin.a_req_mps2, 1.0 / (2.0 * (20.0 + 0.1 - 3.0)), 1e-9);
  // Remaining exhausted room keeps the 0.1m floor and never drops below the
  // zero-delay kinematic requirement (10^2 / (2 * 0.1) * 1.2 = 600).
  kin = ComputeLonBrakeKinematics(10, 0, 0, false, 1,
      speed, margin, 1.2, 0.5, false, -4);
  EXPECT_TRUE(kin.s_brake_at_min);
  EXPECT_NEAR(kin.a_req_mps2, 100.0 / (2.0 * 0.1) * 1.2, 1e-9);
}

TEST(BrakeDemandTest, SharedFormulaProjectsEgoAcceleration) {
  using namespace deepway::safety_guardian;
  EgoState ego;
  ego.valid = true;
  ego.speed_mps = 10;
  ego.acceleration_mps2 = -4;
  ego.lateral_acceleration_mps2 = 1;
  ego.loc_heading = 0.6;
  auto obstacle = Box(20, 0);
  obstacle.sl_coordinate.valid = true;
  obstacle.sl_coordinate.ego_path_heading = 0.3;
  obstacle.sl_coordinate.SL_s_dot = 0;
  const std::vector<double> speed = {0, 100}, margin = {3, 3};
  const auto shared = ComputeObstacleLonBrakeKinematics(
      ego, 10, obstacle, 20, speed, margin, 1.2, 0.5);
  const double projected_accel = -4 * std::cos(0.3) - std::sin(0.3);
  const auto direct = ComputeLonBrakeKinematics(10 * std::cos(0.3), 0, 0,
      false, 20, speed, margin, 1.2, 0.5, false, projected_accel);
  ASSERT_TRUE(shared.valid);
  EXPECT_NEAR(shared.a_req_mps2, direct.a_req_mps2, 1e-9);
}

TEST(BrakeDemandTest, Recorded443CurrentBrakingReducesRawRequestNotOutputCap) {
  using namespace deepway::safety_guardian;
  const std::vector<double> speed = {0, 10, 20, 40, 60, 80};
  const std::vector<double> margin = {3, 3, 3, 3, 4, 4.5};
  const auto old = ComputeLonBrakeKinematics(14.775595, -0.256392, 0,
      true, 24.268454, speed, margin, 1.2, 0.5);
  const auto current = ComputeLonBrakeKinematics(14.775595, -0.256392, 0,
      true, 24.268454, speed, margin, 1.2, 0.5, false, -4.226944);
  ASSERT_TRUE(current.valid);
  EXPECT_NEAR(old.a_req_mps2, 10.391811, 0.001);
  EXPECT_NEAR(current.a_req_mps2, 7.52210, 0.001);
  EXPECT_LT(current.a_req_mps2, old.a_req_mps2);
  EXPECT_GT(current.a_req_mps2, 5.5);
  std::cout << "frame443 raw request: " << old.a_req_mps2
            << " -> " << current.a_req_mps2 << " m/s^2\n";
}

TEST(BrakeDemandTest, EgoAccelerationKeepsLeadStopTransitionContinuous) {
  using namespace deepway::safety_guardian;
  const std::vector<double> speed = {0, 10, 20, 40, 60, 80};
  const std::vector<double> margin = {3, 3, 3, 3, 4, 4.5};
  for (double ego_accel : {-4.0, 0.0, 2.0}) {
    double previous = 0;
    double max_step = 0;
    bool saw_relative = false, saw_stop = false;
    for (double lead_decel = 0.31; lead_decel <= 7; lead_decel += 0.001) {
      const auto kin = ComputeLonBrakeKinematics(20, 17, -lead_decel, true,
          15, speed, margin, 1.2, 0.5, false, ego_accel);
      ASSERT_TRUE(kin.valid);
      if (lead_decel > 0.31)
        max_step = std::max(max_step, std::abs(kin.a_req_mps2 - previous));
      previous = kin.a_req_mps2;
      (kin.lead_stop_bound ? saw_stop : saw_relative) = true;
    }
    EXPECT_TRUE(saw_relative && saw_stop) << ego_accel;
    EXPECT_LT(max_step, 0.02) << ego_accel;
  }
}

TEST(BrakeDemandTest, ResponseBrakingCreditIsCappedNotOutput) {
  using namespace deepway::safety_guardian;
  const std::vector<double> speed = {0, 100}, margin = {3, 3};
  const auto demand = [&](double accel, double cap = 4.0) {
    return ComputeLonBrakeKinematics(10, 0, 0, false, 20,
        speed, margin, 1, 0.5, false, accel, cap);
  };
  EXPECT_DOUBLE_EQ(demand(-6).a_req_mps2, demand(-4).a_req_mps2);
  EXPECT_NEAR(demand(-2).s_brake_m, 12.25, 1e-9);
  EXPECT_NEAR(demand(-2).a_req_mps2, 81.0 / 24.5, 1e-9);
  EXPECT_GT(demand(-2).a_req_mps2, demand(-6).a_req_mps2);
  EXPECT_DOUBLE_EQ(demand(-6, 2).a_req_mps2, demand(-2).a_req_mps2);
  EXPECT_DOUBLE_EQ(demand(2, 2).a_req_mps2, demand(2).a_req_mps2);
  for (double positive : {0.1, 2.0, 5.0}) {
    EXPECT_DOUBLE_EQ(demand(positive).s_brake_m, demand(0).s_brake_m);
    EXPECT_DOUBLE_EQ(demand(positive).a_req_mps2, demand(0).a_req_mps2);
  }
  for (double invalid : {0.0, -1.0,
                         std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
    EXPECT_DOUBLE_EQ(demand(-6, invalid).a_req_mps2, demand(-4).a_req_mps2);
  }
  const auto near = ComputeLonBrakeKinematics(10, 0, 0, false, 1,
      speed, margin, 1, 0.5, false, -6);
  EXPECT_GT(near.a_req_mps2, 5.5);  // Credit cap does not cap requested braking.
}

TEST(BrakeDemandTest, ConfiguredCreditMatchesObstacleAndRiskDemand) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  config.lon_brake.response_decel_credit_cap_mps2 = 2;
  EgoState ego;
  ego.valid = true;
  ego.speed_mps = 10;
  ego.acceleration_mps2 = -6;
  auto obstacle = Box(20, 0);
  obstacle.heading = 0;
  obstacle.front_gap.evaluated = true;
  obstacle.front_gap.valid = true;
  obstacle.front_gap.gap_m = 20;
  const auto& lon = config.lon_brake;
  const auto kin = ComputeObstacleLonBrakeKinematics(ego, ego.speed_mps,
      obstacle, 20, lon.safety_dist_speed_kph, lon.safety_dist_m,
      lon.decel_gain, lon.response_time_sec, lon.response_decel_credit_cap_mps2);
  classified_alarm::TtcAndDecelProximityParams params;
  classified_alarm::ConfigureForwardGrade(config, &params);
  EXPECT_DOUBLE_EQ(params.response_decel_credit_cap_mps2, 2);
  double risk_req = 0;
  ASSERT_TRUE(classified_alarm::ComputeGradeReqDecel(obstacle, ego, 0, &risk_req,
      &lon.safety_dist_speed_kph, &lon.safety_dist_m, lon.decel_gain,
      lon.response_time_sec, params.response_decel_credit_cap_mps2));
  EXPECT_DOUBLE_EQ(risk_req, kin.a_req_mps2);
  const auto expected = ComputeLonBrakeKinematics(10, 0, 0, false, 20,
      lon.safety_dist_speed_kph, lon.safety_dist_m, lon.decel_gain,
      lon.response_time_sec, false, -2);
  EXPECT_DOUBLE_EQ(risk_req, expected.a_req_mps2);
}

namespace {

deepway::safety_guardian::Frame MakeClearActiveReleaseFrame(uint64_t seq,
                                                            double ts_sec) {
  using namespace deepway::safety_guardian;
  Frame frame;
  InputSnapshot input;
  input.prediction.received = true;
  input.prediction.last_receive_time_sec = ts_sec;
  input.planning.received = true;
  input.planning.last_receive_time_sec = ts_sec;
  frame.Init(seq, ts_sec, input);
  frame.mutable_input_health()->observation_ready = true;
  frame.mutable_world_model()->valid = true;
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 3.0;
  ego->state.acceleration_mps2 = -4.0;
  ego->state.loc_heading = 0.0;
  auto* pred = &ego->planning_ego_predicted_trajectory;
  pred->source = EgoPredictedTrajectorySource::PLANNING;
  pred->path_valid = true;
  pred->trajectory_valid = true;
  for (int i = 0; i <= 5; ++i) {
    EgoPredictedPathPoint pt;
    pt.x = 1.0 * i;
    pt.y = 0.0;
    pt.theta = 0.0;
    pt.s = 1.0 * i;
    pred->path_points.push_back(pt);
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.2 * i;
    sample.path_s = 1.0 * i;
    sample.x = 1.0 * i;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.v = std::max(0.0, 3.0 - 0.8 * i);
    sample.tractor_polygon = geometry::BuildVehicleBoxFromReference(
        {sample.x, sample.y}, 0.0, 6.5, 1.5, 1.3);
    pred->trajectory_samples.push_back(sample);
  }
  return frame;
}

deepway::safety_guardian::WorldModelObstacle MakeForwardReleaseObstacle(
    double x_m, double vx_mps) {
  using namespace deepway::safety_guardian;
  WorldModelObstacle obs;
  obs.id = 24184;
  obs.is_in_ego_lane = true;
  obs.x = x_m;
  obs.y = 0.0;
  obs.heading = 0.0;
  obs.vx = vx_mps;
  obs.vy = 0.0;
  obs.length = 4.0;
  obs.width = 1.9;
  obs.sl_coordinate.SL_s = x_m;
  return obs;
}

}  // namespace

TEST(LonBrakeReleaseTest, ForwardReqDecelHysteresisBlocksEarlyExit) {
  using namespace deepway::safety_guardian;
  SafetyInternal internal;
  SafetyGuardianConfig config;
  config.ego_geometry.ego_front_offset_m = 6.5;
  config.lateral_escape.planning_clear_confirm_frames = 2;
  config.lon_brake.safety_dist_speed_kph = {0.0, 100.0};
  config.lon_brake.safety_dist_m = {2.0, 2.0};
  config.lon_brake.release_max_req_decel_mps2 = 2.5;
  config.lon_brake.release_jerk_mps3 = 0.0;
  internal.set_config(config);
  internal.set_search_fsm_state(SearchFsmState::ACTIVE);
  internal.published_brake.valid = true;
  internal.published_brake.decel_mps2 = 4.0;
  internal.published_brake.time_sec = 9.9;

  // Close stationary obstacle (gap=2.5m, req_decel > 2.5): stays ACTIVE.
  for (uint64_t seq = 1; seq <= 4; ++seq) {
    Frame frame = MakeClearActiveReleaseFrame(seq, 10.0 + 0.1 * seq);
    frame.mutable_world_model()->prediction_obstacles.push_back(
        MakeForwardReleaseObstacle(11.0, 0.0));
    EXPECT_EQ(UpdateSearchFsm(frame, &internal), SearchFsmState::ACTIVE);
    EXPECT_EQ(internal.search_fsm_reason(),
              "keep avoidance: forward target req_decel above release threshold");
  }

  // Far/fast obstacle (gap=16.5m, req_decel < 2.5): completes confirm -> IDLE.
  Frame f5 = MakeClearActiveReleaseFrame(5, 10.5);
  f5.mutable_world_model()->prediction_obstacles.push_back(
      MakeForwardReleaseObstacle(25.0, 2.5));
  EXPECT_EQ(UpdateSearchFsm(f5, &internal), SearchFsmState::ACTIVE);
  Frame f6 = MakeClearActiveReleaseFrame(6, 10.6);
  f6.mutable_world_model()->prediction_obstacles.push_back(
      MakeForwardReleaseObstacle(25.0, 2.5));
  EXPECT_EQ(UpdateSearchFsm(f6, &internal), SearchFsmState::IDLE);
}

TEST(LonBrakeReleaseTest, ReleasesImmediatelyToIdleWhenClearOfForwardRisk) {
  using namespace deepway::safety_guardian;
  SafetyInternal internal;
  SafetyGuardianConfig config;
  config.lateral_escape.planning_clear_confirm_frames = 1;
  config.lon_brake.release_max_req_decel_mps2 = 2.5;
  config.lon_brake.release_jerk_mps3 = 5.0;
  internal.set_config(config);
  internal.set_search_fsm_state(SearchFsmState::ACTIVE);
  internal.published_brake.valid = true;
  internal.published_brake.decel_mps2 = 3.0;
  internal.published_brake.time_sec = 10.0;

  Frame f1 = MakeClearActiveReleaseFrame(1, 10.1);
  EXPECT_EQ(UpdateSearchFsm(f1, &internal), SearchFsmState::IDLE);
  EXPECT_EQ(internal.search_fsm_reason(),
            "planning path has no imminent collision");
}

TEST(StrongBrakeTest, ShortPlanningPathExtendsAlongTangentForRearCheck) {
  using namespace deepway::safety_guardian;
  auto config = TestConfig();
  Frame frame;
  InitFrame(&frame, config);
  // Shorten planning path below the 5.5 m/s^2 braking distance (~14 m at 10 m/s).
  std::vector<WorldModelTrajectoryPoint> short_plan;
  for (int i = 0; i <= 10; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = point.s = static_cast<double>(i);
    short_plan.push_back(point);
  }
  auto* ego = frame.mutable_ego_model();
  BuildEgoPredictedTrajectory(
      *ego, short_plan, EgoLongitudinalMotionEstimate{},
      config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, &ego->planning_ego_predicted_trajectory);
  ego->planning_ego_predicted_trajectory.source =
      EgoPredictedTrajectorySource::PLANNING;
  ego->ego_predicted_trajectory = ego->planning_ego_predicted_trajectory;

  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  const auto clear = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(clear.valid) << clear.reason;
  EXPECT_FALSE(clear.has_collision);

  frame.mutable_world_model()->processed_prediction_obstacles = {
      StrongRearTarget()};
  const auto hit = EvaluateStrongBrakingRearCollision(frame, config, 5.5);
  ASSERT_TRUE(hit.valid) << hit.reason;
  EXPECT_TRUE(hit.has_collision);
}
