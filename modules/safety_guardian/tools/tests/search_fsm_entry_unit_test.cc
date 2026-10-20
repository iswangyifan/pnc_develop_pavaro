/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <vector>

#include "common/config/safety_guardian_config_loader.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/ego/planning_path_collision.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/frame/frame.h"
#include "common/foundation/safety_internal.h"
#include "common/gflags/global_gflags.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/guardian/guardian_output.h"
#include "common/risk/lon_brake_decel.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"
#include "tasks/risk/planning/planner_road_departure_check.h"

using namespace deepway::safety_guardian;
namespace deepway {
namespace safety_guardian {
class TrajectorySearchTaskTestPeer {
 public:
  static double Update(TrajectorySearchTask* task, Frame& frame,
                       bool active = true) {
    task->UpdateSqueezeSeparationBrake(frame, active);
    return task->squeeze_brake_mps2_;
  }
};
}  // namespace safety_guardian
}  // namespace deepway

namespace {

Frame MakeFutureOverlapFrame(const SafetyGuardianConfig& config,
                             const InputSnapshot& input = InputSnapshot{},
                             uint64_t sequence = 562, double timestamp = 10.0) {
  Frame frame;
  frame.Init(sequence, timestamp, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 7.553168;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.max_brake_deceleration_mps2 = -5.0;
  auto& predicted = ego->ego_predicted_trajectory;
  predicted.path_valid = true;
  predicted.trajectory_valid = true;
  predicted.horizon_sec = 4.0;
  for (int i = 0; i <= 20; ++i) {
    EgoPredictedPathPoint path;
    path.x = path.s = i * 2.0;
    predicted.path_points.push_back(path);
    EgoPredictedTrajectorySample sample;
    sample.relative_time = i * 0.2;
    sample.x = sample.path_s = ego->state.speed_mps * sample.relative_time;
    sample.v = ego->state.speed_mps;
    sample.tractor_polygon = geometry::BuildVehicleBoxFromReference(
        {sample.x, 0.0}, 0.0,
        config.ego_geometry.ego_front_offset_m,
        config.ego_geometry.ego_rear_offset_m,
        config.ego_geometry.ego_half_width_m);
    predicted.trajectory_samples.push_back(sample);
  }
  frame.mutable_world_model()->valid = true;
  frame.mutable_world_model()->has_processed_prediction_obstacles = true;
  return frame;
}

WorldModelObstacle MakeCrossingObstacle() {
  WorldModelObstacle obstacle;
  obstacle.id = 33587;
  obstacle.x = 17.656778;
  obstacle.y = -9.249268;
  obstacle.heading = 0.788022;
  obstacle.length = 13.353464;
  obstacle.width = 2.778774;
  obstacle.vx = 3.228124;
  obstacle.vy = 2.858832;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.is_debug_obstacle = 1;
  obstacle.collision_prediction_cached = true;
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  for (int i = 0; i <= 10; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i * 0.5;
    point.x = obstacle.x + obstacle.vx * point.relative_time;
    point.y = obstacle.y + obstacle.vy * point.relative_time;
    point.theta = 0.724803;
    trajectory.points.push_back(point);
  }
  obstacle.collision_prediction_trajectories.push_back(trajectory);
  return obstacle;
}

template <typename Check>
void TestSharedPlanningCollisionResult(Check check) {
  SafetyGuardianConfig config;
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  check(!frame.safety_codriver_model().planning_path_collision.evaluated,
        "new frame has no planning collision result");
  const auto& missing = EvaluatePlanningPathCollision(frame, config);
  check(missing.evaluated && !missing.trajectory_available && !missing.IsClear(),
        "unavailable planning must not be reported clear");

  auto baseline = MakeFutureOverlapFrame(config);
  *frame.mutable_ego_model() = baseline.ego_model();
  frame.mutable_ego_model()->planning_ego_predicted_trajectory =
      baseline.ego_model().ego_predicted_trajectory;
  auto* world = frame.mutable_world_model();
  world->valid = true;
  world->has_processed_prediction_obstacles = true;
  WorldModelObstacle obstacle;
  obstacle.id = 12625;
  obstacle.x = 12.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.is_static = true;
  world->processed_prediction_obstacles.push_back(obstacle);
  frame.set_sequence_num(2);
  const auto& collision = EvaluatePlanningPathCollision(frame, config);
  check(collision.trajectory_available && collision.has_imminent_collision &&
            !collision.IsClear() &&
            &collision == &frame.safety_codriver_model().planning_path_collision,
        "planning collision is stored in the shared per-frame model");
  check(collision.targets.size() == 1 &&
            collision.targets.front().obstacle_id == 12625 &&
            std::isfinite(collision.targets.front().time_sec) &&
            collision.targets.front().contact_detail.valid,
        "same planning pass records target identity and contact");

  // Deliberately alter a query input to prove later consumers reuse the
  // snapshot rather than running geometry again within the same frame.
  world->processed_prediction_obstacles.clear();
  check(EvaluatePlanningPathCollision(frame, config).has_imminent_collision,
        "same-frame consumers reuse the original collision result");
  SafetyInternal internal;
  internal.Init();
  internal.set_config(config);
  internal.set_search_fsm_state(SearchFsmState::ACTIVE);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
            internal.planning_clear_exit_count() == 0,
        "FSM reads the shared collision result instead of reevaluating");

  frame.set_sequence_num(3);
  check(EvaluatePlanningPathCollision(frame, config).IsClear(),
        "new sequence reevaluates planning against current obstacles");
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
            internal.planning_clear_exit_count() == 1,
        "FSM consumes the new clear result for exit confirmation");
  UpdateSearchFsm(frame, &internal);
  check(internal.planning_clear_exit_count() == 1,
        "sharing the result does not count the same frame twice");

  frame.Init(3, 10.1, InputSnapshot{});
  check(!frame.safety_codriver_model().planning_path_collision.evaluated &&
            !EvaluatePlanningPathCollision(frame, config).IsClear(),
        "frame initialization clears cached results even if sequence repeats");
}

Frame MakeContinuedBrakeFrame(const SafetyGuardianConfig& config,
                              uint64_t sequence, double speed,
                              bool safe_plan = false, double target_y = 0.0,
                              double target_speed = 0.0, bool has_target = true,
                              uint32_t target_id = 12625) {
  auto frame = MakeFutureOverlapFrame(config, InputSnapshot{}, sequence,
                                      10.0 + sequence * 0.1);
  auto* ego = frame.mutable_ego_model();
  ego->planning_ego_predicted_trajectory = ego->ego_predicted_trajectory;
  ego->state.speed_mps = speed;
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = 0; i <= 80; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = point.s = i;
    path.push_back(point);
  }
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = speed;
  motion.acceleration_mps2 = -2.0;
  BuildEgoPredictedTrajectory(*ego, path, motion, config.ego_predicted_trajectory,
      config.ego_geometry, config.ego_geometry.trailer,
      &ego->ego_predicted_trajectory);
  if (safe_plan) {
    std::vector<WorldModelTrajectoryPoint> stopped;
    for (int i = 0; i <= 20; ++i) {
      WorldModelTrajectoryPoint point;
      point.relative_time = i * 0.2;
      point.x = point.s = 0.5 * point.relative_time;
      point.v = 0.5;
      stopped.push_back(point);
    }
    BuildEgoPredictedFromTimedTrajectory(*ego, stopped,
        config.ego_predicted_trajectory, config.ego_geometry,
        config.ego_geometry.trailer, &ego->planning_ego_predicted_trajectory);
  }
  if (has_target) {
    WorldModelObstacle obstacle;
    obstacle.id = target_id;
    obstacle.x = 24.0;
    obstacle.y = target_y;
    obstacle.vx = target_speed;
    obstacle.length = 4.0;
    obstacle.width = 2.0;
    obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
    obstacle.is_static = target_speed == 0.0;
    obstacle.sl_coordinate.valid = true;
    obstacle.sl_coordinate.SL_s = obstacle.x;
    obstacle.sl_coordinate.SL_l = target_y;
    obstacle.sl_coordinate.SL_s_dot = target_speed;
    obstacle.collision_prediction_cached = true;
    WorldModelObstacle::PredictionTrajectory trajectory;
    trajectory.probability = 1.0;
    for (int i = 0; i <= 25; ++i) {
      WorldModelObstacle::TrajectoryPoint point;
      point.relative_time = i * 0.2;
      point.x = obstacle.x + target_speed * point.relative_time;
      point.y = target_y;
      point.v = target_speed;
      trajectory.points.push_back(point);
    }
    obstacle.collision_prediction_trajectories.push_back(trajectory);
    frame.mutable_world_model()->processed_prediction_obstacles.push_back(obstacle);
  }
  return frame;
}

template <typename Check>
void TestContinuedForwardBrake(Check check) {
  SafetyGuardianConfig config;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  TrajectorySearchTask search(injector);
  TrajectoryTrackingTask tracking(injector);
  auto run = [&](Frame* frame, bool released = true) {
    GuardianOutput output;
    check(search.Execute(frame, &output) && tracking.Execute(frame, &output),
          "continued forward-brake pipeline executes");
    if (released) {
      RecordForwardBrakeForStopHold(*frame, output, injector->internal().get());
    }
    return output;
  };
  auto initial = MakeContinuedBrakeFrame(config, 1, 6.0);
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = RiskSeverity::CRITICAL;
  evidence.evidence_id = "released_front_12625";
  ObstacleCollisionDetails details;
  details.obstacle_id = 12625;
  details.target_id = "12625";
  evidence.details = details;
  initial.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  const auto first = run(&initial, false);
  check(first.decelerate_isvalid &&
            !injector->internal()->forward_stop_hold.armed,
        "unreleased command does not arm continuation");
  auto unarmed = MakeContinuedBrakeFrame(config, 2, 5.0);
  check(!run(&unarmed).decelerate_isvalid,
        "planning collision alone does not start a new braking episode");
  RecordForwardBrakeForStopHold(initial, first, injector->internal().get());

  auto continuing = MakeContinuedBrakeFrame(config, 3, 5.0);
  const auto continued = run(&continuing);
  const auto& target =
      continuing.world_model().processed_prediction_obstacles.front();
  const double gap = FrontHardBrakeGapM(target, config.ego_geometry.ego_front_offset_m);
  const auto kin = ComputeObstacleLonBrakeKinematics(
      continuing.ego_model().State(), 5.0, target, gap,
      config.lon_brake.safety_dist_speed_kph, config.lon_brake.safety_dist_m,
      config.lon_brake.decel_gain, config.lon_brake.response_time_sec);
  check(continued.decelerate_isvalid &&
            std::fabs(-continued.decelerate - std::max(1.0, kin.a_req_mps2)) < 1e-9 &&
            continued.decelerate > first.decelerate &&
            continued.controlling_evidence_id == evidence.evidence_id &&
            continuing.safety_codriver_model().risk_ledger.evidences().empty(),
        "lost risk evidence still recomputes the matched target from current motion");

  auto safe = MakeContinuedBrakeFrame(config, 4, 5.0, true);
  check(!run(&safe).decelerate_isvalid &&
            safe.safety_codriver_model().planning_path_collision.IsClear() &&
            injector->internal()->search_fsm_state() == SearchFsmState::ACTIVE,
        "safe planning releases braking while FSM still waits for exit confirmation");
  auto lateral = MakeContinuedBrakeFrame(config, 5, 5.0, false, 10.0);
  check(!run(&lateral).decelerate_isvalid,
        "target leaving planning path does not retain braking");
  auto reappeared = MakeContinuedBrakeFrame(config, 6, 5.0);
  check(run(&reappeared).decelerate_isvalid &&
            injector->internal()->planning_clear_exit_count() == 0,
        "current target collision reappearing during ACTIVE resumes computed braking");
  auto missing = MakeContinuedBrakeFrame(config, 7, 5.0, false, 0.0, 0.0, false);
  check(!run(&missing).decelerate_isvalid,
        "absent current target never reuses historical kinematics");
  auto replacement = MakeContinuedBrakeFrame(config, 8, 5.0, false, 0.0,
                                             0.0, true, 12626);
  check(!run(&replacement).decelerate_isvalid &&
            replacement.safety_codriver_model().planning_path_collision.has_imminent_collision,
        "different planning target cannot inherit a historical brake request");
  auto no_demand = MakeContinuedBrakeFrame(config, 9, 1.0, false, 0.0, 3.0);
  check(!run(&no_demand).decelerate_isvalid &&
            no_demand.safety_codriver_model().planning_path_collision.has_imminent_collision,
        "zero required deceleration does not become a minimum or maximum brake");
  for (uint64_t sequence = 10; sequence <= 12; ++sequence) {
    auto clear = MakeContinuedBrakeFrame(config, sequence, 5.0, true);
    check(!run(&clear).decelerate_isvalid,
          "clear confirmation frames never force longitudinal braking");
  }
  check(injector->internal()->search_fsm_state() == SearchFsmState::IDLE &&
            !injector->internal()->forward_stop_hold.armed,
        "three clear frames finish the episode and clear its retained target");
}

template <typename Check>
void TestPlanningCollisionTargetCollection(Check check) {
  SafetyGuardianConfig config;
  config.lateral_escape.planning_path_occ_enabled = true;
  auto frame = MakeContinuedBrakeFrame(config, 30, 5.0, false, 0.0, 3.0);
  auto* world = frame.mutable_world_model();
  WorldModelObstacle stationary;
  stationary.id = 12626;
  stationary.x = 18.0;
  stationary.length = 4.0;
  stationary.width = 2.0;
  stationary.is_static = true;
  world->processed_prediction_obstacles.push_back(stationary);
  stationary.id = 12627;
  stationary.x = -30.0;
  world->processed_prediction_obstacles.push_back(stationary);
  WorldModelOccPolygon occ;
  occ.points = {{14.0, -1.0}, {16.0, -1.0}, {16.0, 1.0}, {14.0, 1.0}};
  world->has_processed_occ_polygons = true;
  world->processed_occ_polygons.push_back(occ);
  const auto& result = EvaluatePlanningPathCollision(frame, config);
  check(result.has_imminent_collision && result.targets.size() == 3 &&
            result.targets[0].obstacle_id == 12625 &&
            result.targets[1].obstacle_id == 12626 &&
            result.targets[2].source == PathCollisionTargetSource::OCC &&
            result.targets[2].object_index == 0,
        "single planning pass collects dynamic/static/OCC hits with original rear filtering");
  check(result.has_imminent_collision ==
            PlanningPathHasImminentCollision(frame, config),
        "collecting targets preserves the original collision verdict");
  for (const auto& target : result.targets) {
    check(std::isfinite(target.time_sec) && std::isfinite(target.path_s) &&
              target.contact_detail.valid,
          "collision metadata comes from the original refined contact");
  }
  SafetyGuardianDebugFrame debug;
  debug.planning_path_collision = result;
  const auto json = DebugFrameToJson(debug);
  check(json.find("\"planning_path_collision\":{\"evaluated\":true") != std::string::npos &&
            json.find("\"obstacle_id\":12625") != std::string::npos &&
            json.find("\"source\":\"OCC\"") != std::string::npos,
        "debug JSON exports the shared verdict and hit targets");
}

void AddFutureFrontEvidence(Frame* frame, RiskSeverity severity) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = severity;
  evidence.evidence_id = "future_front_overlap_test";
  ObstacleCollisionDetails details;
  details.obstacle_id = 33587;
  details.target_id = "33587";
  details.direction = RiskDirection::FRONT;
  details.ttc_sec = 2.2;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void PrepareElkaFrame(Frame* frame, RiskSeverity severity,
                      double reference_end = 80.0) {
  auto* world = frame->mutable_world_model();
  world->has_lead_reference_line = true;
  for (double x = -10.0; x <= reference_end; x += 1.0) {
    world->lead_reference_line.points.push_back(WorldModelLanePoint{x, 0.0});
  }
  auto* free_l = &frame->mutable_safety_codriver_model()->action_workspace
                     .mutable_search_space()->lateral_free_l;
  free_l->valid = true;
  free_l->lat_search_space = {{-2.0, 2.0}};
  RiskEvidence evidence;
  evidence.evidence_id = "road_departure";
  evidence.type = RiskType::EGO_ROAD_DEPARTURE;
  evidence.severity = severity;
  EgoPlanningDetails details;
  details.side = "left";
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

bool HasElkaCandidate(const Frame& frame) {
  for (const auto& candidate : frame.safety_codriver_model()
                                   .lateral_escape_debug.candidates) {
    if (candidate.candidate_id.find("ELKA:") == 0) return true;
  }
  return false;
}

InputSnapshot MakeTightCurveInput() {
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;
  for (int i = 0; i <= 20; ++i) {
    PlanningTrajectoryPointSnapshot point;
    point.relative_time = i * 0.1;
    point.kappa = 0.02;
    input.planning_snapshot.trajectory_points.push_back(point);
  }
  return input;
}

template <typename Check>
void TestRoadDepartureTightCurveAdmission(Check check) {
  SafetyGuardianConfig config;
  for (auto severity : {RiskSeverity::NONE, RiskSeverity::WARNING,
                        RiskSeverity::IMMINENT, RiskSeverity::CRITICAL}) {
    SafetyInternal internal;
    internal.Init();
    internal.set_config(config);
    auto frame = MakeFutureOverlapFrame(config, MakeTightCurveInput());
    AddFutureFrontEvidence(&frame, RiskSeverity::IMMINENT);
    RiskEvidence departure;
    departure.type = RiskType::EGO_ROAD_DEPARTURE;
    departure.severity = severity;
    auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
    ledger->AddEvidence(departure);
    check(UpdateTightCurveBrakeOnly(frame, &internal),
          "tight curve is inhibited before ACTIVE entry");
    check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE,
          "confirmed risk enters ACTIVE on tight curve");
    const bool exempt = severity >= RiskSeverity::IMMINENT;
    check(UpdateTightCurveBrakeOnly(frame, &internal) == !exempt,
          "entry road departure severity controls same-frame curve exemption");
    ledger->Clear();
    departure.severity = exempt ? RiskSeverity::WARNING : RiskSeverity::IMMINENT;
    ledger->AddEvidence(departure);
    frame.set_sequence_num(frame.sequence_num() + 1);
    check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
              UpdateTightCurveBrakeOnly(frame, &internal) == !exempt,
          "entry exemption persists across downgrade and is not armed later");
    ledger->Clear();
    frame.set_sequence_num(frame.sequence_num() + 1);
    check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
              UpdateTightCurveBrakeOnly(frame, &internal) == !exempt,
          "missing evidence during ACTIVE does not change entry exemption");
    internal.set_search_fsm_state(SearchFsmState::IDLE);
    check(UpdateTightCurveBrakeOnly(frame, &internal),
          "IDLE restores the tight-curve gate even within the cached frame");
  }

  config.elka.enabled = true;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  deepway::control::StanleyControllerConf stanley_conf;
  std::string error;
  check(LoadStanleyControllerConf("", config.lateral_escape.stanley_controller_conf_file,
                                &stanley_conf, &error),
        "load Stanley controller for tight-curve ELKA tracking");
  injector->internal()->set_stanley_controller_conf(stanley_conf);
  auto frame = MakeFutureOverlapFrame(config, MakeTightCurveInput());
  PrepareElkaFrame(&frame, RiskSeverity::IMMINENT);
  TrajectorySearchTask search(injector);
  TrajectoryTrackingTask tracking(injector);
  GuardianOutput output;
  check(search.Execute(&frame, &output) && HasElkaCandidate(frame),
        "ELKA path is accepted on tight curve");
  check(tracking.Execute(&frame, &output) &&
            frame.safety_codriver_model().trajectory_tracking_control.evaluated &&
            frame.safety_codriver_model().trajectory_tracking_control.tracking_valid &&
            output.steering_isvalid,
        "tight-curve road-departure entry executes the accepted ELKA path");
}

template <typename Check>
void TestRoadDepartureUpgradeSwitchGatesElka(Check check) {
  for (bool upgrade_enabled : {false, true}) {
    for (const auto severity : {RiskSeverity::WARNING, RiskSeverity::IMMINENT}) {
      SafetyGuardianConfig config;
      config.planning_monitor.road_departure_upgrade_enabled = upgrade_enabled;
      config.elka.enabled = true;
      config.elka.exit_on_completion = false;
      // Even a lower configured gate cannot admit WARNING into ELKA.
      config.elka.min_severity = RiskSeverity::WARNING;
      auto injector = std::make_shared<DependencyInjector>();
      injector->internal()->Init();
      injector->internal()->set_config(config);
      TrajectorySearchTask search(injector);
      auto frame = MakeFutureOverlapFrame(config);
      PrepareElkaFrame(&frame, severity);
      GuardianOutput output;
      check(search.Execute(&frame, &output), "road departure ELKA gate executes");
      const bool expected = upgrade_enabled && severity == RiskSeverity::IMMINENT;
      check(HasElkaCandidate(frame) == expected,
            "ELKA requires road upgrade enabled and current imminent evidence");
      if (expected) {
        const auto selected = frame.safety_codriver_model().action_workspace.selected_trajectory();
        check(selected.valid && selected.check.collision_free &&
                  selected.reason.find("elka pursuit") == 0 &&
                  !selected.stitch.samples.empty(),
              "ELKA accepts a checked pursuit candidate");
        check(injector->internal()->search_fsm_state() == SearchFsmState::ACTIVE,
              "ELKA keeps the shared FSM and stop-hold state");
        CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
        std::vector<WorldModelTrajectoryPoint> loaded;
        check(LoadFollowedEscapePathInCurrentFrame(*injector->internal(), frame, &loaded) &&
                  loaded.size() == selected.points.size(),
              "stored pursuit geometry is not regenerated into a quintic");
        auto next = MakeFutureOverlapFrame(config);
        next.set_sequence_num(frame.sequence_num() + 1);
        PrepareElkaFrame(&next, RiskSeverity::IMMINENT);
        check(search.Execute(&next, &output), "consecutive ELKA frame executes");
        const auto& next_selected = next.safety_codriver_model()
                                        .action_workspace.selected_trajectory();
        check(next_selected.valid && !next_selected.stitch.samples.empty(),
              "consecutive ELKA retains pursuit stitching");
        auto warning_frame = MakeFutureOverlapFrame(config);
        warning_frame.set_sequence_num(next.sequence_num() + 1);
        PrepareElkaFrame(&warning_frame, RiskSeverity::WARNING);
        check(search.Execute(&warning_frame, &output) && HasElkaCandidate(warning_frame),
              "accepted ELKA keeps rolling during WARNING handback");
        check(warning_frame.safety_codriver_model().risk_ledger.evidences().size() == 1 &&
                  warning_frame.safety_codriver_model().action_workspace
                      .selected_trajectory().severity == RiskSeverity::WARNING,
              "continuation preserves current warning severity without adding evidence");
      }
    }
  }
}

template <typename Check>
void TestElkaFallbackAndTarget(Check check) {
  SafetyGuardianConfig config;
  config.elka.enabled = true;
  config.elka.exit_on_completion = false;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  for (bool short_reference : {false, true}) {
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    injector->internal()->set_config(config);
    TrajectorySearchTask search(injector);
    auto frame = MakeFutureOverlapFrame(config);
    PrepareElkaFrame(&frame, RiskSeverity::IMMINENT, short_reference ? 15.0 : 80.0);
    auto* free_l = &frame.mutable_safety_codriver_model()->action_workspace
                       .mutable_search_space()->lateral_free_l;
    free_l->lat_search_space = {{0.5, 1.5}};
    if (short_reference) {
      injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
      injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    } else {
      RiskEvidence collision;
      collision.type = RiskType::SIDE_MERGING;
      collision.severity = RiskSeverity::IMMINENT;
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(collision);
    }
    GuardianOutput output;
    check(search.Execute(&frame, &output), "ELKA target/fallback frame executes");
    const auto& selected = frame.safety_codriver_model().action_workspace.selected_trajectory();
    check(selected.valid, "ELKA or its normal-search fallback supplies a candidate");
    if (short_reference) {
      check(selected.reason.find("elka pursuit") == std::string::npos &&
                selected.reason.find("lat_search dodge") != std::string::npos &&
                frame.safety_codriver_model().lateral_escape_debug.candidates.size() > 1,
            "failed ELKA falls through BRAKE_ONLY into normal lateral search");
    } else {
      check(selected.reason.find("elka pursuit") == 0 &&
                std::fabs(selected.current_target_l_m - 0.5) < 1e-9,
            "ELKA uses nearest feasible lat_search target despite other collision evidence");
    }
  }
}

template <typename Check>
void TestElkaRequiresCollisionBaseline(Check check) {
  SafetyGuardianConfig config;
  config.elka.enabled = true;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  auto frame = MakeFutureOverlapFrame(config);
  PrepareElkaFrame(&frame, RiskSeverity::IMMINENT);
  frame.mutable_ego_model()->ego_predicted_trajectory = {};
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  check(search.Execute(&frame, &output) && !HasElkaCandidate(frame),
        "ELKA does not bypass search admission when collision baseline is missing");
  const auto& selected = frame.safety_codriver_model().action_workspace.selected_trajectory();
  check(selected.valid && selected.reason.find("ego time trajectory unavailable") !=
                            std::string::npos,
        "missing collision baseline uses existing brake fallback");
}

template <typename Check>
void TestElkaCollisionFallback(Check check) {
  SafetyGuardianConfig config;
  config.elka.enabled = true;
  config.elka.exit_on_completion = false;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  config.ego_geometry.ego_front_offset_m = 1.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.ego_half_width_m = 0.8;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  auto frame = MakeFutureOverlapFrame(config);
  PrepareElkaFrame(&frame, RiskSeverity::IMMINENT);
  auto* free_l = &frame.mutable_safety_codriver_model()->action_workspace
                     .mutable_search_space()->lateral_free_l;
  free_l->lat_search_space = {{-3.0, 3.0}};
  WorldModelObstacle obstacle;
  obstacle.id = 123;
  obstacle.x = 18.0;
  obstacle.length = 2.0;
  obstacle.width = 0.5;
  obstacle.is_static = true;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  frame.mutable_world_model()->processed_prediction_obstacles.push_back(obstacle);
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  check(search.Execute(&frame, &output), "ELKA collision fallback executes");
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  check(debug.candidates.size() > 1 &&
            debug.candidates.front().candidate_id.find("ELKA:") == 0 &&
            !debug.candidates.front().valid,
        "colliding ELKA is rejected before normal search candidates");
  const auto& selected = frame.safety_codriver_model().action_workspace.selected_trajectory();
  check(selected.valid && selected.reason.find("elka pursuit") == std::string::npos,
        "ELKA collision failure returns normal search or braking fallback");
}

Frame MakeRoadExitFrame(const SafetyGuardianConfig& config,
                       double boundary_y, bool occ = false,
                       uint64_t sequence = 562, double timestamp = 10.0) {
  auto frame = MakeFutureOverlapFrame(config, InputSnapshot{}, sequence, timestamp);
  auto* ego = frame.mutable_ego_model();
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = 0; i <= 80; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = point.s = i;
    path.push_back(point);
  }
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = ego->state.speed_mps;
  BuildEgoPredictedTrajectory(*ego, path, motion, config.ego_predicted_trajectory,
      config.ego_geometry, config.ego_geometry.trailer,
      &ego->planning_ego_predicted_trajectory);
  auto* world = frame.mutable_world_model();
  if (occ) {
    WorldModelOccPolygon rail;
    rail.type = kOccGuardrailType;
    rail.sub_type = kOccGuardrailSubType;
    rail.points = {{-50.0, boundary_y}, {100.0, boundary_y}};
    world->has_processed_occ_polygons = true;
    world->processed_occ_polygons.push_back(rail);
  } else {
    WorldModelLaneLine line;
    line.type = boundary_y > 0.0 ? "LEFT_ROAD_BOUNDARY" : "RIGHT_ROAD_BOUNDARY";
    line.points = {{-50.0, boundary_y}, {100.0, boundary_y}};
    world->has_lane_lines = true;
    world->lane_lines.push_back(line);
  }
  return frame;
}

template <typename Check>
void TestElkaRollingHorizonAndHandback(Check check, double target_side) {
  SafetyGuardianConfig config;
  config.elka.enabled = true;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  config.elka.exit_on_completion = false;
  config.elka.brake_enabled = false;
  config.elka.max_active_sec = 5.0;  // Legacy config must not impose a timeout.
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  // Unsafe primary planning prevents handback, not WARNING itself. Continue
  // past both the initial 3s path and the removed 5s timeout.
  for (int step = 0; step < 80; ++step) {
    auto frame = MakeRoadExitFrame(config, 3.0, false,
                                   700 + step, 10.0 + step * 0.1);
    frame.mutable_ego_model()->state.world_x = step * 0.75;
    PrepareElkaFrame(&frame, step == 0 ? RiskSeverity::IMMINENT
                                     : RiskSeverity::WARNING);
    for (auto& vertex : frame.mutable_ego_model()
             ->planning_ego_predicted_trajectory.trajectory_samples.back()
             .tractor_polygon) {
      vertex.y += 2.0;
    }
    auto& intervals = frame.mutable_safety_codriver_model()->action_workspace
                          .mutable_search_space()->lateral_free_l.lat_search_space;
    const double clearance = step == 0 ? 0.6 : step == 1 ? 0.2 :
                             step == 20 ? 0.8 : 0.0;
    double expected_target = target_side * clearance;
    intervals = target_side < 0.0
        ? std::vector<LateralLInterval>{{-2.0, -clearance}}
        : std::vector<LateralLInterval>{{clearance, 2.0}};
    if (step == 10) {
      intervals = {{-2.0, -1.0}, {0.3, 1.0}};
      expected_target = 0.3;
    }
    check(search.Execute(&frame, &output) && HasElkaCandidate(frame),
          "ELKA refreshes on every warning frame beyond its initial horizon");
    const auto& selected = frame.safety_codriver_model().action_workspace
                               .selected_trajectory();
    check(selected.valid && selected.points.size() > 2 &&
              std::fabs(selected.points.back().relative_time - 3.0) < 1e-9 &&
              selected.points.back().x > 15.0 &&
              std::fabs(selected.create_time_sec - frame.timestamp_sec()) < 1e-9,
          "continuation publishes a fresh complete 3s path ahead of ego");
    check(std::fabs(selected.current_target_l_m - expected_target) < 1e-9,
          "ELKA refreshes the nearest feasible target as space expands or contracts");
    check(selected.stitch.valid && !selected.stitch.samples.empty(),
          "changing ELKA targets preserves the sampled stitch for the next frame");
    check(selected.severity == (step == 0 ? RiskSeverity::IMMINENT
                                         : RiskSeverity::WARNING) &&
              frame.safety_codriver_model().risk_ledger.evidences().size() == 1,
          "continuation leaves evidence and severity unchanged");
    if (step > 0) {
      check(frame.safety_codriver_model().lateral_escape_debug.avoidance_reason
                    .find("planning path near road boundary") != std::string::npos,
            "rolling correction preserves the actual handback blocker in debug");
    }
    CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
  }
  for (int step = 0; step < 3; ++step) {
    auto frame = MakeRoadExitFrame(config, 3.0, false,
                                   800 + step, 18.0 + step * 0.1);
    PrepareElkaFrame(&frame, RiskSeverity::WARNING);
    if (step == 1) frame.mutable_safety_codriver_model()->risk_ledger.Clear();
    check(search.Execute(&frame, &output), "ELKA handback frame executes");
    if (step < 2) {
      const auto& selected = frame.safety_codriver_model().action_workspace
                                 .selected_trajectory();
      check(HasElkaCandidate(frame) && selected.valid &&
                selected.severity == (step == 0 ? RiskSeverity::WARNING
                                                : RiskSeverity::NONE),
            "safe planning confirms handback across forecast WARNING and empty evidence");
      CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
    } else {
      check(!HasElkaCandidate(frame) &&
                injector->internal()->search_fsm_state() == SearchFsmState::IDLE &&
                !injector->internal()->followed_escape_path().valid,
            "original clear-frame confirmation ends rolling ELKA");
    }
  }
  auto warning = MakeRoadExitFrame(config, 3.0, false, 900, 18.3);
  PrepareElkaFrame(&warning, RiskSeverity::WARNING);
  check(search.Execute(&warning, &output) && !HasElkaCandidate(warning),
        "WARNING cannot start a new episode after handback");
}

template <typename Check>
void TestRoadExitUsesExistingInflation(Check check) {
  for (bool occ : {false, true}) {
    for (double buffer : {0.0, 0.2, 0.35}) {
      for (int side : {1, -1}) {
        SafetyGuardianConfig config;
        config.ego_geometry.collision_buffer_m = buffer;
        config.lateral_escape.planning_ego_collision_buffer_m = 1.0;
        // Isolate planning clearance from the independent current-body alarm.
        config.planning_monitor.road_departure_occ_guardrail_margin_m = 0.0;
        const uint8_t sides = side > 0 ? 1u : 2u;
        for (double clearance : {0.39, 0.4, 0.41}) {
          const double edge = side * (config.ego_geometry.ego_half_width_m +
                                      buffer + clearance);
          const auto frame = MakeRoadExitFrame(config, edge, occ);
          std::string reason;
          check(PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
                    frame, config, 4.0, sides, &reason) == (clearance >= 0.4),
                "road/guardrail exit keeps unified body inflation and adds 0.4m once");
        }
      }
    }
  }
  SafetyGuardianConfig config;
  auto angled = MakeRoadExitFrame(config, 3.0);
  const double intercept = config.ego_geometry.ego_half_width_m +
      config.ego_geometry.collision_buffer_m + 0.43 +
      0.5 * (config.ego_geometry.ego_rear_offset_m +
             config.ego_geometry.collision_buffer_m);
  for (auto& point : angled.mutable_world_model()->lane_lines.front().points) {
    point.y = intercept + 0.5 * point.x;
  }
  std::string angled_reason;
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            angled, config, 4.0, 1u, &angled_reason),
        "angled boundary uses actual segment clearance instead of only y separation");
  auto frame = MakeRoadExitFrame(config, 2.0);
  config.lateral_escape.planning_road_boundary_clearance_m = 0.6;
  std::string reason;
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 4.0, 1u, &reason), "exit margin is configurable");
  config.lateral_escape.planning_road_boundary_clearance_m = 0.4;
  auto& planning = frame.mutable_ego_model()->planning_ego_predicted_trajectory;
  auto& future = planning.trajectory_samples.back();
  for (auto& vertex : future.tractor_polygon) vertex.y += 1.0;
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 4.0, 1u, &reason),
        "exit checks primary planning prediction even if active safety path is clear");
  check(PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 1.0, 1u, &reason),
        "boundary exit uses existing planning-clear time horizon");
  planning.trajectory_samples.front().tractor_polygon.clear();
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 4.0, 1u, &reason), "missing current body cannot confirm exit");
}

template <typename Check>
void TestRoadExitTrailerAndCoverage(Check check) {
  SafetyGuardianConfig config;
  auto frame = MakeRoadExitFrame(config, 3.0);
  frame.mutable_ego_model()->state.lateral_speed_mps = 0.5;
  auto* world = frame.mutable_world_model();
  WorldModelLaneLine right;
  right.type = "RIGHT_ROAD_BOUNDARY";
  right.points = {{-50.0, -2.0}, {100.0, -2.0}};
  world->lane_lines.push_back(right);
  auto& samples = frame.mutable_ego_model()->planning_ego_predicted_trajectory
                      .trajectory_samples;
  for (auto& sample : samples) {
    sample.trailer_valid = true;
    sample.trailer_polygon = geometry::BuildVehicleBoxFromReference(
        {sample.x - 9.0, -0.4}, 0.0, 9.0, 3.0, 1.5);
  }
  std::string reason;
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 4.0, 1u, &reason),
        "exit checks trailer on both sides regardless of lateral movement direction");
  world->lane_lines.clear();
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 4.0, 1u, &reason) && reason.find("coverage") != std::string::npos,
        "missing departing-side boundaries cannot confirm exit");
  auto short_frame = MakeRoadExitFrame(config, 3.0);
  short_frame.mutable_world_model()->lane_lines.front().points.back().x = 10.0;
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            short_frame, config, 4.0, 1u, &reason),
        "exit does not extrapolate short road boundaries over the planning horizon");
}

template <typename Check>
void TestRoadExitVirtualCoverageAndCurrentBody(Check check) {
  SafetyGuardianConfig config;
  std::string reason;
  for (int side : {1, -1}) {
    auto frame = MakeRoadExitFrame(config, side * 1.3);
    auto& edge = frame.mutable_world_model()->lane_lines.front();
    for (auto& point : edge.points) {
      point.has_boundary_type = true;
      point.boundary_type = 4;  // Explicit VIRTUAL, not an unobserved edge.
    }
    const uint8_t required_side = side > 0 ? 1u : 2u;
    check(PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
              frame, config, 4.0, required_side, &reason),
          "observed virtual edge covers recovery side without acting as a wall");
    check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
              frame, config, 4.0, side > 0 ? 2u : 1u, &reason),
          "opposite virtual edge cannot cover the departing side");
    for (auto& point : edge.points) point.boundary_type = 0;
    check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
              frame, config, 4.0, required_side, &reason),
          "NONE boundary type does not prove observed virtual coverage");
    for (auto& point : edge.points) point.boundary_type = 4;
    edge.points.back().x = 10.0;
    check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
              frame, config, 4.0, required_side, &reason),
          "virtual coverage also cannot be extrapolated beyond its observed extent");
    edge.points.back().x = 100.0;
    WorldModelLaneLine hard_edge;
    hard_edge.type = edge.type;
    hard_edge.points = {{-50.0, side * 1.8}, {100.0, side * 1.8}};
    frame.mutable_world_model()->lane_lines.push_back(hard_edge);
    check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
              frame, config, 4.0, required_side, &reason),
          "virtual coverage never bypasses an unsafe observed physical edge");
  }
  auto frame = MakeRoadExitFrame(config, 3.0);
  auto* world = frame.mutable_world_model();
  world->has_ego_region_map = true;
  world->ego_region_map.valid = true;
  world->ego_region_map.tractor_polygon = geometry::BuildVehicleBoxFromReference(
      {0.0, 1.6}, 0.0, config.ego_geometry.ego_front_offset_m,
      config.ego_geometry.ego_rear_offset_m, config.ego_geometry.ego_half_width_m);
  check(!PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 4.0, 1u, &reason) &&
            reason.find("current body") != std::string::npos,
        "actual body near the curb blocks handback even if planning starts clear");
}

template <typename Check>
void TestTimedPlanningZeroPose(Check check) {
  SafetyGuardianConfig config;
  auto frame = MakeRoadExitFrame(config, 3.0);
  auto* ego = frame.mutable_ego_model();
  std::vector<WorldModelTrajectoryPoint> raw;
  for (int i = 0; i <= 201; ++i) {
    WorldModelTrajectoryPoint point;
    point.relative_time = -0.018 + 0.02 * i;
    point.x = point.s = 5.0 * point.relative_time;
    point.v = 5.0;
    raw.push_back(point);
  }
  auto geometry = config.ego_geometry;
  geometry.collision_buffer_m = config.lateral_escape.planning_ego_collision_buffer_m;
  auto build = [&]() {
    BuildEgoPredictedFromTimedTrajectory(*ego, raw,
        config.ego_predicted_trajectory, geometry, geometry.trailer,
        &ego->planning_ego_predicted_trajectory);
  };
  build();
  const auto& samples = ego->planning_ego_predicted_trajectory.trajectory_samples;
  check(samples.size() > 2 && samples.front().relative_time == 0.0 &&
            std::fabs(samples.front().x) < 1e-9 &&
            std::fabs(samples[1].relative_time - 0.002) < 1e-9,
        "timed planning interpolates zero without retiming future samples");
  check(std::fabs(samples.front().tractor_polygon.front().x -
            geometry.ego_front_offset_m - geometry.collision_buffer_m) < 1e-9 &&
            raw.front().relative_time == -0.018,
        "zero pose uses existing inflated geometry and leaves raw planning unchanged");
  std::string reason;
  check(PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
            frame, config, 4.0, 1u, &reason),
        "fractional planning timestamps can confirm road-boundary clearance");
  SafetyInternal internal;
  internal.Init();
  internal.set_config(config);
  internal.set_search_fsm_state(SearchFsmState::ACTIVE);
  internal.road_departure_recovery_sides = 1u;
  for (uint64_t sequence = 1; sequence <= 3; ++sequence) {
    frame.set_sequence_num(sequence);
    check(UpdateSearchFsm(frame, &internal) ==
              (sequence == 3 ? SearchFsmState::IDLE : SearchFsmState::ACTIVE),
          "fractional planning timestamps release only after three clear frames");
  }
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.trailer_jointed = true;
  ego->has_trailer_articulation = true;
  ego->trailer_articulation_rad = 0.1;
  build();
  check(samples.front().trailer_valid && samples.front().trailer_polygon.size() == 4,
        "interpolated current pose includes the existing articulated trailer geometry");
  ego->has_chassis = false;
  raw.front().theta = std::acos(-1.0) - 0.01;
  raw[1].theta = -std::acos(-1.0) + 0.01;
  build();
  check(std::fabs(std::fabs(samples.front().theta) - std::acos(-1.0)) < 0.011,
        "zero-pose heading interpolation follows shortest angle across pi");
  raw.erase(raw.begin());
  build();
  check(samples.front().relative_time > 0.0 &&
            !PlannerRoadDepartureCheck::IsPlanningTrajectoryBoundaryClear(
                frame, config, 4.0, 1u, &reason),
        "missing bracketing pose is not silently retimed or accepted");
}

template <typename Check>
void TestRoadHandbackDoesNotCreateBrake(Check check) {
  SafetyGuardianConfig config;
  config.elka.enabled = true;
  config.elka.exit_on_completion = false;
  config.elka.brake_enabled = false;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  for (auto severity : {RiskSeverity::WARNING, RiskSeverity::NONE}) {
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    injector->internal()->set_config(config);
    injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
    injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    injector->internal()->road_departure_recovery_sides = 1u;
    auto frame = MakeRoadExitFrame(config, 3.0);
    PrepareElkaFrame(&frame, severity);
    TrajectorySearchTask search(injector);
    TrajectoryTrackingTask tracking(injector);
    GuardianOutput output;
    check(search.Execute(&frame, &output) && tracking.Execute(&frame, &output) &&
              !output.decelerate_isvalid &&
              !frame.safety_codriver_model().action_workspace.selected_trajectory().valid,
          "road-only WARNING or empty ledger cannot turn stale BRAKE_ONLY into braking");
    check(injector->internal()->search_fsm_reason().find("confirm") !=
              std::string::npos,
          "waiting response preserves the actual handback blocker");
  }
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  TrajectorySearchTask search(injector);
  auto entry = MakeRoadExitFrame(config, 3.0);
  PrepareElkaFrame(&entry, RiskSeverity::IMMINENT);
  GuardianOutput output;
  check(search.Execute(&entry, &output), "road handback entry plans ELKA");
  CaptureFollowedEscapePath(injector->internal().get(), entry,
      entry.safety_codriver_model().action_workspace.selected_trajectory());
  injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
  auto next = MakeRoadExitFrame(config, 3.0);
  next.set_sequence_num(entry.sequence_num() + 1);
  PrepareElkaFrame(&next, RiskSeverity::WARNING);
  check(search.Execute(&next, &output), "road WARNING follows stored ELKA path");
  const auto& selected = next.safety_codriver_model().action_workspace.selected_trajectory();
  check(selected.valid && selected.deceleration_mps2 == 0.0 &&
            IsLateralEscapeType(selected.type) &&
            injector->internal()->search_fsm_mode() == SearchFsmMode::SEARCH &&
            HasElkaCandidate(next),
        "road handback refreshes lateral geometry without creating a brake");
  next.set_sequence_num(next.sequence_num() + 1);
  next.mutable_safety_codriver_model()->risk_ledger.Clear();
  next.mutable_safety_codriver_model()->action_workspace.mutable_search_space()
      ->lateral_free_l.lat_search_space.clear();
  WorldModelObstacle blocker;
  blocker.id = 123;
  blocker.x = 10.0;
  blocker.length = 4.0;
  blocker.width = 2.0;
  blocker.is_static = true;
  next.mutable_world_model()->processed_prediction_obstacles.push_back(blocker);
  check(search.Execute(&next, &output), "unsafe followed path fallback executes");
  const auto& failed = next.safety_codriver_model().action_workspace.selected_trajectory();
  check(failed.valid && failed.type == ResponseTrajectoryType::BRAKE &&
            failed.deceleration_mps2 == 5.0 &&
            failed.reason.find("unsafe followed path") != std::string::npos,
        "an actually unsafe followed path still has an explicit braking failsafe");
}

template <typename Check>
void TestMixedRoadAndObstacleBraking(Check check) {
  SafetyGuardianConfig config;
  config.elka.enabled = false;
  auto evaluate = [&](bool road, bool lateral, bool invalid_front = false) {
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    injector->internal()->set_config(config);
    injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
    injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    auto frame = MakeFutureOverlapFrame(config);
    if (road) PrepareElkaFrame(&frame, RiskSeverity::CRITICAL);
    // No lateral space: exercise the brake fallback, not successful ELKA.
    frame.mutable_safety_codriver_model()->action_workspace.mutable_search_space()
        ->lateral_free_l.valid = false;
    RiskEvidence risk;
    risk.type = lateral ? RiskType::SIDE_SQUEEZE : RiskType::FRONT_VEHICLE;
    risk.severity = RiskSeverity::IMMINENT;
    risk.evidence_id = "actual_obstacle_brake";
    if (lateral) {
      ObstacleNearDetails details;
      details.obstacle_id = 123;
      details.hit_left = true;
      risk.details = details;
    } else {
      ObstacleCollisionDetails details;
      details.obstacle_id = 123;
      risk.details = details;
    }
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(risk);
    if (!invalid_front) {
      WorldModelObstacle obstacle;
      obstacle.id = 123;
      obstacle.x = lateral ? 0.0 : 35.0;
      obstacle.y = lateral ? 4.0 : 0.0;
      obstacle.length = 4.0;
      obstacle.width = 2.0;
      obstacle.vx = 2.0;
      obstacle.sl_coordinate.valid = true;
      obstacle.sl_coordinate.SL_s = obstacle.x;
      obstacle.sl_coordinate.SL_s_dot = obstacle.vx;
      frame.mutable_world_model()->processed_prediction_obstacles.push_back(obstacle);
    }
    TrajectorySearchTask search(injector);
    GuardianOutput output;
    check(search.Execute(&frame, &output), "mixed road and obstacle brake executes");
    return frame.safety_codriver_model().action_workspace.selected_trajectory();
  };
  const auto side = evaluate(true, true);
  check(side.valid && std::fabs(side.deceleration_mps2 - 3.0) < 1e-9 &&
            side.source == RiskType::SIDE_SQUEEZE,
        "critical road departure cannot replace lateral fallback 3 with maximum brake");
  const auto front = evaluate(false, false);
  const auto mixed = evaluate(true, false);
  check(front.valid && front.deceleration_mps2 < 5.0 &&
            std::fabs(mixed.deceleration_mps2 - front.deceleration_mps2) < 1e-9 &&
            mixed.source == RiskType::FRONT_VEHICLE,
        "road evidence does not mask the actual front-obstacle braking calculation");
  check(evaluate(true, false, true).deceleration_mps2 == 5.0,
        "confirmed front request with unavailable gap still uses maximum-brake failsafe");
}

template <typename Check>
void TestSeparationBrakeSurvivesEvidenceLoss(Check check) {
  SafetyGuardianConfig config;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  TrajectorySearchTask search(injector);
  TrajectoryTrackingTask tracking(injector);
  auto sample = [&](uint64_t sequence, double x, bool evidence,
                    bool missing = false, bool front = false,
                    bool planning_blocked = false,
                    bool planning_available = true) {
    auto base = MakeRoadExitFrame(config, 3.0);
    Frame frame;
    frame.Init(sequence, 10.0 + sequence * 0.1, InputSnapshot{});
    *frame.mutable_ego_model() = base.ego_model();
    *frame.mutable_world_model() = base.world_model();
    if (!planning_available) {
      frame.mutable_ego_model()->planning_ego_predicted_trajectory = {};
    }
    if (!missing) {
      WorldModelObstacle target;
      target.id = 7711;
      target.x = x;
      target.y = 4.0;
      target.length = 4.0;
      target.width = 2.0;
      frame.mutable_world_model()->processed_prediction_obstacles.push_back(target);
    }
    if (planning_blocked) {
      WorldModelObstacle blocker;
      blocker.id = 9922;
      blocker.x = 12.0;
      blocker.length = 4.0;
      blocker.width = 2.0;
      blocker.is_static = true;
      frame.mutable_world_model()->processed_prediction_obstacles.push_back(blocker);
    }
    if (evidence) {
      RiskEvidence risk;
      risk.type = RiskType::SIDE_SQUEEZE;
      risk.severity = RiskSeverity::IMMINENT;
      risk.evidence_id = "original_squeeze";
      ObstacleNearDetails details;
      details.obstacle_id = 7711;
      details.hit_left = true;
      risk.details = details;
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(risk);
    }
    if (front) {
      RiskEvidence risk;
      risk.type = RiskType::FRONT_VEHICLE;
      risk.severity = RiskSeverity::CRITICAL;
      risk.evidence_id = "fresh_front";
      ObstacleCollisionDetails details;
      details.obstacle_id = 9911;
      risk.details = details;  // Confirmed request with unavailable gap: failsafe.
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(risk);
    }
    GuardianOutput output;
    check(search.Execute(&frame, &output) && tracking.Execute(&frame, &output),
          "separation-brake search and output execute");
    return output;
  };
  check(sample(1, 7.0, true).decelerate == -3.0,
        "side-front squeeze starts separation brake");
  for (uint64_t seq = 2; seq <= 10; ++seq) {
    const auto output = sample(seq, seq == 7 ? 0.0 : 7.0,
                               false, seq == 4, seq == 5);
    check(output.decelerate_isvalid &&
              output.decelerate == (seq == 5 ? -5.0 : -3.0) &&
              output.controlling_evidence_id ==
                  (seq == 5 ? "fresh_front" : "original_squeeze") &&
              injector->internal()->search_fsm_state() == SearchFsmState::ACTIVE &&
              injector->internal()->planning_clear_exit_count() == 0,
          "minimum one-second hold survives evidence loss, dropout and target movement");
  }
  check(sample(11, 10.0, false, false, false, true).decelerate == -3.0,
        "after one second collision with another target retains braking");
  check(sample(12, 10.0, false, false, false, false, false).decelerate == -3.0,
        "unavailable planning after one second cannot release braking");
  check(!sample(13, 10.0, false).decelerate_isvalid &&
            injector->internal()->search_fsm_state() == SearchFsmState::ACTIVE &&
            injector->internal()->planning_clear_exit_count() == 1,
        "safe planning immediately removes braking and starts normal exit confirmation");
  check(sample(14, 10.0, false, false, false, true).decelerate == -3.0,
        "planning collision during exit confirmation restores three-mps2 braking");
  for (uint64_t seq = 15; seq <= 17; ++seq) {
    check(!sample(seq, 10.0, false, seq == 16).decelerate_isvalid,
          "safe planning removes all retained braking without a ramp or gap requirement");
    check(injector->internal()->search_fsm_state() ==
              (seq == 17 ? SearchFsmState::IDLE : SearchFsmState::ACTIVE),
          "handback still requires the original three planning-clear frames");
  }
  check(injector->internal()->search_fsm_state() == SearchFsmState::IDLE,
        "normal planning-clear confirmation exits after timed brake release");
  check(sample(18, 7.0, true).decelerate == -3.0 &&
            sample(19, 10.0, false).decelerate == -3.0,
        "immediate reentry after handback starts a fresh minimum hold");
}

template <typename Check>
void TestElkaRoadExitConfirmation(Check check) {
  SafetyGuardianConfig config;
  config.elka.enabled = true;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  SafetyInternal internal;
  internal.Init();
  internal.set_config(config);
  auto frame = MakeRoadExitFrame(config, 3.0);
  auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
  RiskEvidence departure;
  departure.type = RiskType::EGO_ROAD_DEPARTURE;
  departure.severity = RiskSeverity::IMMINENT;
  EgoPlanningDetails details;
  details.side = "left";
  departure.details = details;
  ledger->AddEvidence(departure);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
            internal.road_departure_recovery_sides == 1u &&
            internal.road_departure_on_active_entry,
        "ELKA entry latches departing side for later handback");
  departure.severity = RiskSeverity::WARNING;
  ledger->Clear();
  ledger->AddEvidence(departure);
  auto& future_polygon = frame.mutable_ego_model()
      ->planning_ego_predicted_trajectory.trajectory_samples.back().tractor_polygon;
  for (auto& vertex : future_polygon) vertex.y += 2.0;
  for (int i = 0; i < 4; ++i) {
    frame.set_sequence_num(frame.sequence_num() + 1);
    check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
              internal.planning_clear_exit_count() == 0,
          "unsafe primary planning prevents handback after risk drops to WARNING");
  }
  for (auto& vertex : future_polygon) vertex.y -= 2.0;
  for (int i = 0; i < 2; ++i) {
    frame.set_sequence_num(frame.sequence_num() + 1);
    check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
              internal.planning_clear_exit_count() == static_cast<unsigned>(i + 1),
          "boundary-safe planning accumulates confirmation despite forecast WARNING");
    UpdateSearchFsm(frame, &internal);
    check(internal.planning_clear_exit_count() == static_cast<unsigned>(i + 1),
          "same-frame boundary checks cannot count exit twice");
  }
  frame.mutable_world_model()->lane_lines.front().points[0].y = 1.8;
  frame.mutable_world_model()->lane_lines.front().points[1].y = 1.8;
  frame.set_sequence_num(frame.sequence_num() + 1);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
            internal.planning_clear_exit_count() == 0,
        "insufficient boundary margin resets accumulated exit frames");
  frame.mutable_world_model()->lane_lines.clear();
  frame.set_sequence_num(frame.sequence_num() + 1);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE &&
            internal.planning_clear_exit_count() == 0,
        "boundary dropout retains recovery without accumulating clear frames");
  WorldModelLaneLine line;
  line.type = "LEFT_ROAD_BOUNDARY";
  line.points = {{-50.0, 3.0}, {100.0, 3.0}};
  frame.mutable_world_model()->lane_lines.push_back(line);
  for (int i = 0; i < 3; ++i) {
    frame.set_sequence_num(frame.sequence_num() + 1);
    check(UpdateSearchFsm(frame, &internal) ==
              (i == 2 ? SearchFsmState::IDLE : SearchFsmState::ACTIVE),
          "three safe planning frames release ELKA even while forecast WARNING remains");
  }
  check(internal.road_departure_recovery_sides == 0 &&
            !internal.road_departure_on_active_entry,
        "completed handback clears road recovery and curve exemption");
  internal.road_departure_recovery_sides = 3;
  internal.road_departure_on_active_entry = true;
  internal.reset_search_fsm();
  check(internal.road_departure_recovery_sides == 0 &&
            !internal.road_departure_on_active_entry,
        "explicit reset clears road recovery state");
}

template <typename Check>
void TestFutureFrontOverlap(Check check) {
  SafetyGuardianConfig config;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.lateral_escape.front_critical_overlap_brake_m = 0.1;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 4.0;
  config.prediction_obstacle_collision.yaw_rate_collision_horizon_sec = 0.0;
  auto make_injector = [](const SafetyGuardianConfig& config) {
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    injector->internal()->set_config(config);
    return injector;
  };
  auto injector = make_injector(config);
  auto frame = MakeFutureOverlapFrame(config);
  frame.mutable_world_model()->processed_prediction_obstacles.push_back(
      MakeCrossingObstacle());
  GuardianOutput output;
  PredictionObstacleCollisionTask collision_task(injector);
  check(collision_task.Execute(&frame, &output), "crossing collision executes");
  const auto& collision = frame.world_model()
                              .processed_prediction_obstacles.front()
                              .collision_info;
  check(collision.has_collision && collision.ttc_sec > 0.0 &&
            collision.future_overlap_valid &&
            std::fabs(collision.future_lateral_overlap_m - 2.55) < 1e-6,
        "future crossing overlap uses selected future poses and raw body width");
  check(collision.ego_trajectory_source ==
            EgoCollisionTrajectorySource::PREDICTED,
        "future overlap follows selected collision trajectory source");
  AddFutureFrontEvidence(&frame, RiskSeverity::CRITICAL);
  TrajectorySearchTask search(injector);
  check(search.Execute(&frame, &output),
        "crossing future overlap search executes");
  check(frame.safety_codriver_model().action_workspace.selected_trajectory()
                .reason.find("future front overlap") != std::string::npos &&
            injector->internal()->search_fsm_mode() == SearchFsmMode::BRAKE_ONLY &&
            frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
        "crossing future overlap enters brake-only before lateral search");
  TrajectoryTrackingTask tracking(injector);
  check(tracking.Execute(&frame, &output) && output.decelerate_isvalid &&
            output.decelerate < 0.0 && !output.steering_isvalid,
        "future overlap braking does not request steering");

  // Verify the coordinates returned by collision detection match the refined
  // TTC, rather than the original 0.2s occupancy sample.
  const auto future = EvaluatePredictionObstacleFutureCollision(
      MakeCrossingObstacle(), frame.ego_model().PredictedTrajectory(),
      config.ego_geometry, config.prediction_obstacle_collision,
      config.ego_geometry.trailer, false, nullptr);
  check(future.contact_detail.valid &&
            std::fabs(future.ego_x - future.contact_detail.ego_reference.x) <
                1e-9 &&
            std::fabs(future.ego_heading - future.contact_detail.ego_heading) <
                1e-9 &&
            std::fabs(future.obstacle_y -
                      (-9.249268 + 2.858832 * future.time_sec)) < 1e-9,
        "future collision poses remain synchronized after contact refinement");

  // A rotated future ego pose and selected obstacle heading produce exactly
  // 0.5m raw overlap. Current pose and buffered dimensions give other values.
  auto rotated_frame = MakeFutureOverlapFrame(config);
  auto& rotated_samples = rotated_frame.mutable_ego_model()
                              ->ego_predicted_trajectory.trajectory_samples;
  rotated_samples.resize(1);
  auto& rotated_sample = rotated_samples.front();
  rotated_sample.relative_time = 1.0;
  rotated_sample.x = 10.0;
  rotated_sample.y = 5.0;
  rotated_sample.theta = std::acos(-1.0) * 0.5;
  rotated_sample.tractor_polygon = geometry::BuildVehicleBoxFromReference(
      {10.0, 5.0}, rotated_sample.theta,
      config.ego_geometry.ego_front_offset_m,
      config.ego_geometry.ego_rear_offset_m, 1.275);
  auto rotated_obstacle = MakeCrossingObstacle();
  rotated_obstacle.length = 4.0;
  rotated_obstacle.width = 2.0;
  auto& rotated_prediction =
      rotated_obstacle.collision_prediction_trajectories.front().points;
  rotated_prediction.resize(2);
  rotated_prediction.back().relative_time = 1.0;
  rotated_prediction.back().x = 11.775;
  rotated_prediction.back().y = 11.0;
  rotated_prediction.back().theta = rotated_sample.theta;
  rotated_frame.mutable_world_model()->processed_prediction_obstacles.push_back(
      rotated_obstacle);
  check(collision_task.Execute(&rotated_frame, &output),
        "rotated future collision executes");
  const auto& rotated_info = rotated_frame.world_model()
                                 .processed_prediction_obstacles.front()
                                 .collision_info;
  check(rotated_info.future_overlap_valid &&
            std::fabs(rotated_info.future_lateral_overlap_m - 0.5) < 1e-9,
        "future overlap uses translated rotated poses without buffer inflation");

  struct Case {
    double overlap;
    double threshold;
    bool valid;
    CollisionContactRegion region;
    const char* body;
    RiskSeverity severity;
    bool brake;
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Case cases[] = {
      {0.5, 0.5, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::IMMINENT, true},
      {0.49, 0.5, true, CollisionContactRegion::FRONT_RIGHT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {0.51, 0.5, true, CollisionContactRegion::FRONT_LEFT, "TRACTOR",
       RiskSeverity::CRITICAL, true},
      {2.55, -1.0, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, false, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {nan, 0.5, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::RIGHT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::REAR, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::FRONT, "TRAILER",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::WARNING, false},
  };
  for (const auto& sample : cases) {
    for (bool holding : {false, true}) {
      auto case_config = config;
      case_config.lateral_escape.future_front_overlap_brake_m = sample.threshold;
      auto case_injector = make_injector(case_config);
      auto case_frame = MakeFutureOverlapFrame(case_config);
      auto obstacle = MakeCrossingObstacle();
      auto& info = obstacle.collision_info;
      info.has_collision = true;
      info.ttc_sec = 2.2;
      info.contact_region = sample.region;
      info.contact_body = sample.body;
      info.future_overlap_valid = sample.valid;
      info.future_lateral_overlap_m = sample.overlap;
      case_frame.mutable_world_model()->processed_prediction_obstacles.push_back(
          obstacle);
      AddFutureFrontEvidence(&case_frame, sample.severity);
      if (holding) {
        FollowedEscapePath followed;
        followed.valid = true;
        case_injector->internal()->set_followed_escape_path(followed);
        case_injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
        case_injector->internal()->set_search_fsm_mode(SearchFsmMode::HOLD);
      }
      TrajectorySearchTask case_search(case_injector);
      check(case_search.Execute(&case_frame, &output),
            "future overlap boundary case executes");
      const auto& selected = case_frame.safety_codriver_model().action_workspace
                                 .selected_trajectory();
      check((selected.reason.find("future front overlap") != std::string::npos) ==
                sample.brake,
            "future overlap threshold, contact, validity and severity gate independently");
      if (sample.brake) {
        check(selected.type == ResponseTrajectoryType::BRAKE &&
                  !case_injector->internal()->followed_escape_path().valid &&
                  case_frame.safety_codriver_model()
                      .lateral_escape_debug.candidates.empty(),
              "future overlap gate clears HOLD and skips lateral search");
      }
    }
  }
  const char* path = "/tmp/future_front_overlap_config_test.conf";
  {
    std::ofstream stream(path);
    stream << "lateral_escape.future_front_overlap_brake_m = -1.0\n"
           << "lateral_escape.front_critical_overlap_brake_m = 0.1\n";
  }
  SafetyGuardianConfig loaded;
  std::string error;
  check(LoadSafetyGuardianConfig(path, &loaded, &error) &&
            loaded.lateral_escape.future_front_overlap_brake_m == -1.0 &&
            loaded.lateral_escape.front_critical_overlap_brake_m == 0.1 &&
            SafetyGuardianConfig{}.lateral_escape.future_front_overlap_brake_m ==
                0.5,
        "future overlap config loads independently and defaults to 0.5m");
  std::remove(path);
}

}  // namespace

int main() {
  const std::string source_path = __FILE__;
  FLAGS_truck_config_file =
      source_path.substr(0, source_path.find_last_of('/')) +
      "/../../../configs/common/truck_config.pb.txt";
  SafetyInternal internal;
  internal.Init();
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto risk = [&]() {
    RiskEvidence evidence;
    evidence.severity = RiskSeverity::IMMINENT;
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  };
  int failures = 0;
  auto check = [&](bool ok, const char* message) {
    if (!ok) { ++failures; std::cerr << message << '\n'; }
  };
  TestSharedPlanningCollisionResult(check);
  TestPlanningCollisionTargetCollection(check);
  TestContinuedForwardBrake(check);
  TestFutureFrontOverlap(check);
  TestRoadDepartureTightCurveAdmission(check);
  TestRoadDepartureUpgradeSwitchGatesElka(check);
  TestElkaFallbackAndTarget(check);
  TestElkaCollisionFallback(check);
  TestElkaRequiresCollisionBaseline(check);
  TestElkaRollingHorizonAndHandback(check, -1.0);
  TestElkaRollingHorizonAndHandback(check, 1.0);
  TestRoadExitUsesExistingInflation(check);
  TestRoadExitTrailerAndCoverage(check);
  TestRoadExitVirtualCoverageAndCurrentBody(check);
  TestElkaRoadExitConfirmation(check);
  TestTimedPlanningZeroPose(check);
  TestRoadHandbackDoesNotCreateBrake(check);
  TestMixedRoadAndObstacleBraking(check);
  TestSeparationBrakeSurvivesEvidenceLoss(check);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "no evidence stays idle");
  frame.set_sequence_num(2);
  RiskEvidence warning;
  warning.severity = RiskSeverity::WARNING;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(warning);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "warning does not activate");
  frame.set_sequence_num(3);
  risk();
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE, "confirmed imminent activates immediately");
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE, "same frame retains activation");
  internal.reset_search_fsm();
  frame.set_sequence_num(4);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  RiskEvidence critical;
  critical.severity = RiskSeverity::CRITICAL;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(critical);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE, "critical activates immediately after reset");
  internal.reset_search_fsm();
  frame.set_sequence_num(5);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "reset without evidence stays idle");
  // A clear planning path cannot release already confirmed obstacle risk.
  SafetyInternal clear_internal;
  clear_internal.Init();
  Frame clear_frame;
  clear_frame.Init(200, 20.0, InputSnapshot{});
  auto* clear_ego = clear_frame.mutable_ego_model();
  clear_ego->has_state = true;
  clear_ego->state.valid = true;
  clear_ego->state.speed_mps = 6.0;
  clear_ego->planning_ego_predicted_trajectory.trajectory_valid = true;
  clear_ego->planning_ego_predicted_trajectory.trajectory_samples.resize(2);
  clear_ego->planning_ego_predicted_trajectory.trajectory_samples.back()
      .relative_time = 1.0;
  auto* clear_ledger = &clear_frame.mutable_safety_codriver_model()->risk_ledger;
  RiskEvidence ongoing_risk;
  ongoing_risk.type = RiskType::SIDE_VRU;
  ongoing_risk.severity = RiskSeverity::CRITICAL;
  clear_ledger->AddEvidence(ongoing_risk);
  for (uint64_t seq = 200; seq <= 204; ++seq) {
    clear_frame.set_sequence_num(seq);
    check(UpdateSearchFsm(clear_frame, &clear_internal) == SearchFsmState::ACTIVE,
          "planning clear with ongoing critical risk cannot exit");
    check(clear_internal.planning_clear_exit_count() == 0,
          "ongoing risk does not accumulate planning-clear confirmation");
  }
  clear_ledger->Clear();
  for (uint64_t seq = 205; seq <= 206; ++seq) {
    clear_frame.set_sequence_num(seq);
    check(UpdateSearchFsm(clear_frame, &clear_internal) == SearchFsmState::ACTIVE,
          "risk-free planning needs all three release frames");
  }
  ongoing_risk.severity = RiskSeverity::IMMINENT;
  clear_ledger->AddEvidence(ongoing_risk);
  clear_frame.set_sequence_num(207);
  check(UpdateSearchFsm(clear_frame, &clear_internal) == SearchFsmState::ACTIVE &&
            clear_internal.planning_clear_exit_count() == 0,
        "reappearing imminent risk resets two accumulated clear frames");
  clear_ledger->Clear();
  ongoing_risk.severity = RiskSeverity::WARNING;
  clear_ledger->AddEvidence(ongoing_risk);
  for (uint64_t seq = 208; seq <= 210; ++seq) {
    clear_frame.set_sequence_num(seq);
    const auto expected = seq == 210 ? SearchFsmState::IDLE
                                    : SearchFsmState::ACTIVE;
    check(UpdateSearchFsm(clear_frame, &clear_internal) == expected,
          "warning-only planning releases after three new clear frames");
    const auto count = clear_internal.planning_clear_exit_count();
    check(UpdateSearchFsm(clear_frame, &clear_internal) == expected &&
              clear_internal.planning_clear_exit_count() == count,
          "same-frame search and tracking calls do not count release twice");
  }
  SafetyInternal curve_internal;
  curve_internal.Init();
  uint64_t sequence = 20;
  auto curve = [&](double now, double kappa, bool spike = false,
                   bool far = false, bool missing = false) {
    InputSnapshot input;
    input.planning_snapshot.has_message = !missing;
    input.planning_snapshot.timestamp_sec = now;
    for (int i = 0; i <= 30; ++i) {
      PlanningTrajectoryPointSnapshot point;
      point.relative_time = i * 0.1;
      point.kappa = spike ? (i == 5 ? kappa : 0.0) :
                    far ? (i > 20 ? kappa : 0.0) : kappa;
      input.planning_snapshot.trajectory_points.push_back(point);
    }
    Frame current;
    current.Init(sequence++, now, input);
    return UpdateTightCurveBrakeOnly(current, &curve_internal);
  };
  check(!curve(1.0, 0.01), "radius exactly 100m does not enter");
  check(!curve(1.1, 0.02, true), "single curvature spike does not enter");
  check(!curve(1.2, 0.02, false, true), "far future curve does not enter");
  check(curve(1.3, -0.02), "sustained negative curvature enters brake-only");
  check(curve(1.4, 0.0, false, false, true), "missing planning retains inhibition");
  check(curve(1.5, 0.009), "radius between thresholds retains inhibition");
  check(curve(1.6, 0.0), "clear curve begins exit hold");
  check(curve(2.0, 0.0), "exit needs 0.5s continuous clear");
  check(!curve(2.1, 0.0), "clear for 0.5s releases inhibition");
  check(curve(2.2, 0.02), "positive tight curve re-enters");
  check(curve(1.0, 0.0), "time rollback does not bypass exit hold");
  curve_internal.set_search_fsm_state(SearchFsmState::ACTIVE);
  FollowedEscapePath ongoing;
  ongoing.valid = true;
  ongoing.type = ResponseTrajectoryType::LATERAL_RIGHT;
  curve_internal.set_followed_escape_path(ongoing);
  check(!curve(3.0, 0.02), "already started lateral avoidance ignores tight curve gate");
  curve_internal.clear_followed_escape_path();
  check(!curve(3.1, 0.02), "exemption survives path rebuild in same avoidance episode");
  curve_internal.set_search_fsm_state(SearchFsmState::IDLE);
  check(curve(3.2, 0.02), "next avoidance episode again checks tight curve admission");
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  injector->internal()->set_search_fsm_mode(SearchFsmMode::HOLD);
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;
  for (int i = 0; i <= 20; ++i) {
    PlanningTrajectoryPointSnapshot point;
    point.relative_time = i * 0.1;
    point.kappa = 0.02;
    input.planning_snapshot.trajectory_points.push_back(point);
  }
  Frame active_frame;
  active_frame.Init(100, 10.0, input);
  auto* ego = active_frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 10.0;
  RiskEvidence evidence;
  evidence.type = RiskType::SIDE_SQUEEZE;
  evidence.severity = RiskSeverity::IMMINENT;
  active_frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  check(search.Execute(&active_frame, &output), "tight curve search executes");
  const auto& selected = active_frame.safety_codriver_model()
                             .action_workspace.selected_trajectory();
  check(injector->internal()->search_fsm_mode() == SearchFsmMode::BRAKE_ONLY,
        "tight curve replaces hold with brake-only");
  check(selected.valid &&
        (selected.type == ResponseTrajectoryType::BRAKE ||
         selected.type == ResponseTrajectoryType::EMERGENCY_BRAKE),
        "tight curve selects longitudinal response");
  Frame no_risk_frame;
  no_risk_frame.Init(101, 10.0, input);
  no_risk_frame.mutable_ego_model()->has_state = true;
  no_risk_frame.mutable_ego_model()->state.valid = true;
  no_risk_frame.mutable_ego_model()->state.speed_mps = 10.0;
  check(search.Execute(&no_risk_frame, &output), "active tight curve without risk executes");
  const auto& no_risk_selected = no_risk_frame.safety_codriver_model()
      .action_workspace.selected_trajectory();
  check(!no_risk_selected.valid && no_risk_selected.deceleration_mps2 == 0.0,
        "ACTIVE tight curve alone cannot force maximum brake without evidence");
  auto separation_injector = std::make_shared<DependencyInjector>();
  separation_injector->internal()->Init();
  TrajectorySearchTask separation_task(separation_injector);
  auto separation_frame = [&](double time, double x, double vx, uint32_t id,
                              bool planning_available = true,
                              bool planning_blocked = false) {
    auto sample = MakeRoadExitFrame(separation_injector->internal()->config(),
                                    3.0, false,
                                    static_cast<uint64_t>(time * 1000), time);
    if (!planning_available) {
      sample.mutable_ego_model()->planning_ego_predicted_trajectory = {};
    }
    WorldModelObstacle target;
    target.id = id;
    target.x = x;
    target.y = 3.0;
    target.length = 4.0;
    target.width = 2.0;
    target.vx = vx;
    sample.mutable_world_model()->processed_prediction_obstacles.push_back(target);
    if (planning_blocked) {
      WorldModelObstacle blocker;
      blocker.id = 9922;
      blocker.x = 12.0;
      blocker.length = 4.0;
      blocker.width = 2.0;
      blocker.is_static = true;
      sample.mutable_world_model()->processed_prediction_obstacles.push_back(blocker);
    }
    RiskEvidence evidence;
    evidence.type = RiskType::SIDE_SQUEEZE;
    evidence.severity = RiskSeverity::IMMINENT;
    ObstacleNearDetails details;
    details.obstacle_id = id;
    evidence.details = details;
    sample.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    return TrajectorySearchTaskTestPeer::Update(&separation_task, sample);
  };
  check(separation_frame(0.9, 0.0, 12.0, 7711) == 0.0,
        "pure lateral faster squeeze does not force separation braking");
  check(separation_frame(1.0, 7.0, 9.0, 7711) == 3.0,
        "slower side-front vehicle also acquires separation brake");
  check(separation_frame(1.1, 7.0, 12.0, 7711) == 3.0,
        "evidence refresh does not bypass minimum brake hold");
  check(separation_frame(1.2, 30.0, 12.0, 8822) == 3.0,
        "a changed target does not restart or end the minimum hold");
  check(separation_frame(1.999, 0.0, 12.0, 7711) == 3.0,
        "target becoming purely lateral cannot release before one second");
  check(separation_frame(2.0, 10.0, 0.0, 7711) == 0.0,
        "at one second safe planning immediately releases braking with a stationary nearby target");
  check(separation_frame(2.1, 10.0, 0.0, 7711, true, true) == 3.0,
        "planning collision restores the braking floor");
  check(separation_frame(2.2, 10.0, 0.0, 7711, false) == 3.0,
        "missing planning trajectory retains the braking floor");
  check(separation_frame(2.3, 10.0, 0.0, 7711) == 0.0,
        "safe planning immediately releases braking without restarting the one-second timer");
  check(separation_frame(1.0, 10.0, 0.0, 7711) == 3.0 &&
            separation_frame(1.9, 10.0, 0.0, 7711) == 3.0,
        "clock rollback restarts the minimum hold instead of allowing early release");
  separation_task.Reset();
  check(separation_frame(2.0, 0.0, 12.0, 7711) == 0.0,
        "episode reset clears locked target and brake floor");
  return failures ? 1 : 0;
}
