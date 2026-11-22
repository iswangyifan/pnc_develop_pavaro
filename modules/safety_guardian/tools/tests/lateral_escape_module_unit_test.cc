/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "tasks/action/lateral_escape/lateral_escape_dynamics.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "tasks/action/lateral_escape/lateral_escape_search.h"
#include "tasks/action/lateral_escape/lateral_escape_option.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/action/lateral_escape/target_l_slew.h"
#include "tasks/action/control/lateral_tracker.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/search_space_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "common/config/safety_guardian_config.h"
#include "common/config/safety_guardian_config_loader.h"
#include "common/foundation/dependency_injector.h"
#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/geometry/geometry2d.h"
#include "common/gflags/global_gflags.h"
#include "common/guardian/guardian_state.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/risk/risk_evidence.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/world/world_model.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
class TrajectorySearchTaskTestPeer {
 public:
  static double CurrentTarget(TrajectorySearchTask* task, const Frame& frame,
                               double target_l, bool previous_valid = false,
                               double previous_l = 0.0) {
    return task->ComputeSlewedCurrentTargetL(
        frame, target_l, previous_valid, previous_l);
  }
  static void Commit(TrajectorySearchTask* task, Frame* frame,
                     SelectedTrajectory* selected, double current_l) {
    task->CommitCurrentTargetL(frame, selected, 0.0, false, current_l);
  }
  static bool Previous(const TrajectorySearchTask& task, double* previous_l) {
    return task.PrevCurrentTargetL(SelectedTrajectory{}, previous_l);
  }
};

namespace {

namespace geom = ::deepway::safety_guardian::geometry;

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectNear(double actual, double expected, double tolerance,
                const std::string& message) {
  if (std::fabs(actual - expected) > tolerance) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

double ControlStyleWheelbase(double geometric_m, double speed_mps,
                             double mass_kg) {
  double k_delta = 0.001;
  if (mass_kg >= 49000.0) {
    k_delta = 0.003;
  } else if (mass_kg > 17000.0) {
    k_delta = 0.001 + 0.002 * (mass_kg - 17000.0) / 32000.0;
  }
  const double v = std::min(20.0, std::max(1.0, std::fabs(speed_mps)));
  return geometric_m * (1.0 + k_delta * v * v);
}

void ResolveTestVehicleParams(const LateralEscapeConfig& escape_config,
                              double* wheelbase_m, double* steer_ratio) {
  *wheelbase_m = escape_config.tractor_wheel_base_m > 1.0e-6
                     ? escape_config.tractor_wheel_base_m
                     : 5.0;
  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  *steer_ratio = tractor.steer_ratio();
  if (tractor.has_wheel_base() && tractor.wheel_base() > 0.0) {
    *wheelbase_m = tractor.wheel_base();
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(
    const SafetyGuardianConfig& config = SafetyGuardianConfig{}) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

WorldModelTrajectoryPoint MakeTrajectoryPoint(double x, double y, double s,
                                              double relative_time) {
  WorldModelTrajectoryPoint point;
  point.x = x;
  point.y = y;
  point.theta = 0.0;
  point.s = s;
  point.relative_time = relative_time;
  return point;
}

WorldModelOccPolygon MakeOccBox(double center_x, double center_y,
                                double half_length, double half_width) {
  WorldModelOccPolygon polygon;
  polygon.points.push_back(
      WorldModelOccPoint{center_x - half_length, center_y - half_width});
  polygon.points.push_back(
      WorldModelOccPoint{center_x + half_length, center_y - half_width});
  polygon.points.push_back(
      WorldModelOccPoint{center_x + half_length, center_y + half_width});
  polygon.points.push_back(
      WorldModelOccPoint{center_x - half_length, center_y + half_width});
  return polygon;
}

WorldModelObstacle MakeObstacle(uint32_t id, double x, double y,
                                double length, double width) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = length;
  obstacle.width = width;
  return obstacle;
}

void CacheConstantVelocityPrediction(WorldModelObstacle* obstacle) {
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  for (int i = 0; i <= 30; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i * 0.2;
    point.x = obstacle->x + obstacle->vx * point.relative_time;
    point.y = obstacle->y + obstacle->vy * point.relative_time;
    point.theta = obstacle->heading;
    trajectory.points.push_back(point);
  }
  obstacle->collision_prediction_cached = true;
  obstacle->collision_prediction_trajectories.push_back(trajectory);
}

std::vector<WorldModelTrajectoryPoint> BuildStraightTrajectory() {
  std::vector<WorldModelTrajectoryPoint> trajectory;
  for (int i = 0; i <= 6; ++i) {
    trajectory.emplace_back(MakeTrajectoryPoint(5.0 * i, 0.0, 5.0 * i,
                                               static_cast<double>(i)));
  }
  return trajectory;
}

void TestScenePrefersControlAdjustedTrajectoryAndSamplesWindow() {
  PrimaryDriverModel primary_driver;
  primary_driver.has_planning_behavior = true;
  primary_driver.planning.valid = true;
  primary_driver.planning.trajectory.emplace_back(
      MakeTrajectoryPoint(100.0, 0.0, 100.0, 10.0));
  primary_driver.has_control_adjusted_planning_trajectory = true;
  primary_driver.control_adjusted_planning_trajectory.emplace_back(
      MakeTrajectoryPoint(0.0, 0.0, 0.0, 0.0));
  WorldModelTrajectoryPoint invalid = MakeTrajectoryPoint(
      std::numeric_limits<double>::quiet_NaN(), 0.0, 0.5, 0.1);
  primary_driver.control_adjusted_planning_trajectory.emplace_back(invalid);
  primary_driver.control_adjusted_planning_trajectory.emplace_back(
      MakeTrajectoryPoint(0.5, 0.0, 0.5, 0.2));
  primary_driver.control_adjusted_planning_trajectory.emplace_back(
      MakeTrajectoryPoint(1.0, 0.0, 1.0, 0.3));
  primary_driver.control_adjusted_planning_trajectory.emplace_back(
      MakeTrajectoryPoint(1.5, 0.0, 1.5, 0.4));
  primary_driver.control_adjusted_planning_trajectory.emplace_back(
      MakeTrajectoryPoint(2.2, 0.0, 2.2, 0.5));
  primary_driver.control_adjusted_planning_trajectory.emplace_back(
      MakeTrajectoryPoint(3.0, 0.0, 3.0, 0.6));
  primary_driver.control_adjusted_planning_trajectory.emplace_back(
      MakeTrajectoryPoint(4.0, 0.0, 4.0, 0.7));

  EgoPredictedTrajectory ego_predicted_trajectory;
  ego_predicted_trajectory.source = EgoPredictedTrajectorySource::PLANNING;
  for (const auto& point : primary_driver.QueryPlanningTrajectory()) {
    EgoPredictedTrajectorySample sample;
    sample.x = point.x;
    sample.y = point.y;
    sample.theta = point.theta;
    sample.path_s = point.s;
    sample.relative_time = point.relative_time;
    ego_predicted_trajectory.trajectory_samples.emplace_back(sample);
  }
  ego_predicted_trajectory.trajectory_valid =
      !ego_predicted_trajectory.trajectory_samples.empty();

  const auto trajectory_points =
      CollectLateralEscapeTrajectoryPoints(ego_predicted_trajectory);
  ExpectTrue(trajectory_points.size() == 7,
             "scene should filter invalid trajectory point");
  if (!trajectory_points.empty()) {
    ExpectNear(trajectory_points.front().x, 0.0, 1.0e-9,
               "scene should prefer control adjusted trajectory");
    ExpectNear(trajectory_points.back().x, 4.0, 1.0e-9,
               "scene should keep adjusted points before search sampling");
  }

  LateralEscapeConfig config;
  config.max_consider_path_s_m = 3.0;
  const auto search_points =
      BuildLateralEscapeSearchTrajectoryPoints(trajectory_points, config);
  ExpectTrue(search_points.size() == 4,
             "search trajectory should sample by path distance and keep edge");
  if (search_points.size() == 4) {
    ExpectNear(search_points[0].s, 0.0, 1.0e-9, "search point 0");
    ExpectNear(search_points[1].s, 1.0, 1.0e-9, "search point 1");
    ExpectNear(search_points[2].s, 2.2, 1.0e-9, "search point 2");
    ExpectNear(search_points[3].s, 3.0, 1.0e-9, "search point edge");
  }
}

void TestSceneFiltersStaticFarObstacleButKeepsDynamicFutureOverlap() {
  WorldModel world_model;
  world_model.has_prediction_obstacles = true;
  world_model.prediction_obstacles.emplace_back(
      MakeObstacle(1, 5.0, 0.0, 2.0, 2.0));
  world_model.prediction_obstacles.emplace_back(
      MakeObstacle(2, 100.0, 100.0, 2.0, 2.0));
  world_model.has_processed_prediction_obstacles = true;
  for (auto& obstacle : world_model.prediction_obstacles) {
    obstacle.is_static = true;
    world_model.processed_prediction_obstacles.emplace_back(obstacle);
  }
  world_model.has_occ_polygons = true;
  WorldModelOccPolygon moving_occ = MakeOccBox(101.0, 0.0, 1.0, 0.5);
  moving_occ.has_velocity = true;
  moving_occ.is_static = false;
  moving_occ.vx = -100.0;
  moving_occ.vy = 0.0;
  world_model.occ_polygons.emplace_back(moving_occ);
  WorldModelOccPolygon far_occ = MakeOccBox(100.0, 100.0, 1.0, 1.0);
  far_occ.is_static = true;
  world_model.occ_polygons.emplace_back(far_occ);
  world_model.has_processed_occ_polygons = true;
  world_model.processed_occ_polygons.emplace_back(moving_occ);
  world_model.processed_occ_polygons.emplace_back(far_occ);

  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.0;
  ego_geometry.ego_front_offset_m = 2.0;
  ego_geometry.ego_rear_offset_m = 1.0;
  SafetyGuardianConfig scene_config;
  scene_config.lateral_escape.search_candidate_occ_enabled = true;
  const auto obstacles =
      CollectLateralEscapeObstaclePolygons(world_model, scene_config);
  ExpectTrue(obstacles.size() == 4,
             "scene should collect prediction and OCC obstacles");

  LateralEscapeConfig escape_config;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.8;
  const std::vector<WorldModelTrajectoryPoint> trajectory = {
      MakeTrajectoryPoint(0.0, 0.0, 0.0, 0.0),
      MakeTrajectoryPoint(10.0, 0.0, 10.0, 1.0)};
  const auto filtered = FilterLateralEscapeObstaclePolygonsForSearch(
      obstacles, trajectory, escape_config, ego_geometry);
  ExpectTrue(filtered.size() == 2,
             "scene should keep near and dynamic future-overlap obstacles");
  bool has_dynamic = false;
  bool has_static = false;
  for (const auto& obstacle : filtered) {
    has_dynamic = has_dynamic || obstacle.has_velocity;
    has_static = has_static || !obstacle.has_velocity;
  }
  ExpectTrue(has_dynamic, "filtered scene should keep moving OCC");
  ExpectTrue(has_static, "filtered scene should keep near static obstacle");
}

void TestSceneSkipsOccWhenCollisionDisabled() {
  WorldModel world_model;
  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle prediction = MakeObstacle(19, 23.0, -2.4, 4.3, 1.8);
  prediction.is_static = false;
  prediction.vx = 7.7;
  world_model.processed_prediction_obstacles.emplace_back(prediction);
  world_model.has_processed_occ_polygons = true;
  world_model.processed_occ_polygons.emplace_back(
      MakeOccBox(23.0, -2.4, 2.0, 1.0));

  SafetyGuardianConfig config;
  config.lateral_escape.search_candidate_occ_enabled = false;
  config.occ_collision.collision_enabled = true;
  const auto obstacles =
      CollectLateralEscapeObstaclePolygons(world_model, config);
  ExpectTrue(obstacles.size() == 1 && obstacles.front().source_id == "19",
             "disabled OCC search polygons must not enter lateral-escape clearance");

  SafetyGuardianConfig independent;
  independent.lateral_escape.search_candidate_occ_enabled = true;
  independent.occ_collision.collision_enabled = false;
  const auto with_occ =
      CollectLateralEscapeObstaclePolygons(world_model, independent);
  ExpectTrue(with_occ.size() == 2,
             "search OCC polygons stay on when only OccCollisionTask is off");
}

void TestSceneUsesClassifiedOccPolygonsWhenAvailable() {
  WorldModel world_model;
  world_model.has_occ_polygons = true;
  world_model.occ_polygons.emplace_back(MakeOccBox(100.0, 100.0, 1.0, 1.0));

  world_model.has_processed_occ_polygons = true;
  WorldModelOccPolygon static_occ = MakeOccBox(4.0, 0.0, 1.0, 1.0);
  static_occ.is_static = true;
  world_model.processed_occ_polygons.emplace_back(static_occ);

  WorldModelOccPolygon dynamic_occ = MakeOccBox(8.0, 0.0, 1.0, 1.0);
  dynamic_occ.has_velocity = true;
  dynamic_occ.is_static = false;
  dynamic_occ.vx = 1.0;
  dynamic_occ.vy = 0.0;
  world_model.processed_occ_polygons.emplace_back(dynamic_occ);

  EgoGeometryConfig ego_geometry;
  SafetyGuardianConfig scene_config;
  scene_config.lateral_escape.search_candidate_occ_enabled = true;
  const auto obstacles =
      CollectLateralEscapeObstaclePolygons(world_model, scene_config);
  ExpectTrue(obstacles.size() == 2,
             "classified OCC should replace raw OCC fallback");

  bool has_dynamic = false;
  bool has_static = false;
  for (const auto& obstacle : obstacles) {
    has_dynamic = has_dynamic || obstacle.has_velocity;
    has_static = has_static || !obstacle.has_velocity;
  }
  ExpectTrue(has_static, "classified static OCC should be collected");
  ExpectTrue(has_dynamic, "classified dynamic OCC should be collected");
}

void TestSceneUsesClassifiedPredictionObstaclesWhenAvailable() {
  WorldModel world_model;
  world_model.has_prediction_obstacles = true;
  world_model.prediction_obstacles.emplace_back(
      MakeObstacle(99, 100.0, 100.0, 2.0, 2.0));

  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle static_obstacle = MakeObstacle(1, 4.0, 0.0, 2.0, 2.0);
  static_obstacle.is_static = true;
  world_model.processed_prediction_obstacles.emplace_back(static_obstacle);

  WorldModelObstacle dynamic_obstacle = MakeObstacle(2, 8.0, 0.0, 2.0, 2.0);
  dynamic_obstacle.is_static = false;
  dynamic_obstacle.vx = 3.0;
  dynamic_obstacle.vy = -0.5;
  world_model.processed_prediction_obstacles.emplace_back(dynamic_obstacle);

  EgoGeometryConfig ego_geometry;
  const auto obstacles = CollectLateralEscapeObstaclePolygons(world_model, SafetyGuardianConfig{});
  ExpectTrue(obstacles.size() == 2,
             "classified prediction should replace raw prediction fallback");

  bool has_static = false;
  bool has_dynamic = false;
  for (const auto& obstacle : obstacles) {
    if (obstacle.has_velocity) {
      has_dynamic = true;
      ExpectNear(obstacle.vx, 3.0, 1.0e-9,
                 "dynamic prediction vx should be preserved");
      ExpectNear(obstacle.vy, -0.5, 1.0e-9,
                 "dynamic prediction vy should be preserved");
    } else {
      has_static = true;
    }
  }
  ExpectTrue(has_static, "classified static prediction should be collected");
  ExpectTrue(has_dynamic, "classified dynamic prediction should be collected");
}

void TestSearchRemovesOnlyTriggerObstacleBuffer() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.2;
  config.ego_geometry.ego_front_offset_m = 1.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.2;
  config.lateral_escape.dynamics_validation_enabled = false;

  WorldModel world;
  world.has_processed_prediction_obstacles = true;
  auto trigger = MakeObstacle(101, 5.0, 1.35, 2.0, 0.2);
  trigger.is_static = false;
  CacheConstantVelocityPrediction(&trigger);
  auto other = MakeObstacle(102, 5.0, -5.0, 2.0, 0.2);
  other.is_static = true;
  world.processed_prediction_obstacles = {trigger, other};

  LateralEscapePathPlan plan;
  for (int x : {0, 10}) {
    LateralEscapePathPoint point;
    point.x = x;
    point.s = x;
    point.v = 5.0;
    point.relative_time = x / 5.0;
    plan.points.push_back(point);
  }
  const auto evaluate = [&](const WorldModel& scene,
                            const std::string& trigger_id) {
    const auto obstacles =
        CollectLateralEscapeObstaclePolygons(scene, config, trigger_id);
    return EvaluateLateralEscapeOptionWithDynamics(
        scene, EgoModel{}, {}, {}, obstacles, config.lateral_escape,
        config.ego_geometry, EgoCapabilityLimits{}, TrailerCollisionConfig{},
        1, 0.0, std::chrono::steady_clock::now() + std::chrono::seconds(1),
        nullptr, {}, nullptr, &plan);
  };

  ExpectTrue(!evaluate(world, "").valid,
             "normal target buffer rejects the near-side candidate");
  ExpectTrue(!evaluate(world, "999").valid,
             "an unmatched trigger must not relax other targets");
  const auto candidate = evaluate(world, "101");
  ExpectTrue(candidate.valid,
             "trigger target is checked without its additional buffer");
  ExpectNear(candidate.clearance_m, 0.05, 1.0e-6,
             "candidate retains the original 0.2m ego buffer");
  const auto collected =
      CollectLateralEscapeObstaclePolygons(world, config, "101");
  ExpectNear(collected.front().prediction_half_width_m, 0.1, 1.0e-9,
             "dynamic target projections also use its physical width");
  ExpectNear(collected.front().prediction_half_length_m, 1.0, 1.0e-9,
             "dynamic target projections also use its physical length");

  world.processed_prediction_obstacles[1].y = -1.35;
  ExpectTrue(!evaluate(world, "101").valid,
             "another obstacle keeps its buffer and still blocks the path");
  world.processed_prediction_obstacles[1].y = -5.0;
  world.processed_prediction_obstacles[0].is_static = true;
  ExpectTrue(evaluate(world, "101").valid,
             "static trigger polygons also remove only their own buffer");
  world.processed_prediction_obstacles[0].y = 1.05;
  ExpectTrue(!evaluate(world, "101").valid,
             "unbuffered trigger is still checked for physical overlap");
  ExpectNear(config.ego_geometry.collision_buffer_m, 0.2, 1.0e-9,
             "shared ego geometry is unchanged");
  ExpectNear(config.prediction_obstacle_collision.obstacle_buffer_m, 0.2,
             1.0e-9, "risk-task obstacle buffer is unchanged");
}

void TestSearchFindsLeftEscapeWhenRightSideBlocked() {
  WorldModel world_model;
  world_model.has_lane_lines = false;
  const auto trajectory = BuildStraightTrajectory();

  std::vector<LateralEscapeObstaclePolygon> obstacles;
  LateralEscapeObstaclePolygon front_obstacle;
  front_obstacle.polygon =
      geom::BuildOrientedBox({15.0, 0.0}, 0.0, 1.0, 1.0);
  obstacles.emplace_back(front_obstacle);
  LateralEscapeObstaclePolygon right_obstacle;
  right_obstacle.polygon =
      geom::BuildOrientedBox({15.0, -3.0}, 0.0, 2.0, 1.0);
  obstacles.emplace_back(right_obstacle);

  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 30.0;
  escape_config.candidate_collision_horizon_sec = -1.0;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.1;
  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.0;
  ego_geometry.ego_front_offset_m = 1.0;
  ego_geometry.ego_rear_offset_m = 1.0;

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  LateralEscapeSideDebug left_debug;
  std::vector<LateralEscapeSideDebug> candidates;
  const auto left = EvaluateBestLateralEscapeOption(
      world_model, trajectory, obstacles, escape_config, ego_geometry, 1,
      deadline, &left_debug, &candidates);
  ExpectTrue(left.valid, "left escape should be valid");
  ExpectTrue(left.lateral_shift_m > 0.0 &&
                 left.lateral_shift_m <= escape_config.lateral_shift_m,
             "left escape shift should be bounded");
  ExpectTrue(!left.avoidance_path.empty(),
             "valid left escape should include avoidance path");
  ExpectTrue(!candidates.empty(),
             "search should expose evaluated candidates");

  LateralEscapeSideDebug right_debug;
  const auto right = EvaluateBestLateralEscapeOption(
      world_model, trajectory, obstacles, escape_config, ego_geometry, -1,
      deadline, &right_debug, nullptr);
  ExpectTrue(!right.valid, "right escape should be blocked");
}

void TestCandidateCollisionHorizonIgnoresLaterOnPathObstacle() {
  WorldModel world_model;
  world_model.has_lead_reference_line = true;
  world_model.lead_reference_line.id = "lead";
  world_model.lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  for (int x = -10; x <= 80; ++x) {
    world_model.lead_reference_line.points.push_back(
        WorldModelLanePoint{static_cast<double>(x), 0.0});
  }

  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;

  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;
  escape_config.candidate_collision_horizon_sec = 2.0;
  escape_config.lateral_shift_m = 0.2;
  escape_config.required_clearance_m = 0.1;
  escape_config.dynamics_validation_enabled = false;

  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.0;
  ego_geometry.ego_front_offset_m = 1.0;
  ego_geometry.ego_rear_offset_m = 1.0;

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);

  std::vector<LateralEscapeObstaclePolygon> near_obstacles;
  LateralEscapeObstaclePolygon near;
  near.polygon = geom::BuildOrientedBox({12.0, 0.0}, 0.0, 1.0, 1.0);
  near_obstacles.emplace_back(near);
  LateralEscapeSideDebug near_debug;
  const auto near_option = EvaluateLateralEscapeOptionWithDynamics(
      world_model, ego_model, {}, {}, near_obstacles, escape_config,
      ego_geometry, EgoCapabilityLimits{}, TrailerCollisionConfig{}, 1, 0.2,
      deadline, &near_debug);
  ExpectTrue(!near_option.valid,
             "obstacle inside 2s candidate horizon should block");

  std::vector<LateralEscapeObstaclePolygon> mid_static_obstacles;
  LateralEscapeObstaclePolygon mid_static;
  mid_static.polygon = geom::BuildOrientedBox({25.0, 0.0}, 0.0, 1.0, 1.0);
  mid_static_obstacles.emplace_back(mid_static);
  LateralEscapeSideDebug mid_static_debug;
  const auto mid_static_option = EvaluateLateralEscapeOptionWithDynamics(
      world_model, ego_model, {}, {}, mid_static_obstacles, escape_config,
      ego_geometry, EgoCapabilityLimits{}, TrailerCollisionConfig{}, 1, 0.2,
      deadline, &mid_static_debug);
  ExpectTrue(!mid_static_option.valid,
             "static obstacle inside 3s candidate horizon should block");

  std::vector<LateralEscapeObstaclePolygon> far_static_obstacles;
  LateralEscapeObstaclePolygon far_static;
  far_static.polygon = geom::BuildOrientedBox({35.0, 0.0}, 0.0, 1.0, 1.0);
  far_static_obstacles.emplace_back(far_static);
  LateralEscapeSideDebug far_static_debug;
  const auto far_static_option = EvaluateLateralEscapeOptionWithDynamics(
      world_model, ego_model, {}, {}, far_static_obstacles, escape_config,
      ego_geometry, EgoCapabilityLimits{}, TrailerCollisionConfig{}, 1, 0.2,
      deadline, &far_static_debug);
  ExpectTrue(far_static_option.valid,
             "static obstacle after 3s candidate horizon should not block");

  std::vector<LateralEscapeObstaclePolygon> far_moving_obstacles;
  LateralEscapeObstaclePolygon far_moving;
  far_moving.polygon = geom::BuildOrientedBox({35.0, 0.0}, 0.0, 1.0, 1.0);
  far_moving.has_velocity = true;
  far_moving_obstacles.emplace_back(far_moving);
  LateralEscapeSideDebug far_moving_debug;
  const auto far_moving_option = EvaluateLateralEscapeOptionWithDynamics(
      world_model, ego_model, {}, {}, far_moving_obstacles, escape_config,
      ego_geometry, EgoCapabilityLimits{}, TrailerCollisionConfig{}, 1, 0.2,
      deadline, &far_moving_debug);
  ExpectTrue(far_moving_option.valid,
             "moving obstacle after 2s candidate horizon should not block");
}

void TestLtcpQuinticAvoidancePathConnectsEgoToOffsetLead() {
  WorldModel world_model;
  world_model.has_lead_reference_line = true;
  world_model.lead_reference_line.id = "lead";
  world_model.lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  for (int x = -10; x <= 80; ++x) {
    world_model.lead_reference_line.points.push_back(
        WorldModelLanePoint{static_cast<double>(x), 0.0});
  }

  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;

  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;
  const double shift_m = 2.0;
  const auto path = BuildLateralEscapeAvoidancePath(
      world_model, ego_model, {}, 1, shift_m, escape_config);
  ExpectTrue(path.size() >= 3, "ltcp path should sample along lead reference");
  if (path.size() < 3) {
    return;
  }
  ExpectNear(path.front().y, 0.0, 0.05,
             "s=0 should start at ego Frenet l on the lead line");
  ExpectNear(path.front().theta, 0.0, 0.05,
             "s=0 heading should match lead tangent plus l'");

  const double ds = 20.0;
  double y_at_half = std::numeric_limits<double>::quiet_NaN();
  double y_at_ds = std::numeric_limits<double>::quiet_NaN();
  double theta_at_ds = std::numeric_limits<double>::quiet_NaN();
  double y_tail = std::numeric_limits<double>::quiet_NaN();
  for (const auto& point : path) {
    if (std::fabs(point.s - 0.5 * ds) <= 0.51) {
      y_at_half = point.y;
    }
    if (std::fabs(point.s - ds) <= 0.51) {
      y_at_ds = point.y;
      theta_at_ds = point.theta;
    }
    if (point.s >= ds) {
      y_tail = point.y;
    }
  }
  ExpectNear(y_at_half, 1.0, 0.15,
             "quintic with zero end slopes is about half offset at s=ds/2");
  ExpectNear(y_at_ds, shift_m, 0.08,
             "s=ds should land on the offset lead reference");
  ExpectNear(theta_at_ds, 0.0, 0.05, "s=ds heading should be parallel to lead");
  ExpectNear(y_tail, shift_m, 0.08,
             "after ds the path should hold target_l on the lead line");
}

void TestLtcpQuinticStartsWithEgoHeading() {
  WorldModel world_model;
  world_model.has_lead_reference_line = true;
  world_model.lead_reference_line.id = "lead";
  world_model.lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  const double lead_heading = 10.0 * M_PI / 180.0;
  for (int i = -10; i <= 80; ++i) {
    const double s = static_cast<double>(i);
    world_model.lead_reference_line.points.push_back(WorldModelLanePoint{
        s * std::cos(lead_heading), s * std::sin(lead_heading)});
  }

  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;

  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;
  const auto path = BuildLateralEscapeAvoidancePath(
      world_model, ego_model, {}, 1, 2.0, escape_config);
  ExpectTrue(path.size() >= 2, "yawed-lead quintic should still sample");
  if (path.empty()) {
    return;
  }
  ExpectNear(path.front().theta, 0.0, 0.05,
             "s=0 heading must match current ego heading, not the lead tangent");
}

WorldModel MakeStraightLeadWorld(double y = 0.0) {
  WorldModel world_model;
  world_model.has_lead_reference_line = true;
  world_model.lead_reference_line.id = "lead";
  world_model.lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  for (int x = -10; x <= 80; ++x) {
    world_model.lead_reference_line.points.push_back(
        WorldModelLanePoint{static_cast<double>(x), y});
  }
  return world_model;
}

EgoModel MakePursuitEgo(double speed = 10.0) {
  EgoModel ego;
  ego.has_chassis = true;
  ego.chassis.valid = true;
  ego.chassis.speed_mps = speed;
  return ego;
}

void TestElkaPursuitRolloutAndStitch() {
  const auto world = MakeStraightLeadWorld();
  const auto ego = MakePursuitEgo();
  LateralEscapeConfig config;
  config.max_stitch_err_m = 1.2;
  ElkaConfig elka;
  const auto plan = PlanElkaPursuitPath(world, ego, 1.0, config, elka);
  ExpectTrue(plan.reject_reason.empty() && plan.points.size() > 15,
             "pursuit should generate a spatially sampled path");
  if (plan.points.size() < 2) return;
  ExpectNear(plan.points.front().x, 0.0, 1e-9, "fresh pursuit starts at ego x");
  ExpectNear(plan.points.front().y, 0.0, 1e-9, "fresh pursuit starts at ego y");
  ExpectNear(plan.points.front().theta, 0.0, 1e-9,
             "fresh pursuit starts at ego heading");
  ExpectNear(plan.points.back().relative_time, 3.0, 1e-9,
             "pursuit horizon is three seconds");
  ExpectNear(plan.points.back().s, 30.0, 1e-9,
             "pursuit uses ego speed for forward rollout");
  ExpectTrue(plan.points.back().y > 0.5 && plan.points.back().y < 1.3,
             "pursuit should approach the offset LEAD reference");
  for (std::size_t i = 1; i < plan.points.size(); ++i) {
    const auto& point = plan.points[i];
    ExpectTrue(point.s > plan.points[i - 1].s &&
                   point.s - plan.points[i - 1].s <= 1.0 + 1e-9,
               "pursuit preserves search spatial resolution");
    ExpectTrue(100.0 * std::fabs(point.curvature) <=
                   0.95 * ego.CapabilityLimits().max_lateral_acceleration_mps2 +
                       1e-9,
               "pursuit command respects lateral acceleration limit");
  }
  ExpectTrue(plan.stitch.valid && !plan.stitch.samples.empty(),
             "pursuit keeps sampled stitch states");
  const auto next = PlanElkaPursuitPath(world, ego, 1.0, config, elka, plan.stitch);
  ExpectTrue(next.stitch_used && next.reject_reason.empty(),
             "next pursuit starts from the previous sampled stitch");
  if (!next.points.empty()) {
    ExpectNear(next.points.front().y, plan.points[1].y, 1e-6,
               "sampled stitch uses existing speed*0.1 advancement");
    ExpectNear(next.points.front().theta, plan.points[1].theta, 1e-6,
               "sampled stitch preserves heading");
    ExpectNear(next.points.front().curvature, plan.points[1].curvature, 1e-6,
               "sampled stitch preserves curvature");
  }
  LateralEscapeQuinticStitch previous;
  previous.valid = true;
  previous.total_s_m = 20.0;
  previous.coeffs = {0.4, 0.03, 0.001, 0.0, 0.0, 0.0};
  const auto stitched = PlanElkaPursuitPath(world, ego, 1.0, config, elka, previous);
  ExpectTrue(stitched.stitch_used && stitched.reject_reason.empty(),
             "pursuit accepts the existing quintic stitch");
  if (!stitched.points.empty()) {
    ExpectNear(stitched.points.front().y, 0.431, 1e-9,
               "quintic stitch is evaluated at existing stitch distance");
    ExpectNear(stitched.points.front().theta, std::atan(0.032), 1e-9,
               "pursuit keeps quintic stitch slope");
  }
  previous.coeffs[0] = 4.0;
  const auto rejected = PlanElkaPursuitPath(world, ego, 1.0, config, elka, previous);
  ExpectTrue(!rejected.stitch_used, "stitch error guard is retained");
  const auto search = PlanLateralEscapePathToTargetL(
      world, ego, {}, 1.0, config, plan.stitch, 3.0);
  ExpectTrue(search.stitch_used,
             "ordinary search can consume the pursuit stitch on fallback");
}

void TestElkaPursuitClampsStartToTarget() {
  const auto world = MakeStraightLeadWorld();
  const auto ego = MakePursuitEgo();
  LateralEscapeConfig config;
  // The legacy gate is sized for metre-scale avoidance; it accepts a 0.9 m
  // stitch so the clamp is the only thing that can bound the start.
  config.max_stitch_err_m = 1.2;
  ElkaConfig elka;
  const double target_l = 0.5;
  // Stitch is evaluated at max(v * 0.1 s, 0.5 m) = 1.0 m for v = 10 m/s:
  // l(1.0) = 0.9 m, l'(1.0) = 0.27, i.e. a start well past target_l = 0.5 m.
  LateralEscapeQuinticStitch previous;
  previous.valid = true;
  previous.total_s_m = 20.0;
  previous.coeffs = {0.63, 0.27, 0.0, 0.0, 0.0, 0.0};

  elka.clamp_start_to_target = false;
  const auto legacy =
      PlanElkaPursuitPath(world, ego, target_l, config, elka, previous);
  ExpectTrue(legacy.stitch_used && legacy.reject_reason.empty(),
             "clamp disabled: stitched start is kept");
  if (!legacy.points.empty()) {
    ExpectNear(legacy.points.front().y, 0.9, 1e-9,
               "clamp disabled: start stays past the offset target");
    ExpectNear(legacy.points.front().theta, std::atan(0.27), 1e-9,
               "clamp disabled: stitched slope is kept");
  }

  elka.clamp_start_to_target = true;
  const auto clamped =
      PlanElkaPursuitPath(world, ego, target_l, config, elka, previous);
  ExpectTrue(clamped.stitch_used && clamped.reject_reason.empty(),
             "clamp enabled: stitch is still used, only the offset is bounded");
  if (!clamped.points.empty()) {
    ExpectNear(clamped.points.front().y, target_l, 1e-9,
               "clamp pulls the start back onto the offset target");
    ExpectNear(clamped.points.front().theta, 0.0, 1e-9,
               "clamp drops the stitched slope so the start cannot walk out");
  }

  // A stitch inside [ego_l, target_l] must be left untouched, slope included:
  // l(1.0) = 0.3 m, l'(1.0) = 0.27.
  previous.coeffs = {0.03, 0.27, 0.0, 0.0, 0.0, 0.0};
  const auto inside =
      PlanElkaPursuitPath(world, ego, target_l, config, elka, previous);
  ExpectTrue(inside.stitch_used && inside.reject_reason.empty(),
             "clamp enabled: in-range stitch is accepted");
  if (!inside.points.empty()) {
    ExpectNear(inside.points.front().y, 0.3, 1e-9,
               "clamp leaves an in-range start alone");
    ExpectNear(inside.points.front().theta, std::atan(0.27), 1e-9,
               "clamp leaves an in-range start slope alone");
  }
}

void TestElkaPursuitUsesEgoAccelerationLimit() {
  const auto world = MakeStraightLeadWorld();
  for (const double target_l : {-3.0, 3.0}) {
    for (const double ay_limit : {0.4, 1.5, 1.7}) {
      auto ego = MakePursuitEgo();
      ego.capability_limits.max_lateral_acceleration_mps2 = ay_limit;
      ElkaConfig elka;
      // Neither a tighter nor a looser legacy ELKA value changes the cap.
      for (const double legacy_limit : {0.01, 100.0}) {
        elka.max_lateral_accel_mps2 = legacy_limit;
        const auto plan = PlanElkaPursuitPath(
            world, ego, target_l, LateralEscapeConfig{}, elka);
        ExpectTrue(plan.reject_reason.empty() && plan.points.size() > 1,
                   "pursuit accepts the unified ego acceleration limit");
        double peak_ay = 0.0;
        for (const auto& point : plan.points) {
          peak_ay = std::max(peak_ay, point.v * point.v *
                                        std::fabs(point.curvature));
        }
        ExpectNear(peak_ay, 0.95 * ay_limit, 1e-9,
                   "both correction directions reserve 5 percent of the ego cap");
        auto checked_path = plan.points;
        const auto dynamics = ValidateLateralEscapeDynamics(
            ego, {}, world, ego.CapabilityLimits(), LateralEscapeConfig{},
            TrailerCollisionConfig{}, {},
            std::chrono::steady_clock::now() + std::chrono::seconds(1),
            nullptr, &checked_path);
        ExpectTrue(dynamics.valid && dynamics.dynamics_valid &&
                       dynamics.max_lateral_acceleration_mps2 <= ay_limit,
                   "saturated pursuit passes the unchanged chord-based check");
      }
    }
  }
  auto invalid_ego = MakePursuitEgo();
  invalid_ego.capability_limits.max_lateral_acceleration_mps2 = 0.0;
  const auto invalid = PlanElkaPursuitPath(
      world, invalid_ego, 3.0, LateralEscapeConfig{}, ElkaConfig{});
  ExpectTrue(!invalid.reject_reason.empty(),
             "invalid ego acceleration capability rejects pursuit");

  auto excessive_ego = MakePursuitEgo();
  excessive_ego.capability_limits.max_lateral_acceleration_mps2 = 3.0;
  auto excessive = PlanElkaPursuitPath(
      world, excessive_ego, 3.0, LateralEscapeConfig{}, ElkaConfig{});
  auto check_limits = excessive_ego.CapabilityLimits();
  check_limits.max_lateral_acceleration_mps2 = 1.5;
  const auto rejected = ValidateLateralEscapeDynamics(
      excessive_ego, {}, world, check_limits, LateralEscapeConfig{},
      TrailerCollisionConfig{}, {},
      std::chrono::steady_clock::now() + std::chrono::seconds(1),
      nullptr, &excessive.points);
  ExpectTrue(!rejected.valid && rejected.blocked_reason ==
                 "lateral acceleration exceeds capability limit",
             "unchanged dynamics check still rejects genuinely excessive ay");
}

void TestElkaPursuitForwardReference() {
  auto world = MakeStraightLeadWorld();
  for (auto& point : world.lead_reference_line.points) {
    point.y = std::tan(0.6) * point.x;
  }
  ElkaConfig elka;
  const auto plan = PlanElkaPursuitPath(
      world, MakePursuitEgo(5.0), 0.0, LateralEscapeConfig{}, elka);
  ExpectTrue(plan.reject_reason.empty(), "large heading error can use pursuit");
  if (plan.points.size() > 1) {
    ExpectNear(plan.points.front().theta, 0.0, 1e-9,
               "large heading error starts from ego instead of reference tangent");
    ExpectTrue(plan.points.back().theta > 0.2,
               "forward preview turns toward the yawed reference");
  }
  auto curved = MakeStraightLeadWorld();
  for (auto& point : curved.lead_reference_line.points) {
    const double angle = point.x / 100.0;
    point.x = 100.0 * std::sin(angle);
    point.y = 100.0 * (1.0 - std::cos(angle));
  }
  const auto curved_plan = PlanElkaPursuitPath(
      curved, MakePursuitEgo(5.0), 0.5, LateralEscapeConfig{}, elka);
  ExpectTrue(curved_plan.reject_reason.empty(), "pursuit follows a curved offset reference");
  const auto curved_next = PlanElkaPursuitPath(
      curved, MakePursuitEgo(5.0), 0.5, LateralEscapeConfig{}, elka,
      curved_plan.stitch);
  ExpectTrue(curved_next.stitch_used && curved_next.reject_reason.empty(),
             "sampled stitch also supports curved references");
  auto limited_ego = MakePursuitEgo();
  limited_ego.capability_limits.max_abs_steering_rate_degps = 9.0;
  const auto limited = PlanElkaPursuitPath(
      MakeStraightLeadWorld(), limited_ego, 1.0, LateralEscapeConfig{}, elka);
  ExpectTrue(limited.reject_reason.empty(), "rate-limited pursuit produces a path");
  const double steering_ratio =
      pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
  double previous_steering = 0.0;
  for (std::size_t i = 1; i + 1 < limited.points.size(); i += 2) {
    const double steering = std::atan(5.0 * limited.points[i].curvature) *
                            steering_ratio * 180.0 / std::acos(-1.0);
    ExpectTrue(std::fabs(steering - previous_steering) <= 9.0 * 0.2 + 1e-9,
               "pursuit respects steering rate at the 0.2s controller period");
    ExpectNear(limited.points[i].curvature, limited.points[i + 1].curvature,
               1e-9, "pursuit holds each command between controller updates");
    previous_steering = steering;
  }
  world.lead_reference_line.points.resize(23);
  const auto short_plan = PlanElkaPursuitPath(
      world, MakePursuitEgo(), 0.0, LateralEscapeConfig{}, elka);
  ExpectTrue(!short_plan.reject_reason.empty() && !short_plan.stitch.valid,
             "insufficient forward reference rejects ELKA for search fallback");
  const auto missing = PlanElkaPursuitPath(
      WorldModel{}, MakePursuitEgo(), 0.0, LateralEscapeConfig{}, elka);
  ExpectTrue(!missing.reject_reason.empty(), "ELKA requires the LEAD reference");
  const auto stopped = PlanElkaPursuitPath(
      MakeStraightLeadWorld(), MakePursuitEgo(0.0), 0.0,
      LateralEscapeConfig{}, elka);
  ExpectTrue(!stopped.reject_reason.empty(), "stopped rollout cannot create a path");
}

void TestElkaPursuitLookaheadReducesTurnIn() {
  const auto world = MakeStraightLeadWorld();
  const auto ego = MakePursuitEgo(10.0);
  LateralEscapeConfig config;
  ElkaConfig base;  // historical 1.0 s
  ElkaConfig longer;
  longer.pursuit_lookahead_sec = 1.5;
  const auto tight = PlanElkaPursuitPath(world, ego, 1.0, config, base);
  const auto gentle = PlanElkaPursuitPath(world, ego, 1.0, config, longer);
  ExpectTrue(tight.points.size() > 2 && gentle.points.size() > 2,
             "both lookaheads produce a pursuit path");
  if (tight.points.size() > 2 && gentle.points.size() > 2) {
    ExpectTrue(std::fabs(gentle.points[1].curvature) <
                   std::fabs(tight.points[1].curvature),
               "longer lookahead must reduce the initial turn-in curvature");
  }
  ExpectNear(gentle.points.back().relative_time, 3.0, 1e-9,
             "longer lookahead keeps the 3 s horizon");
}

void TestElkaUsesExistingCandidateCollisionChecks() {
  const auto world = MakeStraightLeadWorld();
  const auto ego = MakePursuitEgo();
  LateralEscapeConfig config;
  EgoGeometryConfig geometry;
  geometry.ego_half_width_m = 1.0;
  geometry.ego_front_offset_m = 1.0;
  geometry.ego_rear_offset_m = 1.0;
  geometry.collision_buffer_m = 0.2;
  const auto plan = PlanElkaPursuitPath(world, ego, 0.0, config, ElkaConfig{});
  auto evaluate = [&](double x, double y, bool moving,
                      const LateralEscapeConfig& cfg) {
    LateralEscapeObstaclePolygon obstacle;
    obstacle.polygon = geom::BuildOrientedBox({x, y}, 0.0, 1.0, 1.0);
    obstacle.has_velocity = moving;
    return EvaluateLateralEscapeOptionWithDynamics(
        world, ego, {}, {}, {obstacle}, cfg, geometry, EgoCapabilityLimits{},
        TrailerCollisionConfig{}, 1, 0.0,
        std::chrono::steady_clock::now() + std::chrono::seconds(1),
        nullptr, {}, nullptr, &plan);
  };
  ExpectTrue(!evaluate(12.0, 0.0, true, config).valid,
             "ELKA moving collision within existing 2s horizon blocks");
  ExpectTrue(evaluate(25.0, 0.0, true, config).valid,
             "ELKA retains existing 2s moving collision horizon");
  ExpectTrue(!evaluate(25.0, 0.0, false, config).valid,
             "ELKA retains existing 3s static collision horizon");
  auto short_config = config;
  short_config.max_consider_path_s_m = 10.0;
  ExpectTrue(evaluate(18.0, 0.0, false, short_config).valid,
             "ELKA collision check retains configured search distance cap");
  ExpectTrue(!evaluate(12.0, 1.65, false, config).valid,
             "ELKA retains existing ego collision buffer");
  auto shifted_plan = PlanElkaPursuitPath(
      world, ego, 1.0, config, ElkaConfig{});
  const auto accepted = EvaluateLateralEscapeOptionWithDynamics(
      world, ego, {}, {}, {}, config, geometry, EgoCapabilityLimits{},
      TrailerCollisionConfig{}, 1, 1.0,
      std::chrono::steady_clock::now() + std::chrono::seconds(1),
      nullptr, {}, nullptr, &shifted_plan);
  ExpectTrue(accepted.valid && accepted.avoidance_path.size() == shifted_plan.points.size(),
             "validator uses the supplied pursuit path without quintic regeneration");
  if (!accepted.avoidance_path.empty()) {
    ExpectNear(accepted.avoidance_path.back().y, shifted_plan.points.back().y,
               1e-9, "candidate validation does not apply lateral shift twice");
  }
}

void TestLtcpStitchStartsFromPreviousQuintic() {
  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;
  escape_config.max_stitch_err_m = 1.2;

  LateralEscapeQuinticStitch prev;
  prev.valid = true;
  prev.coeffs = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  prev.total_s_m = 20.0;
  const auto plan = PlanLateralEscapeAvoidancePath(
      MakeStraightLeadWorld(), ego_model, {}, 1, 2.0, escape_config, prev, 3.0);
  ExpectTrue(plan.stitch_used,
             "stitch should start from previous quintic when error is within limit");
  ExpectTrue(plan.points.size() >= 2, "stitched path should still be sampled");
  if (!plan.points.empty()) {
    ExpectNear(plan.points.front().y, 1.0, 0.08,
               "s=0 should start at stitched l, not ego l=0");
  }
  ExpectTrue(plan.reject_reason.empty(), "stitched path should pass ay check");
}

void TestLtcpStitchRejectsWhenErrorExceedsLimit() {
  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;
  escape_config.max_stitch_err_m = 0.3;

  LateralEscapeQuinticStitch prev;
  prev.valid = true;
  prev.coeffs = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  prev.total_s_m = 20.0;
  const auto plan = PlanLateralEscapeAvoidancePath(
      MakeStraightLeadWorld(), ego_model, {}, 1, 2.0, escape_config, prev, 3.0);
  ExpectTrue(!plan.stitch_used,
             "stitch should be rejected when |stitch_l-ego_l| exceeds max_err");
  if (!plan.points.empty()) {
    ExpectNear(plan.points.front().y, 0.0, 0.08,
               "rejected stitch should replan from ego l=0");
  }
}

void TestLtcpAnalyticAyRejectsExcessiveAcceleration() {
  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;
  const auto plan = PlanLateralEscapeAvoidancePath(
      MakeStraightLeadWorld(), ego_model, {}, 1, 2.0, escape_config, {}, 0.01);
  ExpectTrue(plan.points.size() >= 2,
             "ay-reject should still keep the path for debug draw");
  ExpectTrue(plan.reject_reason.find("excessive lateral acceleration") !=
                 std::string::npos,
             "analytic ay check should reject over-limit quintic");
  ExpectTrue(plan.max_frenet_ay_mps2 > 0.01, "recorded ay should exceed the cap");
}

void TestOptionRejectedForLateralAccelerationReasons() {
  LateralEscapeOption option;
  option.blocked_reason = "ltcp excessive lateral acceleration";
  ExpectTrue(OptionRejectedForLateralAcceleration(option),
             "LTCP analytic ay reject should prune the side");
  option.blocked_reason = "lateral acceleration exceeds capability limit";
  ExpectTrue(OptionRejectedForLateralAcceleration(option),
             "dynamics ay reject should prune the side");
  option.blocked_reason = "obstacle/OCC overlap";
  ExpectTrue(!OptionRejectedForLateralAcceleration(option),
             "collision reject must not prune the side");
  option.valid = true;
  option.blocked_reason = "ltcp excessive lateral acceleration";
  ExpectTrue(!OptionRejectedForLateralAcceleration(option),
             "a valid option is never an ay prune");
}

void TestSearchStopsSideAfterAnalyticAyReject() {
  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;
  EgoCapabilityLimits limits;
  limits.valid = true;
  limits.max_lateral_acceleration_mps2 = 0.01;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;
  escape_config.lateral_shift_m = 1.0;
  escape_config.dynamics_validation_enabled = false;
  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.0;
  ego_geometry.ego_front_offset_m = 1.0;
  ego_geometry.ego_rear_offset_m = 1.0;
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  LateralEscapeSideDebug side_debug;
  std::vector<LateralEscapeSideDebug> candidates;
  const auto left = EvaluateBestLateralEscapeOptionWithDynamics(
      MakeStraightLeadWorld(), ego_model, {}, BuildStraightTrajectory(), {},
      escape_config, ego_geometry, limits, TrailerCollisionConfig{}, 1,
      deadline, &side_debug, &candidates);
  ExpectTrue(!left.valid, "0.2 m at 10 m/s should exceed 0.01 m/s^2 ay");
  const auto plan = PlanLateralEscapeAvoidancePath(
      MakeStraightLeadWorld(), ego_model, BuildStraightTrajectory(), 1, 0.2,
      escape_config, {}, limits.max_lateral_acceleration_mps2);
  ExpectNear(left.max_lateral_acceleration_mps2, plan.max_frenet_ay_mps2,
             1.0e-9, "rejected option retains the analytic acceleration peak");
  ExpectTrue(candidates.size() == 1U,
             "ay reject must stop that side instead of sampling 0.4..1.0");
  if (!candidates.empty()) {
    ExpectNear(candidates.front().lateral_shift_m, 0.2, 1.0e-6,
               "only the first 0.2 m sample on that side is evaluated");
    ExpectNear(candidates.front().max_lateral_acceleration_mps2,
               plan.max_frenet_ay_mps2, 1.0e-9,
               "candidate debug retains the rejected path acceleration peak");
    ExpectTrue(candidates.front().blocked_reason.find(
                   "excessive lateral acceleration") != std::string::npos,
               "the evaluated sample should carry the ay reject reason");
  }
  ExpectTrue(side_debug.blocked_reason.find("side pruned") != std::string::npos,
             "side debug should record that larger shifts were pruned");

  // Disabling rollout must not erase the peak already computed by LTCP.
  limits.max_lateral_acceleration_mps2 = 3.0;
  const auto accepted = EvaluateLateralEscapeOptionWithDynamics(
      MakeStraightLeadWorld(), ego_model, {}, BuildStraightTrajectory(), {},
      escape_config, ego_geometry, limits, TrailerCollisionConfig{}, 1, 0.2,
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100),
      nullptr);
  ExpectTrue(accepted.valid, "candidate below the ay cap is accepted");
  ExpectNear(accepted.max_lateral_acceleration_mps2, plan.max_frenet_ay_mps2,
             1.0e-9, "disabled rollout preserves the analytic acceleration peak");
}

void TestPlanToTargetLHoldsConstantOffsetOnLiveLead() {
  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.speed_mps = 10.0;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 40.0;

  const auto plan = PlanLateralEscapePathToTargetL(
      MakeStraightLeadWorld(-1.5), ego_model, {}, 2.0, escape_config, {}, 3.0);
  ExpectTrue(plan.points.size() >= 3,
             "sticky target_l should still sample along the live lead");
  ExpectNear(plan.target_l_m, 2.0, 1.0e-6,
             "plan should keep the latched absolute target_l");
  if (!plan.points.empty()) {
    ExpectNear(plan.points.front().y, 0.0, 0.08,
               "s=0 should start at current ego (lead at y=-1.5, ego_l=1.5)");
  }
  double y_tail = std::numeric_limits<double>::quiet_NaN();
  for (const auto& point : plan.points) {
    if (point.s >= 20.0) {
      y_tail = point.y;
    }
  }
  ExpectNear(y_tail, 0.5, 0.08,
             "tail should hold sticky l=2 on the live lead, not restack 1.5+2");
}

void TestFollowedEscapeRegeneratesStickyTargetOnLiveLead() {
  Frame frame;
  *frame.mutable_world_model() = MakeStraightLeadWorld(-1.5);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  ego->state.world_x = 0.0;
  ego->state.world_y = 0.0;
  ego->state.world_heading = 0.0;
  ego->state.speed_mps = 10.0;
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 10.0;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.max_lateral_acceleration_mps2 = 3.0;

  SelectedTrajectory selected;
  selected.valid = true;
  selected.type = ResponseTrajectoryType::LATERAL_LEFT;
  selected.direction = 1;
  selected.lateral_shift_m = 2.0;
  selected.sticky_target_valid = true;
  selected.sticky_target_l_m = 2.0;
  for (int i = 0; i <= 20; ++i) {
    ResponseTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 2.0;
    point.theta = 0.0;
    point.s = static_cast<double>(i);
    selected.points.emplace_back(point);
  }

  auto injector = MakeInjector();
  CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
  ExpectTrue(injector->internal()->followed_escape_path().sticky_target_valid,
             "capture should latch the sticky absolute target_l");
  ExpectNear(injector->internal()->followed_escape_path().sticky_target_l_m, 2.0,
             1.0e-9, "sticky target_l must not be recomputed from current ego_l");

  SelectedTrajectory followed;
  ExpectTrue(FillSelectedFromFollowedEscapePath(*injector->internal(), frame,
                                               &followed),
             "follow should regenerate the sticky offset on the live lead");
  ExpectTrue(followed.sticky_target_valid, "regenerated selected keeps sticky l");
  ExpectNear(followed.sticky_target_l_m, 2.0, 1.0e-9,
             "follow must not restack shift onto current ego_l");
  ExpectTrue(followed.points.size() >= 3U, "regenerated path needs geometry");
  double y_tail = std::numeric_limits<double>::quiet_NaN();
  for (const auto& point : followed.points) {
    if (point.s >= 20.0) {
      y_tail = point.y;
    }
  }
  ExpectNear(y_tail, 0.5, 0.12,
             "live-lead regen tail is lead_y+sticky_l, not frozen cartesian y=2");
  ExpectTrue(followed.points.back().s > followed.points.front().s + 1.0,
             "HOLD regen must keep advancing path s instead of collapsing to stitch");
  ExpectTrue(followed.points.back().relative_time >
                 followed.points.front().relative_time + 0.05,
             "HOLD regen must keep relative_time so later lon-brake resampling can move");
  const double regen_span = std::hypot(
      followed.points.back().x - followed.points.front().x,
      followed.points.back().y - followed.points.front().y);
  ExpectTrue(regen_span > 1.0,
             "HOLD regen cartesian path must not be a single stitch point");

  selected.lateral_shift_m = 3.5;
  selected.sticky_target_l_m = 3.5;
  CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
  ExpectNear(injector->internal()->followed_escape_path().sticky_target_l_m, 3.5,
             1.0e-9, "later capture with a new sticky target_l must update the latch");
}

std::vector<LateralEscapePathPoint> BuildDynamicsTestPath(
    double speed_mps, double final_heading) {
  std::vector<LateralEscapePathPoint> path;
  for (int i = 0; i < 3; ++i) {
    LateralEscapePathPoint point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.theta = i == 0 ? 0.0 : final_heading;
    point.s = point.x;
    point.v = speed_mps;
    point.relative_time = static_cast<double>(i);
    path.emplace_back(point);
  }
  return path;
}

void TestDynamicsValidationAcceptsLowSpeedTractorPath() {
  WorldModel world_model;
  LateralEscapeConfig escape_config;
  EgoCapabilityLimits limits;
  limits.valid = true;
  limits.max_lateral_acceleration_mps2 = 3.0;
  limits.max_abs_steering_deg = 540.0;
  limits.max_abs_steering_rate_degps = 495.0;
  auto path = BuildDynamicsTestPath(2.0, 0.03);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto result = ValidateLateralEscapeDynamics(
      EgoModel{}, std::vector<WorldModelTrajectoryPoint>{}, world_model, limits,
      escape_config, TrailerCollisionConfig{}, {}, deadline, nullptr, &path);
  ExpectTrue(result.valid && result.dynamics_valid,
             "low-speed tractor maneuver should be dynamically feasible");
  ExpectTrue(result.trailer_trajectory_valid,
             "detached trailer should not block maneuver validation");
  ExpectTrue(path.front().dynamics_valid,
             "validated path should carry per-point dynamics");
  const double steering_ratio =
      pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
  ExpectTrue(std::isfinite(steering_ratio) && steering_ratio > 0.0,
             "truck config must provide a valid steering ratio");
  const double expected_steering_deg =
      std::atan(escape_config.tractor_wheel_base_m * 0.03 / 5.0) *
      steering_ratio * 180.0 / std::acos(-1.0);
  ExpectNear(path.front().steering_feedforward, expected_steering_deg, 1.0e-9,
             "dynamics feedforward must use truck_config steering ratio");
}

void TestDynamicsValidationRejectsExcessiveLateralAcceleration() {
  WorldModel world_model;
  LateralEscapeConfig escape_config;
  EgoCapabilityLimits limits;
  limits.valid = true;
  limits.max_lateral_acceleration_mps2 = 3.0;
  limits.max_abs_steering_deg = 540.0;
  limits.max_abs_steering_rate_degps = 495.0;
  auto path = BuildDynamicsTestPath(20.0, 0.2);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto result = ValidateLateralEscapeDynamics(
      EgoModel{}, std::vector<WorldModelTrajectoryPoint>{}, world_model, limits,
      escape_config, TrailerCollisionConfig{}, {}, deadline, nullptr, &path);
  ExpectTrue(!result.valid,
             "high-speed curved maneuver should be rejected");
  ExpectTrue(result.blocked_reason ==
                 "lateral acceleration exceeds capability limit",
             "lateral acceleration rejection reason");
}

void TestDynamicsValidationRollsOutJointedTrailer() {
  WorldModel world_model;
  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.trailer_jointed = true;
  ego_model.has_trailer_heading = true;
  ego_model.trailer_heading = 0.0;
  std::vector<WorldModelTrajectoryPoint> planning_trajectory;

  LateralEscapeConfig escape_config;
  EgoCapabilityLimits limits;
  limits.valid = true;
  auto path = BuildDynamicsTestPath(2.0, 0.0);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto result = ValidateLateralEscapeDynamics(
      ego_model, planning_trajectory, world_model, limits, escape_config,
      TrailerCollisionConfig{}, {}, deadline, nullptr, &path);
  ExpectTrue(result.valid && result.trailer_trajectory_valid,
             "jointed trailer should not block tractor dynamics");

  ego_model.trailer_heading = -1.0;
  auto jackknife_path = BuildDynamicsTestPath(2.0, 0.0);
  const auto jackknife_result = ValidateLateralEscapeDynamics(
      ego_model, planning_trajectory, world_model, limits, escape_config,
      TrailerCollisionConfig{}, {}, deadline, nullptr, &jackknife_path);
  ExpectTrue(jackknife_result.valid,
             "trailer articulation is no longer a candidate reject");
}

void TestDynamicsValidationRejectsTrailerSideCollision() {
  WorldModel world_model;
  EgoModel ego_model;
  ego_model.has_chassis = true;
  ego_model.chassis.valid = true;
  ego_model.chassis.trailer_jointed = true;
  ego_model.has_trailer_heading = true;
  ego_model.trailer_heading = 0.0;
  std::vector<WorldModelTrajectoryPoint> planning_trajectory;

  LateralEscapeConfig escape_config;
  EgoCapabilityLimits limits;
  limits.valid = true;
  auto path = BuildDynamicsTestPath(2.0, 0.0);

  LateralEscapeObstaclePolygon side_obstacle;
  side_obstacle.polygon =
      geom::BuildOrientedBox({-3.0, 1.5}, 0.0, 0.3, 0.3);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto result = ValidateLateralEscapeDynamics(
      ego_model, planning_trajectory, world_model, limits, escape_config,
      TrailerCollisionConfig{},
      std::vector<LateralEscapeObstaclePolygon>{side_obstacle}, deadline,
      nullptr, &path);
  ExpectTrue(result.valid,
             "trailer obstacle clearance is no longer a candidate reject");
}

SelectedTrajectory BuildTrackerTestTrajectory() {
  SelectedTrajectory plan;
  plan.valid = true;
  plan.dynamics_valid = true;
  plan.trailer_trajectory_valid = true;
  plan.trajectory_id = 42;
  plan.create_time_sec = 0.0;
  plan.valid_until_sec = 2.0;
  for (int i = 0; i < 3; ++i) {
    ResponseTrajectoryPoint point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.v = 2.0;
    point.relative_time = static_cast<double>(i);
    point.dynamics_valid = true;
    plan.points.emplace_back(point);
  }
  return plan;
}

Frame BuildTrackerTestFrame(double ego_y, int hnp_work_status = -1) {
  Frame frame;
  if (hnp_work_status >= 0) {
    InputSnapshot input;
    input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
        hnp_work_status);
    frame.Init(1, 0.0, input);
  }
  frame.mutable_world_model()->valid = true;
  auto* ego_model = frame.mutable_ego_model();
  ego_model->has_state = true;
  ego_model->state.valid = true;
  ego_model->state.loc_x = 0.0;
  ego_model->state.loc_y = ego_y;
  ego_model->state.loc_heading = 0.0;
  ego_model->state.speed_mps = 2.0;
  ego_model->has_chassis = true;
  ego_model->chassis.valid = true;
  ego_model->chassis.speed_mps = 2.0;
  ego_model->has_capability_limits = true;
  auto* limits = &ego_model->capability_limits;
  limits->valid = true;
  limits->speed_mps = 2.0;
  limits->max_lateral_acceleration_mps2 = 3.0;
  limits->max_abs_steering_deg = 540.0;
  limits->max_abs_steering_rate_degps = 495.0;
  return frame;
}

void TestTrackerProducesValidCommand() {
  Frame frame = BuildTrackerTestFrame(0.0);
  auto plan = BuildTrackerTestTrajectory();
  LateralEscapeConfig escape_config;
  LateralTracker tracker;
  const auto control = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "tracker should accept a feasible maneuver");
  ExpectNear(control.limited_steering_deg, 0.0, 1.0e-3,
             "straight maneuver steering");
  ExpectNear(control.cross_track_error_m, 0.0, 1.0e-3,
             "straight maneuver cross-track error");
  ExpectNear(control.heading_error_deg, 0.0, 1.0e-3,
             "straight maneuver heading error");
  ExpectTrue(control.activation_seeded,
             "first command should seed rate limit from measured steer");
}

void TestTrackerScalesElkaHeadingGain() {
  Frame frame = BuildTrackerTestFrame(0.0);
  SelectedTrajectory plan;
  plan.valid = true;
  plan.dynamics_valid = true;
  plan.source = RiskType::EGO_ROAD_DEPARTURE;
  const double heading = std::atan2(0.2, 2.0);
  for (int i = 0; i <= 10; ++i) {
    ResponseTrajectoryPoint point;
    point.x = 2.0 * i;
    point.y = 0.2 * i;
    point.theta = heading;
    point.s = std::hypot(2.0, 0.2) * i;
    point.relative_time = 0.5 * i;
    point.dynamics_valid = true;
    plan.points.emplace_back(point);
  }
  LateralEscapeConfig escape_config;
  ElkaConfig full;  // scale 1.0
  ElkaConfig half;
  half.heading_err_gain_scale = 0.5;
  LateralTracker tracker_full;
  LateralTracker tracker_half;
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load tracker conf for heading gain test: " + error);
  // Test gain scaling independently of the optional post-gain saturation.
  conf.clear_heading_steer_limit_scheduler();
  ExpectTrue(tracker_full.Init(conf) && tracker_half.Init(conf),
             "initialize trackers for heading gain test");
  const auto a = tracker_full.Evaluate(frame, plan, escape_config, full);
  const auto b = tracker_half.Evaluate(frame, plan, escape_config, half);
  ExpectTrue(a.tracking_valid && b.tracking_valid,
             "both heading gains keep tracking valid");
  ExpectNear(a.heading_err_gain, 1.0, 1e-9, "base heading gain");
  ExpectNear(b.heading_err_gain, 0.5, 1e-9, "ELKA heading gain is scaled");
  ExpectTrue(std::fabs(b.stanley_steering_deg) <
                 0.6 * std::fabs(a.stanley_steering_deg),
             "halved heading gain lowers the Stanley demand");

  // ELKA-only: the same scale must not change another lateral maneuver.
  plan.source = RiskType::UNKNOWN;
  LateralTracker tracker_other;
  const auto c = tracker_other.Evaluate(frame, plan, escape_config, half);
  ExpectNear(c.heading_err_gain, 1.0, 1e-9,
             "heading scale is ELKA-only");
}

void TestTrackerPreviewUsesEgoSpeedInsteadOfRelativeTime() {
  Frame frame = BuildTrackerTestFrame(0.0);
  SelectedTrajectory plan;
  plan.valid = true;
  plan.dynamics_valid = true;
  plan.trajectory_id = 7;
  for (int i = 0; i <= 20; ++i) {
    ResponseTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = (i >= 18) ? 1.2 : 0.0;
    point.s = point.x;
    point.relative_time = 0.1 * i;
    point.dynamics_valid = true;
    plan.points.emplace_back(point);
  }
  LateralEscapeConfig escape_config;
  LateralTracker tracker;
  const auto control = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "path-distance preview should still track");
  ExpectNear(control.preview_time_sec, 0.3, 1.0e-6,
             "preview table is constant 0.3s");
  ExpectNear(control.target_x, 0.6, 1.0e-6,
             "2 m/s ego speed and 0.3s preview should select 0.6m, not t=1s at 10m");
  ExpectTrue(std::fabs(control.preview_heading_error_deg) < 5.0,
             "distance preview should not jump to the turned last point");
}

void TestTrackerPreviewIgnoresMissingOrInvalidRelativeTime() {
  Frame frame = BuildTrackerTestFrame(0.0);
  SelectedTrajectory plan;
  plan.valid = true;
  plan.dynamics_valid = true;
  plan.trajectory_id = 8;
  for (int i = 0; i <= 20; ++i) {
    ResponseTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = (i >= 18) ? 1.2 : 0.0;
    point.s = point.x;
    point.relative_time = 0.0;
    point.dynamics_valid = true;
    plan.points.emplace_back(point);
  }
  LateralEscapeConfig escape_config;
  LateralTracker tracker;
  const auto control = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "path without relative_time should still track");
  ExpectNear(control.target_x, 0.6, 1.0e-6,
             "all-zero relative_time must not select the last path point");
  ExpectNear(control.feedforward_steering_deg, 0.0, 1.0e-6,
             "distant turn must not cause premature steering");
  for (std::size_t i = 0; i < plan.points.size(); ++i) {
    plan.points[i].relative_time = i % 2 == 0
        ? std::numeric_limits<double>::quiet_NaN() : -100.0 * i;
    plan.points[i].v = 100.0;
  }
  tracker.Reset();
  const auto invalid_time_control = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(invalid_time_control.tracking_valid,
             "path preview does not require usable point timestamps");
  ExpectNear(invalid_time_control.target_x, control.target_x, 1.0e-6,
             "point timing and planned speed must not change preview distance");
}

void TestTrackerPreviewInterpolatesAlongPathFromEgoProjection() {
  Frame frame = BuildTrackerTestFrame(0.0);
  frame.mutable_ego_model()->state.loc_x = 1.5;
  SelectedTrajectory plan;
  plan.valid = true;
  for (const auto& xy : std::vector<geom::Point2D>{
           {0.0, 0.0}, {3.0, 0.0}, {3.0, 4.0}, {3.0, 4.0}, {3.0, 10.0}}) {
    ResponseTrajectoryPoint point;
    point.x = xy.x;
    point.y = xy.y;
    // Leave both s and relative_time unset: only geometry is needed.
    plan.points.push_back(point);
  }
  LateralTracker tracker;
  LateralEscapeConfig escape_config;
  auto control = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(control.tracking_valid, "sparse path should be trackable");
  ExpectNear(control.target_x, 2.1, 1.0e-6,
             "0.6m preview from x=1.5 stays on the first segment");
  ExpectNear(control.target_y, 0.0, 1.0e-6,
             "0.3s preview at 2 m/s does not yet reach the bend");
  ExpectTrue(control.target_point_index == 0,
             "interpolated target index identifies its starting vertex");

  frame.mutable_ego_model()->chassis.speed_mps = 7.0;
  tracker.Reset();
  control = tracker.Evaluate(frame, plan, escape_config);
  ExpectNear(control.target_x, 3.0, 1.0e-6,
             "2.1m preview reaches the vertical segment");
  ExpectNear(control.target_y, 0.6, 1.0e-6,
             "distance traversal should skip remaining first-segment length");

  frame.mutable_ego_model()->chassis.speed_mps = 0.0;
  tracker.Reset();
  control = tracker.Evaluate(frame, plan, escape_config);
  ExpectNear(control.target_x, 1.5, 1.0e-6,
             "zero speed preview should remain at the ego projection");
  ExpectNear(control.target_y, 0.0, 1.0e-6, "zero speed preview y");

  frame.mutable_ego_model()->chassis.speed_mps = 50.0;
  tracker.Reset();
  control = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(!control.tracking_valid &&
                 control.rejection_reason.find("forward coverage") != std::string::npos,
             "preview beyond the path end rejects the depleted trajectory");
}

void TestTrackerPreviewInterpolatesHeadingAcrossPi() {
  Frame frame = BuildTrackerTestFrame(0.0);
  frame.mutable_ego_model()->state.loc_x = -5.0;
  frame.mutable_ego_model()->state.loc_heading = M_PI;
  SelectedTrajectory plan;
  plan.valid = true;
  ResponseTrajectoryPoint point;
  point.theta = 179.0 * M_PI / 180.0;
  plan.points.push_back(point);
  point.x = -10.0;
  point.theta = -179.0 * M_PI / 180.0;
  plan.points.push_back(point);
  LateralTracker tracker;
  const auto control = tracker.Evaluate(frame, plan, LateralEscapeConfig{});
  ExpectTrue(control.tracking_valid, "heading wrap path should be trackable");
  ExpectNear(control.target_x, -5.6, 1.0e-6, "heading wrap preview position");
  ExpectNear(control.target_heading, -179.88 * M_PI / 180.0, 1.0e-3,
             "heading interpolation should use the short arc across pi");
  const double expected_preview_heading_error_deg =
      geometry::NormalizeAngle(M_PI - control.target_heading) * 180.0 / M_PI;
  ExpectNear(control.preview_heading_error_deg,
             expected_preview_heading_error_deg, 1.0e-6,
             "heading feedback is ego heading vs preview reference heading");
}

void TestTrackerPreviewHeadingErrorUsesEgoVersusLookahead() {
  Frame frame = BuildTrackerTestFrame(0.0);
  frame.mutable_ego_model()->state.loc_heading = 10.0 * M_PI / 180.0;
  LateralEscapeConfig escape_config;
  LateralTracker tracker;
  const auto control =
      tracker.Evaluate(frame, BuildTrackerTestTrajectory(), escape_config);
  ExpectTrue(control.tracking_valid,
             "ego heading offset on a straight path should still track");
  ExpectNear(control.heading_error_deg, 10.0, 1.0e-3,
             "nearest-point heading error is ego vs current reference");
  ExpectNear(control.preview_heading_error_deg, 10.0, 1.0e-3,
             "heading feedback is ego vs preview reference, not path vs preview");
}

void TestTrackerCommandsSteerOnLateralOffset() {
  LateralEscapeConfig escape_config;
  LateralTracker tracker;

  Frame offset_frame = BuildTrackerTestFrame(3.0);
  auto plan = BuildTrackerTestTrajectory();
  const auto offset_control =
      tracker.Evaluate(offset_frame, plan, escape_config);
  ExpectTrue(offset_control.evaluated && offset_control.tracking_valid,
             "stanley should keep tracking with a large cross-track error");
  ExpectTrue(std::fabs(offset_control.limited_steering_deg) > 1.0e-3,
             "offset pose should request a non-zero stanley steer");
}

void TestTrackerSeedsRateLimitFromMeasuredSteer() {
  constexpr double kDegToRad = M_PI / 180.0;
  constexpr double kMeasuredSteerDeg = 100.0;
  LateralEscapeConfig escape_config;
  LateralTracker tracker;

  Frame frame = BuildTrackerTestFrame(0.0);
  frame.mutable_ego_model()->chassis.steer_angle_rad =
      kMeasuredSteerDeg * kDegToRad;
  const auto control =
      tracker.Evaluate(frame, BuildTrackerTestTrajectory(), escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "first active frame should still track");
  ExpectTrue(control.limited_steering_deg > 40.0,
             "first command must rate-limit from the current wheel, not 0");
  ExpectTrue(control.limited_steering_deg < kMeasuredSteerDeg,
             "first command should start closing toward the stanley target");
}

void TestTrackerHoldsSteerWhenStopped() {
  constexpr double kDegToRad = M_PI / 180.0;
  constexpr double kHeldSteerDeg = 80.0;
  LateralEscapeConfig escape_config;
  LateralTracker tracker;

  Frame frame = BuildTrackerTestFrame(3.0);
  frame.mutable_ego_model()->state.speed_mps = 0.05;
  frame.mutable_ego_model()->chassis.speed_mps = 0.05;
  frame.mutable_ego_model()->chassis.steer_angle_rad =
      kHeldSteerDeg * kDegToRad;
  auto plan = BuildTrackerTestTrajectory();
  const auto first = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(first.evaluated && first.tracking_valid,
             "standstill first frame should stay valid");
  ExpectNear(first.limited_steering_deg, kHeldSteerDeg, 1.0e-3,
             "activation while stopped should hold the current wheel");

  const auto second = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(second.evaluated && second.tracking_valid,
             "standstill second frame should stay valid");
  ExpectNear(second.limited_steering_deg, kHeldSteerDeg, 1.0e-3,
             "standstill must not keep turning the wheel");
}

SelectedTrajectory BuildConstantKappaArc(double kappa, double length_m,
                                         double step_m) {
  SelectedTrajectory plan;
  plan.valid = true;
  plan.dynamics_valid = true;
  plan.trajectory_id = 99;
  const double radius = 1.0 / kappa;
  const int count = static_cast<int>(std::ceil(length_m / step_m));
  for (int i = 0; i <= count; ++i) {
    const double s = step_m * i;
    const double theta = kappa * s;
    ResponseTrajectoryPoint point;
    point.x = radius * std::sin(theta);
    point.y = radius * (1.0 - std::cos(theta));
    point.theta = theta;
    point.s = s;
    point.v = 2.0;
    point.curvature = kappa;
    point.dynamics_valid = true;
    plan.points.emplace_back(point);
  }
  return plan;
}

void TestTrackerCurvatureFeedforwardCanBeDisabled() {
  constexpr double kKappa = 0.02;
  LateralEscapeConfig escape_config;
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load stanley conf to disable curvature feedforward: " + error);
  conf.set_enable_curvature_feedforward(false);
  LateralTracker tracker;
  ExpectTrue(tracker.Init(conf), "init tracker with curvature feedforward off");
  const auto control = tracker.Evaluate(
      BuildTrackerTestFrame(0.0), BuildConstantKappaArc(kKappa, 20.0, 1.0),
      escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "constant-kappa arc should be trackable");
  ExpectNear(control.curvature_feedforward_steering_deg, 0.0, 1.0e-6,
             "curvature feedforward stays off when disabled");
}

void TestTrackerCurvatureFeedforwardWhenEnabled() {
  constexpr double kKappa = 0.02;
  constexpr double kRadToDeg = 180.0 / M_PI;
  LateralEscapeConfig escape_config;
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load stanley conf for curvature feedforward test: " + error);
  conf.set_enable_curvature_feedforward(true);
  LateralTracker tracker;
  ExpectTrue(tracker.Init(conf), "init tracker with curvature feedforward");
  const auto control = tracker.Evaluate(
      BuildTrackerTestFrame(0.0), BuildConstantKappaArc(kKappa, 20.0, 1.0),
      escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "enabled curvature feedforward should still track");

  double wheelbase_m = 5.0;
  double steer_ratio = 0.0;
  ResolveTestVehicleParams(escape_config, &wheelbase_m, &steer_ratio);
  const double l0 = conf.curvature_feedforward_wheel_base() > 1.0e-6
                        ? conf.curvature_feedforward_wheel_base()
                        : wheelbase_m;
  const double effective_wheelbase_m =
      ControlStyleWheelbase(l0, control.speed_mps, control.vehicle_mass_kg);
  ExpectNear(control.curvature_feedforward_wheelbase_m, effective_wheelbase_m,
             1.0e-4, "curvature L should follow stanley L0 and mass/speed map");
  const double expected =
      std::atan(effective_wheelbase_m * kKappa) * steer_ratio * kRadToDeg;
  ExpectNear(control.curvature_feedforward_steering_deg, expected, 1.0e-3,
             "enabled curvature feedforward should be atan(L_eff*kappa)*ratio");
}

void TestTrackerCurvatureFeedforwardUsesPreviewPoint() {
  constexpr double kAheadKappa = 0.04;
  constexpr double kRadToDeg = 180.0 / M_PI;
  LateralEscapeConfig escape_config;
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load stanley conf for preview-kappa test: " + error);
  conf.set_enable_curvature_feedforward(true);
  conf.set_curvature_feedforward_preview_time(0.5);
  LateralTracker tracker;
  ExpectTrue(tracker.Init(conf), "init tracker with 0.5s curvature preview");

  SelectedTrajectory plan;
  plan.valid = true;
  plan.dynamics_valid = true;
  plan.trajectory_id = 100;
  for (int i = 0; i <= 20; ++i) {
    ResponseTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.v = 2.0;
    point.curvature = (i >= 1) ? kAheadKappa : 0.0;
    point.dynamics_valid = true;
    plan.points.emplace_back(point);
  }
  const auto control =
      tracker.Evaluate(BuildTrackerTestFrame(0.0), plan, escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "preview-kappa path should be trackable");
  ExpectNear(control.target_curvature, 0.0, 1.0e-6,
             "matched reference curvature stays at the current point");
  ExpectNear(control.curvature_feedforward_preview_time_sec, 0.5, 1.0e-6,
             "preview time comes from conf");
  ExpectNear(control.curvature_feedforward_kappa, kAheadKappa, 1.0e-6,
             "2 m/s * 0.5s should sample kappa 1m ahead, not the match point");

  double wheelbase_m = 5.0;
  double steer_ratio = 0.0;
  ResolveTestVehicleParams(escape_config, &wheelbase_m, &steer_ratio);
  const double l0 = conf.curvature_feedforward_wheel_base() > 1.0e-6
                        ? conf.curvature_feedforward_wheel_base()
                        : wheelbase_m;
  const double effective_wheelbase_m =
      ControlStyleWheelbase(l0, control.speed_mps, control.vehicle_mass_kg);
  const double expected =
      std::atan(effective_wheelbase_m * kAheadKappa) * steer_ratio * kRadToDeg;
  ExpectNear(control.curvature_feedforward_steering_deg, expected, 1.0e-3,
             "feedforward must use the 0.5s-ahead kappa");
}

void SetTrackerTermLimit(deepway::control::GainScheduler* table,
                         double low_value, double high_value) {
  table->clear_scheduler();
  auto* low = table->add_scheduler();
  low->set_speed(0.0);
  low->set_ratio(low_value);
  auto* high = table->add_scheduler();
  high->set_speed(100.0);
  high->set_ratio(high_value);
}

void TestTrackerIndependentTermLimits() {
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load conf for term limits: " + error);
  conf.set_heading_steer_limit_curvature_scale(0.0);
  SetTrackerTermLimit(conf.mutable_heading_steer_limit_scheduler(), 30.0, 10.0);
  SetTrackerTermLimit(conf.mutable_lateral_error_input_limit_scheduler(), 0.5,
                      0.2);
  SetTrackerTermLimit(conf.mutable_steer_derivative_limit_scheduler(), 10.0,
                      2.0);
  for (double speed_kph : {0.0, 50.0, 100.0, 110.0}) {
    const double fraction = std::min(speed_kph, 100.0) / 100.0;
    for (double sign : {-1.0, 1.0}) {
      LateralTracker tracker;
      ExpectTrue(tracker.Init(conf), "init independent term limits");
      Frame frame = BuildTrackerTestFrame(sign * 10.0);
      frame.mutable_ego_model()->chassis.speed_mps = speed_kph / 3.6;
      frame.mutable_ego_model()->state.loc_heading = sign * 0.4;
      const auto plan = BuildTrackerTestTrajectory();
      auto control = tracker.Evaluate(frame, plan, LateralEscapeConfig{});
      ExpectTrue(control.tracking_valid, "limited feedback remains trackable");
      const double heading_limit = 30.0 - 20.0 * fraction;
      const double lateral_limit = 0.5 - 0.3 * fraction;
      const double damping_limit = 10.0 - 8.0 * fraction;
      ExpectNear(control.heading_steering_limit_deg, heading_limit, 1e-6,
                 "heading limit interpolates in kph and holds end value");
      ExpectNear(control.feedforward_steering_deg, -sign * heading_limit, 1e-6,
                 "post-gain heading saturates symmetrically in wheel deg");
      ExpectTrue(std::fabs(control.heading_steering_raw_deg) > heading_limit,
                 "heading input actually exceeds its limit");
      ExpectNear(control.lateral_error_input_limit_m, lateral_limit, 1e-6,
                 "cross-track INPUT limit interpolates in meters");
      ExpectNear(control.cross_track_error_m, sign * 10.0, 1e-6,
                 "measured error debug retains the unclipped meters");
      ExpectNear(control.lateral_error_input_m, sign * lateral_limit, 1e-6,
                 "cross-track input saturates symmetrically before atan2");
      double wheelbase_m = 5.0;
      double steer_ratio = 0.0;
      ResolveTestVehicleParams(LateralEscapeConfig{}, &wheelbase_m,
                               &steer_ratio);
      const double protected_speed =
          std::max(speed_kph / 3.6, conf.minimum_speed_protection());
      const double expected_feedback_deg =
          std::atan2(-control.lat_err_k * sign * lateral_limit,
                     protected_speed) *
          180.0 / M_PI * steer_ratio;
      ExpectNear(
          control.feedback_steering_deg, expected_feedback_deg, 1e-6,
          "feedback angle is computed from clipped meters, not angle-capped");
      ExpectNear(control.steer_d_term_deg, 0.0, 1e-6,
                 "first measured steer sample has no derivative kick");
      frame.mutable_ego_model()->chassis.steer_angle_rad =
          sign * 500.0 * M_PI / 180.0;
      control = tracker.Evaluate(frame, plan, LateralEscapeConfig{});
      ExpectNear(control.steer_d_term_raw_deg, -sign * 500.0 * conf.kd_steer(),
                 1e-6, "damping keeps original measured difference without dt");
      ExpectNear(control.steer_d_term_limit_deg, damping_limit, 1e-6,
                 "damping limit interpolates independently");
      ExpectNear(control.steer_d_term_deg, -sign * damping_limit, 1e-6,
                 "damping saturates symmetrically in wheel deg");
      ExpectNear(control.requested_steering_deg,
                 control.feedforward_steering_deg +
                     control.feedback_steering_deg +
                     control.lateral_integral_deg +
                     control.curvature_feedforward_steering_deg +
                     control.yaw_rate_feedback_deg + control.steer_d_term_deg,
                 1e-6, "only limited terms participate in steering sum");
      control = tracker.Evaluate(frame, plan, LateralEscapeConfig{});
      ExpectNear(control.steer_d_term_deg, 0.0, 1e-6,
                 "saturation must not freeze measured-steer history");
      tracker.Reset();
      control = tracker.Evaluate(frame, plan, LateralEscapeConfig{});
      ExpectNear(control.steer_d_term_raw_deg, 0.0, 1e-6,
                 "Reset clears derivative history");
    }
  }
}

void TestTrackerLateralErrorLimitBeforeGainLookup() {
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load conf for cross-track input test: " + error);
  SetTrackerTermLimit(conf.mutable_lateral_error_input_limit_scheduler(), 0.2,
                      0.2);
  // Make K(error) nonconstant so the test detects lookup with the raw error.
  for (auto& knot : *conf.mutable_lat_err_k_scheduler()->mutable_scheduler()) {
    knot.set_ratio(knot.error());
  }
  auto legacy_conf = conf;
  legacy_conf.clear_lateral_error_input_limit_scheduler();
  LateralTracker tracker;
  LateralTracker legacy;
  ExpectTrue(tracker.Init(conf) && legacy.Init(legacy_conf),
             "init cross-track input and legacy trackers");
  Frame frame = BuildTrackerTestFrame(2.0);
  frame.mutable_ego_model()->chassis.speed_mps = 10.0;
  const auto plan = BuildTrackerTestTrajectory();
  for (int i = 0; i < 2; ++i) {
    const auto control = tracker.Evaluate(frame, plan, LateralEscapeConfig{});
    const auto without = legacy.Evaluate(frame, plan, LateralEscapeConfig{});
    ExpectTrue(control.tracking_valid && without.tracking_valid,
               "cross-track error input remains trackable");
    ExpectNear(control.lateral_error_input_m, 0.2, 1e-6,
               "large measured error clamps to configured meters");
    ExpectNear(control.lat_err_k, 0.2, 1e-6,
               "gain scheduler uses clipped cross-track error");
    ExpectNear(without.lat_err_k, 0.5, 1e-6,
               "legacy gain lookup uses the original error");
    ExpectNear(control.lateral_integral_deg, without.lateral_integral_deg, 1e-6,
               "input limit does not change separate integral/reset behavior");
    ExpectNear(control.cross_track_error_m, 2.0, 1e-6,
               "debug measured error remains unclipped");
  }
}

void TestTrackerHeadingLimitCurvatureAllowance() {
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load conf for heading curvature limit: " + error);
  SetTrackerTermLimit(conf.mutable_heading_steer_limit_scheduler(), 6.0, 6.0);
  conf.set_heading_steer_limit_curvature_scale(0.3);
  Frame frame = BuildTrackerTestFrame(0.0);
  frame.mutable_ego_model()->state.loc_heading = 0.5;
  auto plan = BuildTrackerTestTrajectory();
  plan.points.back().curvature = -0.02;
  LateralTracker tracker;
  ExpectTrue(tracker.Init(conf), "init heading curvature allowance");
  const auto control = tracker.Evaluate(frame, plan, LateralEscapeConfig{});
  double wheelbase_m = 5.0;
  double steer_ratio = 0.0;
  ResolveTestVehicleParams(LateralEscapeConfig{}, &wheelbase_m, &steer_ratio);
  const double expected_limit =
      6.0 + 0.3 * std::atan(wheelbase_m * 0.02) * 180.0 / M_PI * steer_ratio;
  ExpectTrue(control.tracking_valid, "curvature limit path trackable");
  ExpectNear(
      control.heading_steering_limit_deg, expected_limit, 1e-6,
      "heading allowance uses max absolute path curvature and geometric L");
  ExpectNear(control.feedforward_steering_deg, -expected_limit, 1e-6,
             "heading output uses curvature-relaxed cap");
  auto legacy_conf = conf;
  legacy_conf.clear_heading_steer_limit_scheduler();
  LateralTracker legacy;
  ExpectTrue(legacy.Init(legacy_conf), "init without heading limit");
  const auto without = legacy.Evaluate(frame, plan, LateralEscapeConfig{});
  ExpectNear(control.curvature_feedforward_steering_deg,
             without.curvature_feedforward_steering_deg, 1e-6,
             "heading cap does not change curvature feedforward");
}

void TestTrackerTermLimitsOptionalAndZero() {
  deepway::control::StanleyControllerConf conf;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &conf, &error),
             "load conf for optional term limits: " + error);
  conf.clear_heading_steer_limit_scheduler();
  conf.clear_lateral_error_input_limit_scheduler();
  conf.clear_steer_derivative_limit_scheduler();
  Frame frame = BuildTrackerTestFrame(0.1);
  frame.mutable_ego_model()->state.loc_heading = 0.001;
  LateralTracker tracker;
  ExpectTrue(tracker.Init(conf), "legacy config without new fields accepted");
  auto control = tracker.Evaluate(frame, BuildTrackerTestTrajectory(),
                                  LateralEscapeConfig{});
  ExpectNear(control.heading_steering_limit_deg, -1.0, 1e-6,
             "absent heading table disables cap");
  ExpectNear(control.lateral_error_input_limit_m, -1.0, 1e-6,
             "absent cross-track table disables input limit");
  ExpectNear(control.steer_d_term_limit_deg, -1.0, 1e-6,
             "absent derivative table disables cap");
  ExpectNear(control.feedforward_steering_deg, control.heading_steering_raw_deg,
             1e-6, "unsaturated heading remains unchanged");
  ExpectNear(control.lateral_error_input_m, control.cross_track_error_m, 1e-6,
             "absent limit preserves the measured cross-track input");
  double wheelbase_m = 5.0;
  double steer_ratio = 0.0;
  ResolveTestVehicleParams(LateralEscapeConfig{}, &wheelbase_m, &steer_ratio);
  const double expected_feedback_deg =
      std::atan2(-control.lat_err_k * control.cross_track_error_m,
                 conf.minimum_speed_protection()) *
      180.0 / M_PI * steer_ratio;
  ExpectNear(control.feedback_steering_deg, expected_feedback_deg, 1e-6,
             "legacy cross-track formula remains unchanged");
  frame.mutable_ego_model()->chassis.steer_angle_rad = 0.2;
  control = tracker.Evaluate(frame, BuildTrackerTestTrajectory(),
                             LateralEscapeConfig{});
  ExpectNear(control.steer_d_term_deg, -0.2 * 180.0 / M_PI * conf.kd_steer(),
             1e-6, "legacy damping remains unchanged");
  // With small errors, enabled limits must preserve each term and final output.
  auto limited_conf = conf;
  SetTrackerTermLimit(limited_conf.mutable_heading_steer_limit_scheduler(),
                      10.0, 10.0);
  SetTrackerTermLimit(
      limited_conf.mutable_lateral_error_input_limit_scheduler(), 0.5, 0.5);
  SetTrackerTermLimit(limited_conf.mutable_steer_derivative_limit_scheduler(),
                      10.0, 10.0);
  // Match the initial heading used by the legacy tracker above.
  Frame matched_frame = BuildTrackerTestFrame(0.1);
  matched_frame.mutable_ego_model()->state.loc_heading = 0.001;
  LateralTracker matched;
  ExpectTrue(matched.Init(limited_conf), "init matching small-error tracker");
  matched.Evaluate(matched_frame, BuildTrackerTestTrajectory(),
                   LateralEscapeConfig{});
  matched_frame.mutable_ego_model()->chassis.steer_angle_rad = 0.2;
  const auto unchanged = matched.Evaluate(
      matched_frame, BuildTrackerTestTrajectory(), LateralEscapeConfig{});
  ExpectTrue(unchanged.tracking_valid,
             "non-saturating term limits remain valid");
  ExpectNear(unchanged.requested_steering_deg, control.requested_steering_deg,
             1e-6, "enabled limits do not change an unsaturated sum");
  ExpectNear(unchanged.limited_steering_deg, control.limited_steering_deg, 1e-6,
             "enabled limits preserve final rate-limited output");
  SetTrackerTermLimit(conf.mutable_heading_steer_limit_scheduler(), 0.0, 0.0);
  conf.set_heading_steer_limit_curvature_scale(0.0);
  SetTrackerTermLimit(conf.mutable_lateral_error_input_limit_scheduler(), 0.0,
                      0.0);
  SetTrackerTermLimit(conf.mutable_steer_derivative_limit_scheduler(), 0.0,
                      0.0);
  LateralTracker suppressed;
  ExpectTrue(suppressed.Init(conf), "zero term limits accepted");
  suppressed.Evaluate(frame, BuildTrackerTestTrajectory(),
                      LateralEscapeConfig{});
  frame.mutable_ego_model()->chassis.steer_angle_rad = -0.2;
  control = suppressed.Evaluate(frame, BuildTrackerTestTrajectory(),
                                LateralEscapeConfig{});
  ExpectNear(control.feedforward_steering_deg, 0.0, 1e-6, "zero heading cap");
  ExpectNear(control.feedback_steering_deg, 0.0, 1e-6, "zero cross-track cap");
  ExpectNear(control.steer_d_term_deg, 0.0, 1e-6, "zero damping cap");
}

void TestTrackerRejectsInvalidTermLimitConfig() {
  deepway::control::StanleyControllerConf base;
  std::string error;
  ExpectTrue(LoadStanleyControllerConf("", "", &base, &error),
             "load conf for invalid term limits: " + error);
  for (int term = 0; term < 3; ++term) {
    for (int invalid = 0; invalid < 7; ++invalid) {
      auto conf = base;
      auto* table = term == 0 ? conf.mutable_heading_steer_limit_scheduler()
                    : term == 1
                        ? conf.mutable_lateral_error_input_limit_scheduler()
                        : conf.mutable_steer_derivative_limit_scheduler();
      SetTrackerTermLimit(table, 10.0, 5.0);
      switch (invalid) {
        case 0:
          table->clear_scheduler();
          break;
        case 1:
          table->mutable_scheduler()->RemoveLast();
          break;
        case 2:
          table->mutable_scheduler(1)->set_speed(0.0);
          break;
        case 3:
          table->mutable_scheduler(0)->set_speed(-1.0);
          break;
        case 4:
          table->mutable_scheduler(0)->set_ratio(-1.0);
          break;
        case 5:
          table->mutable_scheduler(1)->set_ratio(
              std::numeric_limits<double>::quiet_NaN());
          break;
        case 6:
          table->mutable_scheduler(1)->set_speed(
              std::numeric_limits<double>::infinity());
          break;
      }
      LateralTracker tracker;
      ExpectTrue(!tracker.Init(conf), "invalid term limit table rejected");
      ExpectTrue(tracker.Init(base),
                 "valid initialization can retry after failure");
    }
  }
  for (double scale : {-0.1, std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()}) {
    auto conf = base;
    conf.set_heading_steer_limit_curvature_scale(scale);
    LateralTracker tracker;
    ExpectTrue(!tracker.Init(conf), "invalid heading curvature scale rejected");
  }
}

void AddSeverityFrontEvidence(Frame* frame, RiskSeverity severity) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = severity;
  ObstacleCollisionDetails details;
  details.direction = RiskDirection::FRONT;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void AddCriticalFrontEvidence(Frame* frame) {
  AddSeverityFrontEvidence(frame, RiskSeverity::CRITICAL);
}

void TestTrajectoryTrackingBuildsAndLimitsCandidateAction() {
  Frame frame;
  auto* ego_model = frame.mutable_ego_model();
  ego_model->has_capability_limits = true;
  auto* limits = &ego_model->capability_limits;
  limits->valid = true;
  limits->min_allowed_decelerate_mps2 = -2.0;
  limits->max_allowed_decelerate_mps2 = 0.0;

  auto* selected =
      frame.mutable_safety_codriver_model()->action_workspace
          .mutable_selected_trajectory();
  selected->valid = true;
  selected->type = ResponseTrajectoryType::BRAKE;
  selected->trajectory_id = 42;
  selected->severity = RiskSeverity::CRITICAL;
  selected->source = RiskType::FRONT_VEHICLE;
  selected->target_id = "obstacle/42";
  selected->deceleration_mps2 = 4.0;
  selected->reason = "test braking trajectory";
  AddCriticalFrontEvidence(&frame);

  GuardianOutput output;
  TrajectoryTrackingTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "trajectory tracking task should execute");
  ExpectTrue(output.emergency_brake_required && output.decelerate_isvalid,
             "missing trace ID should not block candidate brake output");
  ExpectTrue(output.selected_trajectory_id == 42,
             "trajectory ID should remain available for tracing");
  ExpectNear(output.decelerate, -2.0, 1.0e-9,
             "candidate output should respect ego capability limit");
}

void TestTrajectoryTrackingHoldsWithoutImminentRisk() {
  Frame frame;
  auto* selected = frame.mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  selected->valid = true;
  selected->type = ResponseTrajectoryType::BRAKE;
  selected->deceleration_mps2 = 4.0;
  selected->severity = RiskSeverity::WARNING;
  selected->reason = "should not emit without imminent risk";
  AddSeverityFrontEvidence(&frame, RiskSeverity::WARNING);

  GuardianOutput output;
  output.emergency_brake_required = true;
  output.decelerate_isvalid = true;
  output.decelerate = -3.0;
  TrajectoryTrackingTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "tracking without imminent risk should execute");
  ExpectTrue(output.reason.find("no risk at or above imminent") !=
                 std::string::npos,
             "tracking should report the severity gate");
  ExpectTrue(output.state == GuardianState::OBSERVE &&
                 !output.decelerate_isvalid && !output.steering_isvalid &&
                 !output.emergency_brake_required &&
                 !output.emergency_steering_required,
             "severity<IMMINENT must not emit lon/lat action");
  ExpectTrue(!frame.safety_codriver_model()
                  .trajectory_tracking_control.evaluated,
             "severity<IMMINENT must not run lateral tracking");
}

void TestTrajectoryTrackingEmitsOnImminentRisk() {
  Frame frame;
  auto* ego_model = frame.mutable_ego_model();
  ego_model->has_capability_limits = true;
  auto* limits = &ego_model->capability_limits;
  limits->valid = true;
  limits->min_allowed_decelerate_mps2 = -5.0;
  limits->max_allowed_decelerate_mps2 = 0.0;
  auto* selected = frame.mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  selected->valid = true;
  selected->type = ResponseTrajectoryType::BRAKE;
  selected->deceleration_mps2 = 4.0;
  selected->severity = RiskSeverity::IMMINENT;
  AddSeverityFrontEvidence(&frame, RiskSeverity::IMMINENT);

  GuardianOutput output;
  TrajectoryTrackingTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "tracking with imminent risk should execute");
  ExpectTrue(output.decelerate_isvalid && output.emergency_brake_required,
             "severity>=IMMINENT should emit longitudinal brake");
  ExpectNear(output.decelerate, -4.0, 1.0e-9,
             "imminent risk should keep the selected brake command");
}

void TestTrajectoryTrackingClearsCandidateWithoutAction() {
  Frame frame;
  GuardianOutput output;
  output.emergency_brake_required = true;
  output.emergency_steering_required = true;
  output.decelerate_isvalid = true;
  output.steering_isvalid = true;
  output.decelerate = -3.0;
  output.steering = 100.0;
  output.steering_rate = 50.0;

  TrajectoryTrackingTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "tracking task without trajectory should execute");
  ExpectTrue(!output.emergency_brake_required &&
                 !output.emergency_steering_required &&
                 !output.decelerate_isvalid && !output.steering_isvalid,
             "missing selected trajectory should keep candidate action off");
  ExpectTrue(output.state == GuardianState::OBSERVE,
             "missing selected trajectory should stay in OBSERVE");
  ExpectNear(output.decelerate, 0.0, 1.0e-9,
             "missing trajectory should clear deceleration");
  ExpectNear(output.steering, 0.0, 1.0e-9,
             "missing trajectory should clear steering");
  ExpectNear(output.steering_rate, 0.0, 1.0e-9,
             "missing trajectory should clear steering rate");
}

void TestFilterForceIncludesPrimaryTarget() {
  WorldModel world_model;
  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle far_primary;
  far_primary.id = 99;
  far_primary.x = 80.0;
  far_primary.y = 0.0;
  far_primary.heading = 0.0;
  far_primary.length = 4.0;
  far_primary.width = 1.8;
  far_primary.is_static = true;
  world_model.processed_prediction_obstacles.push_back(far_primary);

  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.0;
  ego_geometry.ego_front_offset_m = 2.0;
  ego_geometry.ego_rear_offset_m = 1.0;
  LateralEscapeConfig escape_config;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.8;
  const std::vector<WorldModelTrajectoryPoint> trajectory = {
      MakeTrajectoryPoint(0.0, 0.0, 0.0, 0.0),
      MakeTrajectoryPoint(10.0, 0.0, 10.0, 1.0)};
  const auto collected = CollectLateralEscapeObstaclePolygons(world_model, SafetyGuardianConfig{});
  const auto without = FilterLateralEscapeObstaclePolygonsForSearch(
      collected, trajectory, escape_config, ego_geometry);
  ExpectTrue(without.empty(),
             "far primary should be filtered without force-include");
  const auto with = FilterLateralEscapeObstaclePolygonsForSearch(
      collected, trajectory, escape_config, ego_geometry, "99");
  ExpectTrue(with.size() == 1 && with.front().source_id == "99",
             "force-include must keep MotionPlanner primary target");
}

void TestFilterDelaysAlreadyOverlappingCurrentEgo() {
  WorldModel world_model;
  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle squeezer = MakeObstacle(99991, 0.2, -2.8, 8.0, 2.5);
  squeezer.is_static = false;
  squeezer.vx = 12.0;
  CacheConstantVelocityPrediction(&squeezer);
  world_model.processed_prediction_obstacles.push_back(squeezer);
  WorldModelObstacle ahead = MakeObstacle(7, 20.0, 0.0, 4.0, 2.0);
  ahead.is_static = true;
  world_model.processed_prediction_obstacles.push_back(ahead);

  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.275;
  ego_geometry.ego_front_offset_m = 6.521;
  ego_geometry.ego_rear_offset_m = 1.454;
  ego_geometry.collision_buffer_m = 0.2;
  LateralEscapeConfig escape_config;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.8;
  const std::vector<WorldModelTrajectoryPoint> trajectory = {
      MakeTrajectoryPoint(0.0, 0.0, 0.0, 0.0),
      MakeTrajectoryPoint(10.0, 0.0, 10.0, 1.0)};
  const auto collected =
      CollectLateralEscapeObstaclePolygons(world_model, SafetyGuardianConfig{});
  ExpectTrue(collected.size() == 2,
             "scene should collect overlapping squeezer and ahead obstacle");
  const auto filtered = FilterLateralEscapeObstaclePolygonsForSearch(
      collected, trajectory, escape_config, ego_geometry);
  ExpectTrue(filtered.size() == 2 && filtered.front().source_id == "99991",
             "t=0 overlapping squeezer should remain in search");
  if (filtered.size() == 2) {
    ExpectNear(filtered.front().collision_check_start_time_sec, 1.0, 1e-9,
               "current-overlap target is checked from 1 s");
    ExpectNear(filtered.back().collision_check_start_time_sec, 0.0, 1e-9,
               "ordinary target is checked from 0 s");
  }
  const auto force_kept = FilterLateralEscapeObstaclePolygonsForSearch(
      collected, trajectory, escape_config, ego_geometry, "99991");
  ExpectTrue(force_kept.size() == 2 &&
                 force_kept.front().collision_check_start_time_sec == 1.0,
             "force-include preserves the delayed current-overlap target");
}

void TestSearchPeelsAwayFromAlreadyOverlappingSqueezer() {
  WorldModel world_model;
  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle squeezer = MakeObstacle(99991, 0.2, -2.8, 8.0, 2.5);
  squeezer.is_static = false;
  squeezer.vx = 12.0;
  CacheConstantVelocityPrediction(&squeezer);
  world_model.processed_prediction_obstacles.push_back(squeezer);

  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.275;
  ego_geometry.ego_front_offset_m = 6.521;
  ego_geometry.ego_rear_offset_m = 1.454;
  ego_geometry.collision_buffer_m = 0.2;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 30.0;
  escape_config.candidate_collision_horizon_sec = -1.0;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.1;
  const auto trajectory = BuildStraightTrajectory();
  const auto collected =
      CollectLateralEscapeObstaclePolygons(world_model, SafetyGuardianConfig{});
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto filtered = FilterLateralEscapeObstaclePolygonsForSearch(
      collected, trajectory, escape_config, ego_geometry);
  ExpectTrue(filtered.size() == 1 &&
                 filtered.front().collision_check_start_time_sec == 1.0,
             "overlapping squeezer stays in search with a 1 s start");
  LateralEscapeSideDebug left_debug;
  const auto left = EvaluateBestLateralEscapeOption(
      world_model, trajectory, filtered, escape_config, ego_geometry, 1,
      deadline, &left_debug, nullptr);
  ExpectTrue(left.valid,
             "left peel-away should succeed when the target clears after 1 s");
  ExpectTrue(left.lateral_shift_m > 0.0,
             "left peel-away should pick a positive offset");
}

void TestCollectDelaysT0CollisionInfoSqueezer() {
  WorldModel world_model;
  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle squeezer = MakeObstacle(99991, 1.28, -3.08, 8.0, 2.5);
  squeezer.is_static = false;
  squeezer.vx = 11.56;
  squeezer.collision_info.has_collision = true;
  squeezer.collision_info.ttc_sec = 0.0;
  squeezer.collision_info.path_s = 0.0;
  CacheConstantVelocityPrediction(&squeezer);
  squeezer.collision_prediction_trajectories.push_back(
      squeezer.collision_prediction_trajectories.front());
  world_model.processed_prediction_obstacles.push_back(squeezer);
  WorldModelObstacle ahead = MakeObstacle(14309, 16.08, 3.69, 4.93, 1.89);
  ahead.is_static = false;
  ahead.vx = 15.12;
  world_model.processed_prediction_obstacles.push_back(ahead);

  const auto collected =
      CollectLateralEscapeObstaclePolygons(world_model, SafetyGuardianConfig{});
  ExpectTrue(collected.size() == 3 && collected.front().source_id == "99991",
             "t=0 collision_info squeezer should enter escape search");
  if (collected.size() == 3) {
    ExpectNear(collected.front().collision_check_start_time_sec, 1.0, 1e-9,
               "t=0 collision_info target is checked from 1 s");
    ExpectNear(collected[1].collision_check_start_time_sec, 1.0, 1e-9,
               "all selected predictions inherit the 1 s check start");
    ExpectNear(collected.back().collision_check_start_time_sec, 0.0, 1e-9,
               "ordinary collected target is checked from 0 s");
  }
}

void TestCollectDelaysT0CollisionInfoOcc() {
  WorldModel world;
  world.has_processed_occ_polygons = true;
  auto occ = MakeOccBox(0.0, 0.0, 1.0, 1.0);
  occ.is_static = true;
  occ.collision_info.has_collision = true;
  occ.collision_info.ttc_sec = 0.0;
  world.processed_occ_polygons.push_back(occ);
  SafetyGuardianConfig config;
  config.lateral_escape.search_candidate_occ_enabled = true;
  const auto collected = CollectLateralEscapeObstaclePolygons(world, config);
  ExpectTrue(collected.size() == 1 &&
                 collected.front().collision_check_start_time_sec == 1.0,
             "t=0 OCC collision target is kept and checked from 1 s");
}

void TestSearchPeelsAwayFromT0CollisionInfoNearMissSqueezer() {
  WorldModel world_model;
  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle squeezer = MakeObstacle(99991, 1.28, -3.08, 8.0, 2.5);
  squeezer.is_static = false;
  squeezer.vx = 11.56;
  CacheConstantVelocityPrediction(&squeezer);
  squeezer.collision_info.has_collision = true;
  squeezer.collision_info.ttc_sec = 0.0;
  squeezer.collision_info.path_s = 0.0;
  world_model.processed_prediction_obstacles.push_back(squeezer);

  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.275;
  ego_geometry.ego_front_offset_m = 6.521;
  ego_geometry.ego_rear_offset_m = 1.454;
  ego_geometry.collision_buffer_m = 0.3;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 30.0;
  escape_config.candidate_collision_horizon_sec = -1.0;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.1;
  const auto trajectory = BuildStraightTrajectory();
  SafetyGuardianConfig config;
  config.ego_geometry = ego_geometry;
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.2;
  const auto collected =
      CollectLateralEscapeObstaclePolygons(world_model, config);
  ExpectTrue(collected.size() == 1 &&
                 collected.front().collision_check_start_time_sec == 1.0,
             "near-miss t=0 collision_info squeezer is checked from 1 s");
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  LateralEscapeSideDebug left_debug;
  const auto left = EvaluateBestLateralEscapeOption(
      world_model, trajectory, collected, escape_config, ego_geometry, 1,
      deadline, &left_debug, nullptr);
  ExpectTrue(left.valid,
             "left peel-away should succeed when the t=0 squeezer clears");
  ExpectTrue(left.lateral_shift_m > 0.0 && left.lateral_shift_m < 1.0,
             "left peel-away should take a small offset, not a 3.6m lane jump");
}

void TestSearchDelaysT0OverlappingSqueezerWithoutFilter() {
  WorldModel world_model;
  world_model.has_processed_prediction_obstacles = true;
  WorldModelObstacle squeezer = MakeObstacle(99991, 0.2, -2.8, 8.0, 2.5);
  squeezer.is_static = false;
  squeezer.vx = 12.0;
  CacheConstantVelocityPrediction(&squeezer);
  world_model.processed_prediction_obstacles.push_back(squeezer);

  EgoGeometryConfig ego_geometry;
  ego_geometry.ego_half_width_m = 1.275;
  ego_geometry.ego_front_offset_m = 6.521;
  ego_geometry.ego_rear_offset_m = 1.454;
  ego_geometry.collision_buffer_m = 0.2;
  LateralEscapeConfig escape_config;
  escape_config.max_consider_path_s_m = 30.0;
  escape_config.candidate_collision_horizon_sec = -1.0;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.1;
  const auto trajectory = BuildStraightTrajectory();
  const auto collected =
      CollectLateralEscapeObstaclePolygons(world_model, SafetyGuardianConfig{});
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  LateralEscapeSideDebug left_debug;
  const auto left = EvaluateBestLateralEscapeOption(
      world_model, trajectory, collected, escape_config, ego_geometry, 1,
      deadline, &left_debug, nullptr);
  ExpectTrue(left.valid,
             "left search delays a t=0 overlap and checks the later path");
  ExpectTrue(left.lateral_shift_m > 0.0,
             "left search should still pick a positive offset");
}

void TestInitialOverlapCheckStartsAtOneSecond() {
  LateralEscapeConfig config;
  config.dynamics_validation_enabled = false;
  config.max_consider_path_s_m = 40.0;
  config.candidate_collision_horizon_sec = 2.0;
  EgoGeometryConfig geometry;
  geometry.ego_front_offset_m = 0.1;
  geometry.ego_rear_offset_m = 0.1;
  geometry.ego_half_width_m = 0.1;
  geometry.collision_buffer_m = 0.0;
  auto evaluate = [&](double obstacle_x, double check_start, bool stationary,
                      bool moving = false) {
    LateralEscapePathPlan plan;
    // The segment [0.8, 1.2] straddles the 1 s boundary.
    for (double time : {0.0, 0.8, 1.2, 2.0, 3.2}) {
      LateralEscapePathPoint point;
      point.x = point.s = stationary ? 0.0 : time * 10.0;
      point.theta = 0.0;
      point.v = stationary ? 0.0 : 10.0;
      point.relative_time = time;
      plan.points.push_back(point);
    }
    LateralEscapeObstaclePolygon obstacle;
    obstacle.polygon =
        geom::BuildOrientedBox({obstacle_x, 0.0}, 0.0, 0.1, 0.1);
    obstacle.has_velocity = moving;
    obstacle.collision_check_start_time_sec = check_start;
    return EvaluateLateralEscapeOptionWithDynamics(
        WorldModel{}, EgoModel{}, {}, {}, {obstacle}, config, geometry,
        EgoCapabilityLimits{}, TrailerCollisionConfig{}, 1, 0.2,
        std::chrono::steady_clock::now() + std::chrono::seconds(1),
        nullptr, {}, nullptr, &plan);
  };
  ExpectTrue(evaluate(5.0, 1.0, false).valid,
             "delayed target collision only before 1 s is ignored");
  ExpectTrue(!evaluate(5.0, 0.0, false).valid,
             "ordinary target collision before 1 s is still checked");
  ExpectTrue(!evaluate(9.8, 1.0, false).valid,
             "contact at exactly 1 s is checked after interpolation");
  ExpectTrue(!evaluate(15.0, 1.0, false).valid,
             "delayed target collision after 1 s rejects the candidate");
  ExpectTrue(!evaluate(0.0, 0.0, true).valid,
             "unfiltered t=0 overlap is retained and checked after 1 s");
  ExpectTrue(!evaluate(25.0, 1.0, false).valid,
             "delayed static target retains the 3 s horizon");
  ExpectTrue(evaluate(25.0, 1.0, false, true).valid,
             "delayed moving target retains the 2 s horizon");
}

void TestTrackingFailsafeOnLateralTrackingError() {
  Frame frame = BuildTrackerTestFrame(0.0);
  frame.mutable_ego_model()->has_state = false;
  frame.mutable_ego_model()->has_capability_limits = true;
  frame.mutable_ego_model()->capability_limits.valid = true;
  frame.mutable_ego_model()->capability_limits.max_brake_deceleration_mps2 = -5.0;
  auto* selected = frame.mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  *selected = BuildTrackerTestTrajectory();
  selected->type = ResponseTrajectoryType::LATERAL_RIGHT;
  selected->deceleration_mps2 = 2.0;
  selected->reason = "first feasible minimum-action lateral trajectory";
  AddCriticalFrontEvidence(&frame);
  frame.mutable_ego_model()->capability_limits.min_allowed_decelerate_mps2 =
      -5.0;
  frame.mutable_ego_model()->capability_limits.max_allowed_decelerate_mps2 =
      0.0;

  GuardianOutput output;
  TrajectoryTrackingTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "tracking task should execute on a selected lateral");
  ExpectTrue(output.state == GuardianState::FAILSAFE &&
                 !output.steering_isvalid,
             "missing localization should drop to failsafe without steer");
  ExpectNear(output.decelerate, -5.0, 1.0e-9,
             "tracking failsafe should command the box max brake");
  ExpectTrue(output.reason.find("lateral tracking failed") != std::string::npos,
             "failsafe reason should keep the tracker rejection");
}

void FillPlanningFollowTestScene(Frame* frame) {
  auto* search_selected = frame->mutable_safety_codriver_model()
                              ->action_workspace.mutable_selected_trajectory();
  *search_selected = BuildTrackerTestTrajectory();
  search_selected->type = ResponseTrajectoryType::LATERAL_RIGHT;
  search_selected->deceleration_mps2 = 2.0;
  for (auto& point : search_selected->points) {
    point.y = 3.5;
  }
  search_selected->reason = "first feasible minimum-action lateral trajectory";

  auto* planning = &frame->mutable_primary_driver_model()->planning;
  planning->valid = true;
  planning->trajectory.clear();
  for (int i = 0; i < 5; ++i) {
    WorldModelTrajectoryPoint trajectory_point;
    trajectory_point.x = 2.0 * i;
    trajectory_point.y = 0.0;
    trajectory_point.theta = 0.0;
    trajectory_point.s = trajectory_point.x;
    trajectory_point.kappa = 0.0;
    trajectory_point.v = 2.0;
    trajectory_point.relative_time = 0.1 * i;
    planning->trajectory.emplace_back(trajectory_point);
  }

  // Offset predicted path must not be the tracking target.
  auto* predicted = &frame->mutable_ego_model()->ego_predicted_trajectory;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->path_valid = true;
  predicted->path_points.clear();
  for (int i = 0; i < 5; ++i) {
    EgoPredictedPathPoint path_point;
    path_point.x = 2.0 * i;
    path_point.y = 1.0;
    path_point.theta = 0.0;
    path_point.s = path_point.x;
    path_point.kappa = 0.0;
    predicted->path_points.emplace_back(path_point);
  }
}

void TestTrackingTestModeFollowsPlanningInsteadOfAvoidance() {
  Frame frame = BuildTrackerTestFrame(0.0, 3);  // HNP_CONTROL
  FillPlanningFollowTestScene(&frame);

  SafetyGuardianConfig config;
  config.lateral_escape.tracking_test_use_planning_path = true;
  GuardianOutput output;
  TrajectoryTrackingTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "tracking test mode should execute");
  ExpectTrue(output.reason.find("tracking test mode") != std::string::npos,
             "test mode should tag the reason");
  ExpectTrue(output.state == GuardianState::OVERRIDE && output.steering_isvalid,
             "planning path on ego should produce valid lateral tracking");
  ExpectTrue(!output.decelerate_isvalid,
             "test mode should not force brake on planning follow");
  ExpectNear(output.steering, 0.0, 1.0e-3,
             "on-path planning follow should request near-zero steer");

  const auto& followed = frame.safety_codriver_model()
                             .action_workspace.selected_trajectory();
  ExpectTrue(followed.valid && followed.points.size() == 5,
             "test mode should overwrite selected with planning path");
  ExpectNear(followed.points.front().y, 0.0, 1.0e-9,
             "followed path should be trajectory_point y=0, not predicted y=1 or avoidance y=3.5");
}

void TestTrackingTestModeRequiresRawPlanningPath() {
  Frame frame = BuildTrackerTestFrame(0.0, 3);  // HNP_CONTROL
  FillPlanningFollowTestScene(&frame);
  frame.mutable_primary_driver_model()->planning.trajectory.clear();

  SafetyGuardianConfig config;
  config.lateral_escape.tracking_test_use_planning_path = true;
  GuardianOutput output;
  TrajectoryTrackingTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "tracking test mode should execute without raw planning");
  ExpectTrue(output.reason.find("planning path unavailable") != std::string::npos,
             "missing trajectory_point should not fall back to offset predicted");
  ExpectTrue(!output.steering_isvalid,
             "offset predicted should not produce tracking steer");
}

void ExpectTrackingTestModeSkipped(Frame* frame, const std::string& label) {
  SafetyGuardianConfig config;
  config.lateral_escape.tracking_test_use_planning_path = true;
  GuardianOutput output;
  TrajectoryTrackingTask task(MakeInjector(config));
  ExpectTrue(task.Execute(frame, &output),
             label + ": tracking test mode should still execute");
  ExpectTrue(output.reason == "tracking test mode: skipped, hnp not ready",
             label + ": should skip when HNP is not active");
  ExpectTrue(output.state == GuardianState::OBSERVE &&
                 !output.steering_isvalid && !output.decelerate_isvalid,
             label + ": should not output steer or brake");
  ExpectTrue(!frame->safety_codriver_model()
                  .trajectory_tracking_control.evaluated,
             label + ": should not evaluate the tracker");
  const auto& selected = frame->safety_codriver_model()
                             .action_workspace.selected_trajectory();
  ExpectTrue(!selected.points.empty(),
             label + ": search selected should remain");
  ExpectNear(selected.points.front().y, 3.5, 1.0e-9,
             label + ": should not overwrite search selected with planning");
}

void TestTrackingTestModeRequiresHnpActive() {
  Frame off_frame = BuildTrackerTestFrame(0.0, 0);  // HNP_OFF
  FillPlanningFollowTestScene(&off_frame);
  ExpectTrackingTestModeSkipped(&off_frame, "HNP_OFF");

  Frame ready_frame = BuildTrackerTestFrame(0.0, 2);  // HNP_READY
  FillPlanningFollowTestScene(&ready_frame);
  ExpectTrackingTestModeSkipped(&ready_frame, "HNP_READY");

  Frame missing_frame = BuildTrackerTestFrame(0.0);
  FillPlanningFollowTestScene(&missing_frame);
  ExpectTrackingTestModeSkipped(&missing_frame, "missing HNP");
}

void FillPlanningPredictedForTracking(Frame* frame, double speed_mps) {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  auto* ego = frame->mutable_ego_model();
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = 0; i <= 40; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.kappa = 0.0;
    point.s = static_cast<double>(i);
    path.emplace_back(point);
  }
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = speed_mps;
  BuildEgoPredictedTrajectory(
      *ego, path, motion, config.ego_predicted_trajectory,
      config.ego_geometry, config.ego_geometry.trailer,
      &ego->planning_ego_predicted_trajectory);
}

void AddTrackingPlanningBox(Frame* frame, double x, double y) {
  WorldModelObstacle obstacle;
  obstacle.id = 7;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.is_static = true;
  auto* world_model = frame->mutable_world_model();
  world_model->valid = true;
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.push_back(obstacle);
}

SelectedTrajectory MakeTrackingLeftEscape() {
  auto plan = BuildTrackerTestTrajectory();
  plan.type = ResponseTrajectoryType::LATERAL_LEFT;
  plan.direction = 1;
  return plan;
}

void TestTrajectoryTrackingKeepsFollowedEscapeWhenPlanningStillHits() {
  Frame frame = BuildTrackerTestFrame(0.0);
  FillPlanningPredictedForTracking(&frame, 2.0);
  AddTrackingPlanningBox(&frame, 8.0, 0.0);
  auto selected = MakeTrackingLeftEscape();
  *frame.mutable_safety_codriver_model()
       ->action_workspace.mutable_selected_trajectory() = selected;

  auto injector = MakeInjector();
  CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
  GuardianOutput output;
  TrajectoryTrackingTask task(injector);
  ExpectTrue(task.Execute(&frame, &output),
             "tracking should execute while planning still collides");
  ExpectTrue(injector->internal()->followed_escape_path().valid,
             "planning-path collision should keep the followed escape");
  ExpectTrue(output.steering_isvalid || output.decelerate_isvalid,
             "held escape should still emit a tracking action");
  ExpectTrue(output.reason.find("planning path has no imminent collision") ==
                 std::string::npos,
             "held escape must not use the planning-clear cancel reason");
}

void TestExhaustedEscapePathCannotBeTrackedOrHeld() {
  auto frame = BuildTrackerTestFrame(0.0);
  auto plan = MakeTrackingLeftEscape();
  auto injector = MakeInjector();
  CaptureFollowedEscapePath(injector->internal().get(), frame, plan);
  frame.mutable_ego_model()->state.world_x = 10.0;
  SelectedTrajectory held;
  ExpectTrue(!FillSelectedFromFollowedEscapePath(*injector->internal(), frame, &held),
             "HOLD rejects an old path whose end is at ego");
  frame.mutable_ego_model()->state.world_x = 11.0;
  ExpectTrue(!FillSelectedFromFollowedEscapePath(*injector->internal(), frame, &held),
             "HOLD rejects an old path entirely behind ego");
  frame.mutable_ego_model()->state.world_x = 9.0;
  ExpectTrue(FillSelectedFromFollowedEscapePath(*injector->internal(), frame, &held),
             "HOLD still accepts an old path with forward coverage");

  for (double end_x : {-1.0, 0.0, 0.1}) {
    auto exhausted = plan;
    exhausted.points[0].x = end_x - 10.0;
    exhausted.points[1].x = end_x - 5.0;
    exhausted.points[2].x = end_x;
    LateralTracker tracker;
    const auto control = tracker.Evaluate(frame, exhausted, LateralEscapeConfig{});
    ExpectTrue(!control.tracking_valid &&
                   control.rejection_reason.find("forward coverage") != std::string::npos,
               "tracker rejects exhausted or too-short preview instead of clamping to the end");
  }
}

void TestTrajectoryTrackingCancelsWhenPlanningPathClear() {
  Frame frame = BuildTrackerTestFrame(0.0);
  FillPlanningPredictedForTracking(&frame, 2.0);
  AddTrackingPlanningBox(&frame, 8.0, 20.0);
  auto selected = MakeTrackingLeftEscape();
  *frame.mutable_safety_codriver_model()
       ->action_workspace.mutable_selected_trajectory() = selected;

  SafetyGuardianConfig config;
  config.lateral_escape.planning_clear_confirm_frames = 1;
  auto injector = MakeInjector(config);
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
  GuardianOutput output;
  output.emergency_steering_required = true;
  output.steering_isvalid = true;
  TrajectoryTrackingTask task(injector);
  ExpectTrue(task.Execute(&frame, &output),
             "tracking should execute when planning path is clear");
  ExpectTrue(!injector->internal()->followed_escape_path().valid,
             "clear planning path should drop the followed escape");
  ExpectTrue(output.reason.find("planning path has no imminent collision") !=
                 std::string::npos,
             "cancel reason should mention planning-path clearance");
  ExpectTrue(output.state == GuardianState::OBSERVE &&
                 !output.steering_isvalid && !output.decelerate_isvalid,
             "clear planning path must not keep lateral override");
}

double HeadingAtDistance(const std::vector<LateralEscapePathPoint>& path,
                          double distance) {
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double length = std::hypot(path[i].x - path[i - 1].x,
                                     path[i].y - path[i - 1].y);
    if (length <= geom::kEpsilon) continue;
    if (distance > length) {
      distance -= length;
      continue;
    }
    return geom::NormalizeAngle(path[i - 1].theta + distance / length *
        geom::NormalizeAngle(path[i].theta - path[i - 1].theta));
  }
  return std::numeric_limits<double>::quiet_NaN();
}

void TestCurrentTargetInitializesFromPreviewHeading() {
  for (double mirror : {-1.0, 1.0}) {
    SafetyGuardianConfig config;
    config.lateral_escape.target_l_slew_mps = 0.6;
    config.lateral_escape.target_l_slew_escape_mps = 0.8;
    auto injector = MakeInjector(config);
    // Initialization uses a fixed 0.5 s without a controller preview table.
    Frame frame;
    frame.Init(1, 10.0, InputSnapshot{});
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.speed_mps = 7.0;
    // Candidate geometry is vehicle-local even with a nonzero loc heading.
    ego->state.loc_heading = 1.2;
    ego->has_chassis = true;
    ego->chassis.valid = true;
    ego->chassis.speed_mps = 7.0;
    ego->has_capability_limits = true;
    ego->capability_limits.valid = true;
    ego->capability_limits.max_lateral_acceleration_mps2 = 3.0;
    EgoLongitudinalMotionEstimate motion;
    motion.valid = true;
    motion.speed_mps = 7.0;
    BuildEgoPredictedTrajectory(
        *ego, BuildStraightTrajectory(), motion, config.ego_predicted_trajectory,
        config.ego_geometry, config.ego_geometry.trailer,
        &ego->ego_predicted_trajectory);
    auto* world = frame.mutable_world_model();
    world->valid = true;
    world->has_processed_prediction_obstacles = true;
    world->has_lead_reference_line = true;
    for (int i = -20; i <= 160; ++i) {
      const double x = i * 0.5;
      world->lead_reference_line.points.push_back(
          {x, mirror * (0.5 + 0.07 * x + 0.001 * x * x)});
    }
    auto* free_l = &frame.mutable_safety_codriver_model()->action_workspace
                       .mutable_search_space()->lateral_free_l;
    free_l->valid = true;
    free_l->ego_l_m = -mirror * 0.5;
    free_l->lat_search_space = mirror > 0.0
        ? std::vector<LateralLInterval>{{-4.5, -1.5}}
        : std::vector<LateralLInterval>{{1.5, 4.5}};
    RiskEvidence evidence;
    evidence.type = RiskType::SIDE_SQUEEZE;
    evidence.severity = RiskSeverity::CRITICAL;
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    const double target = -mirror * 3.0;
    TrajectorySearchTask task(injector);
    const double initial =
        TrajectorySearchTaskTestPeer::CurrentTarget(&task, frame, target);
    ExpectTrue(std::isfinite(initial) &&
                   initial >= std::min(free_l->ego_l_m, target) &&
                   initial <= std::max(free_l->ego_l_m, target),
               "initial current_target_l stays between ego_l and target_l");
    const auto initialized = PlanLateralEscapePathToTargetL(
        *world, *ego, {}, initial, config.lateral_escape, {}, 3.0);
    const double heading = HeadingAtDistance(initialized.points, 3.5);
    ExpectTrue(std::isfinite(heading) && -mirror * heading >= -1e-6,
               "preview heading starts toward the selected escape side");
    const double old_initial = SlewCurrentTargetL(
        target, 0.0, false, free_l->ego_l_m, 0.1, 0.6, true, 0.8);
    const auto old_plan = PlanLateralEscapePathToTargetL(
        *world, *ego, {}, old_initial, config.lateral_escape, {}, 3.0);
    ExpectTrue(std::fabs(heading) <
                   std::fabs(HeadingAtDistance(old_plan.points, 3.5)),
               "preview is closer to ego heading than the ego_l-based seed");
    ExpectNear(initialized.points.front().y, 0.0, 0.01,
               "selecting the terminal offset does not move the path start");

    const double narrow_target = -mirror * 1.5;
    ExpectTrue(!std::isfinite(TrajectorySearchTaskTestPeer::CurrentTarget(
                   &task, frame, narrow_target)),
               "heading alignment cannot extend initialization beyond target_l");
    const auto curved_reference = world->lead_reference_line;
    world->lead_reference_line =
        MakeStraightLeadWorld(mirror * 0.5).lead_reference_line;
    ExpectNear(TrajectorySearchTaskTestPeer::CurrentTarget(&task, frame, target),
               free_l->ego_l_m, 1e-9,
               "closed interval includes ego_l when its preview is aligned");
    world->lead_reference_line = curved_reference;
    ExpectNear(TrajectorySearchTaskTestPeer::CurrentTarget(
                   &task, frame, free_l->ego_l_m),
               free_l->ego_l_m, 1e-9, "equal ego and target l needs no sampling");

    SelectedTrajectory selected;
    TrajectorySearchTaskTestPeer::Commit(&task, &frame, &selected, initial);
    double previous = 0.0;
    ExpectTrue(TrajectorySearchTaskTestPeer::Previous(task, &previous),
               "heading-based initialization is retained for continuation");
    Frame next_frame;
    next_frame.Init(2, 10.1, InputSnapshot{});
    *next_frame.mutable_ego_model() = *ego;
    // Empty search intervals must not trigger reseeding on a continuation.
    next_frame.mutable_safety_codriver_model()->action_workspace
        .mutable_search_space()->lateral_free_l.ego_l_m = free_l->ego_l_m;
    next_frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    const double next = TrajectorySearchTaskTestPeer::CurrentTarget(
        &task, next_frame, target, true, previous);
    const double expected = SlewCurrentTargetL(
        target, initial, true, free_l->ego_l_m, 0.1, 0.6, true, 0.8);
    ExpectNear(next, expected, 1e-9,
               "subsequent current_target_l uses the original slew rate");
    ExpectTrue(std::fabs(next - initial) <= 0.08 + 1e-9,
               "only initialization bypasses the per-frame target step");
    task.Reset();
    ExpectTrue(!TrajectorySearchTaskTestPeer::Previous(task, &previous),
               "reset clears the initialized terminal offset");

    free_l->lat_search_space = mirror > 0.0
        ? std::vector<LateralLInterval>{{-4.5, -1.5}}
        : std::vector<LateralLInterval>{{1.5, 4.5}};
    auto obstacle = MakeObstacle(991, 5.0, 0.0, 100.0, 100.0);
    obstacle.is_static = true;
    world->processed_prediction_obstacles.push_back(obstacle);
    ExpectTrue(!std::isfinite(
                   TrajectorySearchTaskTestPeer::CurrentTarget(&task, frame, target)),
               "colliding candidates cannot initialize current_target_l");
    ExpectTrue(!TrajectorySearchTaskTestPeer::Previous(task, &previous),
               "rejected initialization does not commit slew state");
    config.lateral_escape.target_l_slew_mps = 0.0;
    config.lateral_escape.target_l_slew_escape_mps = 0.0;
    injector->internal()->set_config(config);
    ExpectNear(TrajectorySearchTaskTestPeer::CurrentTarget(&task, frame, target),
               target, 1e-9, "disabled slew keeps the existing snap-to-target behavior");
  }
}

void TestTargetLSlewRateLimitsExpandingOffset() {
  const double current = SlewCurrentTargetL(
      /*target_l=*/2.0, /*prev_current_l=*/0.0, /*prev_valid=*/true,
      /*ego_l=*/0.0, /*dt_sec=*/0.1, /*slew_mps=*/0.6,
      /*critical_risk=*/false, /*escape_mps=*/1.5);
  ExpectNear(current, 0.06, 1.0e-9,
             "0.6 m/s * 0.1 s should move current_target_l by 0.06 m");
}

void TestTargetLSlewNonPositiveSnapsToTarget() {
  const double current = SlewCurrentTargetL(
      1.5, 0.2, true, 0.0, 0.1, /*slew_mps=*/0.0, false, 0.0);
  ExpectNear(current, 1.5, 1.0e-9,
             "slew_mps<=0 should snap current_target_l to target_l");
}

void TestTargetLSlewRetractsTowardTargetAtRate() {
  const double current = SlewCurrentTargetL(
      0.4, 1.2, true, 0.0, 0.1, 0.6, false, 1.5);
  ExpectNear(current, 1.14, 1.0e-9,
             "retract toward target_l is rate-limited, not a same-frame snap");
}

void TestTargetLSlewIgnoresLatSearch() {
  const double current = SlewCurrentTargetL(
      1.5, 0.7, true, 0.0, 0.1, 0.6, false, 1.5);
  ExpectNear(current, 0.76, 1.0e-9,
             "current follows target_l at 0.6 m/s even if that leaves lat_search");
}

void TestTargetLSlewUsesEscapeRateWhenCritical() {
  ExpectTrue(UseEscapeTargetLSlewMps(RiskSeverity::CRITICAL),
             "CRITICAL should select the escape slew rate");
  ExpectTrue(!UseEscapeTargetLSlewMps(RiskSeverity::IMMINENT),
             "IMMINENT should keep the comfort slew rate");
  ExpectTrue(!UseEscapeTargetLSlewMps(RiskSeverity::WARNING),
             "WARNING should keep the comfort slew rate");
  ExpectTrue(!UseEscapeTargetLSlewMps(RiskSeverity::NONE),
             "no risk should keep the comfort slew rate");
  const double current = SlewCurrentTargetL(
      2.0, 0.0, true, 0.0, 0.1, 0.6, /*critical_risk=*/true, 1.5);
  ExpectNear(current, 0.15, 1.0e-9,
             "CRITICAL should use 1.5 m/s * 0.1 s");
}

void TestTargetLSlewKeepsComfortRateWhenImminent() {
  const double current = SlewCurrentTargetL(
      2.0, 0.0, true, 0.0, 0.1, 0.6, /*critical_risk=*/false, 1.5);
  ExpectNear(current, 0.06, 1.0e-9,
             "IMMINENT should use 0.6 m/s * 0.1 s");
}

void TestTargetLSlewDoesNotSnapOutsideLatSearch() {
  const double current = SlewCurrentTargetL(
      1.00, 1.18, true, 0.04, 0.1, 0.6, false, 1.5);
  ExpectNear(current, 1.12, 1.0e-9,
             "current outside lat_search still steps toward sticky target_l");
}

void TestC5LatSearchUsesStickyNotCurrent() {
  LateralFreeLSpace free_l;
  free_l.valid = true;
  free_l.ego_l_m = 0.0;
  free_l.lat_search_space.push_back(LateralLInterval{-0.5, 0.8});
  ExpectTrue(!TargetLInLatSearchSpace(1.6, free_l),
             "sticky 1.6 m already left the seam");
  ExpectTrue(TargetLInLatSearchSpace(0.4, free_l),
             "current 0.4 m may still be inside; C5 must not use it");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

static int RunLegacyMain(int argc, char** argv) {
  const std::string source_path = __FILE__;
  FLAGS_truck_config_file =
      source_path.substr(0, source_path.find_last_of('/')) +
      "/../../../configs/common/truck_config.pb.txt";
  if (argc == 1 || std::string(argv[1]) == "--term-limits-only") {
    deepway::safety_guardian::TestTrackerIndependentTermLimits();
    deepway::safety_guardian::TestTrackerLateralErrorLimitBeforeGainLookup();
    deepway::safety_guardian::TestTrackerHeadingLimitCurvatureAllowance();
    deepway::safety_guardian::TestTrackerTermLimitsOptionalAndZero();
    deepway::safety_guardian::TestTrackerRejectsInvalidTermLimitConfig();
    if (argc > 1) {
      return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
    }
  }
  if (argc > 1 && std::string(argv[1]) == "--trigger-buffer-only") {
    deepway::safety_guardian::TestSearchRemovesOnlyTriggerObstacleBuffer();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--heading-seed-only") {
    deepway::safety_guardian::TestCurrentTargetInitializesFromPreviewHeading();
    deepway::safety_guardian::TestTargetLSlewRateLimitsExpandingOffset();
    deepway::safety_guardian::TestTargetLSlewUsesEscapeRateWhenCritical();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--initial-overlap-only") {
    deepway::safety_guardian::TestFilterDelaysAlreadyOverlappingCurrentEgo();
    deepway::safety_guardian::TestCollectDelaysT0CollisionInfoSqueezer();
    deepway::safety_guardian::TestCollectDelaysT0CollisionInfoOcc();
    deepway::safety_guardian::TestSearchPeelsAwayFromAlreadyOverlappingSqueezer();
    deepway::safety_guardian::TestSearchPeelsAwayFromT0CollisionInfoNearMissSqueezer();
    deepway::safety_guardian::TestSearchDelaysT0OverlappingSqueezerWithoutFilter();
    deepway::safety_guardian::TestInitialOverlapCheckStartsAtOneSecond();
    deepway::safety_guardian::TestCandidateCollisionHorizonIgnoresLaterOnPathObstacle();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  deepway::safety_guardian::TestExhaustedEscapePathCannotBeTrackedOrHeld();
  deepway::safety_guardian::TestElkaPursuitRolloutAndStitch();
  deepway::safety_guardian::TestElkaPursuitClampsStartToTarget();
  deepway::safety_guardian::TestElkaPursuitUsesEgoAccelerationLimit();
  deepway::safety_guardian::TestElkaPursuitForwardReference();
  deepway::safety_guardian::TestElkaPursuitLookaheadReducesTurnIn();
  deepway::safety_guardian::TestElkaUsesExistingCandidateCollisionChecks();
  if (argc > 1 && std::string(argv[1]) == "--elka-only") {
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--steering-ratio-only") {
    deepway::safety_guardian::
        TestDynamicsValidationAcceptsLowSpeedTractorPath();
    deepway::safety_guardian::TestTrackerCurvatureFeedforwardWhenEnabled();
    deepway::safety_guardian::TestTrackerCurvatureFeedforwardUsesPreviewPoint();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--analytic-ay-only") {
    deepway::safety_guardian::TestLtcpAnalyticAyRejectsExcessiveAcceleration();
    deepway::safety_guardian::TestOptionRejectedForLateralAccelerationReasons();
    deepway::safety_guardian::TestSearchStopsSideAfterAnalyticAyReject();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  deepway::safety_guardian::
      TestScenePrefersControlAdjustedTrajectoryAndSamplesWindow();
  deepway::safety_guardian::
      TestSceneFiltersStaticFarObstacleButKeepsDynamicFutureOverlap();
  deepway::safety_guardian::TestSceneSkipsOccWhenCollisionDisabled();
  deepway::safety_guardian::
      TestSceneUsesClassifiedOccPolygonsWhenAvailable();
  deepway::safety_guardian::
      TestSceneUsesClassifiedPredictionObstaclesWhenAvailable();
  deepway::safety_guardian::TestSearchRemovesOnlyTriggerObstacleBuffer();
  deepway::safety_guardian::TestSearchFindsLeftEscapeWhenRightSideBlocked();
  deepway::safety_guardian::
      TestCandidateCollisionHorizonIgnoresLaterOnPathObstacle();
  deepway::safety_guardian::
      TestLtcpQuinticAvoidancePathConnectsEgoToOffsetLead();
  deepway::safety_guardian::TestLtcpQuinticStartsWithEgoHeading();
  deepway::safety_guardian::TestLtcpStitchStartsFromPreviousQuintic();
  deepway::safety_guardian::TestLtcpStitchRejectsWhenErrorExceedsLimit();
  deepway::safety_guardian::
      TestLtcpAnalyticAyRejectsExcessiveAcceleration();
  deepway::safety_guardian::TestOptionRejectedForLateralAccelerationReasons();
  deepway::safety_guardian::TestSearchStopsSideAfterAnalyticAyReject();
  deepway::safety_guardian::
      TestPlanToTargetLHoldsConstantOffsetOnLiveLead();
  deepway::safety_guardian::
      TestFollowedEscapeRegeneratesStickyTargetOnLiveLead();
  deepway::safety_guardian::
      TestDynamicsValidationAcceptsLowSpeedTractorPath();
  deepway::safety_guardian::
      TestDynamicsValidationRejectsExcessiveLateralAcceleration();
  deepway::safety_guardian::
      TestDynamicsValidationRollsOutJointedTrailer();
  deepway::safety_guardian::
      TestDynamicsValidationRejectsTrailerSideCollision();
  deepway::safety_guardian::
      TestTrackerProducesValidCommand();
  deepway::safety_guardian::
      TestTrackerScalesElkaHeadingGain();
  deepway::safety_guardian::
      TestTrackerPreviewUsesEgoSpeedInsteadOfRelativeTime();
  deepway::safety_guardian::
      TestTrackerPreviewIgnoresMissingOrInvalidRelativeTime();
  deepway::safety_guardian::
      TestTrackerPreviewInterpolatesAlongPathFromEgoProjection();
  deepway::safety_guardian::TestTrackerPreviewInterpolatesHeadingAcrossPi();
  deepway::safety_guardian::
      TestTrackerPreviewHeadingErrorUsesEgoVersusLookahead();
  deepway::safety_guardian::
      TestTrackerCommandsSteerOnLateralOffset();
  deepway::safety_guardian::
      TestTrackerSeedsRateLimitFromMeasuredSteer();
  deepway::safety_guardian::
      TestTrackerHoldsSteerWhenStopped();
  deepway::safety_guardian::
      TestTrackerCurvatureFeedforwardCanBeDisabled();
  deepway::safety_guardian::
      TestTrackerCurvatureFeedforwardWhenEnabled();
  deepway::safety_guardian::
      TestTrackerCurvatureFeedforwardUsesPreviewPoint();
  deepway::safety_guardian::
      TestTrajectoryTrackingBuildsAndLimitsCandidateAction();
  deepway::safety_guardian::
      TestTrajectoryTrackingHoldsWithoutImminentRisk();
  deepway::safety_guardian::
      TestTrajectoryTrackingEmitsOnImminentRisk();
  deepway::safety_guardian::
      TestTrajectoryTrackingClearsCandidateWithoutAction();
  deepway::safety_guardian::TestFilterForceIncludesPrimaryTarget();
  deepway::safety_guardian::TestFilterDelaysAlreadyOverlappingCurrentEgo();
  deepway::safety_guardian::
      TestSearchPeelsAwayFromAlreadyOverlappingSqueezer();
  deepway::safety_guardian::TestCollectDelaysT0CollisionInfoSqueezer();
  deepway::safety_guardian::TestCollectDelaysT0CollisionInfoOcc();
  deepway::safety_guardian::
      TestSearchPeelsAwayFromT0CollisionInfoNearMissSqueezer();
  deepway::safety_guardian::
      TestSearchDelaysT0OverlappingSqueezerWithoutFilter();
  deepway::safety_guardian::TestInitialOverlapCheckStartsAtOneSecond();
  deepway::safety_guardian::TestTrackingFailsafeOnLateralTrackingError();
  deepway::safety_guardian::
      TestTrackingTestModeFollowsPlanningInsteadOfAvoidance();
  deepway::safety_guardian::TestTrackingTestModeRequiresRawPlanningPath();
  deepway::safety_guardian::TestTrackingTestModeRequiresHnpActive();
  deepway::safety_guardian::
      TestTrajectoryTrackingKeepsFollowedEscapeWhenPlanningStillHits();
  deepway::safety_guardian::      TestTrajectoryTrackingCancelsWhenPlanningPathClear();
  deepway::safety_guardian::TestTargetLSlewRateLimitsExpandingOffset();
  deepway::safety_guardian::TestCurrentTargetInitializesFromPreviewHeading();
  deepway::safety_guardian::TestTargetLSlewNonPositiveSnapsToTarget();
  deepway::safety_guardian::TestTargetLSlewRetractsTowardTargetAtRate();
  deepway::safety_guardian::TestTargetLSlewIgnoresLatSearch();
  deepway::safety_guardian::TestTargetLSlewUsesEscapeRateWhenCritical();
  deepway::safety_guardian::TestTargetLSlewKeepsComfortRateWhenImminent();
  deepway::safety_guardian::TestTargetLSlewDoesNotSnapOutsideLatSearch();
  deepway::safety_guardian::TestC5LatSearchUsesStickyNotCurrent();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " lateral escape module tests failed." << std::endl;
    return 1;
  }
  std::cout << "lateral escape module tests passed." << std::endl;
  return 0;
}

TEST(lateral_escape_module_unit_test, Default) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char* args[] = {arg0, nullptr};
  EXPECT_EQ(RunLegacyMain(1, args), 0);
}

TEST(lateral_escape_module_unit_test, ModeTermLimitsOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--term-limits-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(lateral_escape_module_unit_test, ModeTriggerBufferOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--trigger-buffer-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(lateral_escape_module_unit_test, ModeHeadingSeedOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--heading-seed-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(lateral_escape_module_unit_test, ModeInitialOverlapOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--initial-overlap-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(lateral_escape_module_unit_test, ModeElkaOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--elka-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(lateral_escape_module_unit_test, ModeSteeringRatioOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--steering-ratio-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(lateral_escape_module_unit_test, ModeAnalyticAyOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--analytic-ay-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

