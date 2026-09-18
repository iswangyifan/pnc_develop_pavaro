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
#include "tasks/action/lateral_escape/lateral_escape_lane.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "tasks/action/lateral_escape/lateral_escape_search.h"
#include "tasks/action/control/lateral_tracker.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/search_space_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "common/config/safety_guardian_config_loader.h"
#include "common/foundation/dependency_injector.h"
#include "common/ego/ego_model.h"
#include "common/geometry/geometry2d.h"
#include "common/guardian/guardian_state.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/risk/risk_evidence.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace safety_guardian {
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
  *steer_ratio = escape_config.steering_ratio > 1.0e-6
                     ? escape_config.steering_ratio
                     : 18.0;
  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (tractor.has_wheel_base() && tractor.wheel_base() > 0.0) {
    *wheelbase_m = tractor.wheel_base();
  }
  if (tractor.has_steer_ratio() && tractor.steer_ratio() > 0.0) {
    *steer_ratio = tractor.steer_ratio();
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

  PredictionObstacleCollisionConfig collision_config;
  collision_config.ego_half_width_m = 1.0;
  collision_config.ego_front_offset_m = 2.0;
  collision_config.ego_rear_offset_m = 1.0;
  const auto obstacles = CollectLateralEscapeObstaclePolygons(world_model);
  ExpectTrue(obstacles.size() == 4,
             "scene should collect prediction and OCC obstacles");

  LateralEscapeConfig escape_config;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.8;
  escape_config.lateral_buffer_m = 0.0;
  const std::vector<WorldModelTrajectoryPoint> trajectory = {
      MakeTrajectoryPoint(0.0, 0.0, 0.0, 0.0),
      MakeTrajectoryPoint(10.0, 0.0, 10.0, 1.0)};
  const auto filtered = FilterLateralEscapeObstaclePolygonsForSearch(
      obstacles, trajectory, escape_config, collision_config);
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

  PredictionObstacleCollisionConfig collision_config;
  const auto obstacles = CollectLateralEscapeObstaclePolygons(world_model);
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

  PredictionObstacleCollisionConfig collision_config;
  const auto obstacles = CollectLateralEscapeObstaclePolygons(world_model);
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

void TestLaneConstraintsRequireBoundaryAndRejectRestrictedLine() {
  LateralEscapeConfig config;
  config.require_lane_boundary = true;
  config.min_restricted_line_clearance_m = 0.2;
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  std::vector<geom::Polygon2D> swept_polygons;
  swept_polygons.push_back(geom::BuildOrientedBox({5.0, 0.0}, 0.0, 2.0, 1.0));

  WorldModel no_lane_model;
  no_lane_model.has_lane_lines = false;
  LateralEscapeSideDebug debug;
  const auto no_lane_check = CheckLateralEscapeLaneConstraints(
      no_lane_model, swept_polygons, config, deadline, &debug);
  ExpectTrue(!no_lane_check.valid,
             "lane check should fail when boundary is required and absent");
  ExpectTrue(no_lane_check.blocked_reason == "no lane boundary data",
             "lane check no-boundary reason");

  WorldModel road_model;
  road_model.has_lane_lines = true;
  WorldModelLaneLine road_boundary;
  road_boundary.id = "rb";
  road_boundary.type = "ROAD_BOUNDARY";
  road_boundary.points.push_back(WorldModelLanePoint{0.0, 5.0});
  road_boundary.points.push_back(WorldModelLanePoint{10.0, 5.0});
  road_model.lane_lines.emplace_back(road_boundary);
  const auto road_check = CheckLateralEscapeLaneConstraints(
      road_model, swept_polygons, config, deadline, nullptr);
  ExpectTrue(road_check.valid,
             "lane check should pass when road boundary is present and clear");
  ExpectTrue(road_check.has_road_boundary,
             "lane check should record road boundary presence");

  WorldModel blocked_model = road_model;
  WorldModelLaneLine solid_line;
  solid_line.id = "solid";
  solid_line.type = "SOLID";
  solid_line.points.push_back(WorldModelLanePoint{0.0, 0.0});
  solid_line.points.push_back(WorldModelLanePoint{10.0, 0.0});
  blocked_model.lane_lines.emplace_back(solid_line);
  LateralEscapeSideDebug blocked_debug;
  const auto blocked_check = CheckLateralEscapeLaneConstraints(
      blocked_model, swept_polygons, config, deadline, &blocked_debug);
  ExpectTrue(!blocked_check.valid,
             "lane check should reject restricted line overlap");
  ExpectTrue(blocked_check.blocked_reason.find("restricted lane line solid") !=
                 std::string::npos,
             "lane check restricted-line reason");
  ExpectTrue(blocked_debug.lane_segment_count > 0,
             "lane check should count inspected segments");
  ExpectTrue(blocked_debug.lane_precise_distance_count > 0,
             "lane check should count precise distances");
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
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.1;
  escape_config.lateral_buffer_m = 0.0;
  escape_config.require_lane_boundary = false;
  PredictionObstacleCollisionConfig collision_config;
  collision_config.ego_half_width_m = 1.0;
  collision_config.ego_front_offset_m = 1.0;
  collision_config.ego_rear_offset_m = 1.0;

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  LateralEscapeSideDebug left_debug;
  std::vector<LateralEscapeSideDebug> candidates;
  const auto left = EvaluateBestLateralEscapeOption(
      world_model, trajectory, obstacles, escape_config, collision_config, 1,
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
      world_model, trajectory, obstacles, escape_config, collision_config, -1,
      deadline, &right_debug, nullptr);
  ExpectTrue(!right.valid, "right escape should be blocked");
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
  escape_config.require_lane_boundary = false;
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
}

void TestDynamicsValidationRejectsExcessiveLateralAcceleration() {
  WorldModel world_model;
  LateralEscapeConfig escape_config;
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
  escape_config.max_abs_articulation_angle_deg = 45.0;
  escape_config.max_abs_articulation_rate_degps = 25.0;
  EgoCapabilityLimits limits;
  limits.valid = true;
  auto path = BuildDynamicsTestPath(2.0, 0.0);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto result = ValidateLateralEscapeDynamics(
      ego_model, planning_trajectory, world_model, limits, escape_config,
      TrailerCollisionConfig{}, {}, deadline, nullptr, &path);
  ExpectTrue(result.valid && result.trailer_trajectory_valid,
             "straight jointed trailer rollout should be valid");
  ExpectTrue(path.back().trailer_state_valid,
             "maneuver points should carry trailer pose and articulation");

  ego_model.trailer_heading = -1.0;
  auto jackknife_path = BuildDynamicsTestPath(2.0, 0.0);
  const auto jackknife_result = ValidateLateralEscapeDynamics(
      ego_model, planning_trajectory, world_model, limits, escape_config,
      TrailerCollisionConfig{}, {}, deadline, nullptr, &jackknife_path);
  ExpectTrue(!jackknife_result.valid,
             "excessive initial articulation should reject maneuver");
  ExpectTrue(jackknife_result.blocked_reason ==
                 "trailer articulation angle exceeds configured limit",
             "articulation rejection reason");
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
  escape_config.require_lane_boundary = false;
  escape_config.trailer_required_clearance_m = 0.5;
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
  ExpectTrue(!result.valid,
             "trailer side collision should reject maneuver");
  ExpectTrue(result.blocked_reason ==
                 "trailer obstacle/OCC clearance too small",
             "trailer side collision rejection reason");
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
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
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
  ExpectNear(control.target_x, 3.0, 1.0e-6, "path-end preview x");
  ExpectNear(control.target_y, 10.0, 1.0e-6,
             "preview longer than remaining path should stop at its end");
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
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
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
  escape_config.require_lane_boundary = false;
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
  double steer_ratio = 18.0;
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
  escape_config.require_lane_boundary = false;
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
  double steer_ratio = 18.0;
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

void AddLaneMark(WorldModel* world_model, const std::string& id,
                 const std::string& type, double y_m) {
  WorldModelLaneLine line;
  line.id = id;
  line.type = type;
  line.points.push_back(WorldModelLanePoint{-1.0, y_m});
  line.points.push_back(WorldModelLanePoint{40.0, y_m});
  world_model->lane_lines.push_back(line);
}

void AddOpenFreespace(WorldModel* world_model) {
  world_model->freespace.valid = true;
  FreeSpaceSample sample;
  sample.valid = true;
  sample.s = 5.0;
  sample.has_road_boundary = true;
  sample.road_left_l = 5.5;
  sample.road_right_l = -5.5;
  sample.free_intervals.push_back(FreeSpaceLateralInterval{-4.0, 4.0});
  world_model->freespace.samples.push_back(sample);
}

Frame MakeSearchSpaceFrame(ControlPermissionLevel configured_level) {
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  auto* permission =
      &frame.mutable_safety_codriver_model()->control_permission;
  permission->configured_level = configured_level;
  permission->released_level = configured_level;
  auto* primary_driver = frame.mutable_primary_driver_model();
  primary_driver->has_planning_behavior = true;
  primary_driver->planning.valid = true;
  primary_driver->planning.trajectory.push_back(
      MakeTrajectoryPoint(0.0, 0.0, 0.0, 0.0));
  auto* ego_path = frame.mutable_ego_model();
  ego_path->ego_predicted_trajectory.source =
      EgoPredictedTrajectorySource::PLANNING;
  for (const auto& point : primary_driver->QueryPlanningTrajectory()) {
    EgoPredictedTrajectorySample sample;
    sample.x = point.x;
    sample.y = point.y;
    sample.theta = point.theta;
    sample.path_s = point.s;
    sample.relative_time = point.relative_time;
    ego_path->ego_predicted_trajectory.trajectory_samples.emplace_back(sample);
  }
  ego_path->ego_predicted_trajectory.trajectory_valid =
      !ego_path->ego_predicted_trajectory.trajectory_samples.empty();
  frame.mutable_world_model()->valid = true;
  auto* world_model = frame.mutable_world_model();
  world_model->has_lane_lines = true;
  AddLaneMark(world_model, "left", "LANE_MARK_DASHED", 1.8);
  AddLaneMark(world_model, "next_left", "LANE_MARK_DASHED", 5.5);
  AddLaneMark(world_model, "right", "LANE_MARK_DASHED", -1.8);
  AddLaneMark(world_model, "next_right", "LANE_MARK_DASHED", -5.5);
  AddOpenFreespace(world_model);
  auto* ego_model = frame.mutable_ego_model();
  ego_model->has_capability_limits = true;
  auto* limits = &ego_model->capability_limits;
  limits->valid = true;
  limits->max_brake_deceleration_mps2 = 5.0;
  return frame;
}

TrajectorySearchSpace RunSearchSpace(
    Frame* frame, const SafetyGuardianConfig& config = SafetyGuardianConfig{}) {
  GuardianOutput output;
  SearchSpaceTask task(MakeInjector(config));
  ExpectTrue(task.Execute(frame, &output), "search space task should execute");
  return frame->safety_codriver_model().action_workspace.search_space();
}

TrajectorySearchSpace ExecuteSearchSpace(SearchSpaceTask* task, Frame* frame) {
  GuardianOutput output;
  ExpectTrue(task->Execute(frame, &output),
             "persistent search space task should execute");
  return frame->safety_codriver_model().action_workspace.search_space();
}

RiskEvidence MakeLedgerEvidence(RiskType type, RiskSeverity severity,
                                const std::string& target_id = "",
                                bool forbid_left = false,
                                bool forbid_right = false,
                                bool allow_brake = true,
                                double ttc_sec = 1.0e9,
                                double longitudinal_distance_m = 1.0e9) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = severity;
  evidence.suggested_action =
      MakeSuggestedAction(forbid_left, forbid_right, allow_brake);
  if (IsSideDodgeFirstType(type) || type == RiskType::POTENTIAL_CUT_IN) {
    ObstacleNearDetails details;
    details.target_id = target_id;
    details.hit_left = forbid_left;
    details.hit_right = forbid_right;
    details.ttc_lat_sec = ttc_sec;
    details.longitudinal_distance_m = longitudinal_distance_m;
    evidence.details = details;
  } else {
    ObstacleCollisionDetails details;
    details.target_id = target_id;
    details.ttc_sec = ttc_sec;
    details.longitudinal_distance_m = longitudinal_distance_m;
    if (type == RiskType::REAR_FAST_APPROACH) {
      details.direction = RiskDirection::REAR;
    } else if (type == RiskType::SIDE_SQUEEZE && forbid_left && !forbid_right) {
      details.direction = RiskDirection::LEFT;
    }
    evidence.details = details;
  }
  return evidence;
}

void AddClassifiedImminent(Frame* frame, const std::string& target_id) {
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::FRONT_VEHICLE, RiskSeverity::IMMINENT,
                         target_id, false, false, true, 1.0));
}

void TestSearchSpaceFollowsReleasedPermission() {
  Frame brake_frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_BRAKE);
  AddClassifiedImminent(&brake_frame, "obstacle");
  const auto brake_only = RunSearchSpace(&brake_frame);
  ExpectTrue(brake_only.allow_brake && !brake_only.allow_left &&
                 !brake_only.allow_right,
             "brake-only permission must exclude lateral search");
  ExpectTrue(brake_only.search_required && !brake_only.warning_only,
             "brake-only permission should still search braking");
  ExpectTrue(brake_only.left_deny_code == "permission" &&
                 brake_only.right_deny_code == "permission",
             "brake-only permission should deny both laterals as permission");

  Frame lateral_frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&lateral_frame, "obstacle");
  const auto lateral = RunSearchSpace(&lateral_frame);
  ExpectTrue(lateral.allow_brake && lateral.allow_left && lateral.allow_right,
             "lateral permission should enable lateral search");
  ExpectTrue(lateral.search_required && !lateral.warning_only,
             "lateral permission should search, not warn-only");
  ExpectTrue(lateral.left_deny_code == "ok" && lateral.right_deny_code == "ok",
             "open dashed scene should report ok on both laterals");
  ExpectTrue(lateral.freespace_status == "ok",
             "open freespace samples should be marked available");

  Frame alert_frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::ALERT_ONLY);
  AddClassifiedImminent(&alert_frame, "obstacle");
  const auto alert = RunSearchSpace(&alert_frame);
  ExpectTrue(alert.valid && alert.warning_only && !alert.search_required,
             "alert-only permission should mark warning without searching");
  ExpectTrue(!alert.allow_brake && !alert.allow_left && !alert.allow_right,
             "alert-only permission must close all control axes");
  ExpectTrue(alert.left_deny_code == "permission" &&
                 alert.right_deny_code == "permission",
             "alert-only permission should deny laterals as permission");
}

void TestSearchSpaceIgnoresClassifiedWarningAsPrimary() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::FRONT_VEHICLE, RiskSeverity::WARNING));
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(!space.valid && !space.search_required,
             "classified warning alone must not open search space");
}

void TestSearchSpaceUsesClassifiedImminentAsPrimary() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::FRONT_VEHICLE, RiskSeverity::IMMINENT,
                         "11"));
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.valid && space.search_required &&
                 space.source == RiskType::FRONT_VEHICLE,
             "classified imminent front collision should open search");
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_right,
             "front classified imminent keeps brake and both laterals");
}

void TestSearchSpaceRearApproachKeepsBrakeAndInLane() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::REAR_FAST_APPROACH, RiskSeverity::WARNING,
                         "", true, true, false));

  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.source == RiskType::FRONT_VEHICLE,
             "rear approach must not become primary");
  ExpectTrue(space.allow_brake,
             "rear WARNING must not veto front IMMINENT brake");
  ExpectTrue(space.allow_in_lane_left && space.allow_in_lane_right,
             "rear must not close in-lane dodge");
  ExpectTrue(!space.allow_neighbor_left && !space.allow_neighbor_right,
             "rear forbids neighbor-lane change on the voted sides");
  ExpectTrue(space.search_required && !space.warning_only,
             "front primary plus rear still requires search");
  ExpectTrue(space.neighbor_left_deny_code == "ledger_forbid" &&
                 space.neighbor_right_deny_code == "ledger_forbid",
             "rear approach should deny neighbor laterals as ledger_forbid");
}

void TestSearchSpaceMergesClassifiedConstraints() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::SIDE_SQUEEZE, RiskSeverity::WARNING, "",
                         true, false, true));

  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.valid && space.search_required,
             "front classified still opens search after side suppressions");
  ExpectTrue(space.source == RiskType::FRONT_VEHICLE &&
                 space.target_id == "front",
             "side warning must not replace front imminent as primary");
  ExpectTrue(space.allow_brake && !space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_in_lane_right &&
                 space.allow_neighbor_right,
             "left squeeze forbids left in-lane and neighbor, keeps brake and right");
  ExpectTrue(space.in_lane_left_deny_code == "ledger_forbid" &&
                 space.neighbor_left_deny_code == "ledger_forbid" &&
                 space.right_deny_code == "ok",
             "left squeeze should deny left as ledger_forbid");
}

void TestSearchSpaceSideSqueezePrefersDodgeKeepsBrake() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::SIDE_SQUEEZE, RiskSeverity::IMMINENT, "41",
                         true, false, true));

  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.valid && space.search_required &&
                 space.source == RiskType::SIDE_SQUEEZE,
             "latched side squeeze should open dodge-first search");
  ExpectTrue(space.allow_brake && !space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_in_lane_right &&
                 space.allow_neighbor_right,
             "left squeeze dodges right in both bands and keeps brake");
}

void TestSearchSpaceClosesWhenAllLateralsSuppressed() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::SIDE_SQUEEZE, RiskSeverity::IMMINENT, "",
                         true, true, true));

  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.valid && space.search_required && !space.warning_only,
             "dual-side squeeze still searches braking");
  ExpectTrue(space.allow_brake && !space.allow_left && !space.allow_right,
             "both-side squeeze closes in-lane and neighbor laterals");
}

void TestSearchSpaceSolidLaneDeniesThatSide() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].type = "LANE_MARK_SOLID";
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "solid left marking should deny neighbor left only");
  ExpectTrue(space.neighbor_left_deny_code == "not_dashed" &&
                 space.in_lane_left_deny_code == "ok" &&
                 space.right_deny_code == "ok",
             "solid nearest marking should report not_dashed on neighbor");
}

void TestSearchSpaceAllowsSolidWhenConfigured() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].type = "LANE_MARK_SOLID";
  SafetyGuardianConfig config;
  config.lateral_escape.require_dashed_marking = false;
  const auto space = RunSearchSpace(&frame, config);
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_right,
             "allow-solid config should keep left open on a solid marking");
  ExpectTrue(space.left_deny_code == "ok" && space.right_deny_code == "ok",
             "allow-solid config should not report not_dashed");
}

void TestSearchSpaceAllowsLaneStartingAheadOfEgo() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].points.front().x = 1.0;
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_right,
             "line starting 1 m ahead should still cover with start slack");
  ExpectTrue(space.left_deny_code == "ok",
             "coverage start slack should not report insufficient_coverage");
}

void TestSearchSpaceStrictCoverageStartDeniesAheadLine() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].points.front().x = 1.0;
  SafetyGuardianConfig config;
  config.lateral_escape.coverage_start_max_m = 0.0;
  const auto space = RunSearchSpace(&frame, config);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "strict coverage start should deny neighbor left only");
  ExpectTrue(space.neighbor_left_deny_code == "insufficient_coverage",
             "strict coverage start should report insufficient_coverage");
}

void TestSearchSpaceShortLaneDeniesCoverage() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].points.back().x = 5.0;
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "short left marking should deny neighbor left only");
  ExpectTrue(space.neighbor_left_deny_code == "insufficient_coverage" &&
                 space.right_deny_code == "ok",
             "short nearest marking should report insufficient_coverage");
}

void TestSearchSpaceMissingNeighborDeniesThatSide() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  auto* world_model = frame.mutable_world_model();
  world_model->lane_lines.erase(world_model->lane_lines.begin() + 1);
  world_model->freespace.samples.front().road_left_l = 1.5;
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "missing left neighbor should deny neighbor left only");
  ExpectTrue(space.neighbor_left_deny_code == "no_neighbor" &&
                 space.right_deny_code == "ok",
             "no outer lane and narrow road boundary should report no_neighbor");
}

void TestSearchSpaceDoubleDashedAllowsThatSide() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].type = "LANE_MARK_DOUBLE_DASHED";
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_right,
             "double dashed nearest marking should stay crossable");
  ExpectTrue(space.left_deny_code == "ok" && space.right_deny_code == "ok",
             "double dashed should not report not_dashed");
}

void TestSearchSpaceMixedMarkingAllowsDashedFace() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].type =
      "LANE_MARK_LEFT_SOLID_RIGHT_DASHED";
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_right,
             "left marking dashed on the ego face should stay open");
  ExpectTrue(space.left_deny_code == "ok",
             "dashed ego-face mixed marking should report ok");
}

void TestSearchSpaceMixedMarkingDeniesSolidFace() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  frame.mutable_world_model()->lane_lines[0].type =
      "LANE_MARK_RIGHT_SOLID_LEFT_DASHED";
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "left marking solid on the ego face should deny neighbor left only");
  ExpectTrue(space.neighbor_left_deny_code == "not_dashed" &&
                 space.in_lane_left_deny_code == "ok" &&
                 space.right_deny_code == "ok",
             "solid ego-face mixed marking should report not_dashed");
}

void TestSearchSpaceFarFreespaceNeighborDoesNotCount() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  auto* world_model = frame.mutable_world_model();
  world_model->lane_lines.erase(world_model->lane_lines.begin() + 1);
  world_model->freespace.samples.front().road_left_l = 1.5;
  FreeSpaceSample far;
  far.valid = true;
  far.s = 80.0;
  far.has_road_boundary = true;
  far.road_left_l = 8.0;
  far.road_right_l = -5.5;
  world_model->freespace.samples.push_back(far);
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "wide road boundary beyond coverage must not open the neighbor");
  ExpectTrue(space.neighbor_left_deny_code == "no_neighbor",
             "far freespace neighbor should still report no_neighbor");
}

void TestSearchSpaceFreespaceDeniesBlockedSide() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  auto* sample = &frame.mutable_world_model()->freespace.samples.front();
  sample->free_intervals.clear();
  sample->free_intervals.push_back(FreeSpaceLateralInterval{-4.0, 0.2});
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "narrow left freespace should deny neighbor left only");
  ExpectTrue(space.neighbor_left_deny_code == "freespace_narrow" &&
                 space.right_deny_code == "ok",
             "blocked left interval should report freespace_narrow");
}

void TestSearchSpaceMarksMissingFreespaceUnavailable() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  auto* world_model = frame.mutable_world_model();
  world_model->freespace.valid = false;
  world_model->freespace.samples.clear();
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_right,
             "missing freespace must not close lateral axes");
  ExpectTrue(space.freespace_status == "unavailable" &&
                 space.reason.find("freespace=unavailable") != std::string::npos,
             "missing freespace should be marked unavailable in reason");
}

void TestSearchSpaceHoldsOpenThroughLaneFlicker() {
  SafetyGuardianConfig config;
  config.lateral_escape.lateral_close_frames = 3;
  SearchSpaceTask task(MakeInjector(config));
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  const auto opened = ExecuteSearchSpace(&task, &frame);
  ExpectTrue(opened.allow_neighbor_left && opened.allow_neighbor_right,
             "first ok frame should open neighbor laterals immediately");

  frame.mutable_world_model()->lane_lines[0].type = "LANE_MARK_SOLID";
  const auto held = ExecuteSearchSpace(&task, &frame);
  ExpectTrue(held.allow_neighbor_left && held.neighbor_left_deny_code == "ok",
             "one solid flicker should keep neighbor left latched open");
  ExpectTrue(held.reason.find("left_raw=not_dashed") != std::string::npos,
             "held-open frame should record the raw not_dashed deny");

  frame.mutable_world_model()->lane_lines[0].type = "LANE_MARK_DASHED";
  const auto recovered = ExecuteSearchSpace(&task, &frame);
  ExpectTrue(recovered.allow_neighbor_left &&
                 recovered.neighbor_left_deny_code == "ok",
             "returning to dashed should keep neighbor left open");
}

void TestSearchSpaceClosesAfterConsecutiveSceneDenies() {
  SafetyGuardianConfig config;
  config.lateral_escape.lateral_close_frames = 3;
  SearchSpaceTask task(MakeInjector(config));
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  ExpectTrue(ExecuteSearchSpace(&task, &frame).allow_neighbor_left,
             "open left before consecutive denies");

  frame.mutable_world_model()->lane_lines[0].type = "LANE_MARK_SOLID";
  ExpectTrue(ExecuteSearchSpace(&task, &frame).allow_neighbor_left,
             "first solid frame should still hold neighbor left open");
  ExpectTrue(ExecuteSearchSpace(&task, &frame).allow_neighbor_left,
             "second solid frame should still hold neighbor left open");
  const auto closed = ExecuteSearchSpace(&task, &frame);
  ExpectTrue(!closed.allow_neighbor_left &&
                 closed.neighbor_left_deny_code == "not_dashed",
             "third consecutive solid frame should close neighbor left");
  ExpectTrue(closed.allow_in_lane_left,
             "solid marking must keep in-lane left open");
}

void TestSearchSpaceLedgerClosesHeldSideImmediately() {
  SafetyGuardianConfig config;
  config.lateral_escape.lateral_close_frames = 3;
  SearchSpaceTask task(MakeInjector(config));
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  AddClassifiedImminent(&frame, "front");
  ExpectTrue(ExecuteSearchSpace(&task, &frame).allow_left,
             "open left before ledger forbid");

  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::SIDE_SQUEEZE, RiskSeverity::WARNING, "",
                         true, false, true));
  const auto closed = ExecuteSearchSpace(&task, &frame);
  ExpectTrue(!closed.allow_in_lane_left && !closed.allow_neighbor_left &&
                 closed.in_lane_left_deny_code == "ledger_forbid",
             "ledger forbid should close in-lane and neighbor on the same frame");
  ExpectTrue(closed.allow_right, "right should stay open when only left is forbidden");
}

WorldModelObstacle MakeNeighborVehicle(uint32_t id, double x, double y) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 1.8;
  obstacle.vx = 10.0;
  obstacle.vel_x_rel = 0.0;
  obstacle.vel_y_rel = 0.0;
  obstacle.ttc_sec = 2.0;
  return obstacle;
}

void TestSearchSpaceNeighborObjDeniesLeft() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 10.0;
  AddClassifiedImminent(&frame, "front");
  auto* world_model = frame.mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(
      MakeNeighborVehicle(11, 8.0, 3.5));
  world_model->has_processed_prediction_obstacles = true;
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_in_lane_left &&
                 !space.allow_neighbor_left && space.allow_right,
             "left adjacent OD should close neighbor left only");
  ExpectTrue(space.neighbor_left_deny_code == "neighbor_occupied",
             "left neighbor OD should report neighbor_occupied");
}

void TestSearchSpaceNeighborOccDeniesRight() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 10.0;
  AddClassifiedImminent(&frame, "front");
  WorldModelOccPolygon polygon;
  polygon.id = 1;
  polygon.has_id = true;
  polygon.occ_source_index = 1;
  polygon.has_occ_source_index = true;
  polygon.has_velocity = true;
  polygon.vx = 0.0;
  polygon.vy = 0.0;
  polygon.points.push_back({5.0, -2.5});
  auto* world_model = frame.mutable_world_model();
  world_model->processed_occ_polygons.push_back(polygon);
  world_model->has_processed_occ_polygons = true;
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_in_lane_right &&
                 !space.allow_neighbor_right,
             "right adjacent OCC should close neighbor right only");
  ExpectTrue(space.neighbor_right_deny_code == "neighbor_occupied",
             "right neighbor OCC should report neighbor_occupied");
}

void TestSearchSpaceNeighborExcludesPrimaryTarget() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 10.0;
  AddClassifiedImminent(&frame, "13");
  auto* world_model = frame.mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(
      MakeNeighborVehicle(13, 8.0, 3.5));
  world_model->has_processed_prediction_obstacles = true;
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.allow_left && space.allow_right,
             "primary collision target must not suppress itself as neighbor");
}

void TestSearchSpaceNeighborDisabledKeepsAxesOpen() {
  SafetyGuardianConfig config;
  config.lateral_escape.neighbor.enabled = false;
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 10.0;
  AddClassifiedImminent(&frame, "front");
  auto* world_model = frame.mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(
      MakeNeighborVehicle(14, 8.0, 3.5));
  world_model->has_processed_prediction_obstacles = true;
  const auto space = RunSearchSpace(&frame, config);
  ExpectTrue(space.allow_left && space.allow_right,
             "disabled neighbor suppress must not close lateral axes");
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

  PredictionObstacleCollisionConfig collision_config;
  collision_config.ego_half_width_m = 1.0;
  collision_config.ego_front_offset_m = 2.0;
  collision_config.ego_rear_offset_m = 1.0;
  LateralEscapeConfig escape_config;
  escape_config.lateral_shift_m = 3.5;
  escape_config.required_clearance_m = 0.8;
  const std::vector<WorldModelTrajectoryPoint> trajectory = {
      MakeTrajectoryPoint(0.0, 0.0, 0.0, 0.0),
      MakeTrajectoryPoint(10.0, 0.0, 10.0, 1.0)};
  const auto collected = CollectLateralEscapeObstaclePolygons(world_model);
  const auto without = FilterLateralEscapeObstaclePolygonsForSearch(
      collected, trajectory, escape_config, collision_config);
  ExpectTrue(without.empty(),
             "far primary should be filtered without force-include");
  const auto with = FilterLateralEscapeObstaclePolygonsForSearch(
      collected, trajectory, escape_config, collision_config, "99");
  ExpectTrue(with.size() == 1 && with.front().source_id == "99",
             "force-include must keep MotionPlanner primary target");
}

void TestSearchSpaceUsesPlatoonAsPrimary() {
  Frame frame =
      MakeSearchSpaceFrame(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::PLATOON_LEAD_FCW, RiskSeverity::IMMINENT,
                         "lead"));
  const auto space = RunSearchSpace(&frame);
  ExpectTrue(space.valid && space.search_required &&
                 space.source == RiskType::PLATOON_LEAD_FCW,
             "platoon imminent evidence should open search");
  ExpectTrue(space.allow_brake && space.allow_left && space.allow_right,
             "platoon without classified constraints keeps all axes");
}

void FillEgoTimeTrajectory(EgoModel* ego, double speed_mps, double dt_sec,
                           int sample_count) {
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  ego->state.speed_mps = speed_mps;
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = speed_mps;
  ego->chassis.trailer_jointed = false;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.speed_mps = speed_mps;
  ego->capability_limits.max_brake_deceleration_mps2 = 5.0;
  ego->capability_limits.min_allowed_decelerate_mps2 = -5.0;
  ego->capability_limits.max_allowed_decelerate_mps2 = 0.0;
  ego->capability_limits.max_lateral_acceleration_mps2 = 3.0;
  ego->capability_limits.max_abs_steering_deg = 540.0;
  ego->capability_limits.max_abs_steering_rate_degps = 495.0;

  auto* trajectory = &ego->ego_predicted_trajectory;
  trajectory->source = EgoPredictedTrajectorySource::PLANNING;
  trajectory->path_valid = true;
  trajectory->trajectory_valid = true;
  trajectory->sample_dt_sec = dt_sec;
  trajectory->horizon_sec = dt_sec * std::max(0, sample_count - 1);
  for (int i = 0; i < sample_count; ++i) {
    const double time_sec = dt_sec * static_cast<double>(i);
    const double s = speed_mps * time_sec;
    EgoPredictedPathPoint path_point;
    path_point.x = s;
    path_point.y = 0.0;
    path_point.theta = 0.0;
    path_point.s = s;
    trajectory->path_points.emplace_back(path_point);
    EgoPredictedTrajectorySample sample;
    sample.relative_time = time_sec;
    sample.path_s = s;
    sample.x = s;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.v = speed_mps;
    sample.a = 0.0;
    trajectory->trajectory_samples.emplace_back(sample);
  }
}

void FillOpenSearchSpace(TrajectorySearchSpace* space,
                         const std::string& evidence_id) {
  space->valid = true;
  space->search_required = true;
  space->allow_brake = true;
  space->allow_small_brake = true;
  space->allow_in_lane_left = false;
  space->allow_in_lane_right = false;
  space->allow_neighbor_left = false;
  space->allow_neighbor_right = false;
  space->allow_left = false;
  space->allow_right = false;
  space->primary_evidence_id = evidence_id;
  space->severity = RiskSeverity::IMMINENT;
  space->source = RiskType::FRONT_VEHICLE;
  space->target_id = "front";
  space->in_lane_shift_min_m = 0.2;
  space->in_lane_shift_max_m = 0.5;
  space->neighbor_shift_min_m = 0.7;
  space->neighbor_shift_max_m = 3.5;
  space->lateral_shift_min_m = 0.2;
  space->lateral_shift_max_m = 3.5;
  space->lateral_shift_step_m = 0.2;
  space->small_deceleration_mps2 = 2.0;
  space->deceleration_min_mps2 = 0.5;
  space->deceleration_max_mps2 = 5.0;
  space->deceleration_step_mps2 = 0.5;
  space->horizon_sec = 2.5;
  space->search_time_budget_ms = 40.0;
}

SelectedTrajectory RunTrajectorySearch(Frame* frame,
                                       const SafetyGuardianConfig& config) {
  GuardianOutput output;
  TrajectorySearchTask task(MakeInjector(config));
  ExpectTrue(task.Execute(frame, &output),
             "trajectory search task should execute");
  return frame->safety_codriver_model()
      .action_workspace.selected_trajectory();
}

void TestSearchSelectsMinimumBrakeAndStopsAlongPath() {
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  FillEgoTimeTrajectory(frame.mutable_ego_model(), 10.0, 0.2, 21);
  FillOpenSearchSpace(frame.mutable_safety_codriver_model()
                          ->action_workspace.mutable_search_space(),
                      "collision/front");
  RiskEvidence evidence = MakeLedgerEvidence(
      RiskType::FRONT_VEHICLE, RiskSeverity::IMMINENT, "front", false, false,
      true, 1.0e9, 20.0);
  evidence.evidence_id = "collision/front";
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);

  const auto selected = RunTrajectorySearch(&frame, SafetyGuardianConfig{});
  ExpectTrue(selected.valid && selected.type == ResponseTrajectoryType::BRAKE,
             "far front collision should pick minimum brake");
  ExpectNear(selected.deceleration_mps2, 2.5, 1.0e-9,
             "required 2.5 m/s2 should stay on the 0.5 step");
  ExpectTrue(!selected.points.empty(), "brake trajectory should have points");
  if (!selected.points.empty()) {
    ExpectNear(selected.points.back().s, 20.0, 0.2,
               "brake trajectory should stop near v^2/2a");
    ExpectNear(selected.points.back().v, 0.0, 1.0e-6,
               "stopped brake samples should have zero speed");
  }
}

void TestSearchEmergencyBrakeWhenLateralClosed() {
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  FillEgoTimeTrajectory(frame.mutable_ego_model(), 10.0, 0.2, 16);
  auto* space = frame.mutable_safety_codriver_model()
                    ->action_workspace.mutable_search_space();
  FillOpenSearchSpace(space, "collision/front");
  space->severity = RiskSeverity::CRITICAL;
  space->allow_left = false;
  space->allow_right = false;
  RiskEvidence evidence = MakeLedgerEvidence(
      RiskType::FRONT_VEHICLE, RiskSeverity::CRITICAL, "front", false, false,
      true, 0.4);
  evidence.evidence_id = "collision/front";
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);

  const auto selected = RunTrajectorySearch(&frame, SafetyGuardianConfig{});
  ExpectTrue(selected.valid &&
                 selected.type == ResponseTrajectoryType::EMERGENCY_BRAKE,
             "closed laterals and insufficient brake should failsafe");
  ExpectTrue(!selected.collision_avoidable,
             "emergency brake must not claim avoidance");
  ExpectNear(selected.deceleration_mps2, 5.0, 1.0e-9,
             "emergency brake uses the box deceleration cap");
}

void TestSearchInsufficientBrakeTriesNeighborBeforeEmergency() {
  SafetyGuardianConfig config;
  config.lateral_escape.require_lane_boundary = false;
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  FillEgoTimeTrajectory(frame.mutable_ego_model(), 8.0, 0.2, 21);
  auto* space = frame.mutable_safety_codriver_model()
                    ->action_workspace.mutable_search_space();
  FillOpenSearchSpace(space, "collision/front");
  space->severity = RiskSeverity::CRITICAL;
  space->allow_neighbor_right = true;
  space->allow_right = true;
  space->prefer_direction = -1;
  RiskEvidence evidence = MakeLedgerEvidence(
      RiskType::FRONT_VEHICLE, RiskSeverity::CRITICAL, "front", false, false,
      true, 0.4);
  evidence.evidence_id = "collision/front";
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);

  const auto selected = RunTrajectorySearch(&frame, config);
  ExpectTrue(selected.valid &&
                 selected.type == ResponseTrajectoryType::LATERAL_RIGHT &&
                 selected.lateral_band == LateralBand::NEIGHBOR,
             "brake that cannot stop should try neighbor dodge before emergency");
}

void TestSearchPrefersLateralFirstForSideSqueeze() {
  SafetyGuardianConfig config;
  config.lateral_escape.require_lane_boundary = false;
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  FillEgoTimeTrajectory(frame.mutable_ego_model(), 8.0, 0.2, 21);
  auto* space = frame.mutable_safety_codriver_model()
                    ->action_workspace.mutable_search_space();
  FillOpenSearchSpace(space, "classified/squeeze");
  space->source = RiskType::SIDE_SQUEEZE;
  space->allow_brake = true;
  space->allow_in_lane_left = false;
  space->allow_neighbor_left = false;
  space->allow_in_lane_right = true;
  space->allow_neighbor_right = true;
  space->allow_left = false;
  space->allow_right = true;
  space->prefer_direction = -1;
  RiskEvidence squeeze = MakeLedgerEvidence(
      RiskType::SIDE_SQUEEZE, RiskSeverity::IMMINENT, "41", true, false, true,
      1.0e9, 80.0);
  squeeze.evidence_id = "classified/squeeze";
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(squeeze);

  const auto selected = RunTrajectorySearch(&frame, config);
  ExpectTrue(selected.valid &&
                 selected.type == ResponseTrajectoryType::LATERAL_RIGHT &&
                 selected.lateral_band == LateralBand::IN_LANE,
             "latched left squeeze should dodge in-lane right first");
  ExpectTrue(selected.lateral_shift_m > 0.0,
             "selected dodge should have a positive shift");
  ExpectTrue(!selected.points.empty(),
             "lateral trajectory should include path points");
}

void TestSearchWarningSideSqueezeDoesNotFlipBrakeFirst() {
  SafetyGuardianConfig config;
  config.lateral_escape.require_lane_boundary = false;
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  FillEgoTimeTrajectory(frame.mutable_ego_model(), 10.0, 0.2, 16);
  FillOpenSearchSpace(frame.mutable_safety_codriver_model()
                          ->action_workspace.mutable_search_space(),
                      "collision/front");
  RiskEvidence front = MakeLedgerEvidence(
      RiskType::FRONT_VEHICLE, RiskSeverity::IMMINENT, "front", false, false,
      true, 1.0e9, 80.0);
  front.evidence_id = "collision/front";
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(front);
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeLedgerEvidence(RiskType::SIDE_SQUEEZE, RiskSeverity::WARNING, "",
                         true, false, true));

  const auto selected = RunTrajectorySearch(&frame, config);
  ExpectTrue(selected.valid && selected.type == ResponseTrajectoryType::BRAKE,
             "WARNING side squeeze must not open laterals; front still brakes");
}

void TestSearchSkipsWithoutTimeTrajectory() {
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  FillOpenSearchSpace(frame.mutable_safety_codriver_model()
                          ->action_workspace.mutable_search_space(),
                      "collision/front");
  const auto selected = RunTrajectorySearch(&frame, SafetyGuardianConfig{});
  ExpectTrue(!selected.valid,
             "search without ego time trajectory must stay invalid");
  ExpectTrue(selected.reason.find("time trajectory") != std::string::npos,
             "missing trajectory should explain why search stopped");
}

void TestTrackingFailsafeOnLateralTrackingError() {
  Frame frame = BuildTrackerTestFrame(0.0);
  frame.mutable_ego_model()->has_state = false;
  auto* space = frame.mutable_safety_codriver_model()
                    ->action_workspace.mutable_search_space();
  space->deceleration_max_mps2 = 5.0;
  auto* selected = frame.mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  *selected = BuildTrackerTestTrajectory();
  selected->type = ResponseTrajectoryType::LATERAL_RIGHT;
  selected->deceleration_mps2 = 2.0;
  selected->reason = "first feasible minimum-action lateral trajectory";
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
  planning->reference_path.clear();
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

    WorldModelTrajectoryPoint path_point = trajectory_point;
    path_point.y = 2.0;
    planning->reference_path.emplace_back(path_point);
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
             "followed path should be trajectory_point y=0, not path_point y=2, predicted y=1, or avoidance y=3.5");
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
             "missing trajectory_point should not fall back to path_point or offset predicted");
  ExpectTrue(!output.steering_isvalid,
             "path_point / offset predicted should not produce tracking steer");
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

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::
      TestScenePrefersControlAdjustedTrajectoryAndSamplesWindow();
  deepway::safety_guardian::
      TestSceneFiltersStaticFarObstacleButKeepsDynamicFutureOverlap();
  deepway::safety_guardian::
      TestSceneUsesClassifiedOccPolygonsWhenAvailable();
  deepway::safety_guardian::
      TestSceneUsesClassifiedPredictionObstaclesWhenAvailable();
  deepway::safety_guardian::
      TestLaneConstraintsRequireBoundaryAndRejectRestrictedLine();
  deepway::safety_guardian::TestSearchFindsLeftEscapeWhenRightSideBlocked();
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
      TestTrajectoryTrackingClearsCandidateWithoutAction();
  deepway::safety_guardian::TestSearchSpaceFollowsReleasedPermission();
  deepway::safety_guardian::TestSearchSpaceIgnoresClassifiedWarningAsPrimary();
  deepway::safety_guardian::TestSearchSpaceUsesClassifiedImminentAsPrimary();
  deepway::safety_guardian::TestSearchSpaceRearApproachKeepsBrakeAndInLane();
  deepway::safety_guardian::TestSearchSpaceMergesClassifiedConstraints();
  deepway::safety_guardian::TestSearchSpaceSideSqueezePrefersDodgeKeepsBrake();
  deepway::safety_guardian::TestSearchSpaceClosesWhenAllLateralsSuppressed();
  deepway::safety_guardian::TestSearchSpaceSolidLaneDeniesThatSide();
  deepway::safety_guardian::TestSearchSpaceAllowsSolidWhenConfigured();
  deepway::safety_guardian::TestSearchSpaceAllowsLaneStartingAheadOfEgo();
  deepway::safety_guardian::TestSearchSpaceStrictCoverageStartDeniesAheadLine();
  deepway::safety_guardian::TestSearchSpaceShortLaneDeniesCoverage();
  deepway::safety_guardian::TestSearchSpaceMissingNeighborDeniesThatSide();
  deepway::safety_guardian::TestSearchSpaceDoubleDashedAllowsThatSide();
  deepway::safety_guardian::TestSearchSpaceMixedMarkingAllowsDashedFace();
  deepway::safety_guardian::TestSearchSpaceMixedMarkingDeniesSolidFace();
  deepway::safety_guardian::TestSearchSpaceFarFreespaceNeighborDoesNotCount();
  deepway::safety_guardian::TestSearchSpaceFreespaceDeniesBlockedSide();
  deepway::safety_guardian::TestSearchSpaceMarksMissingFreespaceUnavailable();
  deepway::safety_guardian::TestSearchSpaceHoldsOpenThroughLaneFlicker();
  deepway::safety_guardian::TestSearchSpaceClosesAfterConsecutiveSceneDenies();
  deepway::safety_guardian::TestSearchSpaceLedgerClosesHeldSideImmediately();
  deepway::safety_guardian::TestSearchSpaceNeighborObjDeniesLeft();
  deepway::safety_guardian::TestSearchSpaceNeighborOccDeniesRight();
  deepway::safety_guardian::TestSearchSpaceNeighborExcludesPrimaryTarget();
  deepway::safety_guardian::TestSearchSpaceNeighborDisabledKeepsAxesOpen();
  deepway::safety_guardian::TestFilterForceIncludesPrimaryTarget();
  deepway::safety_guardian::TestSearchSpaceUsesPlatoonAsPrimary();
  deepway::safety_guardian::TestSearchSelectsMinimumBrakeAndStopsAlongPath();
  deepway::safety_guardian::TestSearchEmergencyBrakeWhenLateralClosed();
  deepway::safety_guardian::
      TestSearchInsufficientBrakeTriesNeighborBeforeEmergency();
  deepway::safety_guardian::TestSearchPrefersLateralFirstForSideSqueeze();
  deepway::safety_guardian::
      TestSearchWarningSideSqueezeDoesNotFlipBrakeFirst();
  deepway::safety_guardian::TestSearchSkipsWithoutTimeTrajectory();
  deepway::safety_guardian::TestTrackingFailsafeOnLateralTrackingError();
  deepway::safety_guardian::
      TestTrackingTestModeFollowsPlanningInsteadOfAvoidance();
  deepway::safety_guardian::TestTrackingTestModeRequiresRawPlanningPath();
  deepway::safety_guardian::TestTrackingTestModeRequiresHnpActive();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " lateral escape module tests failed." << std::endl;
    return 1;
  }
  std::cout << "lateral escape module tests passed." << std::endl;
  return 0;
}
