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
#include "tasks/action/lateral_escape/lateral_escape_tracker.h"
#include "tasks/action/search_space_task.h"
#include "tasks/action/trajectory_tracking_task.h"
#include "common/foundation/dependency_injector.h"
#include "common/ego/ego_model.h"
#include "common/geometry/geometry2d.h"
#include "common/primary_driver/primary_driver_model.h"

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

Frame BuildTrackerTestFrame(double ego_y) {
  Frame frame;
  frame.mutable_world_model()->valid = true;
  auto* ego_model = frame.mutable_ego_model();
  ego_model->has_state = true;
  ego_model->state.valid = true;
  ego_model->state.x = 0.0;
  ego_model->state.y = ego_y;
  ego_model->state.heading = 0.0;
  ego_model->state.speed_mps = 2.0;
  ego_model->planning_frame_state = ego_model->state;
  ego_model->has_planning_frame_state = true;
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
  LateralEscapeTracker tracker;
  const auto control = tracker.Evaluate(frame, plan, escape_config);
  ExpectTrue(control.evaluated && control.tracking_valid,
             "tracker should accept a feasible maneuver");
  ExpectNear(control.limited_steering_deg, 0.0, 1.0e-9,
             "straight maneuver steering");
}

void TestTrackerRejectsLargeTrackingError() {
  LateralEscapeConfig escape_config;
  escape_config.require_lane_boundary = false;
  LateralEscapeTracker tracker;

  Frame offset_frame = BuildTrackerTestFrame(3.0);
  auto plan = BuildTrackerTestTrajectory();
  const auto offset_control =
      tracker.Evaluate(offset_frame, plan, escape_config);
  ExpectTrue(!offset_control.tracking_valid &&
                 offset_control.rejection_reason ==
                     "cross-track error exceeds controller limit",
             "tracker should reject excessive cross-track error");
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
  selected->source = RiskSource::COLLISION;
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
  ExpectNear(output.decelerate, 0.0, 1.0e-9,
             "missing trajectory should clear deceleration");
  ExpectNear(output.steering, 0.0, 1.0e-9,
             "missing trajectory should clear steering");
  ExpectNear(output.steering_rate, 0.0, 1.0e-9,
             "missing trajectory should clear steering rate");
}

void TestSearchSpaceFollowsReleasedPermission() {
  const auto run_case = [](ControlPermissionLevel released_level) {
    Frame frame;
    frame.Init(1, 10.0, InputSnapshot{});
    frame.mutable_safety_codriver_model()->control_permission.released_level =
        released_level;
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
    WorldModelLaneLine lane_line;
    lane_line.points.push_back(WorldModelLanePoint{0.0, 2.0});
    lane_line.points.push_back(WorldModelLanePoint{10.0, 2.0});
    world_model->lane_lines.push_back(lane_line);
    auto* ego_model = frame.mutable_ego_model();
    ego_model->has_capability_limits = true;
    auto* limits = &ego_model->capability_limits;
    limits->valid = true;
    limits->max_brake_deceleration_mps2 = 5.0;
    RiskEvidence evidence;
    evidence.source = RiskSource::COLLISION;
    evidence.severity = RiskSeverity::IMMINENT;
    evidence.target_id = "obstacle";
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    GuardianOutput output;
    SearchSpaceTask task(MakeInjector());
    ExpectTrue(task.Execute(&frame, &output),
               "search space task should execute");
    return frame.safety_codriver_model().action_workspace.search_space();
  };

  const auto brake_only =
      run_case(ControlPermissionLevel::LONGITUDINAL_BRAKE);
  ExpectTrue(brake_only.allow_brake && !brake_only.allow_left &&
                 !brake_only.allow_right,
             "brake-only permission must exclude lateral search");
  const auto lateral =
      run_case(ControlPermissionLevel::LONGITUDINAL_LATERAL);
  ExpectTrue(lateral.allow_brake && lateral.allow_left && lateral.allow_right,
             "lateral permission should enable lateral search");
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
      TestTrackerRejectsLargeTrackingError();
  deepway::safety_guardian::
      TestTrajectoryTrackingBuildsAndLimitsCandidateAction();
  deepway::safety_guardian::
      TestTrajectoryTrackingClearsCandidateWithoutAction();
  deepway::safety_guardian::TestSearchSpaceFollowsReleasedPermission();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " lateral escape module tests failed." << std::endl;
    return 1;
  }
  std::cout << "lateral escape module tests passed." << std::endl;
  return 0;
}
