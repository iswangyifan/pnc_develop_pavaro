/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"
#include "common/world/world_model.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

geometry::Polygon2D MakeBox(double x_min, double x_max, double y_min,
                            double y_max) {
  return {{x_max, y_max}, {x_max, y_min}, {x_min, y_min}, {x_min, y_max}};
}

EgoState MakeEgo() {
  EgoState ego;
  ego.valid = true;
  ego.loc_x = 0.0;
  ego.loc_y = 0.0;
  ego.loc_heading = 0.0;
  ego.speed_mps = 4.0;
  return ego;
}

EgoRegionMap MakeRegionMap() {
  EgoRegionMap region_map;
  region_map.valid = true;
  region_map.has_trailer = true;
  region_map.tractor_polygon = MakeBox(-1.454, 6.521, -1.3, 1.3);
  region_map.trailer_polygon = MakeBox(-12.37, 0.55, -1.275, 1.275);
  region_map.front_blind_area = MakeBox(6.521, 13.521, -1.3, 1.3);
  region_map.front_driving_area = MakeBox(0.0, 14.0, -1.8, 1.8);
  region_map.ego_rear_area = MakeBox(-20.0, 0.0, -5.0, 5.0);
  region_map.ego_right_area = MakeBox(-1.454, 9.521, -8.8, -1.3);
  region_map.ego_right_high_risk_area = MakeBox(-1.454, 6.521, -3.3, -1.3);
  region_map.right_crossing_area = MakeBox(6.521, 16.2, -19.0, 0.0);
  region_map.right_front_cut_in_area = MakeBox(6.521, 26.521, -5.05, -1.3);
  return region_map;
}

WorldModelObstacle MakeBoxObstacle(uint32_t id, double x, double y,
                                   double length, double width) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = length;
  obstacle.width = width;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  return obstacle;
}

WorldModelObstacle Enrich(WorldModelObstacle obstacle,
                          const EgoRegionMap& region_map) {
  PredictionObstacleEnrichmentOptions options;
  EnrichPredictionObstacle(MakeEgo(), 4.0, 1.0,
                           std::vector<WorldModelTrajectoryPoint>{},
                           &region_map, options, nullptr, nullptr, &obstacle);
  return obstacle;
}

bool OnlyEgoBody(const WorldModelObstacle::Region& region) {
  return region.ego_body_area && !region.front_blind_area &&
         !region.front_driving_area && !region.ego_rear_area &&
         !region.ego_left_area && !region.ego_right_area &&
         !region.ego_left_high_risk_area && !region.ego_right_high_risk_area &&
         !region.left_crossing_area && !region.right_crossing_area &&
         !region.left_front_cut_in_area && !region.right_front_cut_in_area;
}

void TestTractorOverlapIsExclusiveEgoBody() {
  // Same geometry as debug 4091: rear-left of the box clips the tractor
  // front-right corner, and also sits in blind / high-risk / right / driving.
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(4091, 7.66, -1.83, 4.0, 1.6), MakeRegionMap());
  ExpectTrue(OnlyEgoBody(obstacle.region),
             "tractor overlap must keep only ego_body_area");
}

void TestTrailerOverlapIsExclusiveEgoBody() {
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(10, -6.0, 0.0, 2.0, 1.0), MakeRegionMap());
  ExpectTrue(OnlyEgoBody(obstacle.region),
             "trailer overlap must keep only ego_body_area");
}

void TestSideHighRiskWithoutBodyStillClassifies() {
  // Right of the tractor, outside the body, inside the high-risk strip.
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(11, 3.0, -2.3, 2.0, 1.0), MakeRegionMap());
  ExpectTrue(!obstacle.region.ego_body_area,
             "right-side obstacle must not be tagged as ego body");
  ExpectTrue(obstacle.region.ego_right_high_risk_area,
             "right-side obstacle should keep high-risk");
  ExpectTrue(obstacle.region.ego_right_area,
             "right-side obstacle should keep right area");
}

void TestFrontBlindWithoutBodyStillClassifies() {
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(12, 8.0, 0.0, 1.0, 1.0), MakeRegionMap());
  ExpectTrue(!obstacle.region.ego_body_area,
             "ahead-of-bumper obstacle must not be tagged as ego body");
  ExpectTrue(obstacle.region.front_blind_area,
             "ahead-of-bumper obstacle should keep front blind");
}

WorldModelTrajectoryPoint PathPt(double x, double y, double s) {
  WorldModelTrajectoryPoint point;
  point.x = x;
  point.y = y;
  point.s = s;
  point.theta = 0.0;
  return point;
}

WorldModelHistoryPoint HistoryPt(double world_x, double world_y) {
  WorldModelHistoryPoint point;
  point.x = world_x;
  point.y = world_y;
  point.theta = 0.0;
  point.v = 4.0;
  return point;
}

void ExpectNear(double value, double expected, double tol,
                const std::string& message) {
  ExpectTrue(std::abs(value - expected) <= tol, message);
}

void TestFrenetOnPredictedPath() {
  std::vector<WorldModelTrajectoryPoint> predicted = {
      PathPt(0.0, 0.0, 0.0), PathPt(10.0, 0.0, 10.0), PathPt(30.0, 0.0, 30.0)};
  WorldModelHistoryTrajectory history;
  EgoState ego = MakeEgo();
  ego.world_x = 100.0;
  ego.world_y = 50.0;
  ego.world_heading = 0.0;
  const auto path = BuildEgoFrenetReferencePath(ego, history, predicted);

  WorldModelObstacle front = MakeBoxObstacle(1, 20.0, 0.4, 4.0, 2.0);
  front.vx = 4.0;
  front.vy = 0.0;
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr,
                           PredictionObstacleEnrichmentOptions{}, nullptr,
                           nullptr, &front);
  ExpectNear(front.sl_coordinate.SL_s, 20.0, 0.15, "front SL_s on predicted");
  ExpectNear(front.sl_coordinate.SL_l, 0.4, 0.15, "front SL_l on predicted");
  ExpectNear(front.sl_coordinate.SL_s_dot, 0.0, 0.15,
             "matched-speed SL_s_dot should be ~0");
  ExpectNear(front.sl_coordinate.SL_l_dot, 0.0, 0.15, "SL_l_dot should be ~0");
}

void TestFrenetRearOnEgoHistory() {
  EgoState ego = MakeEgo();
  ego.world_x = 100.0;
  ego.world_y = 50.0;
  ego.world_heading = 0.0;
  WorldModelHistoryTrajectory history;
  history.valid = true;
  history.points = {HistoryPt(70.0, 50.0), HistoryPt(85.0, 50.0),
                    HistoryPt(100.0, 50.0)};
  std::vector<WorldModelTrajectoryPoint> predicted = {
      PathPt(0.0, 0.0, 0.0), PathPt(20.0, 0.0, 20.0)};
  const auto path = BuildEgoFrenetReferencePath(ego, history, predicted);

  WorldModelObstacle rear = MakeBoxObstacle(2, -15.0, 0.0, 4.0, 2.0);
  rear.vx = 6.0;
  rear.vy = 0.0;
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr,
                           PredictionObstacleEnrichmentOptions{}, nullptr,
                           nullptr, &rear);
  ExpectNear(rear.sl_coordinate.SL_s, -15.0, 0.3, "rear SL_s on ego history");
  ExpectNear(rear.sl_coordinate.SL_l, 0.0, 0.2, "rear SL_l on ego history");
  ExpectNear(rear.sl_coordinate.SL_s_dot, 2.0, 0.3,
             "faster rear SL_s_dot is relative along history");
}

std::vector<WorldModelTrajectoryPoint> MakeStraightPath(double v_mps) {
  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.v = v_mps;
  WorldModelTrajectoryPoint end;
  end.x = 50.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 50.0;
  end.v = v_mps;
  return {start, end};
}

void TestSoftTtcSubtractsSafetyMargin() {
  PredictionObstacleEnrichmentOptions options;
  options.ttc_safety_margin_m = 0.8;
  WorldModelObstacle obstacle = MakeBoxObstacle(20, 20.0, 0.0, 4.0, 2.0);
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  EnrichPredictionObstacle(MakeEgo(), 4.0, 1.0, MakeStraightPath(10.0), nullptr,
                           options, nullptr, nullptr, &obstacle);
  // gap = 20 - 6.521 - 2 = 11.479; remaining = 10.679; closing = 10 m/s
  const double expected = (20.0 - 6.521 - 2.0 - 0.8) / 10.0;
  ExpectTrue(std::fabs(obstacle.ttc_sec - expected) < 1.0e-6,
             "soft TTC must use gap minus 0.8 m safety margin");
}

void TestSoftTtcZeroWhenInsideSafetyMargin() {
  PredictionObstacleEnrichmentOptions options;
  options.ttc_safety_margin_m = 0.8;
  // gap = 9.021 - 6.521 - 2 = 0.5 < 0.8 ⇒ TTC = 0
  WorldModelObstacle obstacle = MakeBoxObstacle(21, 9.021, 0.0, 4.0, 2.0);
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  EnrichPredictionObstacle(MakeEgo(), 4.0, 1.0, MakeStraightPath(10.0), nullptr,
                           options, nullptr, nullptr, &obstacle);
  ExpectTrue(obstacle.ttc_sec == 0.0,
             "soft TTC must be 0 when remaining gap after 0.8 m is not positive");
}

void TestHitchGapIsNotEgoBody() {
  // Artificial split so a gap exists. Production tractor/trailer boxes overlap
  // at the fifth wheel; this only checks the "gap is not body" rule.
  EgoRegionMap region_map;
  region_map.valid = true;
  region_map.has_trailer = true;
  region_map.tractor_polygon = MakeBox(0.0, 6.521, -1.3, 1.3);
  region_map.trailer_polygon = MakeBox(-12.37, -2.0, -1.275, 1.275);
  region_map.ego_rear_area = MakeBox(-20.0, 1.0, -5.0, 5.0);

  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(13, -1.0, 0.0, 0.4, 0.4), region_map);
  ExpectTrue(!obstacle.region.ego_body_area,
             "hitch-gap obstacle must not be tagged as ego body");
  ExpectTrue(obstacle.region.ego_rear_area,
             "hitch-gap obstacle may still sit in rear corridor");
}

void TestVirtualObstacleKeepsPublishedVelocity() {
  ObstacleAccelFilterState filter;
  WorldModelObstacle obstacle = MakeBoxObstacle(99991, 10.0, -3.0, 8.0, 2.5);
  obstacle.is_virtual = true;
  obstacle.vx = 10.83;
  obstacle.vy = -1.91;
  obstacle.heading = std::atan2(obstacle.vy, obstacle.vx);
  EgoState ego = MakeEgo();
  // Close-loop loc.linear_velocity is world-frame; after a 10° yaw it is not
  // (v_forward, v_left). The Kalman must not rewrite virtual (vx, vy).
  ego.speed_mps = 9.85;
  ego.lateral_speed_mps = 1.74;
  ego.world_heading = 10.0 * M_PI / 180.0;
  EnrichPredictionObstacle(ego, 10.0, 1.2, MakeStraightPath(10.0), nullptr,
                           PredictionObstacleEnrichmentOptions{}, &filter,
                           nullptr, &obstacle);
  ExpectNear(obstacle.vx, 10.83, 1.0e-9,
             "virtual vx must stay at the scene-engine value");
  ExpectNear(obstacle.vy, -1.91, 1.0e-9,
             "virtual vy must stay at the scene-engine value");
  ExpectNear(obstacle.heading, std::atan2(-1.91, 10.83), 1.0e-9,
             "virtual heading must stay aligned with (vx, vy)");
}

void TestInternalKalmanIgnoresPerceptionAccel() {
  ObstacleAccelFilterState filter;
  WorldModelObstacle obstacle = MakeBoxObstacle(30, 20.0, 0.0, 4.0, 2.0);
  obstacle.vx = 8.0;
  obstacle.vy = 0.0;
  obstacle.has_acceleration = true;
  obstacle.ax = -9.0;
  obstacle.ay = 4.0;
  EgoState ego = MakeEgo();
  ego.speed_mps = 0.0;
  EnrichPredictionObstacle(ego, 0.0, 1.0, MakeStraightPath(0.0), nullptr,
                           PredictionObstacleEnrichmentOptions{}, &filter,
                           nullptr, &obstacle);
  ExpectTrue(obstacle.has_acceleration,
             "internal kinematic estimate always sets has_acceleration");
  ExpectTrue(std::fabs(obstacle.ax) < 1.0,
             "perception ax must not be copied into the estimate");
  ExpectTrue(std::fabs(obstacle.ay) < 1.0,
             "perception ay must not be copied into the estimate");
}

void TestKalmanPrefersPositionOverRadarLateralSpeed() {
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  EgoState ego = MakeEgo();
  ego.speed_mps = 0.0;
  WorldModelObstacle obstacle = MakeBoxObstacle(31, 15.0, 2.0, 4.0, 2.0);
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  EnrichPredictionObstacle(ego, 0.0, 1.0, MakeStraightPath(0.0), nullptr,
                           options, &filter, nullptr, &obstacle);

  obstacle.x = 15.0;
  obstacle.y = 1.8;  // Δy = -0.2 m / 0.1 s ⇒ about -2 m/s
  obstacle.vx = 0.0;
  obstacle.vy = -20.0;  // radar spike
  obstacle.has_acceleration = true;
  obstacle.ax = 0.0;
  obstacle.ay = 0.0;
  EnrichPredictionObstacle(ego, 0.0, 1.1, MakeStraightPath(0.0), nullptr,
                           options, &filter, nullptr, &obstacle);
  ExpectTrue(obstacle.vy < 0.0, "closing lateral motion should stay negative");
  ExpectTrue(std::fabs(obstacle.vy) < 8.0,
             "radar lateral-speed spike must not pass through the Kalman");
  ExpectTrue(std::fabs(obstacle.vel_y_rel + 2.0) < 3.0,
             "lateral velocity should track position history more than radar");
}

void TestKalmanConstantSpeedAccelStaysSmall() {
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  EgoState ego = MakeEgo();
  ego.speed_mps = 0.0;
  WorldModelObstacle obstacle = MakeBoxObstacle(32, 10.0, 0.0, 4.0, 2.0);
  for (int i = 0; i < 10; ++i) {
    const double t = 1.0 + 0.1 * static_cast<double>(i);
    obstacle.x = 10.0 + 8.0 * 0.1 * static_cast<double>(i);
    obstacle.y = 0.0;
    obstacle.vx = 8.0;
    obstacle.vy = 0.0;
    obstacle.has_acceleration = true;
    obstacle.ax = -5.0;
    EnrichPredictionObstacle(ego, 0.0, t, MakeStraightPath(0.0), nullptr,
                             options, &filter, nullptr, &obstacle);
  }
  ExpectTrue(obstacle.has_acceleration, "constant-speed track has accel flag");
  ExpectTrue(std::fabs(obstacle.vx - 8.0) < 1.5,
             "longitudinal speed should stay near the position rate");
  ExpectTrue(std::fabs(obstacle.ax) < 1.5,
             "constant-speed track should not keep a large accel");
}

void TestNativeVelocitySourceKeepsPerception() {
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.velocity_source = ObstacleVelocitySource::kNative;
  EgoState ego = MakeEgo();
  ego.speed_mps = 0.0;
  WorldModelObstacle obstacle = MakeBoxObstacle(51, 15.0, 2.0, 4.0, 2.0);
  obstacle.vx = 7.0;
  obstacle.vy = -2.0;
  EnrichPredictionObstacle(ego, 0.0, 1.0, MakeStraightPath(0.0), nullptr,
                           options, &filter, nullptr, &obstacle);
  ExpectNear(obstacle.native_vx, 7.0, 1.0e-9, "native_vx snapshot");
  ExpectNear(obstacle.native_vy, -2.0, 1.0e-9, "native_vy snapshot");
  ExpectNear(obstacle.vx, 7.0, 1.0e-9,
             "native source must keep perception vx after Kalman");
  ExpectNear(obstacle.vy, -2.0, 1.0e-9,
             "native source must keep perception vy after Kalman");
  ExpectTrue(obstacle.velocity_source == "native", "velocity_source native");
  ExpectTrue(std::isfinite(obstacle.kalman_vx) && std::isfinite(obstacle.kalman_vy),
             "kalman_vx/vy snapshot after CA filter");
}

void TestFittedVelocityUsesWorldTransformedHistory() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.velocity_source = ObstacleVelocitySource::kFitted;
  options.fitted_min_points = 4;
  options.fitted_min_dt_sec = 0.3;
  options.fitted_min_displacement_m = 0.5;
  EgoState ego = MakeEgo();
  ego.speed_mps = 10.0;
  WorldModelObstacle obstacle = MakeBoxObstacle(52, 20.0, 0.0, 4.0, 2.0);
  for (int i = 0; i < 5; ++i) {
    const double t = 0.25 * static_cast<double>(i);
    ego.world_x = 10.0 * t;
    obstacle.x = 20.0;
    obstacle.y = 0.0;
    obstacle.vx = 0.0;
    obstacle.vy = 3.0;
    EnrichPredictionObstacle(ego, 10.0, t, MakeStraightPath(10.0), nullptr,
                             options, &filter, nullptr, &obstacle, nullptr,
                             &history);
  }
  ExpectTrue(obstacle.has_fitted_velocity,
             "matching-speed lead should produce a fitted velocity");
  ExpectNear(obstacle.fitted_vx, 10.0, 0.25, "fitted vx is world speed");
  ExpectNear(obstacle.fitted_vy, 0.0, 0.25, "fitted vy stays ~0");
  ExpectNear(obstacle.vx, 10.0, 0.25, "selected vx is fitted");
  ExpectNear(obstacle.vy, 0.0, 0.25, "selected vy is fitted");
  ExpectTrue(obstacle.velocity_source == "fitted", "velocity_source fitted");
  ExpectNear(obstacle.native_vx, 0.0, 1.0e-9, "native snapshot stays wrong");
}

void TestFittedParkedHistoryIsStationaryInCurrentEgo() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.velocity_source = ObstacleVelocitySource::kFitted;
  options.fitted_min_points = 4;
  options.fitted_min_dt_sec = 0.3;
  options.fitted_min_displacement_m = 0.5;
  EgoState ego = MakeEgo();
  ego.speed_mps = 10.0;
  WorldModelObstacle obstacle = MakeBoxObstacle(53, 40.0, 0.0, 4.0, 2.0);
  for (int i = 0; i < 5; ++i) {
    const double t = 0.25 * static_cast<double>(i);
    ego.world_x = 10.0 * t;
    obstacle.x = 40.0 - ego.world_x;
    obstacle.y = 0.0;
    obstacle.vx = -10.0;
    obstacle.vy = 0.0;
    EnrichPredictionObstacle(ego, 10.0, t, MakeStraightPath(10.0), nullptr,
                             options, &filter, nullptr, &obstacle, nullptr,
                             &history);
  }
  ExpectTrue(!obstacle.has_fitted_velocity,
             "world-stationary obstacle must not pass min displacement");
  ExpectTrue(obstacle.history_ego_frame.size() >= 4U,
             "parked track still records transformed history");
  double min_x = obstacle.history_ego_frame.front().x;
  double max_x = min_x;
  for (const auto& point : obstacle.history_ego_frame) {
    min_x = std::min(min_x, point.x);
    max_x = std::max(max_x, point.x);
  }
  ExpectTrue(max_x - min_x < 0.2,
             "transformed parked history must sit still in current ego frame");
  ExpectTrue(obstacle.velocity_source == "kalman",
             "fitted fallback is kalman when history does not move");
}

void TestVirtualIgnoresFittedVelocitySource() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.velocity_source = ObstacleVelocitySource::kFitted;
  WorldModelObstacle obstacle = MakeBoxObstacle(54, 10.0, -3.0, 8.0, 2.5);
  obstacle.is_virtual = true;
  obstacle.vx = 10.83;
  obstacle.vy = -1.91;
  EgoState ego = MakeEgo();
  ego.world_x = 5.0;
  EnrichPredictionObstacle(ego, 4.0, 1.0, MakeStraightPath(10.0), nullptr,
                           options, &filter, nullptr, &obstacle, nullptr,
                           &history);
  ExpectNear(obstacle.vx, 10.83, 1.0e-9, "virtual vx stays scene-engine");
  ExpectNear(obstacle.vy, -1.91, 1.0e-9, "virtual vy stays scene-engine");
  ExpectTrue(!obstacle.has_fitted_velocity, "virtual must not fit history");
  ExpectTrue(obstacle.velocity_source == "native",
             "virtual velocity_source is native even if fitted is selected");
  ExpectTrue(history.samples.empty(), "virtual must not fill the history buffer");
}

void TestZeroAyWhenAbsLLarge() {
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  EgoState ego = MakeEgo();
  ego.speed_mps = 0.0;
  ego.lateral_acceleration_mps2 = 0.8;
  WorldModelObstacle obstacle = MakeBoxObstacle(40, 10.0, -4.5, 4.0, 2.0);
  obstacle.vx = 8.0;
  obstacle.vy = 0.0;
  EnrichPredictionObstacle(ego, 0.0, 1.0, MakeStraightPath(0.0), nullptr,
                           options, &filter, nullptr, &obstacle);
  ExpectTrue(std::fabs(obstacle.sl_coordinate.SL_l + 4.5) < 0.2,
             "adjacent obstacle stays at large |l|");
  ExpectNear(obstacle.ay, 0.0, 1.0e-9,
             "large |l| must zero world-frame ay for kinematic collision");
}

void TestKeepsAyWhenInEgoLane() {
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  EgoState ego = MakeEgo();
  ego.speed_mps = 0.0;
  ego.lateral_acceleration_mps2 = 0.8;
  WorldModelObstacle obstacle = MakeBoxObstacle(41, 10.0, 0.3, 4.0, 2.0);
  obstacle.vx = 8.0;
  obstacle.vy = 0.0;
  EnrichPredictionObstacle(ego, 0.0, 1.0, MakeStraightPath(0.0), nullptr,
                           options, &filter, nullptr, &obstacle);
  ExpectTrue(std::fabs(obstacle.sl_coordinate.SL_l) < 0.5,
             "in-lane obstacle has small |l|");
  ExpectTrue(std::fabs(obstacle.ay - 0.8) < 0.15,
             "in-lane world ay should keep ego/Kalman lateral accel");
}

void TestParkedCarVelocitySurvivesEgoYaw() {
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  const double world_x = 17.5;
  const double world_y = -11.15;
  EgoState ego = MakeEgo();
  ego.speed_mps = 3.11;
  ego.lateral_speed_mps = 0.0;
  ego.world_x = 0.0;
  ego.world_y = 0.0;
  ego.world_heading = 0.0;
  ego.yaw_rate = -0.099;

  WorldModelObstacle obstacle = MakeBoxObstacle(886, world_x, world_y, 6.4, 2.6);
  obstacle.vx = 0.0;
  obstacle.vy = 0.14;
  const double dt = 0.1;
  for (int i = 0; i < 20; ++i) {
    if (i > 0) {
      const double heading = ego.world_heading;
      ego.world_x += ego.speed_mps * std::cos(heading) * dt;
      ego.world_y += ego.speed_mps * std::sin(heading) * dt;
      ego.world_heading += ego.yaw_rate * dt;
    }
    const double c = std::cos(ego.world_heading);
    const double s = std::sin(ego.world_heading);
    const double dx = world_x - ego.world_x;
    const double dy = world_y - ego.world_y;
    obstacle.x = dx * c + dy * s;
    obstacle.y = -dx * s + dy * c;
    // Parked in the world: inertial velocity is only the small raw lateral
    // component, expressed in the current vehicle frame.
    obstacle.vx = -0.14 * s;
    obstacle.vy = 0.14 * c;
    EnrichPredictionObstacle(ego, ego.speed_mps, 1.0 + dt * i,
                             MakeStraightPath(0.0), nullptr, options, &filter,
                             nullptr, &obstacle);
  }
  ExpectTrue(std::fabs(obstacle.vy) < 0.6,
             "ego yaw must not turn a parked car into a fast lateral mover");
  ExpectTrue(std::fabs(obstacle.vx) < 0.6,
             "parked car longitudinal speed stays near the raw velocity");
}

void TestZeroAyWhenSideRegion() {
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.kinematic_zero_ay_abs_l_m = 10.0;
  EgoState ego = MakeEgo();
  ego.speed_mps = 0.0;
  ego.lateral_acceleration_mps2 = 0.8;
  WorldModelObstacle obstacle = MakeBoxObstacle(42, 3.0, -2.3, 2.0, 1.0);
  obstacle.vx = 8.0;
  obstacle.vy = 0.0;
  const EgoRegionMap region_map = MakeRegionMap();
  EnrichPredictionObstacle(ego, 0.0, 1.0, MakeStraightPath(0.0), &region_map,
                           options, &filter, nullptr, &obstacle);
  ExpectTrue(obstacle.region.ego_right_area,
             "fixture must sit in ego_right_area");
  ExpectNear(obstacle.ay, 0.0, 1.0e-9,
             "side-region obstacle must zero ay even if |l| gate is loose");
}

}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestSoftTtcSubtractsSafetyMargin();
  deepway::safety_guardian::TestSoftTtcZeroWhenInsideSafetyMargin();
  deepway::safety_guardian::TestTractorOverlapIsExclusiveEgoBody();
  deepway::safety_guardian::TestTrailerOverlapIsExclusiveEgoBody();
  deepway::safety_guardian::TestHitchGapIsNotEgoBody();
  deepway::safety_guardian::TestSideHighRiskWithoutBodyStillClassifies();
  deepway::safety_guardian::TestFrontBlindWithoutBodyStillClassifies();
  deepway::safety_guardian::TestFrenetOnPredictedPath();
  deepway::safety_guardian::TestFrenetRearOnEgoHistory();
  deepway::safety_guardian::TestVirtualObstacleKeepsPublishedVelocity();
  deepway::safety_guardian::TestInternalKalmanIgnoresPerceptionAccel();
  deepway::safety_guardian::TestKalmanPrefersPositionOverRadarLateralSpeed();
  deepway::safety_guardian::TestKalmanConstantSpeedAccelStaysSmall();
  deepway::safety_guardian::TestParkedCarVelocitySurvivesEgoYaw();
  deepway::safety_guardian::TestNativeVelocitySourceKeepsPerception();
  deepway::safety_guardian::TestFittedVelocityUsesWorldTransformedHistory();
  deepway::safety_guardian::TestFittedParkedHistoryIsStationaryInCurrentEgo();
  deepway::safety_guardian::TestVirtualIgnoresFittedVelocitySource();
  deepway::safety_guardian::TestZeroAyWhenAbsLLarge();
  deepway::safety_guardian::TestKeepsAyWhenInEgoLane();
  deepway::safety_guardian::TestZeroAyWhenSideRegion();
  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures << " test(s) failed"
              << std::endl;
    return 1;
  }
  std::cout << "prediction obstacle enrichment tests passed." << std::endl;
  return 0;
}
