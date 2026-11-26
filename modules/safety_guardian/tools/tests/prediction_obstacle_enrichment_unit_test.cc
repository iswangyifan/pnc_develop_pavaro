/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "common/risk/lon_brake_decel.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"
#include "common/world/world_model.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"
#include "gtest/gtest.h"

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
  region_map.ego_right_area = {MakeBox(-1.454, 9.521, -8.8, -1.3)};
  region_map.ego_right_high_risk_area = {MakeBox(-1.454, 6.521, -3.3, -1.3)};
  region_map.right_crossing_area = {MakeBox(6.521, 16.2, -19.0, 0.0)};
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
         !region.left_crossing_area && !region.right_crossing_area;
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

void TestFrenetEndpointExtension() {
  const EgoState ego = MakeEgo();
  const std::vector<WorldModelTrajectoryPoint> path = {
      PathPt(0.0, 0.0, 0.0), PathPt(5.0, 0.0, 5.0),
      PathPt(10.0, 0.0, 10.0), PathPt(15.02, 0.0, 15.02)};
  PredictionObstacleEnrichmentOptions options;
  options.frenet_local_window_m = 1.0;
  options.frenet_max_s_jump_m = 100.0;
  const double prev_s = 5.0;
  for (const double x : {-20.0, 7.0, 77.368214}) {
    auto obstacle = MakeBoxObstacle(7907, x, 0.4, 13.1, 2.64);
    EnrichPredictionObstacle(ego, 1.0, 1.0, path, nullptr, options,
                             nullptr, &prev_s, &obstacle);
    ExpectNear(obstacle.sl_coordinate.SL_s, x, 1.0e-6,
               "endpoint extension / local window fallback preserves s");
    ExpectNear(obstacle.sl_coordinate.SL_l, 0.4, 1.0e-6,
               "endpoint extension preserves lateral offset");
  }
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
  ExpectNear(front.sl_coordinate.SL_s_dot, 4.0, 0.15,
             "SL_s_dot remains absolute at matched ego speed");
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
  ExpectNear(rear.sl_coordinate.SL_s_dot, 6.0, 0.3,
             "rear SL_s_dot is absolute despite historical point speed");
}

void TestFrenetBeyondPathEndKeepsExtendedSlS() {
  // Predicted path ends at s=30; obstacle far ahead projects past terminus.
  std::vector<WorldModelTrajectoryPoint> predicted = {
      PathPt(0.0, 0.0, 0.0), PathPt(10.0, 0.0, 10.0), PathPt(30.0, 0.0, 30.0)};
  WorldModelHistoryTrajectory history;
  EgoState ego = MakeEgo();
  ego.world_x = 100.0;
  ego.world_y = 50.0;
  ego.world_heading = 0.0;
  const auto path = BuildEgoFrenetReferencePath(ego, history, predicted);

  WorldModelObstacle far = MakeBoxObstacle(3, 82.0, 1.9, 14.0, 3.0);
  far.vx = 0.0;
  far.vy = 0.0;
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr,
                           PredictionObstacleEnrichmentOptions{}, nullptr,
                           nullptr, &far);
  ExpectNear(far.sl_coordinate.SL_s, 82.0, 1.0e-6,
             "beyond-path-end SL_s must preserve extended distance");
}

void TestFrenetAtPathEndWithoutBeyondKeepsRealSlS() {
  // Obstacle near the path terminus but still on-path (raw_t <= 1).
  std::vector<WorldModelTrajectoryPoint> predicted = {
      PathPt(0.0, 0.0, 0.0), PathPt(10.0, 0.0, 10.0), PathPt(30.0, 0.0, 30.0)};
  WorldModelHistoryTrajectory history;
  EgoState ego = MakeEgo();
  ego.world_x = 100.0;
  ego.world_y = 50.0;
  ego.world_heading = 0.0;
  const auto path = BuildEgoFrenetReferencePath(ego, history, predicted);

  WorldModelObstacle near_end = MakeBoxObstacle(4, 29.5, 0.2, 4.0, 2.0);
  near_end.vx = 4.0;
  near_end.vy = 0.0;
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr,
                           PredictionObstacleEnrichmentOptions{}, nullptr,
                           nullptr, &near_end);
  ExpectNear(near_end.sl_coordinate.SL_s, 29.5, 0.2,
             "on-path near terminus must keep real SL_s");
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
  // gap = 20 - 6.521 - 2 = 11.479; remaining = 10.679; closing = ego 4 m/s
  const double expected = (20.0 - 6.521 - 2.0 - 0.8) / 4.0;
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

void TestVirtualObstacleMatchesRealKinematics() {
  ObstacleAccelFilterState real_filter;
  ObstacleAccelFilterState virtual_filter;
  WorldModelObstacle real = MakeBoxObstacle(11, 10.0, -3.0, 8.0, 2.5);
  real.vx = 10.83;
  real.vy = -1.91;
  real.heading = std::atan2(real.vy, real.vx);
  real.has_acceleration = true;
  real.ax = -1.5;
  real.ay = 0.0;
  WorldModelObstacle virt = real;
  virt.id = 800011;
  virt.is_virtual = true;
  EgoState ego = MakeEgo();
  ego.speed_mps = 9.85;
  ego.lateral_speed_mps = 1.74;
  ego.world_heading = 10.0 * M_PI / 180.0;
  EnrichPredictionObstacle(ego, 10.0, 1.2, MakeStraightPath(10.0), nullptr,
                           PredictionObstacleEnrichmentOptions{}, &real_filter,
                           nullptr, &real);
  EnrichPredictionObstacle(ego, 10.0, 1.2, MakeStraightPath(10.0), nullptr,
                           PredictionObstacleEnrichmentOptions{},
                           &virtual_filter, nullptr, &virt);
  ExpectTrue(!real.has_acceleration, "first native speed initializes without acceleration evidence");
  ExpectTrue(!virt.has_acceleration, "virtual first sample also needs another measurement");
  ExpectNear(virt.vx, real.vx, 1.0e-9, "virtual vx matches real");
  ExpectNear(virt.vy, real.vy, 1.0e-9, "virtual vy matches real");
  ExpectNear(virt.ax, real.ax, 1.0e-9, "virtual ax matches real");
  ExpectNear(virt.ay, real.ay, 1.0e-9, "virtual ay matches real");
  ExpectTrue(virt.direction_source == real.direction_source,
             "virtual direction_source matches real");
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
  ExpectTrue(!obstacle.has_acceleration,
             "one native speed measurement cannot establish acceleration");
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
  ExpectTrue(std::fabs(obstacle.kalman_vy) < 8.0,
             "Kalman diagnostic velocity still rejects radar spike");
  ExpectNear(std::hypot(obstacle.vx, obstacle.vy), 20.0, 1e-9,
             "selected velocity preserves current native magnitude");
  ExpectNear(obstacle.vel_y_rel, -20.0, 1e-9,
             "relative velocity uses native magnitude and filtered direction");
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
  options.direction_source = ObstacleDirectionSource::kNative;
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
  ExpectTrue(obstacle.direction_source == "native", "direction_source native");
  ExpectTrue(std::isfinite(obstacle.kalman_vx) && std::isfinite(obstacle.kalman_vy),
             "kalman_vx/vy snapshot after CA filter");
}

void TestFittedVelocityUsesWorldTransformedHistory() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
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
  ExpectTrue(obstacle.has_fitted_direction,
             "matching-speed lead should produce a fitted velocity");
  ExpectNear(obstacle.fitted_heading, 0.0, 1e-8, "history fits forward direction");
  ExpectNear(obstacle.vx, 3.0, 0.25, "selected vx retains native speed");
  ExpectNear(obstacle.vy, 0.0, 0.25, "selected vy is fitted");
  ExpectTrue(obstacle.direction_source == "fitted", "direction_source fitted");
  ExpectNear(obstacle.native_vx, 0.0, 1.0e-9, "native snapshot stays wrong");
}

void TestFittedParkedHistoryIsStationaryInCurrentEgo() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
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
  ExpectTrue(!obstacle.has_fitted_direction,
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
  ExpectTrue(obstacle.direction_source == "native",
             "fitted fallback is raw when history does not move");
  ExpectNear(obstacle.vx, -10.0, 1.0e-9, "fallback preserves raw vx");
  ExpectNear(obstacle.vy, 0.0, 1.0e-9, "fallback preserves raw vy");
}

void TestVirtualUsesFittedVelocitySource() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
  options.fitted_min_points = 4;
  options.fitted_min_dt_sec = 0.3;
  options.fitted_min_displacement_m = 0.5;
  EgoState ego = MakeEgo();
  ego.speed_mps = 10.0;
  WorldModelObstacle obstacle = MakeBoxObstacle(800054, 20.0, 0.0, 4.0, 2.0);
  obstacle.is_virtual = true;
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
  ExpectTrue(obstacle.has_fitted_direction,
             "virtual matching-speed lead should produce a fitted velocity");
  ExpectNear(obstacle.fitted_heading, 0.0, 1e-8, "virtual history fits forward direction");
  ExpectNear(obstacle.vx, 3.0, 0.25, "virtual selected vx retains native speed");
  ExpectNear(obstacle.vy, 0.0, 0.25, "virtual selected vy is fitted");
  ExpectTrue(obstacle.direction_source == "fitted",
             "virtual direction_source is fitted");
  ExpectTrue(!history.samples.empty(), "virtual fills the history buffer");
  ExpectTrue(obstacle.has_acceleration, "virtual Kalman sets has_acceleration");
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

void TestWholeHistoryKeepsHighResidualFit() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
  auto ego = MakeEgo();
  ego.speed_mps = 0.0;
  auto obstacle = MakeBoxObstacle(95, 20.0, -6.0, 4.0, 2.0);
  // Uneven sampling: the newest point jumps. All seven observations must
  // contribute even though the resulting RMS exceeds the legacy threshold.
  const double times[] = {0.0, 0.09, 0.21, 0.38, 0.51, 0.74, 1.0};
  for (const double t : times) {
    obstacle.x = 20.0 + 2.0 * t + (t == 1.0 ? 2.0 : 0.0);
    obstacle.vx = 8.0;
    EnrichPredictionObstacle(ego, 0.0, t, MakeStraightPath(0.0), nullptr,
                             options, &filter, nullptr, &obstacle, nullptr,
                             &history);
  }
  ExpectTrue(obstacle.has_fitted_direction, "high-residual whole-history fit usable");
  ExpectNear(obstacle.fitted_heading, 0.0, 1.0e-8,
             "longitudinal observations retain longitudinal direction");
  ExpectNear(obstacle.history_speed_mps, 4.0, 1.0e-8,
             "historical speed uses endpoint displacement and actual time span");
  ExpectNear(obstacle.history_fit_residual_m, 0.49138617071011553, 1.0e-8,
             "high residual remains available for diagnostics");
  ExpectNear(obstacle.vx, 8.0, 1.0e-8,
             "history direction retains native speed");
  ExpectTrue(obstacle.history_motion_valid,
             "residual does not reject motion evidence");
}

void TestFrame567HistoryUsesAllSamples() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
  options.fitted_min_dt_sec = 0.6;
  auto ego = MakeEgo();
  ego.speed_mps = 0.0;
  auto obstacle = MakeBoxObstacle(99921, 0.0, 0.0, 6.0, 2.5);
  const double times[] = {-0.996341, -0.865143, -0.708440, -0.561940,
                          -0.418619, -0.316282, -0.199007, -0.054240};
  const double xs[] = {7.150074, 8.615133, 10.138153, 12.204301,
                       13.559084, 14.808431, 16.730736, 18.298158};
  const double ys[] = {-3.425398, -3.415559, -3.421938, -3.480735,
                       -3.495552, -3.512827, -3.517735, -3.539308};
  for (int i = 0; i < 8; ++i) {
    obstacle.x = xs[i];
    obstacle.y = ys[i];
    obstacle.vx = 12.0;
    obstacle.vy = 0.0;
    EnrichPredictionObstacle(ego, 0.0, 10.0 + times[i], MakeStraightPath(0.0),
                             nullptr, options, &filter, nullptr, &obstacle,
                             nullptr, &history);
  }
  ExpectTrue(obstacle.has_fitted_direction && obstacle.history_motion_valid,
             "frame 567 target 99921 is no longer rejected by inlier fraction");
  ExpectTrue(obstacle.history_speed_mps > 11.8 &&
                 obstacle.history_speed_mps < 12.0,
             "frame 567 endpoint speed is retained");
  ExpectTrue(obstacle.history_ego_frame.size() == 8,
             "frame 567 retains all eight observations");
}

void TestFittedUnavailableAndLowSpeedHistoryUseCurrentRawVelocity() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
  auto ego = MakeEgo();
  ego.speed_mps = 0.0;
  auto obstacle = MakeBoxObstacle(98, 20.0, -6.0, 4.0, 2.0);
  obstacle.vx = 3.0;
  obstacle.vy = -1.0;
  EnrichPredictionObstacle(ego, 0.0, 0.0, MakeStraightPath(0.0), nullptr,
                           options, &filter, nullptr, &obstacle);
  ExpectTrue(!obstacle.has_fitted_direction &&
                 obstacle.direction_source == "native",
             "missing history falls back to raw velocity");
  ExpectNear(obstacle.vx, 3.0, 1.0e-9, "missing-history raw vx");
  ExpectNear(obstacle.vy, -1.0, 1.0e-9, "missing-history raw vy");

  for (int i = 0; i < 7; ++i) {
    // Alternating jitter keeps endpoint displacement below the referee gate.
    obstacle.x = 20.0 + 0.2 * (i % 2);
    const double raw_vx = 3.0 + 0.1 * i;
    const double raw_vy = -1.0 - 0.1 * i;
    obstacle.vx = raw_vx;
    obstacle.vy = raw_vy;
    EnrichPredictionObstacle(ego, 0.0, 0.1 * (i + 1), MakeStraightPath(0.0),
                             nullptr, options, &filter, nullptr, &obstacle,
                             nullptr, &history);
    ExpectTrue(!obstacle.has_fitted_direction &&
                   obstacle.direction_source == "native",
               "short or low-speed history without usable referee stays native");
    ExpectNear(obstacle.vx, raw_vx, 1.0e-9,
               "fallback takes the current sample raw vx");
    ExpectNear(obstacle.vy, raw_vy, 1.0e-9,
               "fallback takes the current sample raw vy");
  }
  ExpectTrue(obstacle.history_motion_valid,
             "low-speed noisy history remains valid evidence without a residual gate");
}

// Frame-568 style: fitted gates fail, but short XY history agrees with body
// heading more than skewed (vx,vy). Raw-direction fallback must pick heading.
void TestHistoryRefereesHeadingOverSkewedVelocity() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
  options.fitted_min_points = 4;
  options.fitted_min_speed_mps = 1.0;
  auto ego = MakeEgo();
  ego.speed_mps = 0.0;
  auto obstacle = MakeBoxObstacle(8716, 17.2, -3.6, 3.0, 1.1);
  obstacle.heading = 3.132488;  // ~179.5 deg, oncoming
  // Two samples (~0.52 m) along heading — below fitted_min_points.
  for (int i = 0; i < 2; ++i) {
    const double t = 0.05 * i;
    obstacle.x = 17.2 - 0.52 * (i == 0 ? 0.0 : 1.0);
    obstacle.y = -3.6;
    // Skewed velocity (~167 deg) vs body heading (~179.5 deg).
    obstacle.vx = -5.221322;
    obstacle.vy = 1.222066;
    EnrichPredictionObstacle(ego, 0.0, t, MakeStraightPath(0.0), nullptr,
                             options, &filter, nullptr, &obstacle, nullptr,
                             &history);
  }
  ExpectTrue(!obstacle.has_fitted_direction,
             "two-point history must not satisfy fitted_min_points");
  ExpectTrue(obstacle.direction_source == "heading",
             "history referee prefers body heading over skewed velocity");
  const double speed = std::hypot(-5.221322, 1.222066);
  ExpectNear(obstacle.vx, speed * std::cos(obstacle.heading), 1.0e-6,
             "selected vx follows heading with native speed");
  ExpectNear(obstacle.vy, speed * std::sin(obstacle.heading), 1.0e-6,
             "selected vy follows heading with native speed");
}

void TestDimensionQualityGateRejectsFitAndKeepsRawVelocity() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
  auto ego = MakeEgo();
  ego.speed_mps = 0.0;
  auto obstacle = MakeBoxObstacle(99, 20.0, -6.0, 4.0, 2.0);
  for (int i = 0; i < 7; ++i) {
    const double t = 0.1 * i;
    obstacle.x = 20.0 + t;
    obstacle.width = 2.0 + 0.2 * i;
    obstacle.vx = 3.0;
    obstacle.vy = -0.4;
    EnrichPredictionObstacle(ego, 0.0, t, MakeStraightPath(0.0), nullptr,
                             options, &filter, nullptr, &obstacle, nullptr,
                             &history);
    if (i == 0) ApplyLegacyStaticEvidence(true, &history, &obstacle);
  }
  ExpectTrue(!obstacle.history_dimensions_stable &&
                 !obstacle.history_motion_valid &&
                 !obstacle.has_fitted_direction && obstacle.history_is_static,
             "changing width invalidates fit and retains confirmed static");
  // Fit is rejected, but XY still moves along heading=0; referee prefers heading
  // over the skewed raw (vx,vy).
  ExpectTrue(obstacle.direction_source == "heading",
             "dimension failure still referees heading vs raw velocity");
  const double speed = std::hypot(3.0, -0.4);
  ExpectNear(obstacle.vx, speed, 1.0e-6, "dimension failure heading vx");
  ExpectNear(obstacle.vy, 0.0, 1.0e-6, "dimension failure heading vy");
}

void TestHistoryExcursionCannotLookStaticByReturningToStart() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.fitted_min_dt_sec = 0.3;  // Exercise the existing short excursion.
  options.history_fit_residual_gate_m = 1.0;
  auto ego = MakeEgo();
  ego.speed_mps = 0.0;
  auto obstacle = MakeBoxObstacle(96, 20.0, -6.0, 4.0, 2.0);
  const double offsets[] = {0.0, 0.4, 0.8, 0.8, 0.4, 0.0};
  for (int i = 0; i < 6; ++i) {
    obstacle.x = 20.0 + offsets[i];
    obstacle.vx = 8.0;
    EnrichPredictionObstacle(ego, 0.0, 0.1 * i, MakeStraightPath(0.0), nullptr,
                             options, &filter, nullptr, &obstacle, nullptr,
                             &history);
  }
  ExpectNear(obstacle.history_speed_mps, 0.0, 1.0e-8,
             "returning to the start has zero endpoint speed");
  ExpectTrue(obstacle.history_displacement_m >
                     options.history_static_max_displacement_m &&
                 !obstacle.history_is_static,
             "whole-window excursion blocks static despite equal endpoints");
}

void TestHistorySamplingDedupRollbackAndInvalidTime() {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.fitted_min_dt_sec = 0.3;  // Isolate sampling and confirmation counts.
  auto ego = MakeEgo();
  auto obstacle = MakeBoxObstacle(97, 20.0, -6.0, 4.0, 2.0);
  const auto sample = [&](double t) {
    obstacle.x = 20.0;
    obstacle.vx = 8.0;
    EnrichPredictionObstacle(ego, 0.0, t, MakeStraightPath(0.0), nullptr,
                             options, &filter, nullptr, &obstacle, nullptr,
                             &history);
  };
  for (int i = 0; i <= 5; ++i) sample(0.1 * i);
  ExpectTrue(obstacle.history_is_static, "independent samples confirm static");
  for (int i = 0; i < 5; ++i) sample(0.5);
  ExpectTrue(history.samples.size() == 6,
             "duplicate measurement adds no history");
  sample(0.3);
  ExpectTrue(history.samples.size() == 1 && !obstacle.history_is_static,
             "prediction rollback clears history and state");
  sample(std::numeric_limits<double>::quiet_NaN());
  ExpectTrue(history.samples.empty() && !obstacle.history_is_static,
             "invalid time clears history and static evidence");
}

void TestBackwardJumpTranslatesHistory() {
  for (const double heading : {0.0, 2.541033, -1.5707963267948966}) {
    for (int mode = 0; mode < 4; ++mode) {
      const double speed = mode == 2 ? 2.0 : 5.0;
      const double displacement = mode == 0 ? -0.61 : mode == 1 ? -0.59 :
                                  mode == 2 ? -1.0 : 0.5;
      ObstacleHistoryBuffer history;
      history.has_last_sample = true;
      history.last_sample_time_sec = 100.2;
      history.has_trend_velocity = true;
      history.trend_world_vx = speed * std::cos(heading);
      history.trend_world_vy = speed * std::sin(heading);
      for (int i = 0; i < 3; ++i) {
        ObstacleHistorySample p;
        p.t = 100.0 + i * 0.1;
        p.ego_world_heading = heading;
        p.obstacle_x = p.raw_obstacle_x = 20.0 + speed * i * 0.1;
        p.length = 4.0;
        p.width = 2.0;
        history.samples.push_back(p);
      }
      const double old_last = history.samples.back().obstacle_x;
      EgoState ego = MakeEgo();
      ego.world_heading = heading;
      ego.world_x = 10.0 * std::cos(heading);
      ego.world_y = 10.0 * std::sin(heading);
      auto obstacle = MakeBoxObstacle(990, old_last + displacement - 10.0,
                                      0.0, 4.0, 2.0);
      obstacle.vx = speed;
      obstacle.vy = 0.0;
      PredictionObstacleEnrichmentOptions options;
      options.history_window_sec = 2.0;
      EnrichPredictionObstacle(ego, 4.0, 100.3, MakeStraightPath(10.0), nullptr,
                               options, nullptr, nullptr, &obstacle, nullptr,
                               &history);
      const double expected_shift = mode == 0 ? displacement - speed * 0.1 : 0.0;
      ExpectTrue(std::abs(history.samples[0].obstacle_x -
                          (20.0 + expected_shift)) < 1e-8,
                 "only fast backward retreat exceeding 0.6m translates history");
      ExpectTrue(std::abs(history.samples[0].raw_obstacle_x - 20.0) < 1e-8,
                 "original history measurement remains unchanged");
      if (mode == 0) {
        ExpectTrue(std::abs(history.samples[1].obstacle_x -
                            history.samples[0].obstacle_x - speed * 0.1) < 1e-8,
                   "translation retains prior displacement and speed trend");
      }
      if (obstacle.has_fitted_direction) {
        const double native_speed = std::hypot(obstacle.native_vx, obstacle.native_vy);
        ExpectNear(history.trend_world_vx,
                   native_speed * std::cos(obstacle.fitted_heading + heading), 1e-8,
                   "stored trend x is in world coordinates");
        ExpectNear(history.trend_world_vy,
                   native_speed * std::sin(obstacle.fitted_heading + heading), 1e-8,
                   "stored trend y is in world coordinates");
      }
    }
  }
}

void TestFrontGapProjectsAllCorners() {
  auto ego = MakeEgo();
  auto path = MakeStraightPath(4.0);
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kNative;
  PrepareEgoFrontProjection(ego, path, &options);
  auto obstacle = MakeBoxObstacle(1, 20.0, 0.0, 4.0, 2.0);
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr, options,
                           nullptr, nullptr, &obstacle);
  ExpectTrue(obstacle.front_gap.valid && obstacle.front_gap.on_path,
             "straight following gap has a shared path projection");
  ExpectNear(FrontHardBrakeGapM(obstacle, 6.521), 18.0 - 6.521, 1e-8,
             "straight following keeps the physical bumper gap");
  ExpectNear(FrontObstacleNearSM(obstacle), 18.0, 1e-8,
             "lead-bound station does not subtract the ego front twice");
  auto vertical = MakeBoxObstacle(2, 20.0, 0.0, 10.0, 2.0);
  vertical.heading = M_PI / 2.0;
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr, options,
                           nullptr, nullptr, &vertical);
  ExpectNear(vertical.front_gap.near_x, 19.0, 1e-6,
             "nearest contour point stays on the facing edge");
  ExpectNear(vertical.front_gap.near_y, 0.0, 1e-6,
             "edge samples select the point closest to the path, not a corner");
  ExpectNear(vertical.front_gap.gap_m, 19.0 - 6.521, 1e-6,
             "facing edge uses the same reference as the ego front");
  auto overlap = MakeBoxObstacle(3, 6.7, 0.0, 4.0, 2.0);
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr, options,
                           nullptr, nullptr, &overlap);
  ExpectTrue(overlap.front_gap.valid && overlap.front_gap.gap_m <= 1e-8,
             "front-edge contact is never reported as a positive gap");
  auto no_path = MakeBoxObstacle(4, 20.0, 0.0, 4.0, 2.0);
  options.ego_front_projection.reset();
  EnrichPredictionObstacle(ego, 4.0, 1.0, {}, nullptr, options,
                           nullptr, nullptr, &no_path);
  ExpectTrue(no_path.front_gap.valid && !no_path.front_gap.on_path,
             "missing path uses explicitly marked vehicle-axis geometry");
  ExpectNear(no_path.front_gap.gap_m, 18.0 - 6.521, 1e-8,
             "vehicle-axis fallback still uses the nearest contour");
  auto invalid = MakeBoxObstacle(5, 20.0, 0.0, 4.0, 2.0);
  invalid.heading = std::numeric_limits<double>::quiet_NaN();
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr, options,
                           nullptr, nullptr, &invalid);
  ExpectTrue(invalid.front_gap.evaluated && !invalid.front_gap.valid &&
                 !std::isfinite(FrontHardBrakeGapM(invalid, 6.521)),
             "invalid contour cannot silently use an old center-gap approximation");
}

void TestFrontGapPrefersNearestEdgeOverFarCorner() {
  auto ego = MakeEgo();
  std::vector<WorldModelTrajectoryPoint> path(2);
  path[0].x = 0.0;
  path[0].y = 0.0;
  path[0].s = 0.0;
  path[1].x = 5.8;
  path[1].y = 1.3;
  path[1].s = std::hypot(5.8, 1.3);
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kNative;
  PrepareEgoFrontProjection(ego, path, &options);
  auto obstacle = MakeBoxObstacle(34988, 15.545, -1.471, 13.132, 2.819);
  obstacle.heading = 1.628711;
  EnrichPredictionObstacle(ego, 1.0, 1.0, path, nullptr, options, nullptr,
                           nullptr, &obstacle);
  const auto& gap = obstacle.front_gap;
  ExpectTrue(gap.valid && gap.on_path,
             "short curved path still projects the contour");
  ExpectTrue(gap.near_y > -4.0,
             "far lower corner is not selected just because its station is small");
  ExpectNear(gap.gap_m, gap.near_s - gap.ego_front_s, 1e-8,
             "longitudinal gap stays the selected station minus the bumper");
}

void TestFrontGapFrame476() {
  std::string filename = __FILE__;
  filename = filename.substr(0, filename.find_last_of('/')) +
      "/data/front_gap_frame476.csv";
  std::ifstream input(filename);
  ExpectTrue(input.good(), "frame 476 reference fixture is readable");
  if (!input.good()) return;
  std::vector<WorldModelTrajectoryPoint> path;
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#') continue;
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    WorldModelTrajectoryPoint point;
    if (row >> point.x >> point.y >> point.s) path.push_back(point);
  }
  ExpectTrue(path.size() > 100, "frame 476 retains the recorded curved reference");
  auto ego = MakeEgo();
  ego.speed_mps = 4.595269;
  auto obstacle = MakeBoxObstacle(53532, 24.722606, -9.188826,
                                 14.857094, 2.946795);
  obstacle.heading = 1.623630;
  obstacle.vx = -0.885899;
  obstacle.vy = 1.761800;
  PredictionObstacleEnrichmentOptions options;
  options.ego_half_width_m = 1.275;
  options.direction_source = ObstacleDirectionSource::kNative;
  PrepareEgoFrontProjection(ego, path, &options);
  EnrichPredictionObstacle(ego, ego.speed_mps, 1.0, path, nullptr, options,
                           nullptr, nullptr, &obstacle);
  ExpectNear(obstacle.sl_coordinate.SL_s, 17.489922, 1e-3,
             "fixture reproduces the original center projection");
  const auto& gap = obstacle.front_gap;
  ExpectTrue(gap.valid && gap.on_path, "frame 476 gap is projected on the ego path");
  ExpectNear(gap.ego_front_s, 6.598587, 1e-3, "ego front uses the same curved reference");
  ExpectNear(gap.gap_m, gap.near_s - gap.ego_front_s, 1e-8,
             "longitudinal gap is the selected point's station minus the bumper");
  ExpectTrue(std::hypot(gap.near_x - obstacle.x, gap.near_y - obstacle.y) <=
                 0.5 * std::hypot(obstacle.length, obstacle.width) + 1e-6,
             "selected point stays on the obstacle contour");
  ExpectTrue(std::hypot(gap.near_x - 23.643558, gap.near_y - (-16.684815)) > 1.0,
             "minimum-s corner is not selected when it is far from the path");
  const auto kin = ComputeObstacleLonBrakeKinematics(
      ego, ego.speed_mps, obstacle, gap.gap_m,
      {0.0, 10.0, 20.0, 40.0, 60.0, 80.0},
      {3.0, 3.0, 3.0, 3.0, 4.0, 4.5}, 1.2, 0.5);
  ExpectTrue(kin.valid && kin.a_req_mps2 > 0.0,
             "required decel uses the longitudinal gap of the nearest contour point");
  std::cout << "frame476 near_s=" << gap.near_s
            << " ego_front_s=" << gap.ego_front_s << " gap=" << gap.gap_m
            << " req_decel=" << kin.a_req_mps2 << '\n';
  // Verify the per-frame cache gives exactly the standalone enrichment result.
  auto uncached = obstacle;
  options.ego_front_projection.reset();
  EnrichPredictionObstacle(ego, ego.speed_mps, 1.0, path, nullptr, options,
                           nullptr, nullptr, &uncached);
  ExpectNear(uncached.front_gap.gap_m, gap.gap_m, 1e-10,
             "cached and standalone front projections agree");
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(prediction_obstacle_enrichment_unit_test,
     FrontGapRejectsUnboundedSamplingBeforeIntegerConversion) {
  using namespace deepway::safety_guardian;
  auto ego = MakeEgo();
  auto path = MakeStraightPath(4.0);
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kNative;
  PrepareEgoFrontProjection(ego, path, &options);
  // Includes L4-47342's actual length and a count that still fits in int.
  // The latter proves that guarding only integer overflow is insufficient.
  for (const double size : {2616123981824.0, 1000000.0,
                            std::numeric_limits<double>::max()}) {
    for (const bool wide : {false, true}) {
      auto obstacle = MakeBoxObstacle(6017, 12.593895, -4.512214,
                                     wide ? 4.0 : size, wide ? size : 2.0);
      obstacle.heading = 2.79840350151062;
      EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr, options,
                               nullptr, nullptr, &obstacle);
      EXPECT_TRUE(obstacle.front_gap.evaluated);
      EXPECT_FALSE(obstacle.front_gap.valid) << size << " wide=" << wide;
      EXPECT_FALSE(std::isfinite(FrontHardBrakeGapM(obstacle, 6.521)));
    }
  }
}

TEST(prediction_obstacle_enrichment_unit_test,
     FrontGapPreservesLongTruckAndSamplingBudgetBoundary) {
  using namespace deepway::safety_guardian;
  auto ego = MakeEgo();
  auto path = MakeStraightPath(4.0);
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kNative;
  PrepareEgoFrontProjection(ego, path, &options);
  for (const double length : {25.0, 39.5, 40.0}) {
    auto obstacle = MakeBoxObstacle(1, 80.0, 0.0, length, 3.0);
    EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr, options,
                             nullptr, nullptr, &obstacle);
    ASSERT_TRUE(obstacle.front_gap.valid) << length;
    EXPECT_NEAR(obstacle.front_gap.gap_m, 80.0 - length / 2.0 - 6.521,
                1.0e-6);
  }
  auto over_budget = MakeBoxObstacle(2, 80.0, 0.0, 40.5, 3.0);
  EnrichPredictionObstacle(ego, 4.0, 1.0, path, nullptr, options,
                           nullptr, nullptr, &over_budget);
  EXPECT_FALSE(over_budget.front_gap.valid);
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrontGapProjectsAllCorners) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontGapProjectsAllCorners();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrontGapPrefersNearestEdgeOverFarCorner) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontGapPrefersNearestEdgeOverFarCorner();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrontGapFrame476) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontGapFrame476();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrenetEndpointExtension) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetEndpointExtension();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrenetBeyondPathEndKeepsExtendedSlS) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetBeyondPathEndKeepsExtendedSlS();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrenetAtPathEndWithoutBeyondKeepsRealSlS) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetAtPathEndWithoutBeyondKeepsRealSlS();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestBackwardJumpTranslatesHistory) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBackwardJumpTranslatesHistory();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestSoftTtcSubtractsSafetyMargin) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSoftTtcSubtractsSafetyMargin();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestSoftTtcZeroWhenInsideSafetyMargin) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSoftTtcZeroWhenInsideSafetyMargin();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestTractorOverlapIsExclusiveEgoBody) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTractorOverlapIsExclusiveEgoBody();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestTrailerOverlapIsExclusiveEgoBody) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTrailerOverlapIsExclusiveEgoBody();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestHitchGapIsNotEgoBody) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHitchGapIsNotEgoBody();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestSideHighRiskWithoutBodyStillClassifies) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideHighRiskWithoutBodyStillClassifies();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrontBlindWithoutBodyStillClassifies) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontBlindWithoutBodyStillClassifies();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrenetOnPredictedPath) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetOnPredictedPath();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrenetRearOnEgoHistory) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetRearOnEgoHistory();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestVirtualObstacleMatchesRealKinematics) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVirtualObstacleMatchesRealKinematics();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestInternalKalmanIgnoresPerceptionAccel) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInternalKalmanIgnoresPerceptionAccel();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestKalmanPrefersPositionOverRadarLateralSpeed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKalmanPrefersPositionOverRadarLateralSpeed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestKalmanConstantSpeedAccelStaysSmall) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKalmanConstantSpeedAccelStaysSmall();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestParkedCarVelocitySurvivesEgoYaw) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestParkedCarVelocitySurvivesEgoYaw();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestNativeVelocitySourceKeepsPerception) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNativeVelocitySourceKeepsPerception();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFittedVelocityUsesWorldTransformedHistory) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFittedVelocityUsesWorldTransformedHistory();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFittedParkedHistoryIsStationaryInCurrentEgo) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFittedParkedHistoryIsStationaryInCurrentEgo();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestVirtualUsesFittedVelocitySource) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVirtualUsesFittedVelocitySource();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestZeroAyWhenAbsLLarge) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestZeroAyWhenAbsLLarge();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestKeepsAyWhenInEgoLane) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKeepsAyWhenInEgoLane();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestZeroAyWhenSideRegion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestZeroAyWhenSideRegion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestWholeHistoryKeepsHighResidualFit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWholeHistoryKeepsHighResidualFit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFrame567HistoryUsesAllSamples) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrame567HistoryUsesAllSamples();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestFittedUnavailableAndLowSpeedHistoryUseCurrentRawVelocity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFittedUnavailableAndLowSpeedHistoryUseCurrentRawVelocity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestHistoryRefereesHeadingOverSkewedVelocity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHistoryRefereesHeadingOverSkewedVelocity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestHistoryExcursionCannotLookStaticByReturningToStart) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHistoryExcursionCannotLookStaticByReturningToStart();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestHistorySamplingDedupRollbackAndInvalidTime) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHistorySamplingDedupRollbackAndInvalidTime();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_enrichment_unit_test, TestDimensionQualityGateRejectsFitAndKeepsRawVelocity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDimensionQualityGateRejectsFitAndKeepsRawVelocity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

