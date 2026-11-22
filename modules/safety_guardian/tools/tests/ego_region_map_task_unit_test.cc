/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/geometry/geometry2d.h"
#include "common/guardian/guardian_output.h"
#include "tasks/builders/ego_region_map_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectNear(double actual, double expected, double tol,
                const std::string& message) {
  if (!std::isfinite(actual) || std::fabs(actual - expected) > tol) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << " actual=" << actual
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

SafetyGuardianConfig MakeRegionMapConfig(bool clamp_to_lead) {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.front_driving_lateral_offset_m = 0.3;
  config.ego_region_map.front_driving_clamp_to_lead = clamp_to_lead;
  config.ego_region_map.front_driving_lead_bound_margin_m = 0.0;
  config.ego_region_map.default_lane_width_m = 3.0;
  config.ego_region_map.max_lane_width_m = 5.0;
  config.ego_region_map.rear_lane_count = 3.0;
  config.ego_region_map.front_blind_length_m = 7.0;
  config.ego_region_map.high_risk_front_extend_m = 7.0;
  config.ego_region_map.crossing_lane_count = 5.0;
  config.ego_geometry.trailer.enabled = false;
  return config;
}

void FillEgo(Frame* frame, double speed_mps) {
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  ego->state.speed_mps = speed_mps;
}

void AddLead(InputSnapshot* input, int32_t id, double center_x, double center_y,
             double length, double heading = 0.0) {
  input->lead_vehicles.received = true;
  input->lead_vehicles.last_receive_time_sec = 1.0;
  auto* lead = input->lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(id);
  lead->mutable_position()->set_x(center_x);
  lead->mutable_position()->set_y(center_y);
  lead->mutable_position()->set_theta(heading);
  lead->set_length(length);
  lead->set_width(2.55);
}

double PolygonMaxX(const geom::Polygon2D& polygon) {
  double max_x = -1.0e9;
  for (const auto& point : polygon) {
    max_x = std::max(max_x, point.x);
  }
  return max_x;
}

double PolygonMinX(const geom::Polygon2D& polygon) {
  double min_x = 1.0e9;
  for (const auto& point : polygon) {
    min_x = std::min(min_x, point.x);
  }
  return min_x;
}

double PolygonMaxY(const geom::Polygon2D& polygon) {
  double max_y = -1.0e9;
  for (const auto& point : polygon) {
    max_y = std::max(max_y, point.y);
  }
  return max_y;
}

double PolygonMinY(const geom::Polygon2D& polygon) {
  double min_y = 1.0e9;
  for (const auto& point : polygon) {
    min_y = std::min(min_y, point.y);
  }
  return min_y;
}

double PartsMaxX(const std::vector<geom::Polygon2D>& parts) {
  double max_x = -1.0e9;
  for (const auto& part : parts) {
    max_x = std::max(max_x, PolygonMaxX(part));
  }
  return max_x;
}

double PartsMaxY(const std::vector<geom::Polygon2D>& parts) {
  double max_y = -1.0e9;
  for (const auto& part : parts) {
    max_y = std::max(max_y, PolygonMaxY(part));
  }
  return max_y;
}

double PartsMinY(const std::vector<geom::Polygon2D>& parts) {
  double min_y = 1.0e9;
  for (const auto& part : parts) {
    min_y = std::min(min_y, PolygonMinY(part));
  }
  return min_y;
}

void FillStraightPath(Frame* frame, double length_m, double step_m) {
  auto* predicted = &frame->mutable_ego_model()->ego_predicted_trajectory;
  predicted->path_valid = true;
  predicted->trajectory_valid = false;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->path_points.clear();
  predicted->trajectory_samples.clear();
  for (double s = 0.0; s <= length_m + 1.0e-6; s += step_m) {
    EgoPredictedPathPoint point;
    point.x = s;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = s;
    predicted->path_points.push_back(point);
  }
}

void FillLeftCircularPath(Frame* frame, double radius_m, double length_m,
                          double step_m) {
  auto* predicted = &frame->mutable_ego_model()->ego_predicted_trajectory;
  predicted->path_valid = true;
  predicted->trajectory_valid = false;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->path_points.clear();
  predicted->trajectory_samples.clear();
  for (double s = 0.0; s <= length_m + 1.0e-6; s += step_m) {
    const double theta = s / radius_m;
    EgoPredictedPathPoint point;
    point.x = radius_m * std::sin(theta);
    point.y = radius_m * (1.0 - std::cos(theta));
    point.theta = theta;
    point.s = s;
    predicted->path_points.push_back(point);
  }
}

void FillTimedLeftCircularHorizonSamples(Frame* frame, double radius_m,
                                         double horizon_travel_m,
                                         double speed_mps,
                                         double ds_m = 0.25) {
  auto* predicted = &frame->mutable_ego_model()->ego_predicted_trajectory;
  predicted->trajectory_valid = true;
  predicted->path_valid = false;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->horizon_sec =
      horizon_travel_m / std::max(speed_mps, 1.0e-3);
  predicted->sample_dt_sec = ds_m / std::max(speed_mps, 1.0e-3);
  predicted->trajectory_samples.clear();
  predicted->path_points.clear();
  for (double s = 0.0; s <= horizon_travel_m + 1.0e-9; s += ds_m) {
    const double capped = std::min(horizon_travel_m, s);
    const double theta = capped / radius_m;
    EgoPredictedTrajectorySample sample;
    sample.path_s = capped;
    sample.x = radius_m * std::sin(theta);
    sample.y = radius_m * (1.0 - std::cos(theta));
    sample.theta = theta;
    sample.kappa = 1.0 / radius_m;
    sample.v = speed_mps;
    sample.a = 0.0;
    sample.relative_time = capped / std::max(speed_mps, 1.0e-3);
    predicted->trajectory_samples.push_back(sample);
  }
}

void TestRearCorridorIsPavedInLocFrame() {
  EgoRegionMapTask task(MakeInjector());
  ExpectTrue(task.Init(), "region map init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  ego->state.world_x = -1721.5;
  ego->state.world_y = -286.84;
  ego->state.world_heading = M_PI;
  ego->state.speed_mps = 5.0;

  auto* world_model = frame.mutable_world_model();
  world_model->has_ego_history_path = true;
  world_model->ego_history_path.valid = true;
  WorldModelHistoryPoint a;
  a.x = -1720.5;
  a.y = -286.84;
  a.theta = M_PI;
  a.s = 0.0;
  a.v = 5.0;
  WorldModelHistoryPoint b;
  b.x = -1721.5;
  b.y = -286.84;
  b.theta = M_PI;
  b.s = 1.0;
  b.v = 5.0;
  world_model->ego_history_path.points = {a, b};

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "rear corridor execute");
  const auto& rear =
      frame.world_model().QueryEgoRegionMap().ego_rear_area;
  ExpectTrue(rear.size() >= 4U, "rear area should be a box");
  ExpectNear(PolygonMaxX(rear), -1.454, 1.0e-3,
             "rear near edge is the tractor tail in loc frame");
}

void TestRearAreaClearedWhenReverseGear() {
  SafetyGuardianConfig config = MakeRegionMapConfig(false);
  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "reverse rear init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 2.0);
  frame.mutable_ego_model()->has_chassis = true;
  frame.mutable_ego_model()->chassis.gear = 2;  // GEAR_R

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "reverse rear execute");
  ExpectTrue(frame.world_model().QueryEgoRegionMap().ego_rear_area.empty(),
             "reverse gear clears ego_rear_area");
}

void TestFrontDrivingSweepsFullPredictedPath() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "driving full-path init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  const double path_end = 40.0;
  FillStraightPath(&frame, path_end, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "driving full-path execute");

  const auto& driving =
      frame.world_model().QueryEgoRegionMap().front_driving_area;
  const double half_w = 1.275 + 0.3;
  // Occupancy at path end: front bumper at path_end + front_offset.
  ExpectNear(PolygonMaxX(driving), path_end + 6.521, 0.05,
             "driving far edge is tractor front at predicted path end");
  ExpectNear(PolygonMaxY(driving), half_w, 0.05,
             "driving half-width includes lateral offset");
  ExpectNear(PolygonMinX(driving), -1.454, 0.05,
             "driving sweep includes current tractor rear");
}

void TestFrontDrivingClampedByLead() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(true)));
  ExpectTrue(task.Init(), "driving lead-clamp init");

  InputSnapshot input;
  AddLead(&input, 99990, 40.156158, 0.0, 13.120241);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 10.0);
  FillStraightPath(&frame, 100.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "driving lead-clamp execute");

  const double lead_rear_x = 40.156158 - 0.5 * 13.120241;
  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectTrue(PolygonMaxX(regions.front_driving_area) < lead_rear_x + 6.521 + 1.0,
             "lead-clamped driving should not run far past the lead rear");
  ExpectNear(PartsMaxX(regions.left_crossing_area),
             PolygonMaxX(regions.front_driving_area), 0.5,
             "crossing far edge aligns with lead-clamped front_driving");
}

void TestFrontBlindIsSevenMetersEvenWhenStationary() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "blind stationary init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 0.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "blind stationary execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectTrue(blind.size() >= 4U, "stationary blind should be paved");
  // Heading sweep travel=7: front at 6.521+7, rear at -1.454.
  ExpectNear(PolygonMaxX(blind), 6.521 + 7.0, 0.05,
             "stationary blind reaches bumper+7 m");
  ExpectNear(PolygonMaxY(blind), 1.275, 0.05,
             "blind uses ego half-width without lateral offset");
}

void TestFrontBlindShortenedByTrajectory() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "blind short-path init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 5.0);
  // Timed samples (same source as front_driving), horizon travel 3 m.
  FillTimedLeftCircularHorizonSamples(&frame, 1.0e6, 3.0, 5.0, 0.5);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "blind short-path execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  // Same far travel as driving: min(7, sample path_s end=3).
  ExpectNear(PolygonMaxX(regions.front_blind_area),
             PolygonMaxX(regions.front_driving_area), 0.2,
             "moving blind far matches driving corridor end");
  ExpectNear(PolygonMaxX(regions.front_blind_area), 6.521 + 3.0, 0.25,
             "moving blind cuts off at timed-sample path end");
}

void TestFrontBlindCappedAtSevenWhenPathLong() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "blind long-path init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillStraightPath(&frame, 100.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "blind long-path execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectNear(PolygonMaxX(blind), 6.521 + 7.0, 0.15,
             "moving blind never exceeds front_blind_length_m");
}

void TestFrontBlindFollowsCurvedPath() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "blind curve init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 5.0);
  FillLeftCircularPath(&frame, 80.0, 80.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "blind curve execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectTrue(PolygonMaxY(blind) > 1.275 + 0.2,
             "curved blind occupancy leaves the ego-x axis");
}

void TestFrontDrivingShortCurvedHorizonFollowsPath() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "short-curve driving init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 1.0);
  FillTimedLeftCircularHorizonSamples(&frame, 10.0, 4.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "short-curve driving execute");

  const auto& driving =
      frame.world_model().QueryEgoRegionMap().front_driving_area;
  ExpectTrue(driving.size() > 4U,
             "short curved horizon should pave occupancy, not a heading box");
  ExpectTrue(PolygonMaxY(driving) > 1.275 + 0.3 + 0.5,
             "short curved driving must leave the heading-aligned box, max_y=" +
                 std::to_string(PolygonMaxY(driving)));
}

void TestCrossingIsConstantWidthFiveLanes() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "crossing width init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillStraightPath(&frame, 40.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "crossing width execute");

  const auto& left =
      frame.world_model().QueryEgoRegionMap().left_crossing_area;
  const double driving_half = 1.275 + 0.3;
  // Outer = driving_half + 5*lane_width - front_driving_offset = half_w + 5*3.
  const double outer = 1.275 + 5.0 * 3.0;
  ExpectTrue(!left.empty(), "crossing segments should be paved");
  ExpectNear(PartsMinY(left), driving_half, 0.05,
             "left crossing inner edge hugs driving outer contour");
  ExpectNear(PartsMaxY(left), outer, 0.05,
             "left crossing outer is half_w + crossing_lane_count * lane_width");
}

void TestCrossingAlignedWithDrivingFar() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "crossing align-driving init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillStraightPath(&frame, 40.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "crossing align-driving execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectNear(PartsMaxX(regions.left_crossing_area),
             PolygonMaxX(regions.front_driving_area), 0.5,
             "crossing far edge aligns with front_driving");
  ExpectNear(PartsMaxX(regions.left_crossing_area), 40.0 + 6.521, 0.5,
             "crossing bumper-corner ribbon reaches path-end bumper");
}

void TestCrossingFollowsCurvedPath() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(false)));
  ExpectTrue(task.Init(), "crossing curve init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillLeftCircularPath(&frame, 80.0, 80.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "crossing curve execute");

  const auto& left =
      frame.world_model().QueryEgoRegionMap().left_crossing_area;
  ExpectTrue(!left.empty(), "curved crossing should pave segments");
  ExpectTrue(PartsMaxY(left) > 1.275 + 5.0 * 3.0 + 5.0,
             "left crossing must follow the left-curving driving contour");
}

void TestRearWidthUsesDefaultLaneWidth() {
  SafetyGuardianConfig config = MakeRegionMapConfig(false);
  config.ego_region_map.default_lane_width_m = 3.0;
  config.ego_region_map.rear_lane_count = 3.0;
  config.world_model.history_retain_length_m = 50.0;
  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "rear width init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 5.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "rear width execute");

  const auto& rear =
      frame.world_model().QueryEgoRegionMap().ego_rear_area;
  const double half = 0.5 * 3.0 * 3.0;
  ExpectNear(PolygonMaxY(rear), half, 1.0e-3,
             "rear width is rear_lane_count * default_lane_width");
  ExpectNear(PolygonMinY(rear), -half, 1.0e-3,
             "rear width is symmetric about the body axis");
}

void TestHighRiskForwardExtendsFromBumper() {
  SafetyGuardianConfig config = MakeRegionMapConfig(false);
  config.ego_region_map.high_risk_lateral_m = 2.0;
  config.ego_region_map.high_risk_front_extend_m = 7.0;
  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "high-risk forward init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillStraightPath(&frame, 100.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "high-risk forward execute");

  const auto& left_parts =
      frame.world_model().QueryEgoRegionMap().ego_left_high_risk_area;
  ExpectTrue(left_parts.size() >= 2U,
             "high-risk has body flank plus forward segment(s)");
  // Bumper 6.521 + 7 m along path (hat travel = min(7, corridor_end)).
  ExpectNear(PartsMaxX(left_parts), 6.521 + 7.0, 0.2,
             "high-risk forward hat reaches bumper + high_risk_front_extend_m");
  // Hat outer = driving_half + high_risk_lateral - front_driving_offset
  // (= half_w + high_risk_lateral, same as body high-risk outer).
  ExpectNear(PartsMaxY(left_parts), 1.275 + 2.0, 0.05,
             "high-risk hat outer matches body high_risk_outer");
  ExpectNear(PartsMinY(left_parts), 1.275, 0.05,
             "high-risk body inner edge is ego half-width like side bands");
}

void TestHighRiskForwardFollowsCurvedPath() {
  SafetyGuardianConfig config = MakeRegionMapConfig(false);
  config.ego_region_map.high_risk_front_extend_m = 7.0;
  config.ego_region_map.high_risk_lateral_m = 2.0;
  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "high-risk curve init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillLeftCircularPath(&frame, 80.0, 80.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "high-risk curve execute");

  const auto& left_parts =
      frame.world_model().QueryEgoRegionMap().ego_left_high_risk_area;
  ExpectTrue(PartsMaxY(left_parts) > 1.275 + 2.0 + 0.5,
             "high-risk hat must follow left-curving driving contour, max_y=" +
                 std::to_string(PartsMaxY(left_parts)));
}

void TestHighRiskForwardShortenedByDriving() {
  SafetyGuardianConfig config = MakeRegionMapConfig(false);
  config.ego_region_map.high_risk_front_extend_m = 7.0;
  config.ego_region_map.high_risk_lateral_m = 2.0;
  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "high-risk short-horizon init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  // Path ends 2 m past axle → hat travel = min(7, 2) = 2.
  FillStraightPath(&frame, 2.0, 0.5);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "high-risk short-horizon execute");

  const auto& left_parts =
      frame.world_model().QueryEgoRegionMap().ego_left_high_risk_area;
  ExpectNear(PartsMaxX(left_parts), 6.521 + 2.0, 0.2,
             "high-risk hat travel shortened to corridor_end_s");
}

void TestSideBandsUseDefaultLaneWidth() {
  SafetyGuardianConfig config = MakeRegionMapConfig(false);
  config.ego_region_map.default_lane_width_m = 3.0;
  config.ego_region_map.side_adjacent_lane_count = 1.0;
  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "side width init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 5.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "side width execute");

  const auto& left_parts =
      frame.world_model().QueryEgoRegionMap().ego_left_area;
  ExpectTrue(left_parts.size() == 1U, "no-trailer side has one convex part");
  ExpectNear(PolygonMaxY(left_parts.front()), 1.275 + 3.0, 1.0e-3,
             "side band outer edge uses default_lane_width_m");
}

void TestSideBandsKeepArticulationNotch() {
  SafetyGuardianConfig config = MakeRegionMapConfig(false);
  config.ego_geometry.trailer.enabled = true;
  config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m = 0.3;
  config.ego_geometry.trailer.hitch_to_trailer_axle_m = 9.0;
  config.ego_geometry.trailer.trailer_front_offset_m = 9.85;
  config.ego_geometry.trailer.trailer_rear_offset_m = 3.07;
  config.ego_geometry.trailer.trailer_half_width_m = 1.275;
  config.ego_region_map.side_adjacent_lane_count = 1.0;
  config.ego_region_map.default_lane_width_m = 3.0;
  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "side notch init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 5.0);
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.trailer_jointed = true;
  // Trailer swung to the right → hitch bay must stay uncovered by either part.
  const double articulation = -0.6;
  ego->has_trailer_articulation = true;
  ego->trailer_articulation_rad = articulation;
  ego->has_trailer_heading = true;
  ego->trailer_heading = articulation;

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "side notch execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectTrue(regions.has_trailer, "side notch requires trailer body");
  const auto& left = regions.ego_left_area;
  ExpectTrue(left.size() == 2U,
             "articulated side band keeps tractor and trailer as two parts");

  // Chord between tractor front-outer and trailer rear-outer: its midpoint
  // sits in the bay that a ConvexHull join would fill — outside both parts.
  const double half_w = 1.275;
  const double outer = half_w + 3.0;
  const geom::Point2D tractor_front_outer{6.521, outer};
  const double hitch_x = -0.3;
  const double trailer_axle_x =
      hitch_x - 9.0 * std::cos(articulation);
  const double trailer_axle_y = -9.0 * std::sin(articulation);
  const double c = std::cos(articulation);
  const double s = std::sin(articulation);
  const geom::Point2D trailer_rear_outer{
      trailer_axle_x - 3.07 * c - outer * s,
      trailer_axle_y - 3.07 * s + outer * c};
  const geom::Point2D chord_mid{
      0.5 * (tractor_front_outer.x + trailer_rear_outer.x),
      0.5 * (tractor_front_outer.y + trailer_rear_outer.y)};
  ExpectTrue(!geom::IsPointInsidePolygon(chord_mid, left[0]) &&
                 !geom::IsPointInsidePolygon(chord_mid, left[1]),
             "left side parts must leave hitch bay open (no filled hull)");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(ego_region_map_task_unit_test, TestRearCorridorIsPavedInLocFrame) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearCorridorIsPavedInLocFrame();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestRearAreaClearedWhenReverseGear) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearAreaClearedWhenReverseGear();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestFrontDrivingSweepsFullPredictedPath) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontDrivingSweepsFullPredictedPath();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestFrontDrivingClampedByLead) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontDrivingClampedByLead();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestFrontBlindIsSevenMetersEvenWhenStationary) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontBlindIsSevenMetersEvenWhenStationary();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestFrontBlindShortenedByTrajectory) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontBlindShortenedByTrajectory();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestFrontBlindCappedAtSevenWhenPathLong) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontBlindCappedAtSevenWhenPathLong();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestFrontBlindFollowsCurvedPath) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontBlindFollowsCurvedPath();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestFrontDrivingShortCurvedHorizonFollowsPath) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontDrivingShortCurvedHorizonFollowsPath();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestCrossingIsConstantWidthFiveLanes) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingIsConstantWidthFiveLanes();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestCrossingAlignedWithDrivingFar) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingAlignedWithDrivingFar();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestCrossingFollowsCurvedPath) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingFollowsCurvedPath();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestRearWidthUsesDefaultLaneWidth) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearWidthUsesDefaultLaneWidth();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestHighRiskForwardExtendsFromBumper) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskForwardExtendsFromBumper();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestHighRiskForwardFollowsCurvedPath) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskForwardFollowsCurvedPath();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestHighRiskForwardShortenedByDriving) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskForwardShortenedByDriving();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestSideBandsUseDefaultLaneWidth) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideBandsUseDefaultLaneWidth();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(ego_region_map_task_unit_test, TestSideBandsKeepArticulationNotch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideBandsKeepArticulationNotch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

