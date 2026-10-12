/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/geometry/geometry2d.h"
#include "common/guardian/guardian_output.h"
#include "tasks/builders/ego_region_map_task.h"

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

WorldModelHistoryPoint MakeHistoryPoint(double x, double y, double theta,
                                        double s) {
  WorldModelHistoryPoint point;
  point.x = x;
  point.y = y;
  point.theta = theta;
  point.s = s;
  point.v = 5.0;
  return point;
}

SafetyGuardianConfig MakeRegionMapConfig(bool clamp_to_lead) {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.front_driving_lateral_offset_m = 0.5;
  config.ego_region_map.front_driving_max_s_m = 80.0;
  config.ego_region_map.front_driving_stop_speed_mps = 0.2;
  config.ego_region_map.front_driving_clamp_to_lead = clamp_to_lead;
  config.ego_region_map.front_driving_lead_bound_margin_m = 0.0;
  config.ego_region_map.cut_in_adjacent_lane_count = 1.0;
  config.ego_geometry.trailer.enabled = false;
  return config;
}

SafetyGuardianConfig MakeCutInConfig(bool clamp_to_lead) {
  return MakeRegionMapConfig(clamp_to_lead);
}

SafetyGuardianConfig MakeFrontDrivingConfig(bool clamp_to_lead) {
  return MakeRegionMapConfig(clamp_to_lead);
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

void FillTractorWorldPose(Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->state.world_x = -1721.5;
  ego->state.world_y = -286.84;
  ego->state.world_heading = M_PI;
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

void FillStraightPath(Frame* frame, double length_m, double step_m) {
  auto* predicted = &frame->mutable_ego_model()->ego_predicted_trajectory;
  predicted->path_valid = true;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->path_points.clear();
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
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->path_points.clear();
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
  // World path along -x, current pose at the newest point.
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1671.5, -286.84, M_PI, 0.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1696.5, -286.84, M_PI, 25.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1721.5, -286.84, M_PI, 50.0));

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "region map execute");

  const auto& rear = frame.world_model().QueryEgoRegionMap().ego_rear_area;
  ExpectTrue(rear.size() >= 4U, "rear corridor should have a polygon");

  double min_x = 1.0e9;
  double max_x = -1.0e9;
  double min_y = 1.0e9;
  double max_y = -1.0e9;
  bool stays_in_loc = !rear.empty();
  for (const auto& point : rear) {
    min_x = std::min(min_x, point.x);
    max_x = std::max(max_x, point.x);
    min_y = std::min(min_y, point.y);
    max_y = std::max(max_y, point.y);
    if (std::fabs(point.x) > 80.0 || std::fabs(point.y) > 20.0) {
      stays_in_loc = false;
    }
  }

  ExpectTrue(stays_in_loc,
             "rear corridor must be in loc, not world / UTM");
  ExpectTrue(min_x < -20.0, "rear corridor should extend behind ego");
  ExpectTrue(max_x < 20.0, "rear corridor should not stretch far ahead");
  ExpectTrue(min_y > -10.0 && max_y < 10.0,
             "rear corridor lateral extent should stay near ego lane");
}

void FillLocHistoryBehindEgo(Frame* frame) {
  auto* world_model = frame->mutable_world_model();
  world_model->has_ego_history_path = true;
  world_model->ego_history_path.valid = true;
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1671.5, -286.84, M_PI, 0.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1696.5, -286.84, M_PI, 25.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1721.5, -286.84, M_PI, 50.0));
}

void TestRearAreaClearedWhenReverseGear() {
  EgoRegionMapTask task(MakeInjector());
  ExpectTrue(task.Init(), "reverse rear-area init");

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
  ego->state.speed_mps = 1.15;
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 1.15;
  ego->chassis.gear = 2;  // GEAR_R
  FillLocHistoryBehindEgo(&frame);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "reverse rear-area execute");
  ExpectTrue(frame.world_model().QueryEgoRegionMap().ego_rear_area.empty(),
             "reverse gear must leave ego_rear_area empty");
}

void TestRearAreaKeptWhenStandstillLocSpeedNegative() {
  EgoRegionMapTask task(MakeInjector());
  ExpectTrue(task.Init(), "standstill rear-area init");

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
  ego->state.speed_mps = -0.001;
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = 0.0;
  ego->chassis.gear = 4;  // GEAR_D
  ego->chassis.direction = 2;  // STANDSTILL
  FillLocHistoryBehindEgo(&frame);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "standstill rear-area execute");
  ExpectTrue(
      frame.world_model().QueryEgoRegionMap().ego_rear_area.size() >= 4U,
      "standstill loc-speed noise must not clear ego_rear_area");
}

void FillStoppingTrajectory(Frame* frame, double cruise_s, double stop_s,
                            double cruise_v) {
  auto* predicted = &frame->mutable_ego_model()->ego_predicted_trajectory;
  predicted->trajectory_valid = true;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->trajectory_samples.clear();
  const double step = 5.0;
  for (double s = 0.0; s <= stop_s + 1.0e-6; s += step) {
    EgoPredictedTrajectorySample sample;
    sample.path_s = s;
    sample.x = s;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.v = s <= cruise_s + 1.0e-6 ? cruise_v : 0.0;
    sample.relative_time = s / std::max(cruise_v, 1.0e-3);
    predicted->trajectory_samples.push_back(sample);
  }
}

// Axle-origin timed samples: last.path_s is horizon travel, not bumper+travel.
void FillTimedHorizonSamples(Frame* frame, double horizon_travel_m,
                             double speed_mps, double dt_sec = 0.2) {
  auto* predicted = &frame->mutable_ego_model()->ego_predicted_trajectory;
  predicted->trajectory_valid = true;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->horizon_sec =
      horizon_travel_m / std::max(speed_mps, 1.0e-3);
  predicted->sample_dt_sec = dt_sec;
  predicted->trajectory_samples.clear();
  for (double t = 0.0; t <= predicted->horizon_sec + 1.0e-9; t += dt_sec) {
    const double s = std::min(horizon_travel_m, speed_mps * t);
    EgoPredictedTrajectorySample sample;
    sample.path_s = s;
    sample.x = s;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.v = speed_mps;
    sample.a = 0.0;
    sample.relative_time = t;
    predicted->trajectory_samples.push_back(sample);
  }
  if (predicted->trajectory_samples.empty() ||
      predicted->trajectory_samples.back().path_s + 1.0e-6 < horizon_travel_m) {
    EgoPredictedTrajectorySample sample;
    sample.path_s = horizon_travel_m;
    sample.x = horizon_travel_m;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.v = speed_mps;
    sample.relative_time = predicted->horizon_sec;
    predicted->trajectory_samples.push_back(sample);
  }
}

void TestCutInSharesDrivingFarWithoutLead() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in no-lead init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 19.178602);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in no-lead execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double expected_far_x = 6.521 + 80.0;
  ExpectNear(PolygonMaxX(regions.left_front_cut_in_area), expected_far_x,
             1.0e-6, "without lead, cut-in far edge follows driving max_s");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), expected_far_x, 1.0e-6,
             "without lead, crossing far edge follows driving max_s");
  ExpectNear(PolygonMaxX(regions.front_driving_area), expected_far_x, 1.0e-6,
             "front driving far edge is the same without lead");
}

void TestCutInClampedToLeadRear() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in lead clamp init");

  InputSnapshot input;
  AddLead(&input, 99990, 42.632258, -0.254606, 13.025147);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 19.178602);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in lead clamp execute");

  const double lead_rear_x = 42.632258 - 0.5 * 13.025147;
  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectNear(PolygonMaxX(regions.left_front_cut_in_area), lead_rear_x, 1.0e-4,
             "cut-in far edge should sit at the lead rear with driving");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), 6.521 + 80.0, 1.0e-4,
             "crossing far edge should keep max_s, not the lead rear");
  ExpectNear(PolygonMaxX(regions.front_driving_area), lead_rear_x, 1.0e-4,
             "front driving far edge should match cut-in at the lead rear");
}

void TestFrontBlindIsEgoWidthStripAheadOfBumper() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.front_blind_length_m = 7.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "front-blind strip init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 2.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-blind strip execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectTrue(blind.size() >= 4U, "blind strip should be a corridor polygon");

  const double bumper_x = 6.521;
  const double half_w = 1.275;
  const double length = 7.0;
  ExpectNear(PolygonMinX(blind), bumper_x, 1.0e-3,
             "blind strip starts at the bumper");
  ExpectNear(PolygonMaxX(blind), bumper_x + length, 1.0e-3,
             "blind strip extends 7 m ahead of the bumper");
  ExpectNear(PolygonMinY(blind), -half_w, 1.0e-3,
             "blind strip right edge is ego half-width");
  ExpectNear(PolygonMaxY(blind), half_w, 1.0e-3,
             "blind strip left edge is ego half-width");
}

void TestFrontBlindFollowsCurvedPath() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.front_blind_length_m = 7.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "front-blind curved-path init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 2.0);
  FillLeftCircularPath(&frame, 80.0, 80.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-blind curved-path execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectTrue(blind.size() > 4U, "blind strip should pave along the path");
  ExpectTrue(PolygonMaxY(blind) > 1.275 + 0.5,
             "blind strip must follow the left-curving path, not a heading box");
  ExpectTrue(PolygonMinX(blind) > 6.0,
             "blind strip should stay ahead of the bumper on a left curve");
}

void TestFrontBlindClampedToLeadRear() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.front_blind_length_m = 7.0;
  config.ego_region_map.front_driving_lead_bound_margin_m = 0.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "front-blind lead clamp init");

  InputSnapshot input;
  const double lead_length = 10.0;
  const double lead_rear_x = 10.0;
  AddLead(&input, 99990, lead_rear_x + 0.5 * lead_length, 0.0, lead_length);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 2.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-blind lead clamp execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectNear(PolygonMinX(blind), 6.521, 1.0e-3,
             "blind strip still starts at the bumper");
  ExpectNear(PolygonMaxX(blind), lead_rear_x, 1.0e-3,
             "blind far edge should sit at the nearer lead rear, not 7 m");
}

void TestFrontBlindKeepsLengthWhenLeadFartherThan7m() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.front_blind_length_m = 7.0;
  config.ego_region_map.front_driving_lead_bound_margin_m = 0.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "front-blind far-lead init");

  InputSnapshot input;
  AddLead(&input, 99990, 42.632258, -0.254606, 13.025147);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 2.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-blind far-lead execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectNear(PolygonMaxX(blind), 6.521 + 7.0, 1.0e-3,
             "far lead should leave the 7 m blind length unchanged");
}

void TestFrontBlindKeepsLengthWhenPathStopsEarly() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.front_blind_length_m = 7.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "front-blind stop-length init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 2.0);
  // Path ends 2.5 m past the bumper, inside the 7 m blind length.
  auto* predicted = &frame.mutable_ego_model()->ego_predicted_trajectory;
  predicted->path_valid = true;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  const double path_end_s = 9.0;
  for (double s = 0.0; s <= path_end_s + 1.0e-6; s += 1.0) {
    EgoPredictedPathPoint point;
    point.x = s;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = s;
    predicted->path_points.push_back(point);
  }

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-blind stop-length execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectNear(PolygonMinX(blind), 6.521, 1.0e-3,
             "blind strip still starts at the bumper");
  ExpectNear(PolygonMaxX(blind), 6.521 + 7.0, 1.0e-3,
             "a short stopping path must not shrink the 7 m blind length");
  ExpectTrue(PolygonMaxX(blind) > path_end_s + 1.0,
             "blind far edge must extend past the path end");
}

void TestCutInSharesDrivingClampOff() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(false)));
  ExpectTrue(task.Init(), "cut-in clamp-off init");

  InputSnapshot input;
  AddLead(&input, 99990, 42.632258, -0.254606, 13.025147);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 19.178602);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in clamp-off execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double expected_far_x = 6.521 + 80.0;
  ExpectNear(PolygonMaxX(regions.left_front_cut_in_area), expected_far_x,
             1.0e-6, "disabling driving clamp restores the 80 m cut-in length");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), expected_far_x, 1.0e-6,
             "crossing far edge is max_s / stop even when driving clamp is on");
  ExpectNear(PolygonMaxX(regions.front_driving_area), expected_far_x, 1.0e-6,
             "front driving far edge matches cut-in when clamp is off");
}

void TestCutInAlongStraightPathSharesDrivingMaxS() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in straight-path init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 19.178602);
  // Path past bumper+80 so far edge is the bumper-relative max_s cap.
  FillStraightPath(&frame, 100.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in straight-path execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const auto& left = regions.left_front_cut_in_area;
  const double expected_far_x = 6.521 + 80.0;
  ExpectTrue(left.size() > 4U,
             "path-following cut-in should have more than 4 vertices");
  ExpectNear(PolygonMinX(regions.front_driving_area), 6.521, 1.0e-3,
             "front driving corridor starts at the bumper");
  ExpectNear(PolygonMaxX(left), expected_far_x, 1.0e-3,
             "straight path cut-in far edge follows driving max_s from bumper");
  ExpectNear(PolygonMaxX(regions.front_driving_area), expected_far_x, 1.0e-3,
             "front driving far edge matches cut-in along the path");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), expected_far_x, 1.0e-3,
             "straight path crossing far edge follows bumper+max_s");
  ExpectNear(PolygonMinY(left), 1.275, 1.0e-3,
             "straight path left cut-in inner edge stays at half width");
  ExpectNear(PolygonMaxY(left), 1.275 + 3.75, 1.0e-3,
             "straight path left cut-in outer edge stays at one lane");
  const double crossing_base = 1.275 + 0.5;
  const double crossing_far = crossing_base + (25.0 / 3.6) * 2.5;
  ExpectNear(PolygonMinY(regions.left_crossing_area), 0.0, 1.0e-3,
             "straight path left crossing inner edge stays on centerline");
  ExpectNear(PolygonMaxY(regions.left_crossing_area), crossing_far, 1.0e-3,
             "straight path left crossing outer edge spreads with v_cross*T");
}

void TestCutInAndDrivingStopBeforeLead() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in stop-before-lead init");

  InputSnapshot input;
  AddLead(&input, 99990, 40.156158, 0.0, 13.120241);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 5.0);
  FillStoppingTrajectory(&frame, 20.0, 35.0, 5.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in stop-before-lead execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double lead_rear_x = 40.156158 - 0.5 * 13.120241;
  const double stop_s = 20.0;
  ExpectNear(PolygonMaxX(regions.front_driving_area), stop_s, 1.0e-3,
             "front driving should stop where the timed trajectory stops");
  ExpectNear(PolygonMaxX(regions.left_front_cut_in_area), stop_s, 1.0e-3,
             "cut-in should share the driving stop s, not the lead rear");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), stop_s, 1.0e-3,
             "crossing should still follow the planning stop, not max_s");
  ExpectTrue(PolygonMaxX(regions.left_front_cut_in_area) + 1.0 < lead_rear_x,
             "planning stop must beat the lead-rear clamp");
}

void TestFrontDrivingWithoutLeadKeepsMaxS() {
  EgoRegionMapTask task(MakeInjector(MakeFrontDrivingConfig(true)));
  ExpectTrue(task.Init(), "front-driving no-lead init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 13.7);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-driving no-lead execute");

  ExpectNear(PolygonMaxX(
                 frame.world_model().QueryEgoRegionMap().front_driving_area),
             6.521 + 80.0, 1.0e-6,
             "without lead, front driving far edge follows max_s from bumper");
}

void TestFrontDrivingTimedHorizonStartsAtBumperAndAddsTravel() {
  EgoRegionMapTask task(MakeInjector(MakeFrontDrivingConfig(true)));
  ExpectTrue(task.Init(), "front-driving timed-horizon init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 2.841323);
  // 4 s axle-origin samples end near path_s≈11.4; corridor far = bumper+travel.
  const double horizon_travel = 11.365291;
  FillTimedHorizonSamples(&frame, horizon_travel, 2.841323);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "front-driving timed-horizon execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double expected_far = 6.521 + horizon_travel;
  ExpectNear(PolygonMinX(regions.front_driving_area), 6.521, 1.0e-3,
             "timed-horizon front driving starts at the bumper");
  ExpectNear(PolygonMaxX(regions.front_driving_area), expected_far, 1.0e-3,
             "timed-horizon far edge is bumper + sample travel");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), expected_far, 1.0e-3,
             "crossing shares bumper+horizon without lead");
  ExpectTrue(PolygonMaxX(regions.front_driving_area) > horizon_travel + 1.0,
             "far edge must extend past the axle-origin sample end");
}

void TestFrontDrivingTimedHorizonClampedByLeadRear() {
  EgoRegionMapTask task(MakeInjector(MakeFrontDrivingConfig(true)));
  ExpectTrue(task.Init(), "front-driving timed-horizon lead init");

  InputSnapshot input;
  // Lead rear ≈ 14.17, between sample end (~11.4) and bumper+horizon (~17.9).
  AddLead(&input, 99990, 18.062107, -0.086069, 7.792);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 2.841323);
  const double horizon_travel = 11.365291;
  FillTimedHorizonSamples(&frame, horizon_travel, 2.841323);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "front-driving timed-horizon lead execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double lead_rear_x = 18.062107 - 0.5 * 7.792;
  const double unclamped_far = 6.521 + horizon_travel;
  ExpectNear(PolygonMinX(regions.front_driving_area), 6.521, 1.0e-3,
             "lead-clamped timed driving still starts at the bumper");
  ExpectNear(PolygonMaxX(regions.front_driving_area), lead_rear_x, 1.0e-3,
             "timed-horizon far edge is clamped to the lead rear");
  ExpectTrue(PolygonMaxX(regions.front_driving_area) > horizon_travel + 0.5,
             "lead clamp still past the axle-origin sample end");
  ExpectTrue(PolygonMaxX(regions.front_driving_area) + 1.0 < unclamped_far,
             "lead clamp is tighter than bumper+horizon");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), unclamped_far, 1.0e-3,
             "crossing keeps bumper+horizon and is not lead-clamped");
}

void TestFrontDrivingClampedToLeadRear() {
  EgoRegionMapTask task(MakeInjector(MakeFrontDrivingConfig(true)));
  ExpectTrue(task.Init(), "front-driving lead clamp init");

  InputSnapshot input;
  AddLead(&input, 99990, 40.156158, -1.139401, 13.120241);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 13.7);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-driving lead clamp execute");

  const double lead_rear_x = 40.156158 - 0.5 * 13.120241;
  const double far_x = PolygonMaxX(
      frame.world_model().QueryEgoRegionMap().front_driving_area);
  ExpectNear(far_x, lead_rear_x, 1.0e-4,
             "front driving far edge should sit at the lead rear");
  ExpectTrue(far_x + 1.0 < 6.521 + 80.0,
             "lead clamp should be tighter than the 80 m max_s");
}

void TestFrontDrivingClampedToLeadRearAlongPath() {
  EgoRegionMapTask task(MakeInjector(MakeFrontDrivingConfig(true)));
  ExpectTrue(task.Init(), "front-driving path clamp init");

  InputSnapshot input;
  AddLead(&input, 99990, 40.156158, 0.0, 13.120241);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 13.7);
  FillStraightPath(&frame, 100.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-driving path clamp execute");

  const double lead_rear_x = 40.156158 - 0.5 * 13.120241;
  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double far_x = PolygonMaxX(regions.front_driving_area);
  ExpectNear(PolygonMinX(regions.front_driving_area), 6.521, 1.0e-3,
             "path-following front driving starts at the bumper");
  ExpectNear(far_x, lead_rear_x, 1.0e-3,
             "path-following front driving far edge should sit at the lead rear");
  ExpectNear(PolygonMaxX(regions.left_crossing_area), 6.521 + 80.0, 1.0e-3,
             "path-following crossing keeps bumper+max_s, not the lead rear");
}

void TestLeadClampFollowsTrajectoryOnUTurn() {
  EgoRegionMapTask task(MakeInjector(MakeRegionMapConfig(true)));
  ExpectTrue(task.Init(), "u-turn lead clamp init");

  // Left circular path. The lead box sits on the arc, but one corner's ego-x
  // is behind the bumper. Heading-min-x would collapse the strip to the
  // bumper; the path itself meets the box much later.
  const double radius = 12.0;
  const double lead_s = 28.0;
  const double lead_length = 14.0;
  const double heading = lead_s / radius;
  InputSnapshot input;
  AddLead(&input, 99990, radius * std::sin(heading),
          radius * (1.0 - std::cos(heading)), lead_length, heading);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 5.0);
  FillLeftCircularPath(&frame, radius, 40.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "u-turn lead clamp execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double blind_y = PolygonMaxY(regions.front_blind_area);
  const double driving_y = PolygonMaxY(regions.front_driving_area);
  const double cut_in_y = PolygonMaxY(regions.left_front_cut_in_area);
  const double crossing_y = PolygonMaxY(regions.left_crossing_area);
  ExpectTrue(regions.front_blind_area.size() >= 4U,
             "u-turn blind polygon should stay a strip");
  ExpectTrue(blind_y > 5.0 && blind_y < 10.0,
             "u-turn blind keeps the 7 m length instead of collapsing at the bumper, y=" +
                 std::to_string(blind_y));
  ExpectTrue(driving_y > 12.0 && driving_y < 18.0,
             "u-turn driving far edge follows the along-path lead entry, y=" +
                 std::to_string(driving_y));
  ExpectTrue(cut_in_y > 12.0 && cut_in_y < 20.0,
             "u-turn cut-in shares the along-path lead entry, y=" +
                 std::to_string(cut_in_y));
  ExpectTrue(driving_y > blind_y + 3.0,
             "u-turn lead is beyond 7 m, so driving extends past the blind strip, driving_y=" +
                 std::to_string(driving_y) + " blind_y=" + std::to_string(blind_y));
  ExpectTrue(crossing_y > 20.0,
             "u-turn crossing stays on max_s / path end and is not lead-clamped, y=" +
                 std::to_string(crossing_y));
}

void TestFrontDrivingClampDisabledKeepsMaxS() {
  EgoRegionMapTask task(MakeInjector(MakeFrontDrivingConfig(false)));
  ExpectTrue(task.Init(), "front-driving clamp-off init");

  InputSnapshot input;
  AddLead(&input, 99990, 40.156158, -1.139401, 13.120241);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 13.7);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-driving clamp-off execute");

  ExpectNear(PolygonMaxX(
                 frame.world_model().QueryEgoRegionMap().front_driving_area),
             6.521 + 80.0, 1.0e-6,
             "disabling clamp restores the 80 m front driving length");
}

void TestCutInFollowsCurvedPath() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in curved-path init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 19.178602);
  FillLeftCircularPath(&frame, 80.0, 80.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in curved-path execute");

  const auto& left =
      frame.world_model().QueryEgoRegionMap().left_front_cut_in_area;
  const auto& right =
      frame.world_model().QueryEgoRegionMap().right_front_cut_in_area;
  ExpectTrue(left.size() > 4U, "left cut-in should pave along the path");
  ExpectTrue(right.size() > 4U, "right cut-in should pave along the path");

  const double heading_aligned_outer = 1.275 + 3.75;
  ExpectTrue(PolygonMaxY(left) > heading_aligned_outer + 5.0,
             "left cut-in must follow the left-curving path, not a heading box");
  ExpectTrue(PolygonMaxY(right) > 5.0,
             "right cut-in far edge should also shift left with the path");
  ExpectTrue(PolygonMinY(right) < 0.0,
             "right cut-in should still cover the right adjacent lane");

  const auto& left_cross =
      frame.world_model().QueryEgoRegionMap().left_crossing_area;
  const auto& right_cross =
      frame.world_model().QueryEgoRegionMap().right_crossing_area;
  const double heading_aligned_cross_far =
      1.275 + 0.5 + (25.0 / 3.6) * 2.5;
  ExpectTrue(left_cross.size() > 4U, "left crossing should pave along the path");
  ExpectTrue(right_cross.size() > 4U,
             "right crossing should pave along the path");
  ExpectTrue(PolygonMaxY(left_cross) > heading_aligned_cross_far + 5.0,
             "left crossing must follow the left-curving path, not a heading funnel");
  ExpectTrue(PolygonMaxY(right_cross) > 5.0,
             "right crossing far edge should also shift left with the path");
}

void FillValidTrailer(InputSnapshot* input, double articulation_rad) {
  input->trailer_detection.received = true;
  input->trailer_detection.last_receive_time_sec = 1.0;
  input->trailer_detection_snapshot.set_valid(true);
  input->trailer_detection_snapshot.set_theta(articulation_rad);
}

void TestSideBandsIncludeTrailerWhenPoseValid() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.side_longitudinal_extend_m = 3.0;
  config.ego_region_map.high_risk_front_extend_m = 8.0;
  config.ego_region_map.high_risk_rear_extend_m = 0.0;
  config.ego_geometry.trailer.enabled = true;
  config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m = 0.3;
  config.ego_geometry.trailer.hitch_to_trailer_axle_m = 9.0;
  config.ego_geometry.trailer.trailer_front_offset_m = 9.85;
  config.ego_geometry.trailer.trailer_rear_offset_m = 3.07;
  config.ego_geometry.trailer.trailer_half_width_m = 1.275;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "trailer side-band init");

  InputSnapshot input;
  FillValidTrailer(&input, 0.0);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 10.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "trailer side-band execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectTrue(regions.has_trailer,
             "valid trailer pose should populate trailer body");

  const double tractor_only_rear = -1.454;
  const double trailer_tail = -(0.3 + 9.0 + 3.07);
  ExpectNear(PolygonMinX(regions.ego_left_area), trailer_tail, 1.0e-6,
             "left wide band should be flush with trailer tail");
  ExpectNear(PolygonMinX(regions.ego_right_area), trailer_tail, 1.0e-6,
             "right wide band should be flush with trailer tail");
  ExpectTrue(PolygonMinX(regions.ego_left_area) < tractor_only_rear - 1.0,
             "left wide band must extend behind tractor-only strip");
  const double high_risk_front = 6.521 + 8.0;
  ExpectNear(PolygonMinX(regions.ego_left_high_risk_area), trailer_tail,
             1.0e-6, "left high-risk band should be flush with trailer tail");
  ExpectNear(PolygonMinX(regions.ego_right_high_risk_area), trailer_tail,
             1.0e-6,
             "right high-risk band should be flush with trailer tail");
  ExpectNear(PolygonMaxX(regions.ego_left_high_risk_area), high_risk_front,
             1.0e-6, "left high-risk band should extend 8 m ahead of bumper");
  ExpectNear(PolygonMaxX(regions.ego_right_high_risk_area), high_risk_front,
             1.0e-6, "right high-risk band should extend 8 m ahead of bumper");
}

void TestSideBandsTractorOnlyFlushAtRear() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.side_longitudinal_extend_m = 3.0;
  config.ego_region_map.high_risk_front_extend_m = 8.0;
  config.ego_region_map.high_risk_rear_extend_m = 0.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "tractor-only side-band init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "tractor-only side-band execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectTrue(!regions.has_trailer, "trailer collision disabled");
  const double tractor_rear = -1.454;
  const double wide_front = 6.521 + 3.0;
  const double high_risk_front = 6.521 + 8.0;
  ExpectNear(PolygonMinX(regions.ego_left_area), tractor_rear, 1.0e-6,
             "no-trailer left wide band should be flush with tractor tail");
  ExpectNear(PolygonMinX(regions.ego_right_area), tractor_rear, 1.0e-6,
             "no-trailer right wide band should be flush with tractor tail");
  ExpectNear(PolygonMaxX(regions.ego_left_area), wide_front, 1.0e-6,
             "no-trailer left wide band should extend 3 m ahead of tractor");
  ExpectNear(PolygonMinX(regions.ego_left_high_risk_area), tractor_rear, 1.0e-6,
             "no-trailer left high-risk band should be flush with tractor tail");
  ExpectNear(PolygonMinX(regions.ego_right_high_risk_area), tractor_rear, 1.0e-6,
             "no-trailer right high-risk band should be flush with tractor tail");
  ExpectNear(PolygonMaxX(regions.ego_left_high_risk_area), high_risk_front,
             1.0e-6,
             "no-trailer left high-risk band should extend 8 m ahead of bumper");
  ExpectNear(PolygonMaxX(regions.ego_right_high_risk_area), high_risk_front,
             1.0e-6,
             "no-trailer right high-risk band should extend 8 m ahead of bumper");
}

SafetyGuardianConfig MakeTrailerRegionConfig() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.rear_lane_count = 3.0;
  config.ego_region_map.default_lane_width_m = 3.75;
  config.world_model.history_retain_length_m = 50.0;
  config.ego_geometry.trailer.enabled = true;
  config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m = 0.3;
  config.ego_geometry.trailer.hitch_to_trailer_axle_m = 9.0;
  config.ego_geometry.trailer.trailer_front_offset_m = 9.85;
  config.ego_geometry.trailer.trailer_rear_offset_m = 3.07;
  config.ego_geometry.trailer.trailer_half_width_m = 1.275;
  return config;
}

void TestRearAreaAnchoredAtTrailerTailWhenPoseValid() {
  EgoRegionMapTask task(MakeInjector(MakeTrailerRegionConfig()));
  ExpectTrue(task.Init(), "trailer rear-area init");

  InputSnapshot input;
  FillValidTrailer(&input, 0.0);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 10.0);
  FillTractorWorldPose(&frame);
  FillLocHistoryBehindEgo(&frame);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "trailer rear-area execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectTrue(regions.has_trailer, "valid trailer should populate body");
  ExpectTrue(regions.ego_rear_area.size() >= 4U,
             "trailer rear corridor should have a polygon");
  const double trailer_tail = -(0.3 + 9.0 + 3.07);
  ExpectNear(PolygonMaxX(regions.ego_rear_area), trailer_tail, 1.0e-3,
             "rear area near edge should sit on the trailer tail");
  ExpectTrue(PolygonMaxX(regions.ego_rear_area) < -1.0,
             "rear area must not stay anchored at the tractor origin");
  ExpectTrue(PolygonMinX(regions.ego_rear_area) < trailer_tail - 10.0,
             "rear area should still extend backward along history");
}

void TestRearAreaNearEdgeStaysOnTrailerHeading() {
  EgoRegionMapTask task(MakeInjector(MakeTrailerRegionConfig()));
  ExpectTrue(task.Init(), "yawed rear-edge init");

  InputSnapshot input;
  FillValidTrailer(&input, 0.0);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 10.0);
  FillTractorWorldPose(&frame);

  auto* world_model = frame.mutable_world_model();
  world_model->has_ego_history_path = true;
  world_model->ego_history_path.valid = true;
  // Loc (-40, 0) then (-20, 4): the chord into the trailer tail is not the
  // trailer heading. World heading PI maps loc (x, y) to world
  // (ego_x - x, ego_y - y).
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1681.5, -286.84, M_PI, 0.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1701.5, -290.84, M_PI, 20.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1721.5, -286.84, M_PI, 40.0));

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "yawed rear-edge execute");

  const auto& rear = frame.world_model().QueryEgoRegionMap().ego_rear_area;
  ExpectTrue(rear.size() >= 4U, "yawed history should still pave a rear area");
  const double trailer_tail = -(0.3 + 9.0 + 3.07);
  const double half_w = 0.5 * 3.0 * 3.75;
  double best_x = -1.0e9;
  double second_x = -1.0e9;
  double best_y = 0.0;
  double second_y = 0.0;
  for (const auto& point : rear) {
    if (point.x > best_x) {
      second_x = best_x;
      second_y = best_y;
      best_x = point.x;
      best_y = point.y;
    } else if (point.x > second_x) {
      second_x = point.x;
      second_y = point.y;
    }
  }
  ExpectNear(best_x, trailer_tail, 1.0e-3,
             "near-edge corner must stay on the trailer tail");
  ExpectNear(second_x, trailer_tail, 1.0e-3,
             "near edge must stay perpendicular to the trailer heading");
  ExpectNear(std::fabs(best_y - second_y), 2.0 * half_w, 1.0e-3,
             "near edge should span the rear corridor width");
  ExpectNear(PolygonMinX(rear), trailer_tail - 50.0, 1.0e-3,
             "yawed history must not bend the rear box");
  ExpectNear(PolygonMaxY(rear), half_w, 1.0e-3,
             "rear box stays on the trailer heading, not the history chord");
  ExpectNear(PolygonMinY(rear), -half_w, 1.0e-3,
             "rear box stays on the trailer heading, not the history chord");
}

void TestRearAreaFallbackBehindTrailerWithoutHistory() {
  EgoRegionMapTask task(MakeInjector(MakeTrailerRegionConfig()));
  ExpectTrue(task.Init(), "trailer rear fallback init");

  InputSnapshot input;
  FillValidTrailer(&input, 0.0);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 10.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "trailer rear fallback execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectTrue(regions.ego_rear_area.size() >= 4U,
             "no history should still place a rear box at the trailer");
  const double trailer_tail = -(0.3 + 9.0 + 3.07);
  ExpectNear(PolygonMaxX(regions.ego_rear_area), trailer_tail, 1.0e-6,
             "fallback rear box near edge should be the trailer tail");
  ExpectNear(PolygonMinX(regions.ego_rear_area), trailer_tail - 50.0, 1.0e-6,
             "fallback rear box should use history retain length behind tail");
}

void TestRearAreaFollowsArticulatedTrailerTail() {
  EgoRegionMapTask task(MakeInjector(MakeTrailerRegionConfig()));
  ExpectTrue(task.Init(), "articulated rear-area init");

  InputSnapshot input;
  FillValidTrailer(&input, 0.5 * M_PI);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 10.0);
  FillTractorWorldPose(&frame);
  FillLocHistoryBehindEgo(&frame);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "articulated rear-area execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  ExpectTrue(regions.has_trailer, "articulated trailer should populate body");
  ExpectTrue(regions.ego_rear_area.size() >= 4U,
             "articulated rear corridor should have a polygon");
  const double hitch_x = -0.3;
  const double trailer_tail_y = -(9.0 + 3.07);
  ExpectNear(PolygonMaxY(regions.ego_rear_area), trailer_tail_y, 0.5,
             "rear area near edge should follow the jackknifed trailer tail");
  ExpectTrue(PolygonMinY(regions.ego_rear_area) < trailer_tail_y - 5.0,
             "rear area should extend behind the trailer, not along the tractor");
  ExpectTrue(std::fabs(PolygonMaxX(regions.ego_rear_area) - hitch_x) < 8.0,
             "articulated rear area should stay near the trailer, not tractor x=0 history");
}

void TestHighRiskFrontFollowsCurvedPath() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.high_risk_lateral_m = 1.0;
  config.ego_region_map.high_risk_front_extend_m = 8.0;
  config.ego_region_map.high_risk_rear_extend_m = 0.0;
  config.ego_region_map.front_driving_max_s_m = 80.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "high-risk curve init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillLeftCircularPath(&frame, 80.0, 80.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "high-risk curve execute");

  const auto& left =
      frame.world_model().QueryEgoRegionMap().ego_left_high_risk_area;
  const double heading_aligned_outer = 1.275 + 1.0;
  const double heading_aligned_front = 6.521 + 8.0;
  ExpectTrue(left.size() > 4U,
             "left high-risk front should pave along the path");
  ExpectTrue(PolygonMaxY(left) > heading_aligned_outer + 0.8,
             "left high-risk front must follow the left-curving path");
  ExpectTrue(PolygonMaxX(left) < heading_aligned_front - 0.02,
             "curved high-risk front should not be a heading-aligned 8 m box");
}

void TestHighRiskFrontShortensAtStop() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.high_risk_front_extend_m = 8.0;
  config.ego_region_map.high_risk_rear_extend_m = 0.0;
  config.ego_region_map.front_driving_stop_speed_mps = 0.2;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "high-risk stop init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 5.0);
  FillStoppingTrajectory(&frame, 10.0, 20.0, 5.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "high-risk stop execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double stop_s = 10.0;
  const double heading_aligned_front = 6.521 + 8.0;
  ExpectNear(PolygonMaxX(regions.front_driving_area), stop_s, 1.0e-3,
             "front driving should stop where the timed trajectory stops");
  ExpectNear(PolygonMaxX(regions.ego_left_high_risk_area), stop_s, 1.0e-3,
             "high-risk front should shorten to the planning stop");
  ExpectNear(PolygonMaxX(regions.ego_right_high_risk_area), stop_s, 1.0e-3,
             "right high-risk front should shorten to the planning stop");
  ExpectTrue(PolygonMaxX(regions.ego_left_high_risk_area) + 1.0 <
                 heading_aligned_front,
             "planning stop must beat the 8 m high-risk cap");
}

void TestHighRiskFrontCappedAtExtendAlongPath() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_region_map.high_risk_front_extend_m = 8.0;
  config.ego_region_map.front_driving_max_s_m = 80.0;
  config.ego_geometry.trailer.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "high-risk 8 m cap init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 10.0);
  FillStraightPath(&frame, 100.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "high-risk 8 m cap execute");

  const auto& regions = frame.world_model().QueryEgoRegionMap();
  const double high_risk_front = 6.521 + 8.0;
  const double driving_far = 6.521 + 80.0;
  ExpectNear(PolygonMaxX(regions.ego_left_high_risk_area), high_risk_front,
             1.0e-3, "straight-path high-risk front should stop at bumper+8 m");
  ExpectNear(PolygonMinX(regions.front_driving_area), 6.521, 1.0e-3,
             "front driving starts at the bumper along the path");
  ExpectNear(PolygonMaxX(regions.front_driving_area), driving_far, 1.0e-3,
             "front driving far edge is bumper + max_s along the path");
  ExpectTrue(PolygonMaxX(regions.ego_left_high_risk_area) + 1.0 <
                 PolygonMaxX(regions.front_driving_area),
             "high-risk front must stay shorter than the driving corridor");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestRearCorridorIsPavedInLocFrame();
  deepway::safety_guardian::TestRearAreaClearedWhenReverseGear();
  deepway::safety_guardian::TestRearAreaKeptWhenStandstillLocSpeedNegative();
  deepway::safety_guardian::TestCutInSharesDrivingFarWithoutLead();
  deepway::safety_guardian::TestCutInClampedToLeadRear();
  deepway::safety_guardian::TestFrontBlindIsEgoWidthStripAheadOfBumper();
  deepway::safety_guardian::TestFrontBlindFollowsCurvedPath();
  deepway::safety_guardian::TestFrontBlindClampedToLeadRear();
  deepway::safety_guardian::TestFrontBlindKeepsLengthWhenLeadFartherThan7m();
  deepway::safety_guardian::TestFrontBlindKeepsLengthWhenPathStopsEarly();
  deepway::safety_guardian::TestCutInSharesDrivingClampOff();
  deepway::safety_guardian::TestCutInAlongStraightPathSharesDrivingMaxS();
  deepway::safety_guardian::TestCutInAndDrivingStopBeforeLead();
  deepway::safety_guardian::TestFrontDrivingWithoutLeadKeepsMaxS();
  deepway::safety_guardian::TestFrontDrivingTimedHorizonStartsAtBumperAndAddsTravel();
  deepway::safety_guardian::TestFrontDrivingTimedHorizonClampedByLeadRear();
  deepway::safety_guardian::TestFrontDrivingClampedToLeadRear();
  deepway::safety_guardian::TestFrontDrivingClampedToLeadRearAlongPath();
  deepway::safety_guardian::TestLeadClampFollowsTrajectoryOnUTurn();
  deepway::safety_guardian::TestFrontDrivingClampDisabledKeepsMaxS();
  deepway::safety_guardian::TestCutInFollowsCurvedPath();
  deepway::safety_guardian::TestSideBandsIncludeTrailerWhenPoseValid();
  deepway::safety_guardian::TestSideBandsTractorOnlyFlushAtRear();
  deepway::safety_guardian::TestRearAreaAnchoredAtTrailerTailWhenPoseValid();
  deepway::safety_guardian::TestRearAreaNearEdgeStaysOnTrailerHeading();
  deepway::safety_guardian::TestRearAreaFallbackBehindTrailerWithoutHistory();
  deepway::safety_guardian::TestRearAreaFollowsArticulatedTrailerTail();
  deepway::safety_guardian::TestHighRiskFrontFollowsCurvedPath();
  deepway::safety_guardian::TestHighRiskFrontShortensAtStop();
  deepway::safety_guardian::TestHighRiskFrontCappedAtExtendAlongPath();
  if (deepway::safety_guardian::g_failures > 0) {
    std::cerr << deepway::safety_guardian::g_failures << " test(s) failed"
              << std::endl;
    return 1;
  }
  std::cout << "ego_region_map_task_unit_test passed" << std::endl;
  return 0;
}
