/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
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

SafetyGuardianConfig MakeCutInConfig(bool clamp_to_lead) {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_region_map.ego_front_offset_m = 6.521;
  config.ego_region_map.ego_rear_offset_m = 1.454;
  config.ego_region_map.ego_half_width_m = 1.275;
  config.ego_region_map.cut_in_min_length_m = 20.0;
  config.ego_region_map.cut_in_time_sec = 2.5;
  config.ego_region_map.cut_in_max_length_m = 80.0;
  config.ego_region_map.cut_in_clamp_to_lead = clamp_to_lead;
  config.ego_region_map.cut_in_lead_bound_margin_m = 0.0;
  config.trailer_collision.enabled = false;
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

void TestCutInUsesSpeedHorizonWithoutLead() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in no-lead init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 19.178602);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in no-lead execute");

  const double expected_far_x = 6.521 + 19.178602 * 2.5;
  ExpectNear(PolygonMaxX(
                 frame.world_model().QueryEgoRegionMap().left_front_cut_in_area),
             expected_far_x, 1.0e-6,
             "without lead, cut-in far edge follows speed * time");
}

void TestCutInClampedToLeadRear() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in lead clamp init");

  // Frame 509: obstacle 8210 is already ahead of the lead; ROI must stop at
  // the lead rear instead of the 2.5s horizon (~54.5 m).
  InputSnapshot input;
  AddLead(&input, 99990, 42.632258, -0.254606, 13.025147);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 19.178602);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in lead clamp execute");

  const double lead_rear_x = 42.632258 - 0.5 * 13.025147;
  const double unclamped_far_x = 6.521 + 19.178602 * 2.5;
  const double far_x = PolygonMaxX(
      frame.world_model().QueryEgoRegionMap().left_front_cut_in_area);
  ExpectNear(far_x, lead_rear_x, 1.0e-4,
             "cut-in far edge should sit at the lead rear");
  ExpectTrue(far_x < 50.0, "cut-in must not reach a vehicle past the lead");
  ExpectTrue(far_x + 1.0 < unclamped_far_x,
             "lead clamp should be tighter than the speed horizon");
}

void TestCutInMinLengthDoesNotExtendPastLead() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in close-lead init");

  InputSnapshot input;
  AddLead(&input, 7, 18.0, 0.0, 8.0);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 4.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in close-lead execute");

  const double lead_rear_x = 18.0 - 4.0;
  const double far_x = PolygonMaxX(
      frame.world_model().QueryEgoRegionMap().left_front_cut_in_area);
  ExpectNear(far_x, lead_rear_x, 1.0e-4,
             "min_length must not push cut-in past the lead rear");
  ExpectTrue(far_x < 6.521 + 20.0,
             "close lead should beat the 20 m min_length");
}

void TestFrontBlindIsFullCircleAtBumper() {
  SafetyGuardianConfig config;
  config.ego_region_map.enabled = true;
  config.ego_region_map.ego_front_offset_m = 6.521;
  config.ego_region_map.ego_rear_offset_m = 1.454;
  config.ego_region_map.ego_half_width_m = 1.275;
  config.ego_region_map.front_blind_radius_m = 3.5;
  config.ego_region_map.front_blind_arc_samples = 20;
  config.trailer_collision.enabled = false;

  EgoRegionMapTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "front-blind circle init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 2.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "front-blind circle execute");

  const auto& blind =
      frame.world_model().QueryEgoRegionMap().front_blind_area;
  ExpectTrue(blind.size() >= 8U, "blind circle should have arc samples");

  const double bumper_x = 6.521;
  const double radius = 3.5;
  double min_x = 1.0e9;
  double max_x = -1.0e9;
  double min_y = 1.0e9;
  double max_y = -1.0e9;
  bool on_circle = !blind.empty();
  for (const auto& point : blind) {
    min_x = std::min(min_x, point.x);
    max_x = std::max(max_x, point.x);
    min_y = std::min(min_y, point.y);
    max_y = std::max(max_y, point.y);
    const double dist = std::hypot(point.x - bumper_x, point.y);
    if (std::fabs(dist - radius) > 1.0e-6) {
      on_circle = false;
    }
  }

  ExpectTrue(on_circle, "blind vertices should lie on the bumper-centered circle");
  ExpectTrue(min_x < bumper_x - 1.0,
             "full circle must extend behind the bumper, not a forward sector");
  ExpectNear(min_x, bumper_x - radius, 0.2, "circle rear reach");
  ExpectNear(max_x, bumper_x + radius, 0.2, "circle forward reach");
  ExpectTrue(min_y < -3.0 && max_y > 3.0, "circle should cover both sides");
}

void TestCutInClampDisabledKeepsHorizon() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(false)));
  ExpectTrue(task.Init(), "cut-in clamp-off init");

  InputSnapshot input;
  AddLead(&input, 99990, 42.632258, -0.254606, 13.025147);
  Frame frame;
  frame.Init(1, 1.0, input);
  FillEgo(&frame, 19.178602);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in clamp-off execute");

  const double expected_far_x = 6.521 + 19.178602 * 2.5;
  ExpectNear(PolygonMaxX(
                 frame.world_model().QueryEgoRegionMap().left_front_cut_in_area),
             expected_far_x, 1.0e-6,
             "disabling clamp restores the speed-horizon cut-in length");
}

void TestCutInAlongStraightPathMatchesBumperHorizon() {
  EgoRegionMapTask task(MakeInjector(MakeCutInConfig(true)));
  ExpectTrue(task.Init(), "cut-in straight-path init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillEgo(&frame, 19.178602);
  FillStraightPath(&frame, 80.0, 1.0);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "cut-in straight-path execute");

  const auto& left =
      frame.world_model().QueryEgoRegionMap().left_front_cut_in_area;
  const double expected_far_x = 6.521 + 19.178602 * 2.5;
  ExpectTrue(left.size() > 4U,
             "path-following cut-in should have more than 4 vertices");
  ExpectNear(PolygonMaxX(left), expected_far_x, 1.0e-3,
             "straight path cut-in far edge follows bumper + speed * time");
  ExpectNear(PolygonMinY(left), 1.275, 1.0e-3,
             "straight path left cut-in inner edge stays at half width");
  ExpectNear(PolygonMaxY(left), 1.275 + 3.75, 1.0e-3,
             "straight path left cut-in outer edge stays at one lane");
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
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestRearCorridorIsPavedInLocFrame();
  deepway::safety_guardian::TestCutInUsesSpeedHorizonWithoutLead();
  deepway::safety_guardian::TestCutInClampedToLeadRear();
  deepway::safety_guardian::TestCutInMinLengthDoesNotExtendPastLead();
  deepway::safety_guardian::TestFrontBlindIsFullCircleAtBumper();
  deepway::safety_guardian::TestCutInClampDisabledKeepsHorizon();
  deepway::safety_guardian::TestCutInAlongStraightPathMatchesBumperHorizon();
  deepway::safety_guardian::TestCutInFollowsCurvedPath();
  if (deepway::safety_guardian::g_failures > 0) {
    std::cerr << deepway::safety_guardian::g_failures << " test(s) failed"
              << std::endl;
    return 1;
  }
  std::cout << "ego_region_map_task_unit_test passed" << std::endl;
  return 0;
}
