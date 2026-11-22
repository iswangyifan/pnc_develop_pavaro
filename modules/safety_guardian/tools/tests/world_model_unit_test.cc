/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "common/debug/debug_frame_builder.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/frame/frame.h"
#include "common/gflags/global_gflags.h"
#include "common/world/world_model.h"
#include "tasks/action/lateral_free_l_space.h"
#include "tasks/builders/world_model_task.h"
#include "tasks/builders/primary_driver_model_task.h"
#include "safety_guardian.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectEqualSize(std::size_t actual, std::size_t expected,
                     const std::string& message) {
  if (actual != expected) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

void ExpectNear(double actual, double expected, const std::string& message) {
  if (!std::isfinite(actual) || std::fabs(actual - expected) > 1e-9) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

InputSnapshot MakeEmLaneInput() {
  InputSnapshot input;
  input.localization.received = true;
  input.localization.last_receive_time_sec = 10.0;
  input.localization_snapshot.mutable_position()->set_x(100.0);
  input.localization_snapshot.mutable_position()->set_y(200.0);
  input.localization_snapshot.mutable_eular_angles()->set_x(std::acos(-1) / 2);
  input.em_lanes.received = true;
  input.em_lanes.last_receive_time_sec = 9.6;
  auto* lanes = &input.em_lane_snapshot;
  lanes->mutable_header()->set_timestamp_sec(9.6);
  lanes->mutable_em_pose()->set_x(100.0);
  lanes->mutable_em_pose()->set_y(198.0);
  lanes->mutable_em_pose()->set_theta(0.0);
  auto* mark = lanes->add_lane_mark();
  mark->set_id(1);
  auto* center = lanes->add_lane_info();
  center->set_lane_id(2);
  for (double x : {10.0, 11.0}) {
    auto* p = mark->add_pts_vehicle_coord();
    p->set_x(x);
    p->set_y(3.0);
    p = center->add_pts_center();
    p->set_x(x);
    p->set_y(4.0);
    auto* boundary_point = lanes->add_left_road_boudary();
    boundary_point->set_x(x);
    boundary_point->set_y(5.0);
    lanes->add_left_road_boundary_types(pnc::ROAD_BOUNDARY_TYPE_VIRTUAL);
    boundary_point = lanes->add_right_road_boudary();
    boundary_point->set_x(x);
    boundary_point->set_y(-2.0);
    lanes->add_right_road_boundary_types(pnc::ROAD_BOUNDARY_TYPE_CURB);
  }
  auto* curve = lanes->add_lane_mark()->mutable_curve_vehicle_coord();
  curve->set_start(0.0);
  curve->set_end(1.0);
  curve->set_c0(3.0);
  curve = lanes->add_lane_info()->mutable_curve_center();
  curve->set_start(0.0);
  curve->set_end(1.0);
  curve->set_c0(4.0);
  input.reference_lines.received = true;
  input.reference_lines.last_receive_time_sec = 10.0;
  input.reference_line_snapshot.has_message = true;
  input.reference_line_snapshot.timestamp_sec = 10.0;
  LaneLineSnapshot lead;
  lead.type = "REFERENCE_LINE_LEAD_VEHICLE";
  lead.source = "planning";
  lead.points = {{0.0, 0.0}, {10.0, 0.0}};
  input.reference_line_snapshot.lines.push_back(lead);
  return input;
}

void TestEmLanePoseAlignment() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  auto input = MakeEmLaneInput();
  // In this example (x, y) in the EM frame becomes (y - 2, -x).
  // Running twice also checks that the copied snapshot is never transformed.
  for (int sequence = 1; sequence <= 2; ++sequence) {
    Frame frame;
    frame.Init(sequence, 10.0, input);
    ExpectTrue(task.Execute(&frame, nullptr), "world task executes");
    const auto& world = frame.world_model();
    ExpectEqualSize(world.lane_lines.size(), 6, "all EM geometry is present");
    if (world.lane_lines.size() != 6) {
      continue;
    }
    const double expected_x[] = {1.0, 1.0, 2.0, 2.0, 3.0, -4.0};
    const double source_x[] = {10.0, 0.0, 10.0, 0.0, 10.0, 10.0};
    for (std::size_t i = 0; i < world.lane_lines.size(); ++i) {
      const auto& points = world.lane_lines[i].points;
      ExpectEqualSize(points.size(), 2, "point count preserved");
      for (std::size_t j = 0; j < points.size(); ++j) {
        ExpectNear(points[j].x, expected_x[i], "aligned EM point x");
        ExpectNear(points[j].y, -source_x[i] - j, "aligned EM point y");
      }
    }
    ExpectTrue(!IsHardRoadBoundaryPoint(world.lane_lines[4].points[0]) &&
                   IsHardRoadBoundaryPoint(world.lane_lines[5].points[0]),
               "alignment preserves virtual and hard boundary types");
    ExpectTrue(world.HasLeadReferenceLine(), "planning LEAD is present");
    ExpectNear(world.lead_reference_line.points[1].x, 10.0,
               "planning LEAD x is already current and stays unchanged");
    ExpectNear(world.lead_reference_line.points[1].y, 0.0,
               "planning LEAD y stays unchanged");
    ExpectNear(frame.input_snapshot().em_lane_snapshot
                   .right_road_boudary(0).x(),
               10.0, "raw EM input remains unchanged");
    ExpectTrue(world.issues.empty(), "valid alignment has no issue");
  }
}

void TestEmLaneMarkingQualityGate() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);

  const struct {
    int quality0;  // -1 = leave the field unset
    int quality1;
    bool error_status;
    bool clear_marks;
    bool stale;
    int expected_count;
    int expected_invalid_count;
    bool expected_invalid;
    const char* what;
  } scenarios[] = {
      // MakeEmLaneInput builds two marks and never sets quality, so the proto
      // default MARKING_VALID applies: nothing is suppressed.
      {-1, -1, false, false, false, 2, 0, false, "unset quality stays valid"},
      // One invalid mark is enough to drop the whole boundary geometry.
      {0, 1, false, false, false, 2, 1, true, "first mark invalid"},
      {1, 0, false, false, false, 2, 1, true, "second mark invalid"},
      {1, 1, false, false, false, 2, 0, false, "both marks valid"},
      {0, 0, false, false, false, 2, 2, true, "both marks invalid"},
      // quality_status is a different enum (0 = NORMAL); it must not be read
      // as quality.
      {1, 1, true, false, false, 2, 0, false, "error status with valid quality"},
      {0, 1, true, false, false, 2, 1, true, "error status with invalid quality"},
      // No marks at all: nothing to judge, boundary stays usable.
      {-1, -1, false, true, false, 0, 0, false, "no lane marks"},
      // Stale em_lanes: no EM geometry is ingested, fields stay default.
      {0, 0, false, false, true, 0, 0, false, "stale em_lanes"},
  };
  for (const auto& scenario : scenarios) {
    auto input = MakeEmLaneInput();
    auto* lanes = &input.em_lane_snapshot;
    if (scenario.clear_marks) {
      lanes->clear_lane_mark();
    } else {
      if (scenario.quality0 >= 0) {
        lanes->mutable_lane_mark(0)->set_quality(
            scenario.quality0 == 0 ? pnc::MARKING_INVALID : pnc::MARKING_VALID);
      }
      if (scenario.quality1 >= 0) {
        lanes->mutable_lane_mark(1)->set_quality(
            scenario.quality1 == 0 ? pnc::MARKING_INVALID : pnc::MARKING_VALID);
      }
      if (scenario.error_status) {
        lanes->mutable_lane_mark(0)->set_quality_status(pnc::ERROR_CONFIDENCE);
        lanes->mutable_lane_mark(1)->set_quality_status(pnc::ERROR_CONFIDENCE);
      }
    }
    if (scenario.stale) {
      input.em_lanes.received = false;
    }
    Frame frame;
    frame.Init(1, 10.0, input);
    const std::string label(scenario.what);
    ExpectTrue(task.Execute(&frame, nullptr), label + ": world task executes");
    const auto& world = frame.world_model();
    ExpectTrue(world.lane_mark_count == scenario.expected_count,
               label + ": lane mark count");
    ExpectTrue(world.lane_mark_invalid_count == scenario.expected_invalid_count,
               label + ": invalid lane mark count");
    ExpectTrue(world.lane_marking_quality_invalid == scenario.expected_invalid,
               label + ": boundary usability flag");
  }
}

void TestEmLanePoseAlignmentFallback() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  for (int scenario = 0; scenario < 4; ++scenario) {
    auto input = MakeEmLaneInput();
    if (scenario == 0) {
      input.em_lane_snapshot.clear_em_pose();
    } else if (scenario == 1) {
      input.em_lane_snapshot.mutable_em_pose()->clear_theta();
    } else if (scenario == 2) {
      input.em_lane_snapshot.mutable_em_pose()->set_x(
          std::numeric_limits<double>::quiet_NaN());
    } else {
      input.localization.last_receive_time_sec = 0.0;
    }
    Frame frame;
    frame.Init(1, 10.0, input);
    ExpectTrue(task.Execute(&frame, nullptr), "fallback world task executes");
    const auto& world = frame.world_model();
    ExpectTrue(world.HasLaneLines(), "legacy geometry retained without pose");
    ExpectNear(world.lane_lines.front().points.front().x, 10.0,
               "unavailable alignment retains input x");
    ExpectNear(world.lane_lines.front().points.front().y, 3.0,
               "unavailable alignment retains input y");
    ExpectTrue(world.issues.size() == 1 &&
                   world.issues.front().code ==
                       "EM_LANES_POSE_ALIGNMENT_UNAVAILABLE",
               "unavailable alignment is diagnosed");
  }
}

void TestDebugLaneLinesUseAlignedWorldGeometry() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  for (bool offset : {false, true}) {
    auto config = injector->internal()->config();
    config.world_model.debug_road_boundary_offset_enabled = offset;
    config.world_model.debug_road_boundary_left_offset_m = 0.5;
    config.world_model.debug_road_boundary_right_offset_m = 0.2;
    injector->internal()->set_config(config);
    Frame frame;
    frame.Init(1, 10.0, MakeEmLaneInput());
    ExpectTrue(task.Execute(&frame, nullptr), "debug lane world task executes");
    const auto debug = BuildSafetyGuardianDebugFrame(
        1, frame, config, GuardianOutput{});
    const auto& world_lines = frame.world_model().lane_lines;
    ExpectEqualSize(debug.lane_lines.size(), world_lines.size() + 1,
                    "debug includes world lanes and planning reference");
    if (debug.lane_lines.size() != world_lines.size() + 1) {
      continue;
    }
    for (std::size_t i = 0; i < world_lines.size(); ++i) {
      const auto& line = debug.lane_lines[i];
      const auto& world_line = world_lines[i];
      ExpectTrue(line.id == world_line.id && line.type == world_line.type &&
                     line.source == world_line.source,
                 "visualization retains world lane identity and offset tag");
      ExpectEqualSize(line.points.size(), world_line.points.size(),
                      "visualization retains sampled geometry");
      if (line.points.size() != world_line.points.size()) {
        continue;
      }
      for (std::size_t j = 0; j < line.points.size(); ++j) {
        ExpectNear(line.points[j].x, world_line.points[j].x,
                   "visualization x matches aligned world model");
        ExpectNear(line.points[j].y, world_line.points[j].y,
                   "visualization y matches aligned world model");
      }
    }
    ExpectNear(debug.lane_lines[0].points[0].x, 1.0,
               "debug receives aligned lane x rather than raw x=10");
    ExpectNear(debug.lane_lines[0].points[0].y, -10.0,
               "debug receives aligned lane y rather than raw y=3");
    ExpectTrue(debug.lane_lines[4].boundary_types ==
                   std::vector<std::string>({"virtual", "virtual"}) &&
                   debug.lane_lines[5].boundary_types ==
                   std::vector<std::string>({"curb", "curb"}),
               "visualization preserves per-point road boundary types");
    ExpectNear(debug.lane_lines.back().points[1].x, 10.0,
               "planning reference x is not transformed again");
    ExpectNear(debug.lane_lines.back().points[1].y, 0.0,
               "planning reference y is not transformed again");
  }

  auto stale_input = MakeEmLaneInput();
  stale_input.em_lanes.last_receive_time_sec = 0.0;
  Frame stale_frame;
  stale_frame.Init(2, 10.0, stale_input);
  ExpectTrue(task.Execute(&stale_frame, nullptr), "stale lane world executes");
  const auto debug = BuildSafetyGuardianDebugFrame(
      2, stale_frame, injector->internal()->config(), GuardianOutput{});
  ExpectEqualSize(debug.lane_lines.size(), 1,
                  "stale EM input is not reintroduced into visualization");
}

void TestDebugReferenceLinesFollowWorldFreshness() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  for (int scenario = 0; scenario < 3; ++scenario) {
    auto input = MakeEmLaneInput();
    if (scenario == 0) {
      input.reference_lines.received = false;
    } else {
      input.reference_lines.last_receive_time_sec = scenario == 1 ? 0.0 :
          10.0 - injector->internal()->config().world_model.topic_timeout_sec;
    }
    Frame frame;
    frame.Init(1, 10.0, input);
    ExpectTrue(task.Execute(&frame, nullptr), "reference freshness executes");
    const auto debug = BuildSafetyGuardianDebugFrame(
        1, frame, injector->internal()->config(), GuardianOutput{});
    const std::string json = DebugFrameToJson(debug);
    const bool has_reference =
        json.find("REFERENCE_LINE_LEAD_VEHICLE") != std::string::npos;
    ExpectTrue(has_reference == frame.world_model().HasLeadReferenceLine(),
               "JSONL and algorithm use the same reference freshness gate");
    ExpectTrue(has_reference == (scenario == 2),
               "missing/stale references are omitted, timeout edge retained");
    ExpectEqualSize(debug.lane_lines.size(), scenario == 2 ? 7 : 6,
                    "reference filtering preserves aligned EM layers");
  }
}

void TestJsonlWritesFreeLSpaceOnce() {
  SafetyGuardianDebugFrame debug;
  auto& free_l = debug.search_space.lateral_free_l;
  free_l.valid = true;
  free_l.lateral_domain_m = 6.0;
  free_l.occupied = {{-6.0, 0.901}};
  free_l.passable = {{0.901, 6.0}};
  free_l.lat_search_space = {{2.376, 4.525}};
  // A different legacy in-memory value must not become a second output.
  debug.lateral_free_l.lateral_domain_m = 999.0;
  const std::string json = DebugFrameToJson(debug);
  const std::string key = "\"lateral_free_l\":";
  const std::size_t first = json.find(key);
  ExpectTrue(first != std::string::npos &&
                 json.find(key, first + key.size()) == std::string::npos,
             "JSONL writes free-l exactly once");
  ExpectTrue(json.find("\"search_space\":{\"lateral_free_l\":") !=
                 std::string::npos,
             "JSONL retains the canonical search_space path");
  ExpectTrue(json.find("\"l_min\":2.376000,\"l_max\":4.525000") !=
                 std::string::npos &&
                 json.find("\"lateral_domain_m\":999.000000") ==
                     std::string::npos,
             "JSONL preserves search intervals and omits the legacy copy");
}

void TestCycleTimeDoesNotFreezeWithPlanning() {
  SafetyGuardian guardian;
  ExpectTrue(guardian.Init(), "clock test guardian initializes");
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;
  input.planning = {true, 10.0};
  input.localization = {true, 10.2};
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.2);
  GuardianOutput output;
  guardian.Process(input, &output);
  ExpectTrue(guardian.has_last_frame(), "clock test builds frame");
  ExpectNear(guardian.last_frame().timestamp_sec(), 10.2,
             "offline frame follows newer localization, not frozen planning");
  input.cycle_timestamp_sec = 11.3;
  guardian.Process(input, &output);
  ExpectNear(guardian.last_frame().timestamp_sec(), 11.3,
             "live cycle clock advances even when all publishers freeze");
  ExpectTrue(!guardian.last_frame().ego_model().HasState(),
             "frozen localization expires against the cycle clock");
}

void TestEmLanePoseAlignmentMatchesWorldGeometry() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  for (double heading : {0.0, 0.7, -2.8}) {
    auto input = MakeEmLaneInput();
    auto* pose = input.em_lane_snapshot.mutable_em_pose();
    pose->set_x(0.0);
    pose->set_y(0.0);
    pose->set_theta(heading);
    Frame frame;
    frame.Init(1, 10.0, input);
    ExpectTrue(task.Execute(&frame, nullptr), "world invariant task executes");
    const auto& ego = frame.ego_model().State();
    const auto& point = frame.world_model().lane_lines[0].points[0];
    // Reconstruct the world point independently from both vehicle frames.
    ExpectNear(ego.world_x + std::cos(ego.world_heading) * point.x -
                   std::sin(ego.world_heading) * point.y,
               std::cos(heading) * 10.0 - std::sin(heading) * 3.0,
               "world x invariant for arbitrary source heading/zero origin");
    ExpectNear(ego.world_y + std::sin(ego.world_heading) * point.x +
                   std::cos(ego.world_heading) * point.y,
               std::sin(heading) * 10.0 + std::cos(heading) * 3.0,
               "world y invariant for arbitrary source heading/zero origin");
  }
}

void TestAlignedCenterlinePrediction() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask world(injector);
  PrimaryDriverModelTask primary(injector);
  InputSnapshot input;
  input.localization = {true, 10.0};
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  input.localization_snapshot.mutable_position()->set_x(2.0);
  input.localization_snapshot.mutable_position()->set_y(1.0);
  input.localization_snapshot.mutable_linear_velocity()->set_x(5.0);
  input.em_lanes = {true, 9.6};
  auto* pose = input.em_lane_snapshot.mutable_em_pose();
  pose->set_x(0.0);
  pose->set_y(0.0);
  pose->set_theta(0.0);
  auto* lane = input.em_lane_snapshot.add_lane_info();
  lane->set_lane_id(7);
  lane->set_width(3.75);
  for (double x : {0.0, 10.0, 20.0}) {
    auto* point = lane->add_pts_center();
    point->set_x(x);
    point->set_y(1.5);
  }
  Frame frame;
  frame.Init(1, 10.0, input);
  ExpectTrue(world.Execute(&frame, nullptr) && primary.Execute(&frame, nullptr),
             "aligned centerline pipeline executes");
  const auto& ego = frame.ego_model();
  ExpectTrue(ego.HasEgoLaneCenterlineTrajectory(),
             "aligned centerline prediction is available");
  if (ego.HasEgoLaneCenterlineTrajectory()) {
    ExpectNear(ego.ego_lane_centerline_trajectory.front().x, 0.0,
               "centerline projection starts at current ego station");
    ExpectNear(ego.ego_lane_centerline_trajectory.front().y, 0.5,
               "prediction uses corrected centerline, not raw y=1.5");
  }
}

void TestPlanningAndReferenceRetiming() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  InputSnapshot seed;
  seed.localization = {true, 10.0};
  seed.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  seed.localization_snapshot.mutable_linear_velocity()->set_x(10.0);
  Frame first;
  first.Init(1, 10.0, seed);
  task.Execute(&first, nullptr);
  auto input = seed;
  input.localization.last_receive_time_sec = 10.2;
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.2);
  input.localization_snapshot.mutable_position()->set_x(2.0);
  input.planning = {true, 10.0};
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;
  PlanningTrajectoryPointSnapshot point;
  point.x = 5.0;
  point.theta_sub_valid = true;
  point.theta_sub = 0.1;
  point.relative_time = 0.3;
  input.planning_snapshot.trajectory_points.push_back(point);
  input.reference_lines = {true, 10.0};
  input.reference_line_snapshot.has_message = true;
  input.reference_line_snapshot.timestamp_sec = 10.0;
  LaneLineSnapshot line;
  line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  line.points = {{0.0, 0.0}, {10.0, 0.0}};
  input.reference_line_snapshot.lines.push_back(line);
  Frame frame;
  frame.Init(2, 10.21, input);
  task.Execute(&frame, nullptr);
  const auto& points = frame.planning_snapshot().trajectory_points;
  ExpectEqualSize(points.size(), 1, "old planning geometry is matched");
  if (!points.empty()) {
    ExpectNear(points[0].x, 3.0, "planning shifts by ego displacement");
    ExpectNear(points[0].relative_time, 0.1,
               "planning time is rebased to localization, not cycle stamp");
  }
  ExpectNear(frame.world_model().lead_reference_line.points.back().x, 8.0,
             "planning reference uses the same cross-frame correction");
  ExpectNear(frame.input_snapshot().planning_snapshot.trajectory_points[0].x,
             5.0, "raw planning snapshot is retained");
}

void TestAlignedLeadAndObservationHistory() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  InputSnapshot input;
  input.lead_vehicles = {true, 10.0};
  input.lead_vehicles_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* origin = input.lead_vehicles_snapshot.mutable_localization_pose();
  origin->set_x(0.0);
  origin->set_y(0.0);
  origin->set_theta(0.0);
  auto* lead = input.lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(42);
  lead->mutable_position()->set_x(20.0);
  lead->mutable_position()->set_y(2.0);
  lead->mutable_position()->set_theta(0.0);
  lead->set_speed(10.0);
  lead->set_length(4.0);
  lead->set_width(2.0);
  for (double t : {0.0, 0.4}) {
    auto* point = lead->add_prediction_trajectory();
    point->mutable_path_point()->set_x(20.0 + 10.0 * t);
    point->mutable_path_point()->set_y(2.0);
    point->set_relative_time(t);
  }
  input.planning_snapshot.follow_vehicle_id = "42";
  for (int i = 0; i < 2; ++i) {
    const double now = 10.2 + i * 0.1;
    input.localization = {true, now};
    input.localization_snapshot.mutable_header()->set_timestamp_sec(now);
    input.localization_snapshot.mutable_position()->set_x(10.0 * (now - 10));
    input.localization_snapshot.mutable_linear_velocity()->set_x(10.0);
    Frame frame;
    frame.Init(i + 1, now, input);
    task.Execute(&frame, nullptr);
    const auto& leads = frame.lead_vehicles_snapshot();
    ExpectTrue(leads.lead_vehicles_size() == 1, "lead source pose is available");
    if (leads.lead_vehicles_size() != 1) continue;
    ExpectNear(leads.lead_vehicles(0).position().x(), 20.0,
               "lead current center compensates both vehicles' motion");
    ExpectNear(leads.lead_vehicles(0).prediction_trajectory(0).relative_time(),
               0.0, "lead prediction has an interpolated current point");
    const auto& history = frame.world_model().lead_history_path.points;
    ExpectEqualSize(history.size(), 1, "reused lead measurement is not appended");
    if (!history.empty()) {
      ExpectNear(history.back().timestamp, 10.0,
                 "lead history keeps observation time");
      ExpectNear(history.back().x, 20.0,
                 "lead history keeps measured world position");
    }
    const auto debug = BuildSafetyGuardianDebugFrame(
        i + 1, frame, injector->internal()->config(), GuardianOutput{});
    ExpectTrue(debug.platoon_objects.size() == 1 &&
                   std::fabs(debug.platoon_objects[0].x - 20.0) < 1e-9,
               "lead visualization shares the aligned model");
  }
}

void TestPlanningUsesPublishedSourcePose() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  InputSnapshot input;
  input.localization = {true, 10.2};
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.2);
  input.localization_snapshot.mutable_position()->set_x(2.0);
  input.localization_snapshot.mutable_linear_velocity()->set_x(10.0);
  input.planning = {true, 10.19};
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.19;
  auto* origin = &input.planning_snapshot.source_pose;
  origin->set_x(0.0);
  origin->set_y(0.0);
  origin->set_theta(0.0);
  PlanningTrajectoryPointSnapshot point;
  point.x = 5.0;
  point.relative_time = 0.3;
  input.planning_snapshot.trajectory_points.push_back(point);
  Frame frame;
  frame.Init(1, 10.21, input);
  task.Execute(&frame, nullptr);
  const auto& points = frame.planning_snapshot().trajectory_points;
  ExpectEqualSize(points.size(), 1, "planning origin is usable at startup");
  if (!points.empty()) {
    ExpectNear(points[0].x, 3.0,
               "planning geometry uses supplied pose, not publication pose");
    ExpectNear(points[0].relative_time, 0.29,
               "planning trajectory time still uses publication epoch");
  }
}

void TestAlignedRightBoundaryPreservesSideAndPosition() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  WorldModelTask task(injector);
  InputSnapshot input;
  input.localization.received = input.em_lanes.received = true;
  input.localization.last_receive_time_sec = 10.0;
  input.em_lanes.last_receive_time_sec = 9.6;
  input.localization_snapshot.mutable_linear_velocity()->set_x(10.0);
  auto* lanes = &input.em_lane_snapshot;
  constexpr double kSourceHeading = -0.15;
  lanes->mutable_em_pose()->set_x(-4.0);
  lanes->mutable_em_pose()->set_y(0.0);
  lanes->mutable_em_pose()->set_theta(kSourceHeading);
  for (double x : {0.0, 10.0, 20.0, 30.0}) {
    // A right boundary at y=-3 in the current frame. In the older EM frame
    // its far points cross y=0, but it must still constrain only the right.
    auto* point = lanes->add_right_road_boudary();
    point->set_x(std::cos(kSourceHeading) * (x + 4.0) +
                 std::sin(kSourceHeading) * -3.0);
    point->set_y(-std::sin(kSourceHeading) * (x + 4.0) +
                 std::cos(kSourceHeading) * -3.0);
    lanes->add_right_road_boundary_types(pnc::ROAD_BOUNDARY_TYPE_CURB);
  }
  input.reference_lines.received = true;
  input.reference_lines.last_receive_time_sec = 10.0;
  input.reference_line_snapshot.has_message = true;
  input.reference_line_snapshot.timestamp_sec = 10.0;
  LaneLineSnapshot lead;
  lead.type = "REFERENCE_LINE_LEAD_VEHICLE";
  lead.points = {{-20.0, 0.0}, {100.0, 0.0}};
  input.reference_line_snapshot.lines.push_back(lead);
  for (bool aligned : {true, false}) {
    if (!aligned) {
      lanes->clear_em_pose();
    }
    Frame frame;
    frame.Init(1, 10.0, input);
    ExpectTrue(task.Execute(&frame, nullptr), "boundary regression executes");
    const auto space = BuildLateralFreeLSpace(
        frame.world_model(), frame.ego_model(), 6.521, -1.454, 1.275,
        0.2, 0.2, 0.6, 6.0, 0.8, 0.0);
    ExpectTrue(space.valid, "right boundary space is valid");
    if (aligned) {
      ExpectTrue(!space.lat_search_space.empty(),
                 "aligned right boundary leaves usable search space");
    }
    ExpectEqualSize(space.occupied.size(), 1,
                    "right boundary never creates a left constraint");
    if (space.occupied.size() != 1) {
      continue;
    }
    const double expected_boundary_l = aligned ? -3.0 :
        -std::sin(kSourceHeading) * 34.0 +
         std::cos(kSourceHeading) * -3.0;
    ExpectNear(space.occupied.front().l_min, -6.0,
               "right occupancy starts at the domain lower bound");
    ExpectNear(space.occupied.front().l_max, expected_boundary_l + 0.8,
               "pose alignment corrects the right boundary position");
    ExpectNear(frame.world_model().lane_lines.front().points.back().y,
               expected_boundary_l, "world geometry uses the expected frame");
  }
}

WorldModelOccPolygon MakeOccPolygon(uint32_t id) {
  WorldModelOccPolygon polygon;
  polygon.id = id;
  polygon.has_id = true;
  polygon.points.push_back(WorldModelOccPoint{0.0, 0.0});
  polygon.points.push_back(WorldModelOccPoint{1.0, 0.0});
  polygon.points.push_back(WorldModelOccPoint{1.0, 1.0});
  return polygon;
}

void TestOccQueryReturnsRawPolygons() {
  WorldModel world_model;
  world_model.has_occ_polygons = true;
  world_model.occ_polygons.push_back(MakeOccPolygon(1));

  ExpectTrue(world_model.HasOccPolygons(), "raw occ should be valid");
  ExpectEqualSize(world_model.QueryOccPolygons().size(), 1,
                  "query should return raw occ");
  ExpectTrue(world_model.QueryOccPolygons().front().id == 1,
             "raw occ should be returned unchanged");
}

void TestHardRoadBoundaryTypeFilter() {
  WorldModelLanePoint missing;
  ExpectTrue(IsHardRoadBoundaryPoint(missing),
             "missing type should stay hard");

  WorldModelLanePoint none;
  none.has_boundary_type = true;
  none.boundary_type = 0;
  ExpectTrue(!IsHardRoadBoundaryPoint(none), "NONE should be crossable");

  WorldModelLanePoint virtual_point;
  virtual_point.has_boundary_type = true;
  virtual_point.boundary_type = 4;
  ExpectTrue(!IsHardRoadBoundaryPoint(virtual_point),
             "VIRTUAL should be crossable");

  for (int type : {1, 2, 3, 5}) {
    WorldModelLanePoint hard;
    hard.has_boundary_type = true;
    hard.boundary_type = type;
    ExpectTrue(IsHardRoadBoundaryPoint(hard),
               "physical type should be non-crossable");
  }

  WorldModelLanePoint curb_point;
  curb_point.has_boundary_type = true;
  curb_point.boundary_type = 1;
  ExpectTrue(!IsHardRoadBoundarySegment(none, curb_point),
             "mixed NONE-CURB segment should not be hard");
  ExpectTrue(IsHardRoadBoundarySegment(curb_point, curb_point),
             "CURB-CURB segment should be hard");
}

void TestPredictionAndLaneQueriesExposeFactsWithoutSeverity() {
  WorldModel world_model;
  ExpectTrue(!world_model.HasPredictionObstacles(),
             "empty prediction obstacles should be invalid");
  ExpectTrue(!world_model.HasLaneLines(), "empty lane lines should be invalid");

  world_model.has_prediction_obstacles = true;
  WorldModelObstacle obstacle;
  obstacle.id = 42;
  world_model.prediction_obstacles.push_back(obstacle);

  world_model.has_lane_lines = true;
  WorldModelLaneLine lane_line;
  lane_line.id = "road_boundary";
  lane_line.points.push_back(WorldModelLanePoint{0.0, 1.0});
  lane_line.points.push_back(WorldModelLanePoint{1.0, 1.0});
  world_model.lane_lines.push_back(lane_line);

  ExpectTrue(world_model.HasPredictionObstacles(),
             "prediction obstacles should be valid");
  ExpectEqualSize(world_model.QueryPredictionObstacles().size(), 1,
                  "prediction query should return obstacle facts");
  ExpectTrue(world_model.QueryPredictionObstacles().front().id == 42,
             "prediction query should preserve obstacle id");

  obstacle.is_static = true;
  world_model.has_processed_prediction_obstacles = true;
  world_model.processed_prediction_obstacles.push_back(obstacle);
  WorldModelObstacle dynamic_obstacle;
  dynamic_obstacle.id = 43;
  dynamic_obstacle.is_static = false;
  world_model.processed_prediction_obstacles.push_back(dynamic_obstacle);
  ExpectTrue(world_model.HasProcessedPredictionObstacles(),
             "processed prediction obstacles should be valid");
  ExpectEqualSize(world_model.QueryProcessedPredictionObstacles().size(), 2,
                  "processed prediction query should return both obstacles");
  ExpectTrue(world_model.QueryProcessedPredictionObstacles()[0].id == 42 &&
                 world_model.QueryProcessedPredictionObstacles()[0].is_static,
             "processed static prediction should preserve id and is_static");
  ExpectTrue(world_model.QueryProcessedPredictionObstacles()[1].id == 43 &&
                 !world_model.QueryProcessedPredictionObstacles()[1].is_static,
             "processed dynamic prediction should preserve id and is_static");

  ExpectTrue(world_model.HasLaneLines(), "lane lines should be valid");
  ExpectEqualSize(world_model.QueryLaneLines().size(), 1,
                  "lane query should return lane facts");
  ExpectTrue(world_model.QueryLaneLines().front().id == "road_boundary",
             "lane query should preserve line id");

  WorldModelHistoryPoint history_point;
  history_point.x = 1.0;
  history_point.y = 2.0;
  history_point.s = 3.0;
  world_model.ego_history_path.points.push_back(history_point);
  world_model.ego_history_path.valid = true;
  world_model.has_ego_history_path = true;
  world_model.lead_history_path.points.push_back(history_point);
  world_model.lead_history_path.valid = true;
  world_model.lead_history_path.id = 7;
  world_model.has_lead_history_path = true;
  ExpectTrue(world_model.HasEgoHistoryPath(),
             "ego history path should be valid");
  ExpectTrue(world_model.HasLeadHistoryPath(),
             "lead history path should be valid");
  ExpectEqualSize(world_model.QueryEgoHistoryPath().points.size(), 1,
                  "ego history query size");
  ExpectTrue(world_model.QueryLeadHistoryPath().id == 7,
             "lead history query should preserve id");
}

void TestDebugRoadBoundaryOffsetMovesTowardEgo() {
  WorldModel world_model;
  WorldModelLaneLine left;
  left.type = "LEFT_ROAD_BOUNDARY";
  left.source = "perception_em_lanes.road_boundary";
  left.points = {{-10.0, 3.0}, {0.0, 3.0}, {10.0, 3.0}};
  left.points[1].has_boundary_type = true;
  left.points[1].boundary_type = 1;
  WorldModelLaneLine right_reversed;
  right_reversed.type = "RIGHT_ROAD_BOUNDARY";
  right_reversed.points = {{10.0, -3.0}, {0.0, -3.0}, {-10.0, -3.0}};
  WorldModelLaneLine curb;
  curb.type = "LANE_MARK_CURB";
  curb.points = {{-5.0, -4.0}, {0.0, -4.0}, {5.0, -4.0}};
  WorldModelLaneLine dashed;
  dashed.type = "LANE_MARK_DASHED";
  dashed.points = {{-5.0, 1.8}, {5.0, 1.8}};
  world_model.lane_lines = {left, right_reversed, curb, dashed};

  OffsetRoadBoundaryLines(1.0, 0.5, &world_model);
  const auto& lines = world_model.lane_lines;
  bool ok = true;
  for (const auto& p : lines[0].points) ok = ok && std::fabs(p.y - 2.0) < 1e-9;
  ExpectTrue(ok, "left boundary moves 1.0 m toward ego");
  ExpectTrue(lines[0].points[1].has_boundary_type &&
                 lines[0].points[1].boundary_type == 1 &&
                 lines[0].source == "perception_em_lanes.road_boundary+debug_offset",
             "offset keeps point types and marks the source");
  ok = true;
  for (const auto& p : lines[1].points) ok = ok && std::fabs(p.y + 2.5) < 1e-9;
  ExpectTrue(ok, "reversed right boundary moves 0.5 m toward ego");
  ok = true;
  for (const auto& p : lines[2].points) ok = ok && std::fabs(p.y + 3.5) < 1e-9;
  ExpectTrue(ok, "curb side follows its y sign");
  ExpectTrue(std::fabs(lines[3].points[0].y - 1.8) < 1e-9,
             "non-boundary lane marks stay unchanged");

  OffsetRoadBoundaryLines(-1.0, 0.0, &world_model);
  ExpectTrue(std::fabs(world_model.lane_lines[0].points[0].y - 3.0) < 1e-9 &&
                 std::fabs(world_model.lane_lines[1].points[0].y + 2.5) < 1e-9,
             "negative offset widens; zero offset leaves the side unchanged");

  WorldModelLaneLine diagonal;
  diagonal.type = "LEFT_ROAD_BOUNDARY";
  diagonal.points = {{0.0, 3.0}, {10.0, 13.0}};
  world_model.lane_lines = {diagonal};
  OffsetRoadBoundaryLines(std::sqrt(2.0), 0.0, &world_model);
  const auto& d = world_model.lane_lines[0].points[0];
  ExpectTrue(std::fabs(d.x - 1.0) < 1e-9 && std::fabs(d.y - 2.0) < 1e-9,
             "curved/diagonal boundary shifts along its normal");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace {
class world_model_unit_test_Fixture : public ::testing::Test {
 protected:
  void SetUp() override {
    const std::string source = __FILE__;
    FLAGS_truck_config_file = source.substr(0, source.find_last_of('/')) +
    "/../../../configs/common/truck_config.pb.txt";
  }
};
}  // namespace

TEST_F(world_model_unit_test_Fixture, TestOccQueryReturnsRawPolygons) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccQueryReturnsRawPolygons();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestHardRoadBoundaryTypeFilter) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHardRoadBoundaryTypeFilter();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestPredictionAndLaneQueriesExposeFactsWithoutSeverity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPredictionAndLaneQueriesExposeFactsWithoutSeverity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestDebugRoadBoundaryOffsetMovesTowardEgo) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDebugRoadBoundaryOffsetMovesTowardEgo();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestEmLanePoseAlignment) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEmLanePoseAlignment();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestEmLaneMarkingQualityGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEmLaneMarkingQualityGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestEmLanePoseAlignmentFallback) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEmLanePoseAlignmentFallback();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestDebugLaneLinesUseAlignedWorldGeometry) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDebugLaneLinesUseAlignedWorldGeometry();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestDebugReferenceLinesFollowWorldFreshness) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDebugReferenceLinesFollowWorldFreshness();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestJsonlWritesFreeLSpaceOnce) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestJsonlWritesFreeLSpaceOnce();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestCycleTimeDoesNotFreezeWithPlanning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCycleTimeDoesNotFreezeWithPlanning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestEmLanePoseAlignmentMatchesWorldGeometry) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEmLanePoseAlignmentMatchesWorldGeometry();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestAlignedCenterlinePrediction) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAlignedCenterlinePrediction();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestPlanningAndReferenceRetiming) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlanningAndReferenceRetiming();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestAlignedLeadAndObservationHistory) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAlignedLeadAndObservationHistory();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestPlanningUsesPublishedSourcePose) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlanningUsesPublishedSourcePose();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(world_model_unit_test_Fixture, TestAlignedRightBoundaryPreservesSideAndPosition) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAlignedRightBoundaryPreservesSideAndPosition();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

