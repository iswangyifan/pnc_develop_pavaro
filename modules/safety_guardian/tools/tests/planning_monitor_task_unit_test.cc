/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/scene/scene_context.h"
#include "common/truck_config/truck_config_provider.h"
#include "tasks/risk/planning/planning_monitor_task.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

namespace {

constexpr double kDegToRad = M_PI / 180.0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(
    const SafetyGuardianConfig& config) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

SafetyGuardianConfig MakePlanningMonitorConfig() {
  SafetyGuardianConfig config;
  config.risk.min_alarm_hold_sec = 0.0;
  config.planning_monitor.enabled = true;
  config.planning_monitor.planner_sway_enabled = true;
  config.planning_monitor.planner_crosslane_enabled = true;
  config.planning_monitor.sway_angle_threshold_deg = 30.0;
  config.planning_monitor.sway_lat_acc_threshold_mps2 = 0.15;
  config.planning_monitor.sway_pair_window_sec = 6.0;
  config.planning_monitor.sway_total_window_sec = 14.0;
  config.planning_monitor.sway_min_count = 2;
  config.planning_monitor.sway_brake_min_count = 4;
  config.planning_monitor.sway_peak_to_peak_min_deg = 40.0;
  config.planning_monitor.sway_reset_abs_steer_deg = 150.0;
  config.planning_monitor.sway_reset_cooldown_sec = 2.5;
  config.planning_monitor.sway_min_half_cycle_sec = 0.4;
  config.planning_monitor.sway_suppress_on_lane_change = true;
  config.planning_monitor.sway_suppress_on_turn_signal = true;
  config.planning_monitor.sway_curvature_explain_enabled = true;
  config.planning_monitor.sway_curvature_explain_margin_deg = 15.0;
  config.planning_monitor.sway_curvature_min_ff_deg = 8.0;
  config.planning_monitor.sway_same_sign_max_ratio = 0.75;
  config.planning_monitor.sway_ay_filter_alpha = 0.7;
  config.planning_monitor.sway_min_ego_speed_mps = 3.0;
  config.ego_geometry.ego_half_width_m = 1.3;
  config.planning_monitor.crosslane_continuous_sec = 0.1;
  config.planning_monitor.road_departure_consecutive_frames = 3;
  config.planning_monitor.road_departure_toll_buffer_m = 50.0;
  return config;
}

void FillChassis(double steer_angle_deg, Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  ego_model->chassis.valid = true;
  ego_model->chassis.steer_angle_valid = true;
  ego_model->chassis.steer_angle_rad = steer_angle_deg * kDegToRad;
  ego_model->chassis.speed_mps = 5.0;
}

void FillSteerOnly(double steer_angle_deg, Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  ego_model->chassis.valid = false;
  ego_model->chassis.steer_angle_valid = true;
  ego_model->chassis.steer_angle_rad = steer_angle_deg * kDegToRad;
  ego_model->chassis.speed_mps = 5.0;
}

void FillLatAcc(double lat_acc_mps2, Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_state = true;
  ego_model->state.valid = true;
  ego_model->state.lateral_acceleration_mps2 = lat_acc_mps2;
}

void AddLaneMark(double y_m, Frame* frame) {
  auto* world_model = frame->mutable_world_model();
  world_model->has_lane_lines = true;
  WorldModelLaneLine line;
  line.id = y_m > 0.0 ? "left_lane_mark" : "right_lane_mark";
  line.type = "LANE_MARK_SOLID";
  line.source = "unit_test";
  line.points.push_back(WorldModelLanePoint{-1.0, y_m});
  line.points.push_back(WorldModelLanePoint{1.0, y_m});
  world_model->lane_lines.emplace_back(line);
}

void AddRoadBoundary(double y_m, Frame* frame, int boundary_type = -1) {
  auto* world_model = frame->mutable_world_model();
  world_model->has_lane_lines = true;
  WorldModelLaneLine line;
  line.id = y_m > 0.0 ? "left_road_boundary" : "right_road_boundary";
  line.type = y_m > 0.0 ? "LEFT_ROAD_BOUNDARY" : "RIGHT_ROAD_BOUNDARY";
  line.source = "unit_test";
  WorldModelLanePoint start;
  start.x = -5.0;
  start.y = y_m;
  WorldModelLanePoint end;
  end.x = 5.0;
  end.y = y_m;
  if (boundary_type >= 0) {
    start.has_boundary_type = true;
    start.boundary_type = boundary_type;
    end.has_boundary_type = true;
    end.boundary_type = boundary_type;
  }
  line.points.push_back(start);
  line.points.push_back(end);
  world_model->lane_lines.emplace_back(line);
}

void AddOccGuardrail(double y_m, Frame* frame, uint32_t type = 3,
                     uint32_t sub_type = 28) {
  WorldModelOccPolygon polygon;
  polygon.id = 100;
  polygon.has_id = true;
  polygon.type = type;
  polygon.sub_type = sub_type;
  polygon.points.push_back(WorldModelOccPoint{-5.0, y_m});
  polygon.points.push_back(WorldModelOccPoint{5.0, y_m});
  auto* world_model = frame->mutable_world_model();
  world_model->processed_occ_polygons.emplace_back(polygon);
  world_model->has_processed_occ_polygons = true;
}

void AddFreespaceRoad(double left_l, double right_l, Frame* frame) {
  auto* world_model = frame->mutable_world_model();
  world_model->freespace.valid = true;
  world_model->freespace.used_default_road_boundary = false;
  FreeSpaceSample sample;
  sample.valid = true;
  sample.has_road_boundary = true;
  sample.s = 0.0;
  sample.road_left_l = left_l;
  sample.road_right_l = right_l;
  world_model->freespace.samples.push_back(sample);
}

bool RoadDepartureActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.road_departure_warn.active;
}

bool LeftOrRightWarnActive(const Frame& frame) {
  const auto& alarms = frame.safety_codriver_model().alarms;
  return alarms.left_warn.active || alarms.right_warn.active;
}

Frame MakeFrame(uint64_t sequence_num, double timestamp_sec) {
  Frame frame;
  frame.Init(sequence_num, timestamp_sec, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 5.0;
  return frame;
}

RiskType PlanningIssueRiskType(const std::string& code) {
  if (code == "PLANNER_SWAY") {
    return RiskType::EGO_SWAY;
  }
  if (code == "PLANNER_CROSSLANE") {
    return RiskType::EGO_CROSSLANE;
  }
  if (code == "VEHICLE_HARD_STEERING") {
    return RiskType::EGO_HARD_STEERING;
  }
  if (code == "PLANNER_ROAD_DEPARTURE") {
    return RiskType::EGO_ROAD_DEPARTURE;
  }
  return RiskType::EGO_TRAJECTORY_SANITY;
}

void ExpectPlanningMonitorIssue(const Frame& frame,
                                const std::string& code,
                                RiskSeverity severity = RiskSeverity::WARNING) {
  const auto& evidences = frame.safety_codriver_model().risk_ledger.evidences();
  ExpectTrue(!evidences.empty() &&
                 evidences.front().type == PlanningIssueRiskType(code) &&
                 evidences.front().severity == severity,
             code + " should write ledger evidence");
  const auto& issues = frame.primary_driver_model().issues;
  ExpectTrue(issues.size() == 1, code + " issue count");
  if (issues.empty()) {
    return;
  }
  ExpectTrue(issues.front().code == code, code + " code");
  ExpectTrue(!frame.safety_codriver_model().action_workspace.selected_trajectory().valid,
             code + " should not select a trajectory");
}

}  // namespace

void TestPlannerSwayRecordsModelIssue() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillChassis(50.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "sway frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first threshold exceed should not alert");

  auto frame1 = MakeFrame(2, 0.5);
  FillChassis(-50.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "sway frame 1");
  ExpectTrue(frame1.safety_codriver_model().risk_ledger.evidences().empty(),
             "first direction change should not alert");

  auto frame2 = MakeFrame(3, 1.0);
  FillChassis(50.0, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "sway frame 2");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");
  ExpectTrue(frame2.safety_codriver_model().alarms.ego_sway_warn.active,
             "two reversals should set ego_sway_warn");
  ExpectTrue(!frame2.safety_codriver_model().alarms.ego_sway_brake.active,
             "two reversals should not set ego_sway_brake");
}

void TestPlannerSwayBrakeRecordsImminentIssue() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillChassis(50.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "sway brake frame 0");

  auto frame1 = MakeFrame(2, 0.5);
  FillChassis(-50.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "sway brake frame 1");

  auto frame2 = MakeFrame(3, 1.0);
  FillChassis(50.0, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "sway brake frame 2");
  ExpectTrue(frame2.safety_codriver_model().alarms.ego_sway_warn.active,
             "warn should latch at two reversals");
  ExpectTrue(!frame2.safety_codriver_model().alarms.ego_sway_brake.active,
             "two reversals should not set ego_sway_brake");

  auto frame3 = MakeFrame(4, 1.5);
  FillChassis(-50.0, &frame3);
  ExpectTrue(task.Execute(&frame3, &output), "sway brake frame 3");
  ExpectTrue(frame3.safety_codriver_model().alarms.ego_sway_warn.active,
             "warn should already be active before brake");
  ExpectTrue(!frame3.safety_codriver_model().alarms.ego_sway_brake.active,
             "fourth reverse is required for brake");

  auto frame4 = MakeFrame(5, 2.0);
  FillChassis(50.0, &frame4);
  ExpectTrue(task.Execute(&frame4, &output), "sway brake frame 4");
  ExpectPlanningMonitorIssue(frame4, "PLANNER_SWAY", RiskSeverity::IMMINENT);
  ExpectTrue(frame4.safety_codriver_model().alarms.ego_sway_warn.active,
             "brake level should keep ego_sway_warn");
  ExpectTrue(frame4.safety_codriver_model().alarms.ego_sway_brake.active,
             "four reversals should set ego_sway_brake");
}

void TestPlannerSwayUpgradeDisabledPreservesWarning() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_upgrade_enabled = false;
  auto injector = MakeInjector(config);
  PlanningMonitorTask task(injector);
  GuardianOutput output;
  for (int i = 0; i < 5; ++i) {
    auto frame = MakeFrame(i + 1, 0.5 * i);
    FillChassis(i % 2 == 0 ? 50.0 : -50.0, &frame);
    ExpectTrue(task.Execute(&frame, &output), "warning-only sway execute");
    ExpectTrue(!frame.safety_codriver_model().alarms.ego_sway_brake.active,
               "disabled sway upgrade never emits the level-two brake alarm");
    if (i >= 2) {
      ExpectTrue(frame.safety_codriver_model().alarms.ego_sway_warn.active,
                 "disabled sway upgrade preserves the warning alarm");
      ExpectPlanningMonitorIssue(frame, "PLANNER_SWAY", RiskSeverity::WARNING);
    }
  }
}

void TestPlannerSwayRecordsWithoutSpeedValidChassis() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillSteerOnly(50.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "steer-only sway frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "steer-only first threshold exceed should not alert");

  auto frame1 = MakeFrame(2, 0.5);
  FillSteerOnly(-50.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "steer-only sway frame 1");
  ExpectTrue(frame1.safety_codriver_model().risk_ledger.evidences().empty(),
             "steer-only first direction change should not alert");

  auto frame2 = MakeFrame(3, 1.0);
  FillSteerOnly(50.0, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "steer-only sway frame 2");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");
}

void TestPlannerSwayMatchesMonitorMinCount() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_angle_threshold_deg = 60.0;
  config.planning_monitor.sway_pair_window_sec = 3.5;
  config.planning_monitor.sway_total_window_sec = 9.0;
  config.planning_monitor.sway_min_count = 4;
  config.planning_monitor.sway_brake_min_count = 5;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto below = MakeFrame(1, 0.0);
  FillChassis(50.0, &below);
  ExpectTrue(task.Execute(&below, &output), "monitor-threshold below frame");
  ExpectTrue(below.safety_codriver_model().risk_ledger.evidences().empty(),
             "50deg should not count against 60deg monitor threshold");

  auto frame0 = MakeFrame(2, 0.5);
  FillChassis(70.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "monitor-count frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first 70deg exceed should not alert");

  auto frame1 = MakeFrame(3, 1.0);
  FillChassis(-70.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "monitor-count frame 1");
  ExpectTrue(frame1.safety_codriver_model().risk_ledger.evidences().empty(),
             "first 70deg direction change should not alert");

  auto frame2 = MakeFrame(4, 1.5);
  FillChassis(70.0, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "monitor-count frame 2");
  ExpectTrue(frame2.safety_codriver_model().risk_ledger.evidences().empty(),
             "second 70deg direction change should not alert at min_count 4");

  auto frame3 = MakeFrame(5, 2.0);
  FillChassis(-70.0, &frame3);
  ExpectTrue(task.Execute(&frame3, &output), "monitor-count frame 3");
  ExpectTrue(frame3.safety_codriver_model().risk_ledger.evidences().empty(),
             "third 70deg direction change should not alert at min_count 4");

  auto frame4 = MakeFrame(6, 2.5);
  FillChassis(70.0, &frame4);
  ExpectTrue(task.Execute(&frame4, &output), "monitor-count frame 4");
  ExpectPlanningMonitorIssue(frame4, "PLANNER_SWAY");
  ExpectTrue(!frame4.safety_codriver_model().alarms.ego_sway_brake.active,
             "min_count 4 with brake_count 5 should stay at warn");
}

void TestPlannerSwayHoldsIssueForMinDuration() {
  auto config = MakePlanningMonitorConfig();
  config.risk.min_alarm_hold_sec = 1.0;
  config.planning_monitor.sway_pair_window_sec = 1.0;
  config.planning_monitor.sway_total_window_sec = 1.2;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillChassis(50.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "sway hold frame 0");

  auto frame1 = MakeFrame(2, 0.3);
  FillChassis(-50.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "sway hold frame 1");

  auto frame2 = MakeFrame(3, 0.6);
  FillChassis(50.0, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "sway hold frame 2");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");

  // Events at 0.3/0.6; total_window=1.2 → first event drops after t=1.5
  // (count<2, raw off). Hold from latch@0.6 lasts until 1.6.
  auto held = MakeFrame(4, 1.55);
  FillChassis(0.0, &held);
  ExpectTrue(task.Execute(&held, &output), "sway hold active");
  ExpectPlanningMonitorIssue(held, "PLANNER_SWAY");

  auto expired = MakeFrame(5, 1.65);
  FillChassis(0.0, &expired);
  ExpectTrue(task.Execute(&expired, &output), "sway hold expired");
  ExpectTrue(expired.primary_driver_model().issues.empty(),
             "sway issue should drop after min_alarm_hold_sec");
}

void TestPlannerSwayTinyAyDoesNotBlockSteerOscillation() {
  // Bag loc ay often sits in a noisy |ay|<thresh band; that must not veto.
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  const double angles[] = {50.0, -50.0, 50.0};
  for (int i = 0; i < 2; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis(angles[i], &frame);
    FillLatAcc(0.02 * (angles[i] > 0.0 ? 1.0 : -1.0), &frame);
    ExpectTrue(task.Execute(&frame, &output), "tiny-ay sway pre-latch");
    ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
               "tiny ay needs 2 pair events");
  }
  auto frame2 = MakeFrame(3, 1.0);
  FillChassis(angles[2], &frame2);
  FillLatAcc(0.02 * (angles[2] > 0.0 ? 1.0 : -1.0), &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "tiny-ay sway latch");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");
  ExpectTrue(frame2.safety_codriver_model().alarms.ego_sway_warn.active,
             "tiny ay must not block bag-like steer oscillation");
}

void TestPlannerSwayIgnoresCurveUnwind() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  const double angles[] = {50.0, -50.0, 50.0, -50.0};
  for (int i = 0; i < 4; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis(angles[i], &frame);
    FillLatAcc(0.5, &frame);
    ExpectTrue(task.Execute(&frame, &output), "curve-unwind sway frame");
    ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
               "same-sign ay with opposite steer should not count a pair");
    ExpectTrue(!frame.safety_codriver_model().alarms.ego_sway_warn.active,
               "curve unwind should not set ego_sway_warn");
  }
}

void TestPlannerSwayRequiresMatchingLatAcc() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  // Two frames per half-cycle so EMA can track ay sign flips.
  // Pair events form at the first frame of each opposite half-cycle:
  // index 2 → 1st event; index 4 → 2nd event latches warn.
  const double angles[] = {50.0, 50.0, -50.0, -50.0, 50.0};
  const double ays[] = {0.5, 0.5, -0.5, -0.5, 0.5};
  for (int i = 0; i < 4; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis(angles[i], &frame);
    FillLatAcc(ays[i], &frame);
    ExpectTrue(task.Execute(&frame, &output), "matching-ay sway pre-latch");
    ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
               "matching ay needs 2 pair events");
  }
  auto frame4 = MakeFrame(5, 2.0);
  FillChassis(angles[4], &frame4);
  FillLatAcc(ays[4], &frame4);
  ExpectTrue(task.Execute(&frame4, &output), "matching-ay sway latch");
  ExpectPlanningMonitorIssue(frame4, "PLANNER_SWAY");
  ExpectTrue(frame4.safety_codriver_model().alarms.ego_sway_warn.active,
             "matching ay reversals should set ego_sway_warn");
}

void TestPlannerSwayMildAmplitudeLatches() {
  // Bag-like mild sway: ~30deg half-cycles (below old 45deg gate).
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  const double angles[] = {30.0, -30.0, 30.0};
  for (int i = 0; i < 2; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 2.0 * i);
    FillChassis(angles[i], &frame);
    ExpectTrue(task.Execute(&frame, &output), "mild sway pre-latch");
    ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
               "mild sway should need 2 reversals");
  }
  auto frame2 = MakeFrame(3, 4.0);
  FillChassis(angles[2], &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "mild sway latch");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");
}

void TestPlannerSwayBagLikeSegmentLatchesOnce() {
  // Mimic PlotJuggler 60-80s: ~40°/-60° @ ~2.5s half-cycle, noisy |ay|~0.1
  // with occasional same-sign peaks. Expect warn after 2 pairs, not before.
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  // Full cycles: L,R,L,R,L,R → pairs at R,L,R,L,R (5 events by last R).
  const double angles[] = {40.0, -63.0, 40.0, -63.0, 40.0, -63.0, 40.0, -63.0};
  bool saw_warn = false;
  for (int i = 0; i < 8; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 2.5 * i);
    FillChassis(angles[i], &frame);
    // Noisy weak ay + brief same-sign spikes (not a hard veto).
    const double ay =
        (i % 3 == 0) ? 0.25 * (angles[i] > 0.0 ? 1.0 : -1.0) : 0.08;
    FillLatAcc(ay, &frame);
    ExpectTrue(task.Execute(&frame, &output), "bag-like sway frame");
    const bool warn = frame.safety_codriver_model().alarms.ego_sway_warn.active;
    if (i < 2) {
      ExpectTrue(!warn, "bag-like sway should not warn before 2 pairs");
    }
    if (warn) {
      saw_warn = true;
    }
  }
  ExpectTrue(saw_warn, "bag-like 60-80s segment must latch ego_sway_warn");
}

void TestPlannerSwayIgnoresSustainedCurve() {
  auto config = MakePlanningMonitorConfig();
  // Disable ay so steer-only half-cycles can form; same-sign guard suppresses.
  config.planning_monitor.sway_lat_acc_threshold_mps2 = 0.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  // 9x +40deg with a single opposite blip → same-sign ratio ~0.9 > 0.75.
  for (int i = 0; i < 10; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis(i == 5 ? -30.0 : 40.0, &frame);
    ExpectTrue(task.Execute(&frame, &output), "curve sway frame");
  }
  auto last = MakeFrame(11, 5.0);
  FillChassis(40.0, &last);
  ExpectTrue(task.Execute(&last, &output), "curve sway last");
  ExpectTrue(last.safety_codriver_model().risk_ledger.evidences().empty(),
             "sustained same-sign steer must not latch sway");
  ExpectTrue(!last.safety_codriver_model().alarms.ego_sway_warn.active,
             "sustained curve should not set ego_sway_warn");
}

void FillTrajectoryFollowMode(Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  ego_model->chassis.has_ipts_function_mode_req = true;
  ego_model->chassis.ipts_function_mode_req = 2;  // TRAJ_FOLLOW
}

void SetPlanningTurnSignal(uint32_t turn_signal, Frame* frame) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.turn_signal = turn_signal;
}

void SetLaneChangeStatus(uint32_t status, Frame* frame) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.lane_change_status = status;
}

void SetPlanningKappa(double kappa, Frame* frame) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  WorldModelTrajectoryPoint point;
  point.relative_time = 0.0;
  point.kappa = kappa;
  primary->planning.trajectory = {point};
}

void RunSteerOscillation(PlanningMonitorTask* task, double dt_sec, int frames,
                         Frame* last_frame) {
  GuardianOutput output;
  for (int i = 0; i < frames; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), dt_sec * i);
    FillChassis((i % 2 == 0) ? 50.0 : -50.0, &frame);
    ExpectTrue(task->Execute(&frame, &output), "sway oscillation frame");
    *last_frame = frame;
  }
}

void TestPlannerSwaySuppressesOnTurnSignal() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 5; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis((i % 2 == 0) ? 50.0 : -50.0, &frame);
    SetPlanningTurnSignal(1, &frame);
    ExpectTrue(task.Execute(&frame, &output), "turn-signal sway frame");
    last = frame;
  }
  ExpectTrue(last.safety_codriver_model().risk_ledger.evidences().empty(),
             "turn signal should suppress sway latch");
  ExpectTrue(!last.safety_codriver_model().alarms.ego_sway_warn.active,
             "turn signal should not set ego_sway_warn");
}

void TestPlannerSwaySuppressesOnLaneChangeStatus() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 5; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis((i % 2 == 0) ? 50.0 : -50.0, &frame);
    SetLaneChangeStatus(3, &frame);  // LANE_CHANGE
    ExpectTrue(task.Execute(&frame, &output), "lane-change sway frame");
    last = frame;
  }
  ExpectTrue(last.safety_codriver_model().risk_ledger.evidences().empty(),
             "lane_change_status should suppress sway latch");
}

void TestPlannerSwayStillAlarmsInTrajectoryFollow() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 5; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis((i % 2 == 0) ? 50.0 : -50.0, &frame);
    FillTrajectoryFollowMode(&frame);
    ExpectTrue(task.Execute(&frame, &output), "follow-mode sway frame");
    last = frame;
  }
  ExpectPlanningMonitorIssue(last, "PLANNER_SWAY");
}

void TestPlannerSwayMinHalfCycleIgnoresPremature() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_min_half_cycle_sec = 1.0;
  config.planning_monitor.sway_lat_acc_threshold_mps2 = 0.0;
  PlanningMonitorTask task(MakeInjector(config));
  Frame last;
  RunSteerOscillation(&task, 0.3, 8, &last);
  ExpectTrue(last.safety_codriver_model().risk_ledger.evidences().empty(),
             "half-cycles shorter than min should not latch");
}

void TestPlannerSwayLargeSteerCooldown() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_reset_abs_steer_deg = 80.0;
  config.planning_monitor.sway_reset_cooldown_sec = 3.0;
  config.planning_monitor.sway_lat_acc_threshold_mps2 = 0.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto clear_frame = MakeFrame(1, 0.0);
  FillChassis(90.0, &clear_frame);
  ExpectTrue(task.Execute(&clear_frame, &output), "large steer clear");

  Frame last;
  for (int i = 0; i < 5; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 2), 0.4 * (i + 1));
    FillChassis((i % 2 == 0) ? 50.0 : -50.0, &frame);
    ExpectTrue(task.Execute(&frame, &output), "cooldown sway frame");
    last = frame;
  }
  ExpectTrue(last.safety_codriver_model().risk_ledger.evidences().empty(),
             "cooldown should block sway latch");
}

double TestTractorSteeringRatio() {
  const double steering_ratio =
      pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
  return std::isfinite(steering_ratio) && steering_ratio > 1.0e-3
             ? steering_ratio
             : 18.0;
}

double TestTractorWheelBaseM() {
  const double wheel_base =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  return std::isfinite(wheel_base) && wheel_base >= 1.0 ? wheel_base : 5.9;
}

void TestPlannerSwayCurvatureExplainsSteer() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_lat_acc_threshold_mps2 = 0.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  const double steering_ratio = TestTractorSteeringRatio();
  const double kappa =
      std::tan(40.0 * kDegToRad / steering_ratio) / TestTractorWheelBaseM();
  Frame last;
  for (int i = 0; i < 6; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), 0.5 * i);
    FillChassis(40.0, &frame);
    SetPlanningKappa(kappa, &frame);
    ExpectTrue(task.Execute(&frame, &output), "curvature explain frame");
    last = frame;
  }
  ExpectTrue(last.safety_codriver_model().risk_ledger.evidences().empty(),
             "curvature-explained steer should not latch sway");
}

bool CrosslaneActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.ego_crosslane_warn.active;
}

void TestPlannerCrosslaneRecordsModelIssue() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  AddLaneMark(1.2, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "crosslane frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first crosslane frame should not alert");

  auto frame1 = MakeFrame(2, 0.1);
  AddLaneMark(1.2, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "crosslane frame 1");
  ExpectPlanningMonitorIssue(frame1, "PLANNER_CROSSLANE");
}

void TestPlannerCrosslaneSkippedInTrajectoryFollow() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  AddLaneMark(1.2, &frame0);
  FillTrajectoryFollowMode(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "follow crosslane frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "trajectory follow should skip crosslane frame 0");
  ExpectTrue(!CrosslaneActive(frame0),
             "trajectory follow should not set crosslane alarm frame 0");

  auto frame1 = MakeFrame(2, 0.1);
  AddLaneMark(1.2, &frame1);
  FillTrajectoryFollowMode(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "follow crosslane frame 1");
  ExpectTrue(frame1.safety_codriver_model().risk_ledger.evidences().empty(),
             "trajectory follow should skip crosslane frame 1");
  ExpectTrue(!CrosslaneActive(frame1),
             "trajectory follow should not set crosslane alarm frame 1");
}

void TestPlannerCrosslaneFollowSkipCanBeDisabled() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.skip_crosslane_in_follow_mode = false;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  AddLaneMark(1.2, &frame0);
  FillTrajectoryFollowMode(&frame0);
  ExpectTrue(task.Execute(&frame0, &output),
             "follow skip disabled crosslane frame 0");

  auto frame1 = MakeFrame(2, 0.1);
  AddLaneMark(1.2, &frame1);
  FillTrajectoryFollowMode(&frame1);
  ExpectTrue(task.Execute(&frame1, &output),
             "follow skip disabled crosslane frame 1");
  ExpectPlanningMonitorIssue(frame1, "PLANNER_CROSSLANE");
  ExpectTrue(CrosslaneActive(frame1),
             "disabling follow skip should still alert crosslane");
}

void TestPlanningMonitorCanBeDisabled() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.enabled = false;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame = MakeFrame(1, 0.0);
  FillChassis(35.0, &frame);
  AddLaneMark(1.2, &frame);
  AddRoadBoundary(1.0, &frame);
  ExpectTrue(task.Execute(&frame, &output), "disabled monitor execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "disabled planning monitor should not add evidence");
  ExpectTrue(!RoadDepartureActive(frame),
             "disabled planning monitor should not set road departure alarm");
}

void FillHardSteering(double speed_mps, double yaw_rate,
                      double steer_angle_deg, double steer_rate_dps,
                      Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_state = true;
  ego_model->state.valid = true;
  ego_model->state.speed_mps = speed_mps;
  ego_model->state.yaw_rate = yaw_rate;
  ego_model->has_chassis = true;
  ego_model->chassis.valid = true;
  ego_model->chassis.speed_mps = speed_mps;
  ego_model->chassis.steer_angle_valid = true;
  ego_model->chassis.steer_angle_speed_valid = true;
  ego_model->chassis.steer_angle_rad = steer_angle_deg * kDegToRad;
  ego_model->chassis.steer_angle_speed_radps = steer_rate_dps;
}

SafetyGuardianConfig MakeHardSteeringConfig() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.planner_sway_enabled = false;
  config.planning_monitor.planner_crosslane_enabled = false;
  config.planning_monitor.road_departure_enabled = false;
  config.planning_monitor.hard_steering_enabled = true;
  config.planning_monitor.hard_steering_min_ego_speed_mps = 1.0;
  config.planning_monitor.hard_steering_timer_sec = 0.2;
  config.planning_monitor.hard_steering_nominal_period_sec = 0.1;
  return config;
}

bool HardSteeringActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.ego_hard_steering_warn.active;
}

void TestPlannerHardSteeringRecordsModelIssue() {
  PlanningMonitorTask task(MakeInjector(MakeHardSteeringConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillHardSteering(20.0, 0.0, 80.0, 120.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "hard steering frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first hard steering frame should not alert");
  ExpectTrue(!HardSteeringActive(frame0),
             "first hard steering frame should not set alarm");

  auto frame1 = MakeFrame(2, 0.1);
  FillHardSteering(20.0, 0.0, 80.0, 120.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "hard steering frame 1");
  ExpectTrue(HardSteeringActive(frame1),
             "hard steering should set ego_hard_steering_warn");
  ExpectPlanningMonitorIssue(frame1, "VEHICLE_HARD_STEERING");
}

void RunHardSteeringPair(PlanningMonitorTask* task, double speed_mps,
                         double steer_deg, double rate_dps, double kappa,
                         bool set_kappa, Frame* last_frame) {
  GuardianOutput output;
  auto frame0 = MakeFrame(1, 0.0);
  FillHardSteering(speed_mps, 0.0, steer_deg, rate_dps, &frame0);
  if (set_kappa) {
    SetPlanningKappa(kappa, &frame0);
  }
  ExpectTrue(task->Execute(&frame0, &output), "hard steering pair frame 0");
  ExpectTrue(!HardSteeringActive(frame0),
             "first hard steering frame should not set alarm");
  auto frame1 = MakeFrame(2, 0.1);
  FillHardSteering(speed_mps, 0.0, steer_deg, rate_dps, &frame1);
  if (set_kappa) {
    SetPlanningKappa(kappa, &frame1);
  }
  ExpectTrue(task->Execute(&frame1, &output), "hard steering pair frame 1");
  *last_frame = frame1;
}

void TestPlannerHardSteeringGatesAreIndependent() {
  // 20 m/s = 72 km/h: angle cap 40*1.15=46 deg, rate cap 60*1.15=69 deg/s.
  PlanningMonitorTask task(MakeInjector(MakeHardSteeringConfig()));
  Frame last;

  RunHardSteeringPair(&task, 20.0, 30.0, 40.0, 0.0, false, &last);
  ExpectTrue(!HardSteeringActive(last),
             "steer inside both speed caps should not alarm");

  task.Reset();
  RunHardSteeringPair(&task, 20.0, 10.0, 120.0, 0.0, false, &last);
  ExpectTrue(HardSteeringActive(last),
             "rate above the speed cap should alarm without a large angle");

  task.Reset();
  RunHardSteeringPair(&task, 20.0, 80.0, 10.0, 0.0, false, &last);
  ExpectTrue(HardSteeringActive(last),
             "angle above the speed cap should alarm without a large rate");
}

void TestPlannerHardSteeringCurveTrackingDoesNotAlarm() {
  // κ=0.04. Feedforward uses tractor wheel base and steer ratio.
  // |κ|>0.02 doubles the 69 deg/s rate cap to 138. Residual 80 deg
  // stays above the 46 deg angle cap.
  PlanningMonitorTask task(MakeInjector(MakeHardSteeringConfig()));
  Frame last;
  const double kappa = 0.04;
  const double wheelbase_m = TestTractorWheelBaseM();
  const double steering_ratio = TestTractorSteeringRatio();
  const double feedforward_deg =
      std::atan(wheelbase_m * kappa) * steering_ratio *
      (180.0 / 3.14159265358979323846);

  RunHardSteeringPair(&task, 20.0, feedforward_deg, 100.0, kappa, true, &last);
  ExpectTrue(!HardSteeringActive(last),
             "curve tracking inside the doubled rate cap should not alarm");

  task.Reset();
  RunHardSteeringPair(&task, 20.0, feedforward_deg, 200.0, kappa, true, &last);
  ExpectTrue(HardSteeringActive(last),
             "curve rate above the doubled cap should alarm");

  task.Reset();
  RunHardSteeringPair(&task, 20.0, feedforward_deg + 80.0, 10.0, kappa, true,
                      &last);
  ExpectTrue(HardSteeringActive(last),
             "curve residual above the angle cap should alarm");
}

void TestRoadDepartureLaneBoundaryLatches() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  AddRoadBoundary(1.2, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "road departure lane frame 0");
  ExpectTrue(!RoadDepartureActive(frame0),
             "road departure should wait for 3 frames");

  auto frame1 = MakeFrame(2, 0.1);
  AddRoadBoundary(1.2, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "road departure lane frame 1");
  ExpectTrue(!RoadDepartureActive(frame1),
             "road departure should still wait on frame 2");

  auto frame2 = MakeFrame(3, 0.2);
  AddRoadBoundary(1.2, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "road departure lane frame 2");
  ExpectTrue(RoadDepartureActive(frame2),
             "road departure should latch on frame 3");
  ExpectTrue(!LeftOrRightWarnActive(frame2),
             "road departure must not light left_warn or right_warn");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_ROAD_DEPARTURE");
}

void TestRoadDepartureUpgradeSwitchCapsPredictedTtc() {
  for (bool upgrade_enabled : {false, true}) {
    for (double ttc_sec : {0.5, 1.2}) {
      auto config = MakePlanningMonitorConfig();
      config.planning_monitor.road_departure_consecutive_frames = 1;
      config.planning_monitor.road_departure_upgrade_enabled = upgrade_enabled;
      config.elka.prediction_critical_ttc_sec = 0.8;
      config.elka.prediction_imminent_ttc_sec = 1.5;
      PlanningMonitorTask task(MakeInjector(config));
      Frame frame = MakeFrame(1, 1.0);
      AddRoadBoundary(1.4, &frame);
      auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
      yaw.trajectory_valid = true;
      EgoPredictedTrajectorySample sample;
      sample.relative_time = ttc_sec;
      sample.x = 1.0;
      sample.y = 2.0;
      yaw.trajectory_samples.push_back(sample);
      GuardianOutput output;
      ExpectTrue(task.Execute(&frame, &output), "predicted road departure execute");
      ExpectTrue(RoadDepartureActive(frame), "road departure HMI remains active");
      const auto expected = !upgrade_enabled ? RiskSeverity::WARNING
                            : ttc_sec < 0.8 ? RiskSeverity::CRITICAL
                                            : RiskSeverity::IMMINENT;
      ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE", expected);
    }
  }
}

void TestRoadDeparturePredictionReportWindow() {
  const auto check = [](double ttc_sec, double report_window_sec,
                        bool expect_reported,
                        RiskSeverity expected_severity) {
    auto config = MakePlanningMonitorConfig();
    config.planning_monitor.road_departure_consecutive_frames = 1;
    config.planning_monitor.road_departure_upgrade_enabled = true;
    config.planning_monitor.road_departure_prediction_report_ttc_sec =
        report_window_sec;
    config.elka.prediction_critical_ttc_sec = 0.8;
    config.elka.prediction_imminent_ttc_sec = 1.5;
    PlanningMonitorTask task(MakeInjector(config));
    Frame frame = MakeFrame(1, 1.0);
    // The boundary sits outside the current-body alarm band (half width 1.3 +
    // margin 0.15 = 1.45), so only the prediction channel can raise the alarm
    // and the report window is the sole gate under test.
    AddRoadBoundary(1.6, &frame);
    auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
    yaw.trajectory_valid = true;
    EgoPredictedTrajectorySample sample;
    sample.relative_time = ttc_sec;
    sample.x = 1.0;
    sample.y = 2.0;
    yaw.trajectory_samples.push_back(sample);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "prediction window execute");
    const auto& evidences =
        frame.safety_codriver_model().risk_ledger.evidences();
    ExpectTrue(RoadDepartureActive(frame) == expect_reported,
               "prediction report window gates the road departure alarm");
    ExpectTrue(evidences.empty() == !expect_reported,
               "prediction report window gates the road departure evidence");
    if (expect_reported) {
      ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
                                 expected_severity);
    } else {
      bool has_departure_issue = false;
      for (const auto& issue : frame.primary_driver_model().issues) {
        if (issue.code == "PLANNER_ROAD_DEPARTURE") has_departure_issue = true;
      }
      ExpectTrue(!has_departure_issue,
                 "suppressed prediction writes no road departure issue");
    }
  };
  // Frame 353: a 3.8s-ahead prediction with the body still 0.096m clear of the
  // boundary is extrapolation noise, not a departure.
  check(3.8, 2.0, false, RiskSeverity::NONE);
  // Inside the window the TTC escalation is unchanged.
  check(1.8, 2.0, true, RiskSeverity::WARNING);
  check(1.2, 2.0, true, RiskSeverity::IMMINENT);
  check(0.5, 2.0, true, RiskSeverity::CRITICAL);
  // <=0 disables the gate (legacy behavior: any hit reports).
  check(3.8, 0.0, true, RiskSeverity::WARNING);
  // A window below the ELKA arming threshold is clamped up, so a future
  // departure can still escalate to IMMINENT and arm ELKA.
  check(1.2, 0.5, true, RiskSeverity::IMMINENT);
  check(2.0, 0.5, false, RiskSeverity::NONE);
}

void TestRoadDepartureWarningAndUpgradeMarginsAreIndependent() {
  for (bool occ_guardrail : {false, true}) {
    for (double side : {-1.0, 1.0}) {
      for (double warning_margin : {0.15, 0.6}) {
        auto config = MakePlanningMonitorConfig();
        auto& monitor = config.planning_monitor;
        monitor.road_departure_consecutive_frames = 1;
        monitor.road_departure_predicted_occ_guardrail_enabled = true;
        monitor.road_departure_margin_m = warning_margin;
        monitor.road_departure_occ_guardrail_margin_m = warning_margin;
        config.elka.prediction_critical_ttc_sec = 0.8;
        config.elka.prediction_imminent_ttc_sec = 1.5;
        const auto add_boundary = [&](Frame* frame) {
          if (occ_guardrail) {
            AddOccGuardrail(side * 1.8, frame);
          } else {
            AddRoadBoundary(side * 1.8, frame);
          }
        };

        // Current body edge is at 1.3m: a 0.5m gap only hits the 0.6m alarm.
        Frame current = MakeFrame(1, 1.0);
        add_boundary(&current);
        PlanningMonitorTask current_task(MakeInjector(config));
        GuardianOutput output;
        ExpectTrue(current_task.Execute(&current, &output),
                   "current road departure warning executes");
        ExpectTrue(RoadDepartureActive(current) == (warning_margin == 0.6),
                   "current warning uses only its configured alarm margin");
        if (warning_margin == 0.6) {
          ExpectPlanningMonitorIssue(current, "PLANNER_ROAD_DEPARTURE");
        }

        for (double upgrade_margin : {0.15, 0.4}) {
          monitor.road_departure_upgrade_margin_m = upgrade_margin;
          monitor.road_departure_occ_guardrail_upgrade_margin_m = upgrade_margin;
          Frame predicted = MakeFrame(1, 1.0);
          add_boundary(&predicted);
          auto& yaw = predicted.mutable_ego_model()->yaw_rate_predicted_trajectory;
          yaw.trajectory_valid = true;
          for (int i = 0; i < 2; ++i) {
            EgoPredictedTrajectorySample sample;
            sample.relative_time = i == 0 ? 0.5 : 1.2;
            sample.tractor_polygon = {{1.0, side * (i == 0 ? 1.6 : 1.7)}};
            yaw.trajectory_samples.push_back(sample);
          }
          PlanningMonitorTask predicted_task(MakeInjector(config));
          ExpectTrue(predicted_task.Execute(&predicted, &output),
                     "predicted road departure upgrade executes");
          ExpectTrue(RoadDepartureActive(predicted),
                     "future departure is independent of current alarm margin");
          const auto severity = upgrade_margin == 0.15
              ? RiskSeverity::IMMINENT : RiskSeverity::CRITICAL;
          ExpectPlanningMonitorIssue(predicted, "PLANNER_ROAD_DEPARTURE", severity);
          const auto& issues = predicted.primary_driver_model().issues;
          ExpectTrue(!issues.empty() &&
                         std::fabs(issues.front().metric_value -
                                   (upgrade_margin == 0.15 ? 1.2 : 0.5)) < 1e-9,
                     "TTC uses upgrade margin independently of alarm margin");
        }
      }
    }
  }
}

void TestRoadDeparturePredictionIndependentOfCurrentAlarm() {
  for (bool occ_guardrail : {false, true}) {
    for (double side : {-1.0, 1.0}) {
      for (int scenario = 0; scenario < 5; ++scenario) {
        auto config = MakePlanningMonitorConfig();
        auto& monitor = config.planning_monitor;
        monitor.road_departure_consecutive_frames = 1;
        monitor.road_departure_predicted_occ_guardrail_enabled = true;
        monitor.road_departure_max_abs_sample_x_m = 0.5;
        const double near_y = occ_guardrail ? 1.8 : 1.4;
        Frame frame = MakeFrame(1, 1.0);
        auto* world = frame.mutable_world_model();
        const auto add_boundary = [&](bool is_occ, double y, double extent) {
          if (is_occ) {
            AddOccGuardrail(y, &frame);
            world->processed_occ_polygons.back().points =
                {{-extent, y}, {extent, y}};
          } else {
            AddRoadBoundary(y, &frame);
            world->lane_lines.back().points = {{-extent, y}, {extent, y}};
          }
        };
        add_boundary(occ_guardrail, side * near_y, 1.0);
        double corner_x = 0.0;
        double corner_y = side * 3.2;
        if (scenario == 0) {
          // Prediction can independently identify the opposite-side hazard.
          add_boundary(occ_guardrail, -side * 3.0, 5.0);
          corner_y = -side * 3.2;
        } else if (scenario == 1 || scenario == 2) {
          // A different forward boundary/source can independently supply TTC,
          // even though the current warning comes from a shorter edge.
          add_boundary(scenario == 1 ? occ_guardrail : !occ_guardrail,
                       side * 3.0, 20.0);
          corner_x = 10.0;
        } else if (scenario == 3) {
          // An admitted edge with upgrade disabled remains a current alarm.
          monitor.road_departure_upgrade_enabled = false;
        } else {
          // Physical prediction works independently of a freespace warning.
          world->lane_lines.clear();
          world->has_lane_lines = false;
          world->processed_occ_polygons.clear();
          world->has_processed_occ_polygons = false;
          add_boundary(occ_guardrail, side * 3.0, 5.0);
          AddFreespaceRoad(1.2, -1.2, &frame);
        }
        auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
        yaw.trajectory_valid = true;
        EgoPredictedTrajectorySample sample;
        sample.relative_time = 0.5;
        sample.tractor_polygon = {{corner_x, corner_y}};
        yaw.trajectory_samples.push_back(sample);
        PlanningMonitorTask task(MakeInjector(config));
        GuardianOutput output;
        ExpectTrue(task.Execute(&frame, &output), "gated road departure executes");
        ExpectTrue(RoadDepartureActive(frame), "current road alarm is preserved");
        ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
            scenario == 3 ? RiskSeverity::WARNING : RiskSeverity::CRITICAL);
        const auto& issues = frame.primary_driver_model().issues;
        ExpectTrue(!issues.empty() && issues.front().metric_name ==
                       (scenario == 3 ? "road_boundary_exceed"
                                      : "predicted_road_boundary_exceed_ttc_sec"),
                   "prediction uses its own physical boundary candidates");
      }
    }
  }
}

void TestPredictionOnlyDepartureConfirmationAndFilters() {
  for (bool occ : {false, true}) {
    for (int scenario = 0; scenario < 5; ++scenario) {
      auto config = MakePlanningMonitorConfig();
      config.planning_monitor.road_departure_consecutive_frames = 2;
      config.planning_monitor.road_departure_predicted_occ_guardrail_enabled = true;
      config.elka.prediction_imminent_ttc_sec = 1.5;
      config.elka.prediction_critical_ttc_sec = 0.8;
      if (scenario == 1) config.planning_monitor.road_departure_upgrade_enabled = false;
      if (scenario == 2) config.planning_monitor.road_departure_predicted_occ_guardrail_enabled = false;
      PlanningMonitorTask task(MakeInjector(config));
      GuardianOutput output;
      for (int cycle = 0; cycle < 2; ++cycle) {
        auto frame = MakeFrame(cycle + 1, 1.0 + cycle * 0.1);
        const double boundary_y = scenario == 4 ? 30.0 : 3.0;
        if (occ) {
          AddOccGuardrail(boundary_y, &frame, 3, scenario == 3 ? 0 : 28);
        } else {
          AddRoadBoundary(boundary_y, &frame, scenario == 3 ? 4 : 1);
        }
        auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
        yaw.trajectory_valid = true;
        EgoPredictedTrajectorySample sample;
        sample.relative_time = 1.2;
        sample.tractor_polygon = {{1.0, 2.9}};
        yaw.trajectory_samples.push_back(sample);
        ExpectTrue(task.Execute(&frame, &output), "prediction-only road departure executes");
        const bool expected = cycle == 1 && scenario != 1 && scenario != 3 &&
                              scenario != 4 && (!occ || scenario != 2);
        ExpectTrue(RoadDepartureActive(frame) == expected,
                   "prediction-only evidence respects confirmation, source and upgrade switches");
        if (expected) {
          ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE", RiskSeverity::IMMINENT);
        }
      }
    }
  }
}

void TestRoadDeparturePredictsAllAlarmedSides() {
  for (bool occ_guardrail : {false, true}) {
    auto config = MakePlanningMonitorConfig();
    config.planning_monitor.road_departure_consecutive_frames = 1;
    config.planning_monitor.road_departure_margin_m = 0.6;
    config.planning_monitor.road_departure_predicted_occ_guardrail_enabled = true;
    Frame frame = MakeFrame(1, 1.0);
    if (occ_guardrail) {
      AddOccGuardrail(1.8, &frame);
      // One polygon represents both sides; admission must retain each side.
      frame.mutable_world_model()->processed_occ_polygons.front().points =
          {{-5.0, 1.8}, {5.0, 1.8}, {5.0, -1.8}, {-5.0, -1.8}};
    } else {
      AddRoadBoundary(1.8, &frame);
      AddRoadBoundary(-1.8, &frame);
    }
    auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
    yaw.trajectory_valid = true;
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.5;
    sample.tractor_polygon = {{0.0, -2.0}};
    yaw.trajectory_samples.push_back(sample);
    PlanningMonitorTask task(MakeInjector(config));
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "two-sided road alarm executes");
    ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
                               RiskSeverity::CRITICAL);
    const auto& evidence = frame.safety_codriver_model().risk_ledger.evidences();
    ExpectTrue(!evidence.empty() &&
                   std::get<EgoPlanningDetails>(evidence.front().details).side == "right",
               "earliest admitted prediction supplies the matching side");
  }
}

void TestRoadDepartureOccGuardrailLatches() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  AddOccGuardrail(1.2, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "occ guardrail frame 0");
  ExpectTrue(!RoadDepartureActive(frame0),
             "occ guardrail departure should wait for 3 frames");

  auto frame1 = MakeFrame(2, 0.1);
  AddOccGuardrail(1.2, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "occ guardrail frame 1");
  ExpectTrue(!RoadDepartureActive(frame1),
             "occ guardrail departure should still wait on frame 2");

  auto frame2 = MakeFrame(3, 0.2);
  AddOccGuardrail(1.2, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "occ guardrail frame 2");
  ExpectTrue(RoadDepartureActive(frame2),
             "occ guardrail departure should latch on frame 3");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_ROAD_DEPARTURE");
}

void TestRoadDepartureNonGuardrailOccIgnored() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  auto frame = MakeFrame(1, 0.0);
  AddOccGuardrail(1.2, &frame, 3, 0);
  ExpectTrue(task.Execute(&frame, &output), "non-guardrail occ 1");
  frame = MakeFrame(2, 0.1);
  AddOccGuardrail(1.2, &frame, 3, 0);
  ExpectTrue(task.Execute(&frame, &output), "non-guardrail occ 2");
  frame = MakeFrame(3, 0.2);
  AddOccGuardrail(1.2, &frame, 3, 0);
  ExpectTrue(task.Execute(&frame, &output), "non-guardrail occ 3");
  ExpectTrue(!RoadDepartureActive(frame),
             "OCC type 3 without subtype 28 should not alarm");
}

void TestRoadDepartureInsideLaneIgnored() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame = MakeFrame(1, 0.0);
  AddRoadBoundary(4.0, &frame);
  AddRoadBoundary(-4.0, &frame);
  ExpectTrue(task.Execute(&frame, &output), "inside road execute 1");
  frame = MakeFrame(2, 0.1);
  AddRoadBoundary(4.0, &frame);
  AddRoadBoundary(-4.0, &frame);
  ExpectTrue(task.Execute(&frame, &output), "inside road execute 2");
  frame = MakeFrame(3, 0.2);
  AddRoadBoundary(4.0, &frame);
  AddRoadBoundary(-4.0, &frame);
  ExpectTrue(task.Execute(&frame, &output), "inside road execute 3");
  ExpectTrue(!RoadDepartureActive(frame),
             "ego inside road boundary should not alarm");
  ExpectTrue(frame.primary_driver_model().issues.empty(),
             "inside road should not record issue");
}

void TestRoadDepartureFreespaceLatches() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  AddFreespaceRoad(1.0, -4.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "road departure fs frame 0");
  ExpectTrue(!RoadDepartureActive(frame0),
             "freespace road departure should wait");

  auto frame1 = MakeFrame(2, 0.1);
  AddFreespaceRoad(1.0, -4.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "road departure fs frame 1");

  auto frame2 = MakeFrame(3, 0.2);
  AddFreespaceRoad(1.0, -4.0, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "road departure fs frame 2");
  ExpectTrue(RoadDepartureActive(frame2),
             "freespace road departure should latch");
  ExpectTrue(!LeftOrRightWarnActive(frame2),
             "freespace road departure must not light left_warn or right_warn");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_ROAD_DEPARTURE");
}

void TestRoadDepartureDefaultFreespaceIgnored() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  auto MakeDefaultFrame = [](uint64_t seq, double t) {
    auto frame = MakeFrame(seq, t);
    auto* world_model = frame.mutable_world_model();
    world_model->freespace.valid = true;
    world_model->freespace.used_default_road_boundary = true;
    FreeSpaceSample sample;
    sample.valid = true;
    sample.has_road_boundary = true;
    sample.s = 0.0;
    sample.road_left_l = 1.0;
    sample.road_right_l = -1.0;
    world_model->freespace.samples.push_back(sample);
    return frame;
  };

  auto frame = MakeDefaultFrame(1, 0.0);
  ExpectTrue(task.Execute(&frame, &output), "default fs 1");
  frame = MakeDefaultFrame(2, 0.1);
  ExpectTrue(task.Execute(&frame, &output), "default fs 2");
  frame = MakeDefaultFrame(3, 0.2);
  ExpectTrue(task.Execute(&frame, &output), "default fs 3");
  ExpectTrue(!RoadDepartureActive(frame),
             "default freespace boundary should not alarm");
}

void RunRoadDepartureThreeFrames(PlanningMonitorTask* task, int boundary_type,
                                  Frame* last_frame) {
  GuardianOutput output;
  auto frame0 = MakeFrame(1, 0.0);
  AddRoadBoundary(1.2, &frame0, boundary_type);
  ExpectTrue(task->Execute(&frame0, &output), "typed road frame 0");
  auto frame1 = MakeFrame(2, 0.1);
  AddRoadBoundary(1.2, &frame1, boundary_type);
  ExpectTrue(task->Execute(&frame1, &output), "typed road frame 1");
  *last_frame = MakeFrame(3, 0.2);
  AddRoadBoundary(1.2, last_frame, boundary_type);
  ExpectTrue(task->Execute(last_frame, &output), "typed road frame 2");
}

void TestRoadDepartureCrossableTypesIgnored() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame none_frame;
  RunRoadDepartureThreeFrames(&task, 0, &none_frame);
  ExpectTrue(!RoadDepartureActive(none_frame),
             "NONE road boundary should not alarm");
  ExpectTrue(none_frame.primary_driver_model().issues.empty(),
             "NONE road boundary should not record issue");

  task.Reset();
  Frame virtual_frame;
  RunRoadDepartureThreeFrames(&task, 4, &virtual_frame);
  ExpectTrue(!RoadDepartureActive(virtual_frame),
             "VIRTUAL road boundary should not alarm");
  ExpectTrue(virtual_frame.primary_driver_model().issues.empty(),
             "VIRTUAL road boundary should not record issue");
}

void TestRoadDepartureCurbTypeLatches() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame frame;
  RunRoadDepartureThreeFrames(&task, 1, &frame);
  ExpectTrue(RoadDepartureActive(frame),
             "CURB road boundary should latch");
  ExpectTrue(!LeftOrRightWarnActive(frame),
             "CURB road departure must not light left_warn or right_warn");
  ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE");
}

void SetTollStation(Frame* frame, SceneState state, double distance_m,
                    bool distance_valid) {
  auto* scene = &frame->mutable_world_model()->scene_context;
  scene->valid = true;
  scene->toll_station.state = state;
  scene->toll_station.distance_m = distance_m;
  scene->toll_station.distance_valid = distance_valid;
}

void RunRoadDepartureThreeFramesWithToll(PlanningMonitorTask* task,
                                         SceneState state, double distance_m,
                                         bool distance_valid,
                                         Frame* last_frame) {
  GuardianOutput output;
  auto frame0 = MakeFrame(1, 0.0);
  AddRoadBoundary(1.2, &frame0);
  SetTollStation(&frame0, state, distance_m, distance_valid);
  ExpectTrue(task->Execute(&frame0, &output), "toll road frame 0");
  auto frame1 = MakeFrame(2, 0.1);
  AddRoadBoundary(1.2, &frame1);
  SetTollStation(&frame1, state, distance_m, distance_valid);
  ExpectTrue(task->Execute(&frame1, &output), "toll road frame 1");
  *last_frame = MakeFrame(3, 0.2);
  AddRoadBoundary(1.2, last_frame);
  SetTollStation(last_frame, state, distance_m, distance_valid);
  ExpectTrue(task->Execute(last_frame, &output), "toll road frame 2");
}

void TestRoadDepartureSuppressedInTollOn() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame frame;
  RunRoadDepartureThreeFramesWithToll(&task, SceneState::ON, 39.0, true,
                                      &frame);
  ExpectTrue(!RoadDepartureActive(frame),
             "toll ON should suppress road departure");
  ExpectTrue(frame.primary_driver_model().issues.empty(),
             "toll ON should not record road departure issue");
}

void TestRoadDepartureSuppressedNearTollApproachAndExit() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame approach;
  RunRoadDepartureThreeFramesWithToll(&task, SceneState::APPROACH, 30.0, true,
                                      &approach);
  ExpectTrue(!RoadDepartureActive(approach),
             "toll APPROACH within buffer should suppress");

  task.Reset();
  Frame exit_frame;
  RunRoadDepartureThreeFramesWithToll(&task, SceneState::EXIT, 20.0, true,
                                      &exit_frame);
  ExpectTrue(!RoadDepartureActive(exit_frame),
             "toll EXIT within buffer should suppress");
}

void TestRoadDepartureStillAlarmsFarFromToll() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame approach;
  RunRoadDepartureThreeFramesWithToll(&task, SceneState::APPROACH, 80.0, true,
                                      &approach);
  ExpectTrue(RoadDepartureActive(approach),
             "toll APPROACH beyond buffer should still alarm");
  ExpectTrue(!LeftOrRightWarnActive(approach),
             "far-toll road departure must not light left_warn or right_warn");
  ExpectPlanningMonitorIssue(approach, "PLANNER_ROAD_DEPARTURE");

  task.Reset();
  Frame exit_frame;
  RunRoadDepartureThreeFramesWithToll(&task, SceneState::EXIT, 80.0, true,
                                      &exit_frame);
  ExpectTrue(RoadDepartureActive(exit_frame),
             "toll EXIT beyond buffer should still alarm");
  ExpectTrue(!LeftOrRightWarnActive(exit_frame),
             "far-toll road departure must not light left_warn or right_warn");
  ExpectPlanningMonitorIssue(exit_frame, "PLANNER_ROAD_DEPARTURE");
}

}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestPlannerSwayRecordsModelIssue();
  deepway::safety_guardian::TestPlannerSwayBrakeRecordsImminentIssue();
  deepway::safety_guardian::TestPlannerSwayUpgradeDisabledPreservesWarning();
  deepway::safety_guardian::TestPlannerSwayRecordsWithoutSpeedValidChassis();
  deepway::safety_guardian::TestPlannerSwayMatchesMonitorMinCount();
  deepway::safety_guardian::TestPlannerSwayHoldsIssueForMinDuration();
  deepway::safety_guardian::TestPlannerSwayTinyAyDoesNotBlockSteerOscillation();
  deepway::safety_guardian::TestPlannerSwayIgnoresCurveUnwind();
  deepway::safety_guardian::TestPlannerSwayRequiresMatchingLatAcc();
  deepway::safety_guardian::TestPlannerSwayMildAmplitudeLatches();
  deepway::safety_guardian::TestPlannerSwayBagLikeSegmentLatchesOnce();
  deepway::safety_guardian::TestPlannerSwayIgnoresSustainedCurve();
  deepway::safety_guardian::TestPlannerSwaySuppressesOnTurnSignal();
  deepway::safety_guardian::TestPlannerSwaySuppressesOnLaneChangeStatus();
  deepway::safety_guardian::TestPlannerSwayStillAlarmsInTrajectoryFollow();
  deepway::safety_guardian::TestPlannerSwayMinHalfCycleIgnoresPremature();
  deepway::safety_guardian::TestPlannerSwayLargeSteerCooldown();
  deepway::safety_guardian::TestPlannerSwayCurvatureExplainsSteer();
  deepway::safety_guardian::TestPlannerCrosslaneRecordsModelIssue();
  deepway::safety_guardian::TestPlannerCrosslaneSkippedInTrajectoryFollow();
  deepway::safety_guardian::TestPlannerCrosslaneFollowSkipCanBeDisabled();
  deepway::safety_guardian::TestPlanningMonitorCanBeDisabled();
  deepway::safety_guardian::TestPlannerHardSteeringRecordsModelIssue();
  deepway::safety_guardian::TestPlannerHardSteeringGatesAreIndependent();
  deepway::safety_guardian::TestPlannerHardSteeringCurveTrackingDoesNotAlarm();
  deepway::safety_guardian::TestRoadDepartureLaneBoundaryLatches();
  deepway::safety_guardian::TestRoadDepartureUpgradeSwitchCapsPredictedTtc();
  deepway::safety_guardian::TestRoadDeparturePredictionReportWindow();
  deepway::safety_guardian::TestRoadDepartureWarningAndUpgradeMarginsAreIndependent();
  deepway::safety_guardian::TestRoadDeparturePredictionIndependentOfCurrentAlarm();
  deepway::safety_guardian::TestRoadDeparturePredictsAllAlarmedSides();
  deepway::safety_guardian::TestPredictionOnlyDepartureConfirmationAndFilters();
  deepway::safety_guardian::TestRoadDepartureOccGuardrailLatches();
  deepway::safety_guardian::TestRoadDepartureNonGuardrailOccIgnored();
  deepway::safety_guardian::TestRoadDepartureInsideLaneIgnored();
  deepway::safety_guardian::TestRoadDepartureFreespaceLatches();
  deepway::safety_guardian::TestRoadDepartureDefaultFreespaceIgnored();
  deepway::safety_guardian::TestRoadDepartureCrossableTypesIgnored();
  deepway::safety_guardian::TestRoadDepartureCurbTypeLatches();
  deepway::safety_guardian::TestRoadDepartureSuppressedInTollOn();
  deepway::safety_guardian::TestRoadDepartureSuppressedNearTollApproachAndExit();
  deepway::safety_guardian::TestRoadDepartureStillAlarmsFarFromToll();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " planning monitor tests failed." << std::endl;
    return 1;
  }
  std::cout << "planning monitor tests passed." << std::endl;
  return 0;
}
