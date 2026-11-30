/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/scene/scene_context.h"
#include "common/truck_config/truck_config_provider.h"
#include "tasks/risk/planning/planner_road_departure_check.h"
#include "tasks/risk/planning/planning_monitor_task.h"
#include "gtest/gtest.h"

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
  // Type A shares HNP enter-grace with trajectory sanity; disable in unit tests.
  config.planning_trajectory_sanity.input_hnp_control_grace_sec = 0.0;
  config.planning_monitor.enabled = true;
  config.planning_monitor.planner_sway_enabled = true;
  config.planning_monitor.planner_crosslane_enabled = true;
  config.planning_monitor.sway_upgrade_enabled = true;
  config.planning_monitor.sway_pair_window_sec = 6.0;
  config.planning_monitor.sway_total_window_sec = 14.0;
  config.planning_monitor.sway_min_half_cycle_sec = 0.4;
  config.lane_deviation.path_lateral_eps_m = 0.6;
  config.lane_deviation.path_sample_s_min_m = 5.0;
  config.lane_deviation.path_sample_s_max_m = 40.0;
  // Fast unit-test latch: warn at 2 reversals, level 2 at 2 more.
  // Level 2 does not use peak-to-peak.
  auto tighten = [](SwayChannelConfig* channel, double thresh, double ptp) {
    channel->thresh = thresh;
    channel->warn_count = 2;
    channel->brake_count = 4;
    channel->warn_ptp = ptp;
    channel->filter_alpha = 0.0;
  };
  tighten(&config.planning_monitor.sway_heading, 2.0, 5.0);
  tighten(&config.planning_monitor.sway_lat, 0.15, 0.4);
  tighten(&config.planning_monitor.sway_corner, 0.10, 0.25);
  config.planning_monitor.sway_corner_warn_dev_m = 0.20;
  config.planning_monitor.sway_corner_brake_dev_m = 0.28;
  config.planning_monitor.sway_corner_dev_hold_frames = 2;
  config.planning_monitor.sway_yaw_warn_abs_dps = 8.0;
  config.planning_monitor.sway_yaw_brake_abs_dps = 11.0;
  config.planning_monitor.sway_yaw_abs_hold_frames = 2;
  config.planning_monitor.sway_mag_max_same_sign_sec = 1.5;
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.03;
  config.planning_monitor.sway_curve_suppress_hold_sec = 2.0;
  config.planning_monitor.sway_curve_kappa_look_ahead_sec = 2.0;
  config.planning_monitor.sway_single_swing_enabled = true;
  config.planning_monitor.sway_single_swing_min_events = 1;
  config.planning_monitor.sway_single_swing_excess_m = 0.35;
  config.planning_monitor.sway_single_swing_yaw_peak_dps = 4.0;
  config.planning_monitor.sway_single_swing_yaw_window_sec = 2.5;
  config.ego_geometry.ego_half_width_m = 1.3;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.planning_monitor.crosslane_continuous_sec = 0.1;
  config.planning_monitor.road_departure_consecutive_frames = 3;
  config.planning_monitor.road_departure_toll_buffer_m = 50.0;
  return config;
}

void FillStraightPlanningPath(Frame* frame) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.trajectory.clear();
  for (int i = -5; i <= 40; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.relative_time = 0.1 * i;
    primary->planning.trajectory.push_back(point);
  }
}

void FillEgoPose(double loc_x, double loc_y, double loc_heading_rad,
                 double yaw_rate_radps, Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_x = loc_x;
  ego->state.loc_y = loc_y;
  ego->state.loc_heading = loc_heading_rad;
  ego->state.speed_mps = 5.0;
  ego->state.yaw_rate = yaw_rate_radps;
}

void FillChassis(double steer_angle_deg, Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  ego_model->chassis.valid = true;
  ego_model->chassis.steer_angle_valid = true;
  ego_model->chassis.steer_angle_rad = steer_angle_deg * kDegToRad;
  ego_model->chassis.speed_mps = 5.0;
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

void FillSwayLatFrame(uint64_t seq, double t_sec, double loc_y_m, Frame* frame) {
  // Type A requires HNP_CONTROL; seed input so IsHnpControl is true.
  InputSnapshot input;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);
  frame->Init(seq, t_sec, input);
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 5.0;
  FillStraightPlanningPath(frame);
  FillEgoPose(0.0, loc_y_m, 0.0, 0.0, frame);
  FillChassis(0.0, frame);
}

// Rear axle stays on the path (l=0, psi=0). The path under the front overhang
// is shifted so only the corner excess changes sign.
void FillCornerOnlySwayFrame(uint64_t seq, double t_sec, double front_shift_m,
                             Frame* frame) {
  InputSnapshot input;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);
  frame->Init(seq, t_sec, input);
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 5.0;
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.trajectory.clear();
  for (int i = -5; i <= 2; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.relative_time = 0.1 * i;
    primary->planning.trajectory.push_back(point);
  }
  for (int i = 5; i <= 20; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = front_shift_m;
    point.theta = 0.0;
    point.relative_time = 0.1 * i;
    primary->planning.trajectory.push_back(point);
  }
  FillEgoPose(0.0, 0.0, 0.0, 0.0, frame);
  FillChassis(0.0, frame);
}

void TestPlannerSwayRecordsModelIssue() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;

  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.2, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "sway frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first threshold exceed should not alert");

  Frame frame1;
  FillSwayLatFrame(2, 0.5, -0.2, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "sway frame 1");
  ExpectTrue(frame1.safety_codriver_model().risk_ledger.evidences().empty(),
             "first direction change should not alert");

  Frame frame2;
  FillSwayLatFrame(3, 1.0, 0.2, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "sway frame 2");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");
  ExpectTrue(frame2.safety_codriver_model().alarms.ego_sway_warn.active,
             "two lat reversals should set ego_sway_warn");
  ExpectTrue(!frame2.safety_codriver_model().alarms.ego_sway_brake.active,
             "two reversals should not set ego_sway_brake");
  ExpectTrue(frame2.planner_sway_debug().or_warn, "debug or_warn");
  ExpectTrue(frame2.planner_sway_debug().lat.warn, "debug lat warn");
  ExpectTrue(frame2.planner_sway_debug().corner.warn,
             "lat swing should also warn the corner channel");
}

void TestPlannerSwayCornerOnlyDoesNotAlarm() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 3; ++i) {
    Frame frame;
    FillCornerOnlySwayFrame(static_cast<uint64_t>(i + 1), 0.5 * i,
                            (i % 2 == 0) ? 0.25 : -0.25, &frame);
    ExpectTrue(task.Execute(&frame, &output), "corner-only sway frame");
    last = frame;
  }
  ExpectTrue(last.planner_sway_debug().corner.warn, "corner channel should warn");
  ExpectTrue(last.planner_sway_debug().corner.events >= 2,
             "corner-only stimulus should reverse twice");
  ExpectTrue(!last.planner_sway_debug().lat.warn, "lat should stay quiet");
  ExpectTrue(!last.planner_sway_debug().heading.warn, "heading should stay quiet");
  ExpectTrue(std::fabs(last.planner_sway_debug().l_m) < 0.05,
             "rear-axle l should stay inside the lat gate");
  ExpectTrue(std::fabs(last.planner_sway_debug().psi_deg) < 1.0,
             "heading error should stay inside the heading gate");
  ExpectTrue(!last.planner_sway_debug().or_warn,
             "corner alone must not set Type A or_warn");
  ExpectTrue(last.planner_sway_debug().fired.find("corner_osc") ==
                 std::string::npos,
             "corner alone must not be recorded as fired");
  ExpectTrue(last.primary_driver_model().issues.empty(),
             "corner-only oscillation must not issue PLANNER_SWAY");
}

void TestPlannerSwayBrakeRecordsImminentIssue() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 5; ++i) {
    Frame frame;
    FillSwayLatFrame(static_cast<uint64_t>(i + 1), 0.5 * i,
                     (i % 2 == 0) ? 0.2 : -0.2, &frame);
    ExpectTrue(task.Execute(&frame, &output), "sway brake frame");
    last = frame;
  }
  ExpectPlanningMonitorIssue(last, "PLANNER_SWAY", RiskSeverity::IMMINENT);
  ExpectTrue(last.safety_codriver_model().alarms.ego_sway_warn.active,
             "brake level should keep ego_sway_warn");
  ExpectTrue(last.safety_codriver_model().alarms.ego_sway_brake.active,
             "four lat reversals should set ego_sway_brake");
}

void TestPlannerSwayUpgradeDisabledPreservesWarning() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_upgrade_enabled = false;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  for (int i = 0; i < 5; ++i) {
    Frame frame;
    FillSwayLatFrame(static_cast<uint64_t>(i + 1), 0.5 * i,
                     (i % 2 == 0) ? 0.2 : -0.2, &frame);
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

void TestPlannerSwayLatChannelLatches() {
  auto config = MakePlanningMonitorConfig();
  // loc_y=0.5 → corner excess≈0.5. Keep it under the level-2 corner gate so
  // this stays a level-1 lat oscillation.
  config.planning_monitor.sway_corner_brake_dev_m = 1.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.5, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "lat sway 0");
  Frame frame1;
  FillSwayLatFrame(2, 0.5, -0.5, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "lat sway 1");
  Frame frame2;
  FillSwayLatFrame(3, 1.0, 0.5, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "lat sway 2");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");
  ExpectTrue(frame2.planner_sway_debug().lat.warn, "lat channel warn");
}

void TestPlannerSwayCornerMagnitudeLatches() {
  auto config = MakePlanningMonitorConfig();
  // Gate is on excess = corner_dev - half_width; loc_y=0.8 → excess≈0.8.
  config.planning_monitor.sway_corner_warn_dev_m = 0.4;
  config.planning_monitor.sway_corner_dev_hold_frames = 2;
  config.planning_monitor.sway_yaw_warn_abs_dps = 0.0;
  config.planning_monitor.sway_single_swing_enabled = false;
  // Keep osc channels quiet — corner mag alone must not raise PLANNER_SWAY.
  config.planning_monitor.sway_lat.thresh = 100.0;
  config.planning_monitor.sway_heading.thresh = 100.0;
  config.planning_monitor.sway_corner.thresh = 100.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.8, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "corner mag 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "corner mag needs hold frames");

  Frame frame1;
  FillSwayLatFrame(2, 0.1, 0.8, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "corner mag 1");
  ExpectTrue(frame1.primary_driver_model().issues.empty(),
             "corner mag alone must not issue PLANNER_SWAY");
  ExpectTrue(frame1.planner_sway_debug().corner_mag_warn, "corner mag flag");
  ExpectTrue(!frame1.planner_sway_debug().or_warn, "corner mag alone not or_warn");
  ExpectTrue(frame1.planner_sway_debug().corner_excess_m > 0.4,
             "corner excess should exceed half-width gate");
}

void TestPlannerSwayJointMagnitudeLatches() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_corner_warn_dev_m = 0.4;
  config.planning_monitor.sway_corner_brake_dev_m = 1.0;
  config.planning_monitor.sway_corner_dev_hold_frames = 2;
  config.planning_monitor.sway_yaw_warn_abs_dps = 8.0;
  config.planning_monitor.sway_yaw_abs_hold_frames = 2;
  // 10 °/s at 5 m/s → |ω/v|≈0.035; raise curve gate so Type B is not blocked.
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.05;
  config.planning_monitor.sway_single_swing_enabled = false;
  config.planning_monitor.sway_lat.thresh = 100.0;
  config.planning_monitor.sway_heading.thresh = 100.0;
  config.planning_monitor.sway_corner.thresh = 100.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.8, &frame0);
  frame0.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  ExpectTrue(task.Execute(&frame0, &output), "joint mag 0");
  ExpectTrue(!frame0.planner_sway_debug().or_warn, "joint mag needs hold");

  Frame frame1;
  FillSwayLatFrame(2, 0.1, 0.8, &frame1);
  frame1.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  ExpectTrue(task.Execute(&frame1, &output), "joint mag 1");
  ExpectTrue(frame1.planner_sway_debug().corner_mag_warn, "joint corner mag");
  ExpectTrue(frame1.planner_sway_debug().yaw_mag_warn, "joint yaw mag");
  ExpectTrue(frame1.planner_sway_debug().or_warn, "corner+yaw mag should warn");
  ExpectPlanningMonitorIssue(frame1, "PLANNER_SWAY");
}

void TestPlannerSwaySameSignBlocksJointMag() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_corner_warn_dev_m = 0.4;
  config.planning_monitor.sway_corner_dev_hold_frames = 2;
  config.planning_monitor.sway_yaw_warn_abs_dps = 8.0;
  config.planning_monitor.sway_yaw_abs_hold_frames = 2;
  config.planning_monitor.sway_mag_max_same_sign_sec = 0.05;
  config.planning_monitor.sway_single_swing_enabled = false;
  config.planning_monitor.sway_lat.thresh = 100.0;
  config.planning_monitor.sway_heading.thresh = 100.0;
  config.planning_monitor.sway_corner.thresh = 100.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.8, &frame0);
  frame0.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  ExpectTrue(task.Execute(&frame0, &output), "same-sign block 0");

  Frame frame1;
  FillSwayLatFrame(2, 0.1, 0.8, &frame1);
  frame1.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  ExpectTrue(task.Execute(&frame1, &output), "same-sign block 1");
  ExpectTrue(frame1.planner_sway_debug().corner_mag_warn, "mag flags still set");
  ExpectTrue(frame1.planner_sway_debug().yaw_mag_warn, "yaw mag flags still set");
  ExpectTrue(frame1.planner_sway_debug().mag_same_sign_blocked,
             "long same-sign should block Type B");
  ExpectTrue(!frame1.planner_sway_debug().or_warn,
             "blocked joint-mag must not or_warn");
}

void TestPlannerSwaySingleSwingLatches() {
  auto config = MakePlanningMonitorConfig();
  // Disable Type A warn (high warn_count) and Type B (high yaw abs).
  config.planning_monitor.sway_corner.warn_count = 99;
  config.planning_monitor.sway_corner.brake_count = 99;
  config.planning_monitor.sway_corner.filter_alpha = 0.0;
  config.planning_monitor.sway_yaw_warn_abs_dps = 100.0;
  config.planning_monitor.sway_lat.thresh = 100.0;
  config.planning_monitor.sway_heading.thresh = 100.0;
  // Keep brake_dev below the stimulus excess so corner_mag_brake is true;
  // Type C alone must still stay WARNING.
  config.planning_monitor.sway_corner_brake_dev_m = 0.28;
  config.planning_monitor.sway_single_swing_enabled = true;
  config.planning_monitor.sway_single_swing_min_events = 1;
  config.planning_monitor.sway_single_swing_excess_m = 0.35;
  config.planning_monitor.sway_single_swing_yaw_peak_dps = 4.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  // One half-cycle pair (+ then -) with moderate yaw → Type C.
  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.8, &frame0);
  frame0.mutable_ego_model()->state.yaw_rate = 5.0 * kDegToRad;
  ExpectTrue(task.Execute(&frame0, &output), "single swing 0");

  Frame frame1;
  FillSwayLatFrame(2, 0.5, -0.8, &frame1);
  frame1.mutable_ego_model()->state.yaw_rate = 5.0 * kDegToRad;
  ExpectTrue(task.Execute(&frame1, &output), "single swing 1");
  ExpectTrue(frame1.planner_sway_debug().corner.events >= 1,
             "single swing needs one osc event");
  ExpectTrue(frame1.planner_sway_debug().single_swing_warn, "single_swing flag");
  ExpectTrue(frame1.planner_sway_debug().or_warn, "single_swing or_warn");
  ExpectTrue(frame1.planner_sway_debug().corner_mag_brake,
             "excess should trip corner_mag_brake");
  ExpectTrue(!frame1.planner_sway_debug().or_brake,
             "Type C alone must not upgrade to level two");
  ExpectTrue(!frame1.safety_codriver_model().alarms.ego_sway_brake.active,
             "Type C alone must not set ego_sway_brake");
  ExpectPlanningMonitorIssue(frame1, "PLANNER_SWAY", RiskSeverity::WARNING);
}

void TestPlannerSwayHoldsIssueForMinDuration() {
  auto config = MakePlanningMonitorConfig();
  config.risk.min_alarm_hold_sec = 1.0;
  config.planning_monitor.sway_pair_window_sec = 1.0;
  config.planning_monitor.sway_total_window_sec = 1.2;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.2, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "sway hold frame 0");
  Frame frame1;
  FillSwayLatFrame(2, 0.5, -0.2, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "sway hold frame 1");
  Frame frame2;
  FillSwayLatFrame(3, 1.0, 0.2, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "sway hold frame 2");
  ExpectPlanningMonitorIssue(frame2, "PLANNER_SWAY");

  Frame held;
  FillSwayLatFrame(4, 1.9, 0.0, &held);
  ExpectTrue(task.Execute(&held, &output), "sway hold active");
  ExpectPlanningMonitorIssue(held, "PLANNER_SWAY");

  Frame expired;
  FillSwayLatFrame(5, 2.05, 0.0, &expired);
  ExpectTrue(task.Execute(&expired, &output), "sway hold expired");
  ExpectTrue(expired.primary_driver_model().issues.empty(),
             "sway issue should drop after min_alarm_hold_sec");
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
  point.x = 0.0;
  point.y = 0.0;
  point.theta = 0.0;
  point.relative_time = 0.0;
  point.kappa = kappa;
  primary->planning.trajectory = {point};
}

// Near-horizon κ stays small; a sharp bend appears only after ff look-ahead.
void SetPlanningKappaNearAndFar(double near_kappa, double far_kappa,
                                double far_time_sec, Frame* frame) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.trajectory.clear();
  WorldModelTrajectoryPoint near;
  near.x = 0.0;
  near.y = 0.0;
  near.theta = 0.0;
  near.relative_time = 0.0;
  near.kappa = near_kappa;
  primary->planning.trajectory.push_back(near);
  WorldModelTrajectoryPoint mid;
  mid.x = 5.0;
  mid.y = 0.0;
  mid.theta = 0.0;
  mid.relative_time = 0.5;
  mid.kappa = near_kappa;
  primary->planning.trajectory.push_back(mid);
  WorldModelTrajectoryPoint far;
  far.x = 20.0;
  far.y = 0.0;
  far.theta = 0.0;
  far.relative_time = far_time_sec;
  far.kappa = far_kappa;
  primary->planning.trajectory.push_back(far);
}

void TestPlannerSwayTypeAStillAlarmsOnTurnSignal() {
  // Intent gates Type B+C only; lat oscillation (Type A) still latches.
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  // Three samples → two reversals, under brake_count, so this stays level 1.
  for (int i = 0; i < 3; ++i) {
    Frame frame;
    FillSwayLatFrame(static_cast<uint64_t>(i + 1), 0.5 * i,
                     (i % 2 == 0) ? 0.2 : -0.2, &frame);
    SetPlanningTurnSignal(1, &frame);
    ExpectTrue(task.Execute(&frame, &output), "turn-signal Type A frame");
    last = frame;
  }
  ExpectTrue(last.planner_sway_debug().intent_suppress_bc,
             "turn signal should set intent_suppress_bc");
  ExpectPlanningMonitorIssue(last, "PLANNER_SWAY");
  ExpectTrue(last.safety_codriver_model().alarms.ego_sway_warn.active,
             "Type A lat osc should still warn under turn signal");
  ExpectTrue(last.planner_sway_debug().lat.warn, "lat Type A warn under intent");
}

void TestPlannerSwayTypeAStillAlarmsOnLaneChangeStatus() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 3; ++i) {
    Frame frame;
    FillSwayLatFrame(static_cast<uint64_t>(i + 1), 0.5 * i,
                     (i % 2 == 0) ? 0.2 : -0.2, &frame);
    SetLaneChangeStatus(3, &frame);
    ExpectTrue(task.Execute(&frame, &output), "lane-change Type A frame");
    last = frame;
  }
  ExpectTrue(last.planner_sway_debug().intent_suppress_bc,
             "lane_change should set intent_suppress_bc");
  ExpectPlanningMonitorIssue(last, "PLANNER_SWAY");
  ExpectTrue(last.safety_codriver_model().alarms.ego_sway_warn.active,
             "Type A lat osc should still warn under lane_change_status");
}

void TestPlannerSwayIntentSuppressesTypeB() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_corner_warn_dev_m = 0.4;
  config.planning_monitor.sway_corner_dev_hold_frames = 2;
  config.planning_monitor.sway_yaw_warn_abs_dps = 8.0;
  config.planning_monitor.sway_yaw_abs_hold_frames = 2;
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.05;
  config.planning_monitor.sway_single_swing_enabled = false;
  config.planning_monitor.sway_lat.thresh = 100.0;
  config.planning_monitor.sway_heading.thresh = 100.0;
  config.planning_monitor.sway_corner.thresh = 100.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.8, &frame0);
  frame0.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  SetLaneChangeStatus(3, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "intent Type B hold 0");

  Frame frame1;
  FillSwayLatFrame(2, 0.1, 0.8, &frame1);
  frame1.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  SetLaneChangeStatus(3, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "intent Type B hold 1");
  ExpectTrue(frame1.planner_sway_debug().intent_suppress_bc, "intent flag");
  ExpectTrue(frame1.planner_sway_debug().corner_mag_warn,
             "mag flags still computed under intent");
  ExpectTrue(frame1.planner_sway_debug().yaw_mag_warn, "yaw mag under intent");
  ExpectTrue(!frame1.planner_sway_debug().or_warn,
             "Type B must not or_warn under intent");
  ExpectTrue(frame1.primary_driver_model().issues.empty(),
             "intent-gated Type B must not issue");

  // Clear intent: same joint-mag stimulus should warn.
  PlanningMonitorTask task2(MakeInjector(config));
  Frame frame2;
  FillSwayLatFrame(1, 0.0, 0.8, &frame2);
  frame2.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  ExpectTrue(task2.Execute(&frame2, &output), "no-intent Type B 0");
  Frame frame3;
  FillSwayLatFrame(2, 0.1, 0.8, &frame3);
  frame3.mutable_ego_model()->state.yaw_rate = 10.0 * kDegToRad;
  ExpectTrue(task2.Execute(&frame3, &output), "no-intent Type B 1");
  ExpectTrue(!frame3.planner_sway_debug().intent_suppress_bc, "no intent");
  ExpectTrue(frame3.planner_sway_debug().or_warn,
             "Type B should warn without intent");
}

void TestPlannerSwayUsesRawPlanningPathForTracking() {
  // control_adjusted absorbs lateral error; sway must prefer raw planning.
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame frame;
  FillSwayLatFrame(1, 0.0, 0.5, &frame);
  auto* primary = frame.mutable_primary_driver_model();
  primary->has_control_adjusted_planning_trajectory = true;
  primary->control_adjusted_planning_trajectory.clear();
  for (const auto& point : primary->planning.trajectory) {
    WorldModelTrajectoryPoint adjusted = point;
    adjusted.y += 0.5;
    primary->control_adjusted_planning_trajectory.push_back(adjusted);
  }
  ExpectTrue(task.Execute(&frame, &output), "raw path tracking frame");
  ExpectTrue(frame.planner_sway_debug().tracking_valid, "tracking valid");
  ExpectTrue(std::fabs(frame.planner_sway_debug().l_m - 0.5) < 0.05,
             "l_m should reflect raw planning lateral error (~0.5 m)");
  ExpectTrue(std::fabs(frame.planner_sway_debug().lat.raw - 0.5) < 0.05,
             "lat channel raw should track raw-path l_m");
}

void TestPlannerSwayStillAlarmsInTrajectoryFollow() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 3; ++i) {
    Frame frame;
    FillSwayLatFrame(static_cast<uint64_t>(i + 1), 0.5 * i,
                     (i % 2 == 0) ? 0.2 : -0.2, &frame);
    FillTrajectoryFollowMode(&frame);
    ExpectTrue(task.Execute(&frame, &output), "follow-mode sway frame");
    last = frame;
  }
  ExpectPlanningMonitorIssue(last, "PLANNER_SWAY");
}

void TestPlannerSwayMinHalfCycleIgnoresPremature() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.sway_min_half_cycle_sec = 1.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  Frame last;
  for (int i = 0; i < 8; ++i) {
    Frame frame;
    FillSwayLatFrame(static_cast<uint64_t>(i + 1), 0.3 * i,
                     (i % 2 == 0) ? 0.2 : -0.2, &frame);
    ExpectTrue(task.Execute(&frame, &output), "premature half-cycle frame");
    last = frame;
  }
  ExpectTrue(last.safety_codriver_model().risk_ledger.evidences().empty(),
             "half-cycles shorter than min should not latch");
}

void TestPlannerSwayResetsBelowMinSpeed() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  GuardianOutput output;
  Frame frame0;
  FillSwayLatFrame(1, 0.0, 0.2, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "sway speed ok 0");
  Frame frame1;
  FillSwayLatFrame(2, 0.5, -0.2, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "sway speed ok 1");

  Frame slow;
  FillSwayLatFrame(3, 1.0, 0.2, &slow);
  slow.mutable_ego_model()->state.speed_mps = 1.0;
  slow.mutable_ego_model()->chassis.speed_mps = 1.0;
  ExpectTrue(task.Execute(&slow, &output), "sway below min speed");
  ExpectTrue(slow.safety_codriver_model().risk_ledger.evidences().empty(),
             "below sway min speed should reset and not alert");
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
  // Chassis field is rad/s (proto); callers pass handwheel deg/s.
  ego_model->chassis.steer_angle_speed_radps = steer_rate_dps * kDegToRad;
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

void TestPlannerHardSteeringUsesSanitizedYawRate() {
  // |ω|/v is large enough that an opposite-sign feedforward exceeds the
  // low-speed residual cap even at steer ratio 18. The sanitizer result has
  // the same sign as the handwheel, so the residual is the difference.
  auto config = MakeHardSteeringConfig();
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.0;
  constexpr double kSpeedMps = 2.5;
  constexpr double kRawYawRadps = -0.0475;
  constexpr double kSanitizedYawRadps = 0.0475;
  PlanningMonitorTask raw_task(MakeInjector(config));
  GuardianOutput output;
  auto raw0 = MakeFrame(1, 0.0);
  FillHardSteering(kSpeedMps, kRawYawRadps, 50.4, 0.0, &raw0);
  ExpectTrue(raw_task.Execute(&raw0, &output), "raw yaw hard steering frame 0");
  auto raw1 = MakeFrame(2, 0.1);
  FillHardSteering(kSpeedMps, kRawYawRadps, 50.4, 0.0, &raw1);
  ExpectTrue(raw_task.Execute(&raw1, &output), "raw yaw hard steering frame 1");
  ExpectTrue(HardSteeringActive(raw1),
             "raw opposite yaw rate should still trip the residual");

  PlanningMonitorTask task(MakeInjector(config));
  const auto fill = [=](Frame* frame) {
    FillHardSteering(kSpeedMps, kRawYawRadps, 50.4, 0.0, frame);
    auto* ego = frame->mutable_ego_model();
    ego->yaw_rate_sanitize_valid = true;
    ego->yaw_rate_sanitize_clamped = true;
    ego->yaw_rate_sanitize_result_radps = kSanitizedYawRadps;
  };
  auto frame0 = MakeFrame(3, 1.0);
  fill(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "sanitized yaw frame 0");
  auto frame1 = MakeFrame(4, 1.1);
  fill(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "sanitized yaw frame 1");
  ExpectTrue(!HardSteeringActive(frame1),
             "sanitized yaw rate should keep feedforward on the steer side");
}

void TestPlannerHardSteeringGatesAreIndependent() {
  // 20 m/s = 72 km/h, yaw 0 → κ=0 feedforward 0.
  // Residual cap 40*1.15=46 deg, rate cap 60*1.15=69 deg/s.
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
             "residual above the speed cap should alarm without a large rate");
}

void TestPlannerHardSteeringCurveTrackingDoesNotAlarm() {
  // κ=0.04 → rate scale 1.25, residual scale 1.2.
  // Rate cap 60*1.15*1.25=86.25 deg/s. Residual cap 40*1.15*1.2=55.2 deg.
  // Disable the shared sway curve suppress gate so this case only exercises
  // feedforward + κ limit scales.
  auto config = MakeHardSteeringConfig();
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.0;
  PlanningMonitorTask task(MakeInjector(config));
  Frame last;
  const double kappa = 0.04;
  const double wheelbase_m = TestTractorWheelBaseM();
  const double steering_ratio = TestTractorSteeringRatio();
  const double feedforward_deg =
      std::atan(wheelbase_m * kappa) * steering_ratio *
      (180.0 / 3.14159265358979323846);

  RunHardSteeringPair(&task, 20.0, feedforward_deg, 70.0, kappa, true, &last);
  ExpectTrue(!HardSteeringActive(last),
             "curve tracking inside the kappa-scaled rate cap should not alarm");

  task.Reset();
  RunHardSteeringPair(&task, 20.0, feedforward_deg, 200.0, kappa, true, &last);
  ExpectTrue(HardSteeringActive(last),
             "curve rate above the kappa-scaled cap should alarm");

  task.Reset();
  RunHardSteeringPair(&task, 20.0, feedforward_deg + 150.0, 10.0, kappa, true,
                      &last);
  ExpectTrue(HardSteeringActive(last),
             "curve residual above the kappa-scaled residual cap should alarm");
}

void TestPlannerHardSteeringCurveSuppressBlocksAlarm() {
  // Peak |κ| above sway_type_b_curve_kappa_on suppresses hard steering (same
  // gate as sway Type B/C), even when rate/residual would otherwise trip.
  auto config = MakeHardSteeringConfig();
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.03;
  config.planning_monitor.sway_curve_suppress_hold_sec = 2.0;
  PlanningMonitorTask task(MakeInjector(config));
  Frame last;
  const double kappa = 0.04;
  RunHardSteeringPair(&task, 20.0, 80.0, 200.0, kappa, true, &last);
  ExpectTrue(!HardSteeringActive(last),
             "peak path kappa above curve gate should suppress hard steering");
}

// Ramp lateral offset path with finite s for lane_deviation_side path cue.
// Start at y=0 so path-start-relative residual is nonzero (constant y is 0).
void FillLateralOffsetPlanningPath(Frame* frame, double lateral_m) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.lane_change_status = 0;
  primary->planning.turn_signal = 0;
  primary->planning.trajectory.clear();
  constexpr double kSMaxM = 40.0;
  for (int i = 0; i <= 40; i += 2) {
    WorldModelTrajectoryPoint point;
    const double s = static_cast<double>(i);
    point.s = s;
    point.x = s;
    point.y = lateral_m * (s / kSMaxM);
    point.theta = 0.0;
    point.kappa = 0.0;
    primary->planning.trajectory.push_back(point);
  }
}

void TestPlannerHardSteeringIntentSuppressBlocksAlarm() {
  auto config = MakeHardSteeringConfig();
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  Frame last;

  auto frame0 = MakeFrame(1, 0.0);
  FillHardSteering(20.0, 0.0, 10.0, 120.0, &frame0);
  SetLaneChangeStatus(3, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "intent hard steering frame 0");
  ExpectTrue(!HardSteeringActive(frame0),
             "first intent-suppressed hard steering frame should not alarm");

  auto frame1 = MakeFrame(2, 0.1);
  FillHardSteering(20.0, 0.0, 10.0, 120.0, &frame1);
  SetLaneChangeStatus(3, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "intent hard steering frame 1");
  ExpectTrue(!HardSteeringActive(frame1),
             "lane_change_status ACTIVE should suppress hard steering");

  task.Reset();
  auto frame2 = MakeFrame(1, 0.0);
  FillHardSteering(20.0, 0.0, 10.0, 120.0, &frame2);
  SetPlanningTurnSignal(1, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "turn-signal hard steering frame 0");
  auto frame3 = MakeFrame(2, 0.1);
  FillHardSteering(20.0, 0.0, 10.0, 120.0, &frame3);
  SetPlanningTurnSignal(1, &frame3);
  ExpectTrue(task.Execute(&frame3, &output), "turn-signal hard steering frame 1");
  last = frame3;
  ExpectTrue(!HardSteeringActive(last),
             "planning turn_signal should suppress hard steering");

  task.Reset();
  auto frame4 = MakeFrame(1, 0.0);
  FillHardSteering(20.0, 0.0, 10.0, 120.0, &frame4);
  FillLateralOffsetPlanningPath(&frame4, 2.5);
  ExpectTrue(task.Execute(&frame4, &output), "path-lateral hard steering frame 0");
  auto frame5 = MakeFrame(2, 0.1);
  FillHardSteering(20.0, 0.0, 10.0, 120.0, &frame5);
  FillLateralOffsetPlanningPath(&frame5, 2.5);
  ExpectTrue(task.Execute(&frame5, &output), "path-lateral hard steering frame 1");
  ExpectTrue(!HardSteeringActive(frame5),
             "path lateral residual should suppress hard steering");
}

void TestPlannerHardSteeringResidualUsesResidualTable() {
  // 6.5 m/s ≈ 23.4 km/h, κ=0.02 → residual scale 1.1.
  // Residual base ~107 deg, scaled cap ~118 deg. No feedforward: angle gate off.
  PlanningMonitorTask task(MakeInjector(MakeHardSteeringConfig()));
  Frame last;
  const double speed_mps = 6.5;
  const double kappa = 0.02;
  const double feedforward_deg =
      std::atan(TestTractorWheelBaseM() * kappa) * TestTractorSteeringRatio() *
      (180.0 / 3.14159265358979323846);

  RunHardSteeringPair(&task, speed_mps, feedforward_deg + 20.0, 10.0, kappa,
                      true, &last);
  ExpectTrue(!HardSteeringActive(last),
             "20 deg curve residual should stay inside the residual table");

  task.Reset();
  RunHardSteeringPair(&task, speed_mps, feedforward_deg + 280.0, 10.0, kappa,
                      true, &last);
  ExpectTrue(HardSteeringActive(last),
             "280 deg curve residual should exceed the scaled residual table");

  task.Reset();
  // No planning kappa and a non-finite yaw rate: feedforward is unavailable,
  // so the angle gate stays closed. A large steer at a low rate does not alarm.
  {
    GuardianOutput output;
    auto frame0 = MakeFrame(1, 0.0);
    FillHardSteering(speed_mps, 0.0, 400.0, 10.0, &frame0);
    frame0.mutable_ego_model()->state.yaw_rate =
        std::numeric_limits<double>::quiet_NaN();
    ExpectTrue(task.Execute(&frame0, &output), "absolute steer frame 0");
    auto frame1 = MakeFrame(2, 0.1);
    FillHardSteering(speed_mps, 0.0, 400.0, 10.0, &frame1);
    frame1.mutable_ego_model()->state.yaw_rate =
        std::numeric_limits<double>::quiet_NaN();
    ExpectTrue(task.Execute(&frame1, &output), "absolute steer frame 1");
    ExpectTrue(!HardSteeringActive(frame1),
               "large steer without feedforward should not alarm on angle");
  }
}

void TestPlannerHardSteeringFfUsesNearLookAhead() {
  // Residual ff uses hard_steering_ff_kappa_look_ahead_sec (1 s); curve
  // suppress / κ scales still use sway 2 s peak. A distant sharp bend must
  // not inflate residual against the current handwheel.
  auto config = MakeHardSteeringConfig();
  config.planning_monitor.sway_curve_kappa_look_ahead_sec = 2.0;
  config.planning_monitor.hard_steering_ff_kappa_look_ahead_sec = 1.0;
  // Keep suppress off so this case only exercises near vs peak ff.
  config.planning_monitor.sway_type_b_curve_kappa_on = 0.0;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  const double speed_mps = 5.0;  // ~18 km/h, similar to bag frame 473
  const double near_kappa = 0.002;
  // Far κ above residual table / near-ff gap; suppress gate is off in this test.
  const double far_kappa = 0.04;
  const double near_ff_deg =
      std::atan(TestTractorWheelBaseM() * near_kappa) *
      TestTractorSteeringRatio() * (180.0 / 3.14159265358979323846);
  const double far_ff_deg =
      std::atan(TestTractorWheelBaseM() * far_kappa) *
      TestTractorSteeringRatio() * (180.0 / 3.14159265358979323846);
  // Steer tracks near ff; residual vs far ff would exceed the table.
  const double steer_deg = near_ff_deg + 30.0;
  ExpectTrue(std::fabs(steer_deg - far_ff_deg) > 150.0,
             "fixture: residual vs peak-κ ff should be large");

  auto frame0 = MakeFrame(1, 0.0);
  FillHardSteering(speed_mps, 0.0, steer_deg, 10.0, &frame0);
  SetPlanningKappaNearAndFar(near_kappa, far_kappa, 1.8, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "near-ff hard steering frame 0");
  ExpectTrue(!HardSteeringActive(frame0),
             "first near-ff hard steering frame should not set alarm");

  auto frame1 = MakeFrame(2, 0.1);
  FillHardSteering(speed_mps, 0.0, steer_deg, 10.0, &frame1);
  SetPlanningKappaNearAndFar(near_kappa, far_kappa, 1.8, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "near-ff hard steering frame 1");
  ExpectTrue(!HardSteeringActive(frame1),
             "distant peak κ must not trip residual against near-horizon ff");

  task.Reset();
  // Same path, but steer far from near ff → residual gate still fires.
  const double bad_steer_deg = near_ff_deg + 280.0;
  auto frame2 = MakeFrame(1, 0.0);
  FillHardSteering(speed_mps, 0.0, bad_steer_deg, 10.0, &frame2);
  SetPlanningKappaNearAndFar(near_kappa, far_kappa, 1.8, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "near-ff miss frame 0");
  auto frame3 = MakeFrame(2, 0.1);
  FillHardSteering(speed_mps, 0.0, bad_steer_deg, 10.0, &frame3);
  SetPlanningKappaNearAndFar(near_kappa, far_kappa, 1.8, &frame3);
  ExpectTrue(task.Execute(&frame3, &output), "near-ff miss frame 1");
  ExpectTrue(HardSteeringActive(frame3),
             "large residual vs near-horizon ff should still alarm");
}

void ExpectSwaySuppressesHardSteering(const Frame& frame) {
  ExpectTrue(!HardSteeringActive(frame),
             "sway alarm should suppress ego_hard_steering_warn");
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    ExpectTrue(evidence.type != RiskType::EGO_HARD_STEERING,
               "sway alarm should suppress the hard-steering ledger");
  }
  for (const auto& issue : frame.primary_driver_model().issues) {
    ExpectTrue(issue.code != "VEHICLE_HARD_STEERING",
               "sway alarm should suppress the hard-steering issue");
  }
}

void RunSwayHardSteeringFrames(PlanningMonitorTask* task, double lat_abs_m,
                               int frames, bool stop_at_level1, bool* saw_warn,
                               bool* saw_brake, bool* saw_hard_before_sway) {
  GuardianOutput output;
  InputSnapshot hnp;
  hnp.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);
  for (int i = 0; i < frames; ++i) {
    Frame frame;
    frame.Init(static_cast<uint64_t>(i + 1), 0.5 * i, hnp);
    const double lat_m = (i % 2 == 0) ? lat_abs_m : -lat_abs_m;
    FillStraightPlanningPath(&frame);
    FillHardSteering(5.0, 0.0, 0.0, 400.0, &frame);
    FillEgoPose(0.0, lat_m, 0.0, 0.0, &frame);
    ExpectTrue(task->Execute(&frame, &output), "sway suppresses hard steering");
    const auto& alarms = frame.safety_codriver_model().alarms;
    if (alarms.ego_sway_warn.active || alarms.ego_sway_brake.active) {
      ExpectSwaySuppressesHardSteering(frame);
      if (alarms.ego_sway_warn.active) {
        *saw_warn = true;
      }
      if (alarms.ego_sway_brake.active) {
        *saw_brake = true;
      }
      if (stop_at_level1 && *saw_warn && !*saw_brake) {
        return;
      }
    } else if (HardSteeringActive(frame)) {
      *saw_hard_before_sway = true;
    }
  }
}

void TestSafetySteeringSuppressesHardSteering() {
  auto injector = MakeInjector(MakeHardSteeringConfig());
  PlanningMonitorTask task(injector);
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillHardSteering(20.0, 0.0, 80.0, 400.0, &frame0);
  ExpectTrue(task.Execute(&frame0, &output), "safety steering frame 0");
  ExpectTrue(!HardSteeringActive(frame0),
             "first hard steering frame should not set alarm");

  // Command at t=0.1 holds suppression until t=2.1.
  injector->internal()->safety_steering_suppress_until_sec = 2.1;
  auto frame1 = MakeFrame(2, 0.1);
  FillHardSteering(20.0, 0.0, 80.0, 400.0, &frame1);
  ExpectTrue(task.Execute(&frame1, &output), "safety steering frame 1");
  ExpectTrue(!HardSteeringActive(frame1),
             "safety steering should suppress ego_hard_steering_warn");
  ExpectTrue(frame1.primary_driver_model().issues.empty(),
             "safety steering should not record VEHICLE_HARD_STEERING");

  auto frame_hold = MakeFrame(3, 2.0);
  FillHardSteering(20.0, 0.0, 80.0, 400.0, &frame_hold);
  ExpectTrue(task.Execute(&frame_hold, &output), "safety steering hold frame");
  ExpectTrue(!HardSteeringActive(frame_hold),
             "suppression should still hold inside 2s");

  auto frame2 = MakeFrame(4, 2.1);
  FillHardSteering(20.0, 0.0, 80.0, 400.0, &frame2);
  ExpectTrue(task.Execute(&frame2, &output), "safety steering frame 2");
  ExpectTrue(!HardSteeringActive(frame2),
             "suppression expiry should reset the hard-steering timer");

  auto frame3 = MakeFrame(5, 2.2);
  FillHardSteering(20.0, 0.0, 80.0, 400.0, &frame3);
  ExpectTrue(task.Execute(&frame3, &output), "safety steering frame 3");
  ExpectTrue(HardSteeringActive(frame3),
             "hard steering should return after the 2s suppression");
  ExpectPlanningMonitorIssue(frame3, "VEHICLE_HARD_STEERING");
}

void TestSwayAlarmSuppressesHardSteering() {
  // Steer rate 400 deg/s stays above the 18 km/h cap (200*1.15=230).
  // ±0.2 m crosses the lat threshold and stays under the level-2 corner gate.
  auto level1_config = MakeHardSteeringConfig();
  level1_config.planning_monitor.planner_sway_enabled = true;
  PlanningMonitorTask level1(MakeInjector(level1_config));
  bool saw_warn = false;
  bool saw_brake = false;
  bool saw_hard_before_sway = false;
  RunSwayHardSteeringFrames(&level1, 0.2, 7, true, &saw_warn, &saw_brake,
                            &saw_hard_before_sway);
  ExpectTrue(saw_hard_before_sway,
             "hard steering should alarm before the sway alarm");
  ExpectTrue(saw_warn, "level-1 sway should alarm");
  ExpectTrue(!saw_brake, "two lat reversals should stay at level-1");

  auto level2_config = MakeHardSteeringConfig();
  level2_config.planning_monitor.planner_sway_enabled = true;
  PlanningMonitorTask level2(MakeInjector(level2_config));
  bool saw_warn2 = false;
  bool saw_brake2 = false;
  bool ignored = false;
  RunSwayHardSteeringFrames(&level2, 0.2, 5, false, &saw_warn2, &saw_brake2,
                            &ignored);
  ExpectTrue(saw_brake2, "level-2 sway should alarm");
  ExpectTrue(saw_warn2, "level-2 sway should keep the level-1 warn");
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

void FillCurvedLaneCenterline(double radius_m, int lane_id,
                              Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->ego_lane_centerline_trajectory.clear();
  constexpr int kPoints = 20;
  constexpr double kStepM = 2.0;
  for (int i = 0; i <= kPoints; ++i) {
    const double s = i * kStepM;
    WorldModelTrajectoryPoint point;
    // Right turn with constant radius; s is the arc length.
    point.x = radius_m * std::sin(s / radius_m);
    point.y = -radius_m * (1.0 - std::cos(s / radius_m));
    point.theta = -s / radius_m;
    point.s = s;
    point.relative_time = s / 5.0;
    ego->ego_lane_centerline_trajectory.push_back(point);
  }
  ego->ego_lane_centerline_trajectory_valid = true;
  ego->has_ego_lane_id = true;
  ego->ego_lane_id = lane_id;
}

void FillStraightLaneCenterline(int lane_id, Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->ego_lane_centerline_trajectory.clear();
  constexpr int kPoints = 20;
  constexpr double kStepM = 2.0;
  for (int i = 0; i <= kPoints; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = i * kStepM;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = i * kStepM;
    point.relative_time = i * kStepM / 5.0;
    ego->ego_lane_centerline_trajectory.push_back(point);
  }
  ego->ego_lane_centerline_trajectory_valid = true;
  ego->has_ego_lane_id = true;
  ego->ego_lane_id = lane_id;
}

void FillFullLaneCenterline(double radius_m, int lane_id, Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->has_ego_lane_id = true;
  ego->ego_lane_id = lane_id;
  auto* world = frame->mutable_world_model();
  world->has_lane_lines = true;
  WorldModelLaneLine line;
  line.id = "lane_center_" + std::to_string(lane_id);
  line.type = "LANE_CENTER";
  line.source = "unit_test";
  constexpr int kPoints = 30;
  constexpr double kStepM = 2.0;
  for (int i = 0; i <= kPoints; ++i) {
    const double s = i * kStepM;
    WorldModelLanePoint point;
    point.x = radius_m * std::sin(s / radius_m);
    point.y = -radius_m * (1.0 - std::cos(s / radius_m));
    line.points.push_back(point);
  }
  world->lane_lines.push_back(line);
}

void FillReferenceLine(double radius_m, int lane_id, Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->has_ego_lane_id = true;
  ego->ego_lane_id = lane_id;
  auto* world = frame->mutable_world_model();
  world->has_lane_lines = true;
  WorldModelLaneLine line;
  line.id = "reference_line_" + std::to_string(lane_id);
  line.type = "REFERENCE_LINE_LANE";
  line.source = "unit_test";
  constexpr int kPoints = 30;
  constexpr double kStepM = 2.0;
  for (int i = 0; i <= kPoints; ++i) {
    const double s = i * kStepM;
    WorldModelLanePoint point;
    point.x = radius_m * std::sin(s / radius_m);
    point.y = -radius_m * (1.0 - std::cos(s / radius_m));
    line.points.push_back(point);
  }
  world->lane_lines.push_back(line);
}

// lane_mode: 0 = no centerline, 1 = curved (right turn), 2 = straight,
// 3 = full world-model lane centerline (longer than the 4 s projection),
// 4 = planning lane reference line (lane center missing).
RiskSeverity PredictedRoadDepartureSeverity(bool gate_enabled, int lane_mode,
                                            double predicted_y) {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.road_departure_consecutive_frames = 1;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  config.elka.prediction_critical_ttc_sec = 0.8;
  config.elka.prediction_imminent_ttc_sec = 1.5;
  auto& gate = config.planning_monitor.road_departure_curve_gate;
  gate.enabled = gate_enabled;
  gate.enter_radius_m = 200.0;
  gate.exit_radius_m = 250.0;
  gate.lookahead_sec = 4.0;
  gate.min_lookahead_m = 20.0;
  gate.max_lookahead_m = 40.0;
  gate.sub_window_m = 10.0;
  gate.enter_hold_sec = 0.0;
  gate.exit_hold_sec = 0.0;
  gate.lane_id_settle_sec = 0.0;
  gate.max_predicted_exceed_m = 0.30;
  PlanningMonitorTask task(MakeInjector(config));
  Frame frame = MakeFrame(1, 1.0);
  // Right boundary outside the current-body band (1.3 + 0.15); the curved lane
  // is a right turn, so the right side is the inside of the turn. Only the
  // prediction channel hits.
  AddRoadBoundary(-1.6, &frame);
  if (lane_mode == 1) {
    FillCurvedLaneCenterline(40.0, 66, &frame);
  } else if (lane_mode == 2) {
    FillStraightLaneCenterline(66, &frame);
  } else if (lane_mode == 3) {
    FillFullLaneCenterline(40.0, 66, &frame);
  } else if (lane_mode == 4) {
    FillReferenceLine(40.0, 66, &frame);
  }
  auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
  yaw.trajectory_valid = true;
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 0.5;
  sample.x = 1.0;
  sample.y = predicted_y;
  yaw.trajectory_samples.push_back(sample);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "curve gate execute");
  RiskSeverity severity = RiskSeverity::NONE;
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type == RiskType::EGO_ROAD_DEPARTURE) {
      severity = evidence.severity;
    }
  }
  return severity;
}

void TestRoadDepartureCurveGateSuppressesPredictedElka() {
  // Small corner-cut exceed inside a curve: cap at WARNING so ELKA cannot arm.
  ExpectTrue(PredictedRoadDepartureSeverity(true, 1, -0.5) ==
                 RiskSeverity::WARNING,
             "curve gate caps a small predicted corner cut at WARNING");
  // Same geometry with the gate off: unchanged CRITICAL escalation.
  ExpectTrue(PredictedRoadDepartureSeverity(false, 1, -0.5) ==
                 RiskSeverity::CRITICAL,
             "curve gate off keeps the predicted CRITICAL escalation");
  // Valid straight centerline (lead lane change on a straight road): the gate
  // must not suppress, because R is effectively infinite.
  ExpectTrue(PredictedRoadDepartureSeverity(true, 2, -0.5) ==
                 RiskSeverity::CRITICAL,
             "straight lane is not treated as a curve");
  // Full world-model lane centerline is preferred over the 4 s projection, so
  // the gate sees the curve entry earlier.
  ExpectTrue(PredictedRoadDepartureSeverity(true, 3, -0.5) ==
                 RiskSeverity::WARNING,
             "full lane centerline arms the curve gate");
  // No lane centerline: fall back to the planning lane reference line.
  ExpectTrue(PredictedRoadDepartureSeverity(true, 4, -0.5) ==
                 RiskSeverity::WARNING,
             "lane reference line arms the curve gate without a lane center");
  // Missing centerline: do not default to "curve" and suppress on bad data.
  ExpectTrue(PredictedRoadDepartureSeverity(true, 0, -0.5) ==
                 RiskSeverity::CRITICAL,
             "missing centerline does not suppress ELKA");
  // A large predicted exceed is a real departure: keep CRITICAL even in a curve.
  ExpectTrue(PredictedRoadDepartureSeverity(true, 1, -1.5) ==
                 RiskSeverity::CRITICAL,
             "large predicted exceed still escalates in a curve");
}

// The gate's arming progress must survive a single dead-band radius sample
// (exit_radius_m > R > enter_radius_m). Resetting enter_since_sec on every
// dead-band frame kept the gate stuck in "arming" while a real curve was
// starting, and the predicted channel armed ELKA on the very same frames.
void TestRoadDepartureCurveGateKeepsArmingAcrossDeadBand() {
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.road_departure_consecutive_frames = 1;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  auto& gate = config.planning_monitor.road_departure_curve_gate;
  gate.enabled = true;
  gate.enter_radius_m = 200.0;
  gate.exit_radius_m = 250.0;
  // Fix the radius window at 40 m so the test does not depend on ego speed.
  gate.lookahead_sec = 10.0;
  gate.min_lookahead_m = 40.0;
  gate.max_lookahead_m = 40.0;
  gate.sub_window_m = 10.0;
  gate.enter_hold_sec = 0.3;
  gate.exit_hold_sec = 0.5;
  gate.lane_id_settle_sec = 0.0;
  PlanningMonitorTask task(MakeInjector(config));

  // R sequence: curve (150) -> dead band (220) -> curve (150) -> curve (150).
  const double radii[4] = {150.0, 220.0, 150.0, 150.0};
  const double times[4] = {1.0, 1.1, 1.2, 1.3};
  GuardianOutput output;
  for (int i = 0; i < 4; ++i) {
    Frame frame = MakeFrame(static_cast<uint64_t>(i + 1), times[i]);
    FillFullLaneCenterline(radii[i], 66, &frame);
    ExpectTrue(task.Execute(&frame, &output), "curve gate dead band execute");
    if (i < 3) {
      ExpectTrue(!frame.road_departure_debug().gate_active,
                 "curve gate is still arming before enter_hold_sec");
    } else {
      // 0.3 s after the first curved frame, even with the dead band in between.
      ExpectTrue(frame.road_departure_debug().gate_active,
                 "dead band must not reset the curve gate arming progress");
    }
  }
}

// EM keeps publishing lane_center_* geometry when the primary-driver
// lane-centerline selection fails, but EgoModel::has_ego_lane_id stays false.
// Dropping to the road boundary in that case made the radius estimate flicker
// and never arm, so the gate has to resolve the nearest world-model lane center.
void TestRoadDepartureCurveGateResolvesLaneCenterWithoutEgoLaneId() {
  const auto severity_without_ego_lane_id = [](bool gate_enabled) {
    auto config = MakePlanningMonitorConfig();
    config.planning_monitor.road_departure_consecutive_frames = 1;
    config.planning_monitor.road_departure_upgrade_enabled = true;
    config.elka.prediction_critical_ttc_sec = 0.8;
    config.elka.prediction_imminent_ttc_sec = 1.5;
    auto& gate = config.planning_monitor.road_departure_curve_gate;
    gate.enabled = gate_enabled;
    gate.enter_radius_m = 200.0;
    gate.exit_radius_m = 250.0;
    gate.lookahead_sec = 4.0;
    gate.min_lookahead_m = 20.0;
    gate.max_lookahead_m = 40.0;
    gate.sub_window_m = 10.0;
    gate.enter_hold_sec = 0.0;
    gate.exit_hold_sec = 0.0;
    gate.lane_id_settle_sec = 0.0;
    gate.max_predicted_exceed_m = 0.30;
    PlanningMonitorTask task(MakeInjector(config));
    Frame frame = MakeFrame(1, 1.0);
    AddRoadBoundary(-1.6, &frame);
    FillFullLaneCenterline(40.0, 66, &frame);
    // The lane-centerline selection did not run this frame.
    auto* ego = frame.mutable_ego_model();
    ego->has_ego_lane_id = false;
    ego->ego_lane_id = 0;
    auto& yaw = ego->yaw_rate_predicted_trajectory;
    yaw.trajectory_valid = true;
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.5;
    sample.x = 1.0;
    sample.y = -0.5;
    yaw.trajectory_samples.push_back(sample);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output),
               "lane center fallback execute");
    RiskSeverity severity = RiskSeverity::NONE;
    for (const auto& evidence :
         frame.safety_codriver_model().risk_ledger.evidences()) {
      if (evidence.type == RiskType::EGO_ROAD_DEPARTURE) {
        severity = evidence.severity;
      }
    }
    return severity;
  };
  ExpectTrue(severity_without_ego_lane_id(true) == RiskSeverity::WARNING,
             "world-model lane center arms the gate without an ego lane id");
  ExpectTrue(severity_without_ego_lane_id(false) == RiskSeverity::CRITICAL,
             "gate off keeps the predicted escalation");
}

// The yaw-rate predicted corners already carry ego_geometry.collision_buffer_m
// (0.2 m). Comparing them against road_departure_upgrade_margin_m made the
// effective margin config + buffer (0.35 m), so a body still inside the line
// reported an exceed and could escalate to IMMINENT, arming ELKA.
void TestRoadDeparturePredictedDeductsBodyBuffer() {
  // corner_y is the inflated polygon corner; the true body edge is corner_y
  // moved back by ego_geometry.collision_buffer_m (0.2 m).
  const auto severity_with = [](bool deduct, double corner_y) {
    auto config = MakePlanningMonitorConfig();
    config.planning_monitor.road_departure_consecutive_frames = 1;
    config.planning_monitor.road_departure_upgrade_enabled = true;
    config.planning_monitor.road_departure_predicted_deduct_body_buffer =
        deduct;
    config.elka.prediction_critical_ttc_sec = 0.8;
    config.elka.prediction_imminent_ttc_sec = 1.5;
    PlanningMonitorTask task(MakeInjector(config));
    Frame frame = MakeFrame(1, 1.0);
    // Outside the current-body alarm band, so only the prediction channel can
    // raise the alarm.
    AddRoadBoundary(-1.6, &frame);
    auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
    yaw.trajectory_valid = true;
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.5;
    sample.tractor_polygon = {{1.0, corner_y}};
    yaw.trajectory_samples.push_back(sample);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output),
               "predicted body buffer execute");
    RiskSeverity severity = RiskSeverity::NONE;
    for (const auto& evidence :
         frame.safety_codriver_model().risk_ledger.evidences()) {
      if (evidence.type == RiskType::EGO_ROAD_DEPARTURE) {
        severity = evidence.severity;
      }
    }
    return severity;
  };
  // Legacy comparison: the inflated corner reaches the boundary + margin, so
  // the frame reports even though the true body is 0.3 m inside the line.
  ExpectTrue(severity_with(false, -1.5) == RiskSeverity::CRITICAL,
             "legacy inflated corners report the boundary");
  // Deducted comparison: true body edge at -1.3 m, still inside the line.
  ExpectTrue(severity_with(true, -1.5) == RiskSeverity::NONE,
             "body buffer deduction keeps a body inside the line silent");
  // A real departure (true body edge on the boundary) still escalates.
  ExpectTrue(severity_with(true, -1.8) == RiskSeverity::CRITICAL,
             "body buffer deduction still reports a true departure");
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

void TestRoadDeparturePlanSampleWindowRejectsDistantCurb() {
  // The left boundary near the ego is virtual (crossable); the first hard
  // curb point sits ~5 m ahead of the predicted front corner. With the shared
  // 5 m x fallback the plan channel borrows that curb's y and reports risk
  // even though the plan turns right and is well inside the line once it
  // reaches the curb, so the dual-trajectory gate cannot defer the false
  // ELKA escalation. The plan channel's own tighter window must reject the
  // distant curb while a genuine straight-line departure still reports.
  auto config = MakePlanningMonitorConfig();
  auto& monitor = config.planning_monitor;
  monitor.road_departure_consecutive_frames = 1;
  monitor.road_departure_upgrade_enabled = true;
  monitor.road_departure_predicted_deduct_body_buffer = true;
  monitor.road_departure_prediction_report_ttc_sec = 2.5;
  monitor.road_departure_max_abs_sample_x_m = 5.0;
  monitor.road_departure_plan_imminent_ttc_sec = 1.7;
  monitor.road_departure_plan_clear_ttc_sec = 1.0;

  Frame frame = MakeFrame(1, 1.0);
  auto* world = frame.mutable_world_model();
  world->has_lane_lines = true;
  WorldModelLaneLine line;
  line.id = "left_road_boundary";
  line.type = "LEFT_ROAD_BOUNDARY";
  line.source = "unit_test";
  const auto add_point = [&](double x, int boundary_type) {
    WorldModelLanePoint point;
    point.x = x;
    point.y = 0.65;
    point.has_boundary_type = true;
    point.boundary_type = boundary_type;
    line.points.push_back(point);
  };
  add_point(-5.0, 4);  // virtual
  add_point(12.0, 4);  // virtual
  add_point(17.0, 1);  // curb: first hard point
  add_point(25.0, 1);  // curb
  world->lane_lines.push_back(line);

  // Yaw-rate channel: inflated front corner inside the shared 5 m fallback.
  auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
  yaw.trajectory_valid = true;
  EgoPredictedTrajectorySample yaw_sample;
  yaw_sample.relative_time = 1.4;
  yaw_sample.tractor_polygon = {{12.1, 1.15}};
  yaw.trajectory_samples.push_back(yaw_sample);

  // Planning channel: the same corner early on, then steering right so the
  // true body (corner minus the 0.3 m plan buffer) is inside the curb long
  // before reaching it.
  auto& plan = frame.mutable_ego_model()->planning_ego_predicted_trajectory;
  plan.trajectory_valid = true;
  const auto fill_plan = [&](double corner_y_at_t0, double slope) {
    plan.trajectory_samples.clear();
    for (int i = 1; i <= 20; ++i) {
      EgoPredictedTrajectorySample sample;
      sample.relative_time = 0.2 * i;
      sample.tractor_polygon = {
          {6.9 + 4.0 * sample.relative_time,
           corner_y_at_t0 + slope * sample.relative_time}};
      plan.trajectory_samples.push_back(sample);
    }
  };
  fill_plan(1.6, -0.35);

  // The plan verdict only defers while the ego tracks it.
  auto* primary = frame.mutable_primary_driver_model();
  primary->has_control_adjusted_planning_trajectory = true;
  primary->control_adjusted_planning_trajectory.push_back(
      WorldModelTrajectoryPoint{});
  primary->has_tracking_error = true;
  primary->tracking_lateral_error_m = 0.0;

  const auto run_check = [&](double plan_window_m) {
    monitor.road_departure_plan_max_abs_sample_x_m = plan_window_m;
    PlannerRoadDepartureCheck check;
    return check.Check(frame, monitor, 1.3, 0.2, 0.3);
  };

  // Legacy shared window: the plan borrows the curb ~5 m ahead and reports
  // risk, so the gate cannot defer.
  const auto legacy = run_check(5.0);
  ExpectTrue(legacy.triggered && !legacy.current_body_hit,
             "yaw-rate channel reports the distant curb");
  ExpectTrue(legacy.plan_trajectory_risk,
             "legacy 5 m plan window borrows the distant curb");
  ExpectTrue(!legacy.plan_clear_deferred,
             "plan risk blocks the deferral");

  // Tight plan window: no hard boundary within 1 m of any plan corner while
  // the body is still outside the line, so the plan is clear and the false
  // escalation is deferred.
  const auto tightened = run_check(1.0);
  ExpectTrue(tightened.triggered && tightened.raw_predicted_hit,
             "yaw-rate channel keeps the legacy window");
  ExpectTrue(!tightened.plan_trajectory_risk,
             "tight plan window rejects the curb across the virtual stretch");
  ExpectTrue(tightened.plan_clear_deferred &&
                 tightened.cap_severity_at_imminent,
             "clear plan defers the false ELKA escalation");

  // A genuine departure (plan drives straight at the curb) must still be
  // seen once a corner comes within the tight window of the hard boundary.
  fill_plan(1.15, 0.0);
  const auto genuine = run_check(1.0);
  ExpectTrue(genuine.plan_trajectory_risk,
             "tight plan window still reports a genuine departure");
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
    // The 3.6 m corridor below leaves 0.5 m on each side of the 2.6 m body, so
    // the narrow-corridor rule would drop the road departure outright. This test
    // is about which side the prediction reports, so relax that rule here.
    config.planning_monitor.road_departure_narrow_corridor_enabled = false;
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

// planning_msgs::msg::Planning::VehicleBehavior values carried by the
// /pnc/planning scenario_type field. PLATOON_TOLL_GATE is 6 there, while
// pnc::ScenarioType numbers it 9: keep the two apart in tests too.
constexpr uint32_t kPlanningScenarioPlatoon = 4;
constexpr uint32_t kPlanningScenarioTollGate = 6;

Frame MakeFrameWithPlanningScenario(uint64_t sequence_num, double timestamp_sec,
                                    uint32_t scenario_type,
                                    double planning_age_sec) {
  InputSnapshot input;
  input.planning.received = scenario_type != 0;
  input.planning.last_receive_time_sec = timestamp_sec - planning_age_sec;
  input.planning_snapshot.has_message = scenario_type != 0;
  input.planning_snapshot.scenario_type = scenario_type;
  Frame frame;
  frame.Init(sequence_num, timestamp_sec, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 5.0;
  return frame;
}

void RunRoadDepartureThreeFramesWithScenario(PlanningMonitorTask* task,
                                             uint32_t scenario_type,
                                             double planning_age_sec,
                                             Frame* last_frame) {
  GuardianOutput output;
  for (int index = 1; index <= 3; ++index) {
    Frame frame = MakeFrameWithPlanningScenario(
        index, index * 0.1, scenario_type, planning_age_sec);
    AddRoadBoundary(1.2, &frame);
    ExpectTrue(task->Execute(&frame, &output), "toll scenario road frame");
    if (index == 3) {
      *last_frame = frame;
    }
  }
}

void TestRoadDepartureSuppressedInTollScenario() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame frame;
  RunRoadDepartureThreeFramesWithScenario(&task, kPlanningScenarioTollGate, 0.0,
                                          &frame);
  ExpectTrue(!RoadDepartureActive(frame),
             "planning toll-gate scenario should suppress road departure");
  ExpectTrue(frame.primary_driver_model().issues.empty(),
             "planning toll-gate scenario should not record an issue");
  ExpectTrue(frame.road_departure_debug().toll_suppressed,
             "suppressed frame should publish the toll marker");
  ExpectTrue(frame.road_departure_debug().toll_scenario,
             "suppressed frame should name the scenario as the route");
}

void TestRoadDepartureNotSuppressedOutsideTollScenario() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame frame;
  RunRoadDepartureThreeFramesWithScenario(&task, kPlanningScenarioPlatoon, 0.0,
                                          &frame);
  ExpectTrue(RoadDepartureActive(frame),
             "platoon scenario must keep the normal road-departure verdict");
  ExpectTrue(!frame.road_departure_debug().toll_suppressed,
             "non-toll frame must not publish the toll marker");
  ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE");
}

void TestRoadDepartureTollScenarioNeedsFreshPlanning() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  Frame frame;
  // Beyond input.topic_timeout_sec the last scenario must not be held alive:
  // a dead planning topic may not blind the departure monitor.
  RunRoadDepartureThreeFramesWithScenario(&task, kPlanningScenarioTollGate, 5.0,
                                          &frame);
  ExpectTrue(RoadDepartureActive(frame),
             "stale planning must not suppress the road departure");
  ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE");
}

void TestRoadDepartureTollScenarioSwitchDisabledMatchesLegacy() {
  SafetyGuardianConfig config = MakePlanningMonitorConfig();
  config.planning_monitor.road_departure_suppress_in_toll_scenario_enabled =
      false;
  PlanningMonitorTask task(MakeInjector(config));
  Frame frame;
  RunRoadDepartureThreeFramesWithScenario(&task, kPlanningScenarioTollGate, 0.0,
                                          &frame);
  ExpectTrue(RoadDepartureActive(frame),
             "disabled switch must reproduce the legacy verdict exactly");
  ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE");
}

struct ScenarioFrameSpec {
  uint32_t scenario_type;
  double planning_age_sec;
};

// One 0.1 s cycle of the departure scenario, returned so the caller can assert
// on the frame the task actually produced.
Frame RunScenarioFrame(PlanningMonitorTask* task, int index,
                       const ScenarioFrameSpec& spec) {
  GuardianOutput output;
  Frame frame = MakeFrameWithPlanningScenario(index, index * 0.1,
                                              spec.scenario_type,
                                              spec.planning_age_sec);
  AddRoadBoundary(1.2, &frame);
  ExpectTrue(task->Execute(&frame, &output), "toll scenario frame");
  return frame;
}

void TestRoadDepartureTollScenarioHoldCoversPostExit() {
  SafetyGuardianConfig config = MakePlanningMonitorConfig();
  // 5 m/s over a 0.1 s cycle is 0.5 m per frame: 1.2 m covers the first two
  // post-exit frames (1.0 m nominal plus a floating-point margin, since the
  // travelled distance lands just above the nominal value) while the third
  // frame at 1.5 m leaves the plaza for good.
  config.planning_monitor.road_departure_toll_buffer_m = 1.2;
  PlanningMonitorTask task(MakeInjector(config));
  for (int index = 1; index <= 4; ++index) {
    const Frame frame = RunScenarioFrame(
        &task, index, {kPlanningScenarioTollGate, 0.0});
    ExpectTrue(!RoadDepartureActive(frame),
               "in-scenario frame should stay silent");
    ExpectTrue(frame.road_departure_debug().toll_scenario,
               "in-scenario frame should name the scenario");
  }
  for (int index = 5; index <= 6; ++index) {
    const Frame frame = RunScenarioFrame(
        &task, index, {kPlanningScenarioPlatoon, 0.0});
    ExpectTrue(!RoadDepartureActive(frame),
               "post-exit frame within the buffer should stay silent");
    ExpectTrue(frame.road_departure_debug().toll_suppressed,
               "held frame should publish the toll marker");
    ExpectTrue(!frame.road_departure_debug().toll_scenario,
               "held frame is no longer inside the scenario");
  }
  Frame last;
  for (int index = 7; index <= 9; ++index) {
    last = RunScenarioFrame(&task, index, {kPlanningScenarioPlatoon, 0.0});
  }
  ExpectTrue(!last.road_departure_debug().toll_suppressed,
             "hold must expire past the travelled buffer");
  ExpectTrue(RoadDepartureActive(last),
             "road departure must return once the hold expires");
  ExpectPlanningMonitorIssue(last, "PLANNER_ROAD_DEPARTURE");
}

void TestRoadDepartureTollScenarioHoldNeedsFreshPlanning() {
  PlanningMonitorTask task(MakeInjector(MakePlanningMonitorConfig()));
  for (int index = 1; index <= 3; ++index) {
    const Frame frame = RunScenarioFrame(
        &task, index, {kPlanningScenarioTollGate, 0.0});
    ExpectTrue(frame.road_departure_debug().toll_suppressed,
               "fresh toll frames should suppress");
  }
  // Planning goes silent: the last scenario says nothing about where the ego is
  // now, so the hold drops instead of riding the blind spot.
  const Frame stale =
      RunScenarioFrame(&task, 4, {kPlanningScenarioTollGate, 5.0});
  ExpectTrue(!stale.road_departure_debug().toll_suppressed,
             "stale planning must drop the toll hold");
}

// The min-alarm hold replays a real predicted TTC, so every severity cap the
// check layer decided has to travel with that payload. The platoon-follow
// plan-hug cap is one of them: without it a frame that was deliberately held at
// WARNING because the follower is executing a plan that hugs the edge replays as
// CRITICAL and arms ELKA on the case the cap exists to exclude.
void TestRoadDeparturePlanHugSurvivesMinAlarmHold() {
  TriggeredIssueHold<PlanningMonitorCheckResult> hold;
  PlanningMonitorCheckResult hit;
  hit.triggered = true;
  hit.code = "PLANNER_ROAD_DEPARTURE";
  hit.predicted_ttc_sec = 0.6;
  hit.boundary_geometry_untrusted = true;
  hit.cap_severity_at_imminent = true;
  hit.platoon_follow_plan_hug = true;
  const auto first = hold.Apply(hit, 1.0, 1.0);
  ExpectTrue(first.platoon_follow_plan_hug, "a live hit keeps its own cap");

  const auto held = hold.Apply(PlanningMonitorCheckResult{}, 1.1, 1.0);
  ExpectTrue(held.triggered, "the hold keeps the road-departure alarm alive");
  ExpectTrue(held.predicted_ttc_sec == 0.6,
             "the hold replays the predicted TTC");
  ExpectTrue(held.boundary_geometry_untrusted && held.cap_severity_at_imminent,
             "the existing caps still survive the hold");
  ExpectTrue(held.platoon_follow_plan_hug,
             "the plan-hug cap must survive the hold like the other caps");
}

// Below planning_monitor.min_ego_speed_mps the road-departure check is not
// evaluated at all, so the hold must not keep its verdict alive either: the
// replayed TTC alone is enough to arm ELKA for min_alarm_hold_sec on a monitor
// that was intentionally switched off, which is how a toll-plaza crawl produced
// CRITICAL evidence and the lateral-only brake floor.
void TestRoadDepartureHoldDropsBelowMinSpeed() {
  auto config = MakePlanningMonitorConfig();
  config.risk.min_alarm_hold_sec = 1.0;
  config.planning_monitor.road_departure_consecutive_frames = 1;
  config.planning_monitor.road_departure_upgrade_enabled = true;
  config.elka.prediction_imminent_ttc_sec = 1.7;
  config.elka.prediction_critical_ttc_sec = 0.8;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame = MakeFrame(1, 1.0);
  AddRoadBoundary(3.0, &frame);
  auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
  yaw.trajectory_valid = true;
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 0.5;
  sample.tractor_polygon = {{1.0, 2.9}};
  yaw.trajectory_samples.push_back(sample);
  ExpectTrue(task.Execute(&frame, &output), "predicted road departure executes");
  ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
                             RiskSeverity::CRITICAL);

  auto quiet = MakeFrame(2, 1.1);
  AddRoadBoundary(3.0, &quiet);
  quiet.mutable_ego_model()->state.speed_mps = 0.5;
  ExpectTrue(task.Execute(&quiet, &output), "crawl road departure executes");
  ExpectTrue(!RoadDepartureActive(quiet),
             "below the speed floor the road-departure alarm must drop");
  for (const auto& issue : quiet.primary_driver_model().issues) {
    ExpectTrue(issue.code != "PLANNER_ROAD_DEPARTURE",
               "below the speed floor no road-departure issue may be recorded");
  }
  for (const auto& evidence :
       quiet.safety_codriver_model().risk_ledger.evidences()) {
    ExpectTrue(!(evidence.type == RiskType::EGO_ROAD_DEPARTURE &&
                 evidence.severity >= RiskSeverity::IMMINENT),
               "a replayed TTC must not escalate below the speed floor");
  }
}

// A body-width corridor gives ELK no direction to steer to and the warning fires
// on boundary noise on every pass, so the road departure is dropped outright: no
// alarm, no issue, no evidence. The drop must not reach a wide corridor, a body
// already across an edge, a corridor measured on one side only, or a switch that
// is off.
void TestRoadDepartureNarrowCorridorSuppressesRoadDeparture() {
  const struct {
    double left_y;
    double right_y;  // 0 = not measured this frame
    double predicted_y;
    RiskSeverity expected;  // NONE = the road departure is dropped
    const char* what;
  } scenarios[] = {
      // 2.6 m body in a 3.0 m toll corridor: 0.2 m of room on each side.
      {1.5, -1.5, 1.45, RiskSeverity::NONE, "body-width corridor"},
      // 3.5 m corridor: 0.45 m per side, still inside the 0.5 m limit.
      {1.75, -1.75, 1.7, RiskSeverity::NONE, "3.5 m narrow lane"},
      // A 3.75 m+ corridor (0.6 m per side) keeps the full escalation.
      {3.0, -3.0, 2.9, RiskSeverity::CRITICAL, "wide corridor"},
      // Body already past the left edge: a real departure is never dropped.
      {1.25, -1.55, 1.4, RiskSeverity::CRITICAL, "body across the edge"},
      // Corridor measured on one side only: fail-safe, no suppression.
      {1.45, 0.0, 1.4, RiskSeverity::CRITICAL, "one edge missing"},
  };
  for (const auto& scenario : scenarios) {
    auto config = MakePlanningMonitorConfig();
    config.planning_monitor.road_departure_consecutive_frames = 1;
    config.planning_monitor.road_departure_upgrade_enabled = true;
    config.elka.prediction_imminent_ttc_sec = 1.7;
    config.elka.prediction_critical_ttc_sec = 0.8;
    PlanningMonitorTask task(MakeInjector(config));
    GuardianOutput output;
    auto frame = MakeFrame(1, 1.0);
    AddRoadBoundary(scenario.left_y, &frame);
    if (scenario.right_y != 0.0) {
      AddRoadBoundary(scenario.right_y, &frame);
    }
    auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
    yaw.trajectory_valid = true;
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.5;
    sample.tractor_polygon = {{1.0, scenario.predicted_y}};
    yaw.trajectory_samples.push_back(sample);
    const std::string label(scenario.what);
    ExpectTrue(task.Execute(&frame, &output), label + ": frame executes");
    if (scenario.expected == RiskSeverity::NONE) {
      ExpectTrue(!RoadDepartureActive(frame), label + ": alarm suppressed");
      ExpectTrue(frame.primary_driver_model().issues.empty(),
                 label + ": issue suppressed");
      for (const auto& evidence :
           frame.safety_codriver_model().risk_ledger.evidences()) {
        ExpectTrue(evidence.type != RiskType::EGO_ROAD_DEPARTURE,
                   label + ": evidence suppressed");
      }
      // A silent passage still has to be explainable from the frame log.
      const auto& debug = frame.road_departure_debug();
      ExpectTrue(debug.narrow_corridor, label + ": debug suppression marker");
      ExpectTrue(debug.narrow_clearance_valid &&
                 debug.narrow_left_room_m <= 0.5 &&
                 debug.narrow_right_room_m <= 0.5,
                 label + ": debug side clearances");
    } else {
      ExpectTrue(RoadDepartureActive(frame), label + ": alarm kept");
      ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
                                 scenario.expected);
    }
  }

  // The suppression is a config switch, so prove the narrow corridor still
  // alarms and escalates with it off.
  auto config = MakePlanningMonitorConfig();
  config.planning_monitor.road_departure_consecutive_frames = 1;
  config.planning_monitor.road_departure_narrow_corridor_enabled = false;
  config.elka.prediction_imminent_ttc_sec = 1.7;
  config.elka.prediction_critical_ttc_sec = 0.8;
  PlanningMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto frame = MakeFrame(1, 1.0);
  AddRoadBoundary(1.5, &frame);
  AddRoadBoundary(-1.5, &frame);
  auto& yaw = frame.mutable_ego_model()->yaw_rate_predicted_trajectory;
  yaw.trajectory_valid = true;
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 0.5;
  sample.tractor_polygon = {{1.0, 1.45}};
  yaw.trajectory_samples.push_back(sample);
  ExpectTrue(task.Execute(&frame, &output), "narrow corridor off: frame runs");
  ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
                             RiskSeverity::CRITICAL);
}

void TestRoadDepartureLaneQualitySuppressesRoadDeparture() {
  auto make_config = []() {
    auto config = MakePlanningMonitorConfig();
    config.planning_monitor.road_departure_consecutive_frames = 1;
    config.planning_monitor.road_departure_upgrade_enabled = true;
    config.elka.prediction_imminent_ttc_sec = 1.7;
    config.elka.prediction_critical_ttc_sec = 0.8;
    return config;
  };
  // A 3.0/-3.0 corridor leaves 1.7 m per side, so the narrow-corridor rule
  // cannot explain a suppression here. The predicted corner at 2.9 sits 0.1 m
  // inside the left edge, within the 0.15 m upgrade band, at a TTC of 0.5 s.
  auto fill_predicted_hit = [](Frame* frame) {
    AddRoadBoundary(3.0, frame);
    AddRoadBoundary(-3.0, frame);
    auto& yaw = frame->mutable_ego_model()->yaw_rate_predicted_trajectory;
    yaw.trajectory_valid = true;
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.5;
    sample.tractor_polygon = {{1.0, 2.9}};
    yaw.trajectory_samples.push_back(sample);
  };
  auto fill_quality = [](bool invalid, Frame* frame) {
    auto* world_model = frame->mutable_world_model();
    world_model->lane_marking_quality_invalid = invalid;
    world_model->lane_mark_count = 8;
    world_model->lane_mark_invalid_count = invalid ? 8 : 0;
  };
  auto expect_suppressed = [](const Frame& frame, const std::string& label) {
    ExpectTrue(!RoadDepartureActive(frame), label + ": alarm suppressed");
    ExpectTrue(frame.primary_driver_model().issues.empty(),
               label + ": issue suppressed");
    for (const auto& evidence :
         frame.safety_codriver_model().risk_ledger.evidences()) {
      ExpectTrue(evidence.type != RiskType::EGO_ROAD_DEPARTURE,
                 label + ": evidence suppressed");
    }
  };

  // Every channel is dropped, including the hard-obstacle ones: the boundary
  // geometry as a whole is unusable when a lane mark reports quality 0.
  const struct {
    int channel;  // 0 predicted lane, 1 current body, 2 freespace, 3 occ
    const char* what;
  } channels[] = {
      {0, "predicted lane boundary"},
      {1, "current body over the edge"},
      {2, "freespace"},
      {3, "occ guardrail"},
  };
  for (const auto& channel : channels) {
    for (bool invalid : {false, true}) {
      PlanningMonitorTask task(MakeInjector(make_config()));
      GuardianOutput output;
      auto frame = MakeFrame(1, 1.0);
      if (channel.channel == 0) {
        fill_predicted_hit(&frame);
      } else if (channel.channel == 1) {
        AddRoadBoundary(1.2, &frame);
      } else if (channel.channel == 2) {
        AddFreespaceRoad(1.0, -4.0, &frame);
      } else {
        AddOccGuardrail(1.2, &frame);
      }
      fill_quality(invalid, &frame);
      const std::string label =
          std::string(channel.what) + (invalid ? " invalid" : " valid");
      ExpectTrue(task.Execute(&frame, &output), label + ": frame executes");
      if (invalid) {
        expect_suppressed(frame, label);
        const auto& debug = frame.road_departure_debug();
        ExpectTrue(debug.lane_quality_gate_enabled &&
                       debug.lane_quality_untrusted,
                   label + ": debug suppression markers");
        ExpectTrue(debug.lane_mark_count == 8 &&
                       debug.lane_mark_invalid_count == 8,
                   label + ": debug quality counts");
      } else {
        ExpectTrue(RoadDepartureActive(frame), label + ": alarm kept");
        ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
                                   channel.channel == 0
                                       ? RiskSeverity::CRITICAL
                                       : RiskSeverity::WARNING);
        ExpectTrue(!frame.road_departure_debug().lane_quality_untrusted,
                   label + ": valid quality is not marked untrusted");
      }
    }
  }

  // The gate is a config switch: off must reproduce the legacy escalation.
  {
    auto config = make_config();
    config.planning_monitor.road_departure_lane_quality_untrust_enabled = false;
    PlanningMonitorTask task(MakeInjector(config));
    GuardianOutput output;
    auto frame = MakeFrame(1, 1.0);
    fill_predicted_hit(&frame);
    fill_quality(true, &frame);
    ExpectTrue(task.Execute(&frame, &output), "gate off: frame executes");
    ExpectPlanningMonitorIssue(frame, "PLANNER_ROAD_DEPARTURE",
                               RiskSeverity::CRITICAL);
    const auto& debug = frame.road_departure_debug();
    ExpectTrue(!debug.lane_quality_gate_enabled &&
                   !debug.lane_quality_untrusted,
               "gate off: debug stays legacy");
  }

  // A suppressed frame must not leave a held payload behind, or the next quiet
  // frame would replay a real predicted TTC and re-arm ELKA.
  {
    auto config = make_config();
    config.risk.min_alarm_hold_sec = 1.0;
    PlanningMonitorTask task(MakeInjector(config));
    GuardianOutput output;
    auto hit = MakeFrame(1, 1.0);
    fill_predicted_hit(&hit);
    fill_quality(false, &hit);
    ExpectTrue(task.Execute(&hit, &output), "hold: hit frame executes");
    ExpectTrue(RoadDepartureActive(hit), "hold: hit frame alarms");

    auto suppressed = MakeFrame(2, 1.1);
    fill_predicted_hit(&suppressed);
    fill_quality(true, &suppressed);
    ExpectTrue(task.Execute(&suppressed, &output),
               "hold: suppressed frame executes");
    expect_suppressed(suppressed, "hold");

    auto quiet = MakeFrame(3, 1.2);
    fill_quality(false, &quiet);
    ExpectTrue(task.Execute(&quiet, &output), "hold: quiet frame executes");
    ExpectTrue(!RoadDepartureActive(quiet),
               "hold: a cleared hold cannot resurrect the alarm");
  }

  // Suppressed frames do not count towards the consecutive-frame gate: once
  // quality recovers, the departure has to confirm from scratch.
  {
    auto config = make_config();
    config.planning_monitor.road_departure_consecutive_frames = 3;
    PlanningMonitorTask task(MakeInjector(config));
    GuardianOutput output;
    const bool invalid[] = {true, true, false, false, false};
    const bool expected_alarm[] = {false, false, false, false, true};
    for (int i = 0; i < 5; ++i) {
      auto frame = MakeFrame(i + 1, 1.0 + 0.1 * i);
      fill_predicted_hit(&frame);
      fill_quality(invalid[i], &frame);
      ExpectTrue(task.Execute(&frame, &output), "recovery: frame executes");
      ExpectTrue(RoadDepartureActive(frame) == expected_alarm[i],
                 "recovery frame " + std::to_string(i + 1) +
                     ": consecutive gate restarts after suppression");
    }
  }
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(planning_monitor_task_unit_test, TestPlannerSwayRecordsModelIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayRecordsModelIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayCornerOnlyDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayCornerOnlyDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayBrakeRecordsImminentIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayBrakeRecordsImminentIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayUpgradeDisabledPreservesWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayUpgradeDisabledPreservesWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayLatChannelLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayLatChannelLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayCornerMagnitudeLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayCornerMagnitudeLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayJointMagnitudeLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayJointMagnitudeLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwaySameSignBlocksJointMag) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwaySameSignBlocksJointMag();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwaySingleSwingLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwaySingleSwingLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayHoldsIssueForMinDuration) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayHoldsIssueForMinDuration();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayTypeAStillAlarmsOnTurnSignal) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayTypeAStillAlarmsOnTurnSignal();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayTypeAStillAlarmsOnLaneChangeStatus) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayTypeAStillAlarmsOnLaneChangeStatus();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayIntentSuppressesTypeB) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayIntentSuppressesTypeB();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayUsesRawPlanningPathForTracking) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayUsesRawPlanningPathForTracking();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayStillAlarmsInTrajectoryFollow) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayStillAlarmsInTrajectoryFollow();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayMinHalfCycleIgnoresPremature) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayMinHalfCycleIgnoresPremature();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerSwayResetsBelowMinSpeed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerSwayResetsBelowMinSpeed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerCrosslaneRecordsModelIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerCrosslaneRecordsModelIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerCrosslaneSkippedInTrajectoryFollow) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerCrosslaneSkippedInTrajectoryFollow();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerCrosslaneFollowSkipCanBeDisabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerCrosslaneFollowSkipCanBeDisabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlanningMonitorCanBeDisabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlanningMonitorCanBeDisabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringRecordsModelIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringRecordsModelIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringUsesSanitizedYawRate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringUsesSanitizedYawRate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringGatesAreIndependent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringGatesAreIndependent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringCurveTrackingDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringCurveTrackingDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringCurveSuppressBlocksAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringCurveSuppressBlocksAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringIntentSuppressBlocksAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringIntentSuppressBlocksAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringResidualUsesResidualTable) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringResidualUsesResidualTable();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPlannerHardSteeringFfUsesNearLookAhead) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlannerHardSteeringFfUsesNearLookAhead();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestSafetySteeringSuppressesHardSteering) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSafetySteeringSuppressesHardSteering();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestSwayAlarmSuppressesHardSteering) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSwayAlarmSuppressesHardSteering();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureLaneBoundaryLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureLaneBoundaryLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureUpgradeSwitchCapsPredictedTtc) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureUpgradeSwitchCapsPredictedTtc();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureCurveGateSuppressesPredictedElka) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureCurveGateSuppressesPredictedElka();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureCurveGateKeepsArmingAcrossDeadBand) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureCurveGateKeepsArmingAcrossDeadBand();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureCurveGateResolvesLaneCenterWithoutEgoLaneId) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureCurveGateResolvesLaneCenterWithoutEgoLaneId();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDeparturePredictedDeductsBodyBuffer) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDeparturePredictedDeductsBodyBuffer();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDeparturePlanSampleWindowRejectsDistantCurb) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDeparturePlanSampleWindowRejectsDistantCurb();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDeparturePredictionReportWindow) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDeparturePredictionReportWindow();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureWarningAndUpgradeMarginsAreIndependent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureWarningAndUpgradeMarginsAreIndependent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDeparturePredictionIndependentOfCurrentAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDeparturePredictionIndependentOfCurrentAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDeparturePredictsAllAlarmedSides) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDeparturePredictsAllAlarmedSides();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestPredictionOnlyDepartureConfirmationAndFilters) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPredictionOnlyDepartureConfirmationAndFilters();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureOccGuardrailLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureOccGuardrailLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureNonGuardrailOccIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureNonGuardrailOccIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureInsideLaneIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureInsideLaneIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureFreespaceLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureFreespaceLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureDefaultFreespaceIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureDefaultFreespaceIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureCrossableTypesIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureCrossableTypesIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureCurbTypeLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureCurbTypeLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureSuppressedInTollOn) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureSuppressedInTollOn();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureSuppressedNearTollApproachAndExit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureSuppressedNearTollApproachAndExit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureStillAlarmsFarFromToll) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureStillAlarmsFarFromToll();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureSuppressedInTollScenario) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureSuppressedInTollScenario();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureNotSuppressedOutsideTollScenario) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureNotSuppressedOutsideTollScenario();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureTollScenarioNeedsFreshPlanning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureTollScenarioNeedsFreshPlanning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureTollScenarioSwitchDisabledMatchesLegacy) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureTollScenarioSwitchDisabledMatchesLegacy();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureTollScenarioHoldCoversPostExit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureTollScenarioHoldCoversPostExit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureTollScenarioHoldNeedsFreshPlanning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureTollScenarioHoldNeedsFreshPlanning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDeparturePlanHugSurvivesMinAlarmHold) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDeparturePlanHugSurvivesMinAlarmHold();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureHoldDropsBelowMinSpeed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureHoldDropsBelowMinSpeed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureNarrowCorridorSuppressesRoadDeparture) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureNarrowCorridorSuppressesRoadDeparture();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(planning_monitor_task_unit_test, TestRoadDepartureLaneQualitySuppressesRoadDeparture) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRoadDepartureLaneQualitySuppressesRoadDeparture();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

